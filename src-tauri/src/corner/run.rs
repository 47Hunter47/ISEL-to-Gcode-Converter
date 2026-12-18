//! Stage 5 — one machining run: classification (A–D) and factor assignment.
//!
//! `Group` accumulates the points of one run as the driver walks the stream.
//! `flush` is the only entry point that classifies: only whole runs reach it,
//! because a corner is never decided from a fragment — the run itself is the
//! look-ahead window, and there is no chunking at all.
//!
//! # The four stages, in execution order
//!
//! A. `Turns::measure` — one window turn per vertex (interpolated at arc
//!    length), then two booleans per vertex:
//!    * `cand` — the turn is `spike_ratio` times larger than the turn one
//!      window away in the same direction ⇒ the turn is concentrated here;
//!    * `curve` — the path keeps turning one window away ⇒ a curved section.
//!    Vertices below `min_turn_deg` get neither (noise floor).
//!    It also measures the raw per-vertex step turn, which stage B needs.
//!
//! B. `apply_rounded_chains` — a *chain* of corner candidates is one turn seen
//!    many times: the window walk looks from each of them into the same bend.
//!    What tells a rounded turn from a sharp corner cut into fine steps is the
//!    raw step turn of a single step: a 90° corner cut in 0.1 mm steps turns
//!    90° in one step, a 0.6 mm fillet turns ~6° per step. A chain with no
//!    such step is one rounded feature and gets ONE factor from its own arc
//!    length and total turn; its long tangent keeps its feed — the tangent is
//!    not part of the turn, it only touches it.
//!
//! C. `apply_sharp_corners` — the remaining candidates are real corners: the
//!    two segments meeting at the vertex get the angle profile, and the
//!    segments one further out climb back by `ramp_mix` (the half-way step),
//!    but only while they are short (a segment is never split).
//!
//! D. `apply_curve_sections` — a maximal run of `curve` vertices is one curved
//!    section and gets ONE factor, so a polyline arc runs at a steady feed
//!    instead of a different F on every 0.3 mm point. The section's total turn
//!    is `heading(end) − heading(start)` (summing per-vertex window turns would
//!    count the same degrees three times, since the windows overlap); the
//!    radius is `arc_length / total_turn`. A curve never runs slower than the
//!    sharp corner it replaces.
//!
//! Overlapping influences take the **minimum** — the strongest reduction wins,
//! never the sum. Every stage writes into the same `factors` vec keyed by
//! segment index, and the last step maps segment → input line.
//!
//! Debugging aid: `Turns` is the whole classification; print per vertex
//! `i, p.g[i], t, raw, cand, curve, rounded` and the segment factor to see
//! which stage produced (or failed to produce) a value.

use super::geometry::{segment_len, snap, step_turns, Path};
use super::policy::{factor_with, radius_factor, CornerParams};
use super::{CornerPlan, InsertPoint, MIN_REDUCTION, TOL_MM};

/// The move that parks the tool over a dive point runs at half feed: a pass
/// must not enter a Z plunge at full speed. Only that one line, and only
/// while the park is short (`CornerParams::short_seg`) — a segment is never
/// split, so halving a long approach would slow metres of straight to pay
/// for the arrival at the dive point. The dive itself stays at the plunge
/// feed the converter times in 3D.
pub(super) const PLUNGE_PRE_FEED: f64 = 0.5;

/// The point that gives a deceleration zone a block boundary: a feed can only
/// change at a block boundary, so a segment longer than `zone` gets one point
/// `zone` away from its corner. `at_end` = the point sits before the segment's
/// end (the stretch arriving at the corner), otherwise after its start (the
/// stretch leaving the corner). `f` is the feed of the stretch that ends there.
/// The point is interpolated on the segment itself: the path is unchanged.
///
/// A segment at most `zone` long gets nothing — it is already short enough to
/// carry the corner feed from end to end.
pub(super) fn zone_insert(
    a: (f64, f64, f64),
    b: (f64, f64, f64),
    at_end: bool,
    zone: f64,
    f: f64,
) -> Option<InsertPoint> {
    let d = [b.0 - a.0, b.1 - a.1, b.2 - a.2];
    let len = d[0].hypot(d[1]).hypot(d[2]);
    // A plunge has no XY direction and no corner: never insert on one.
    if zone <= 0.0 || len <= zone + TOL_MM || d[0].hypot(d[1]) <= TOL_MM {
        return None;
    }
    let t = if at_end { 1.0 - zone / len } else { zone / len };
    Some(InsertPoint {
        p: (a.0 + d[0] * t, a.1 + d[1] * t, a.2 + d[2] * t),
        f,
        t,
    })
}

/// One continuous machining run (XY, or XYZ in scan mode). `pts[0]` is the
/// position before the first cutting move, so `lines[s]` is the input line of
/// the move `pts[s] -> pts[s+1]`.
#[derive(Default)]
pub(super) struct Group {
    pts: Vec<(f64, f64, f64)>,
    lines: Vec<u64>,
}

/// A depth-committing short move ends a run, but the tool keeps cutting
/// through it, so both ends of that break are real corners — a raster row
/// ending in a step-over at a wall, a row ending where a narrow contour turns
/// back. The per-run loops only visit points `1..n-1`, so neither end would
/// ever be classified; `plan::analyze_with` keeps this until the next run's
/// first segment supplies the outgoing direction.
pub(super) struct Break {
    /// Unit direction of the finished run's last segment (run's own mode: Z is
    /// zero in XY mode).
    pub dir: (f64, f64, f64),
    /// Input line of that segment, its length, and the depth-committing move's line.
    pub tail_line: u64,
    pub tail_len: f64,
    pub gap_line: u64,
    /// Where the finished run ended — the start of the break.
    pub start: (f64, f64, f64),
}

/// Stage A output: everything the assignment stages read about a run's
/// geometry. Kept together so a review/debug session can dump one struct
/// instead of chasing five locals.
struct Turns {
    /// Window turn per vertex (degrees; signed in XY, unsigned in 3D).
    t: Vec<f64>,
    /// Raw step turn per vertex (no window) — stage B's discriminator.
    raw: Vec<f64>,
    /// Corner candidate: turn concentrated at this vertex.
    cand: Vec<bool>,
    /// Curve vertex: the path keeps turning one window away.
    curve: Vec<bool>,
}

impl Turns {
    /// Stage A — measure the run and split every vertex into "nothing",
    /// "corner candidate" or "curve". A repeated point is the same corner
    /// again: the window walk looks through it, so it must not be counted (or
    /// applied) twice.
    fn measure(p: &Path, cp: &CornerParams) -> Turns {
        let n = p.g.len();
        let t: Vec<f64> = (0..n).map(|i| p.turn(p.cum[i])).collect();
        let mut curve = vec![false; n];
        let mut cand = vec![false; n];
        for i in 1..n - 1 {
            if p.g[i] == p.g[i - 1] {
                continue;
            }
            let a = t[i].abs();
            if a <= cp.min_turn_deg {
                continue;
            }
            // How much the path turns one window away, in the same direction: a
            // curve continues, a corner does not.
            let s = p.cum[i];
            let cont = [s - cp.window_mm, s + cp.window_mm]
                .iter()
                .map(|&x| p.turn(x))
                .filter(|&b| b != 0.0 && (b > 0.0) == (t[i] > 0.0))
                .fold(0.0f64, |m, b| m.max(b.abs()));
            if a > cp.spike_ratio * cont {
                cand[i] = true;
            } else {
                curve[i] = true;
            }
        }
        Turns {
            t,
            raw: step_turns(&p.g, p.d3),
            cand,
            curve,
        }
    }
}

impl Group {
    pub(super) fn push(&mut self, from: (f64, f64, f64), to: (f64, f64, f64), line: u64) {
        if self.pts.is_empty() {
            self.pts.push(from);
        }
        self.pts.push(to);
        self.lines.push(line);
    }

    /// True while no cutting segment has been admitted to the run yet.
    pub(super) fn pts_empty(&self) -> bool {
        self.pts.is_empty()
    }

    /// Direction of the run's last segment, in the run's own mode (Z is zero
    /// in XY mode), with that segment's input line — together with the next
    /// run's first segment it is the vertex a run break hides.
    pub(super) fn tail_dir(&self, d3: bool) -> Option<((f64, f64, f64), u64, f64)> {
        if self.pts.len() < 2 {
            return None;
        }
        let (a, b) = (self.pts[self.pts.len() - 2], self.pts[self.pts.len() - 1]);
        let mut d = (b.0 - a.0, b.1 - a.1, if d3 { b.2 - a.2 } else { 0.0 });
        let l = d.0.hypot(d.1).hypot(d.2);
        if l <= TOL_MM {
            return None;
        }
        d = (d.0 / l, d.1 / l, d.2 / l);
        Some((d, *self.lines.last()?, l))
    }

    /// Analyse the finished run: measure (A), then assign factors (B → C → D,
    /// each taking the minimum against what the previous ones wrote), then map
    /// segments to input lines.
    pub(super) fn flush(&mut self, plan: &mut CornerPlan, cp: &CornerParams, d3: bool) {
        let pts = std::mem::take(&mut self.pts);
        let lines = std::mem::take(&mut self.lines);
        if pts.len() < 3 || lines.len() < 2 {
            return;
        }
        let p = Path::new(snap(&pts, d3), cp.window_mm, d3);
        let turns = Turns::measure(&p, cp);
        let mut factors = vec![1.0f64; lines.len()];
        let mut inserts: Vec<Vec<InsertPoint>> = vec![Vec::new(); lines.len()];
        let mut rounded = vec![false; p.g.len()];

        apply_rounded_chains(&p, &pts, cp, &turns, &mut rounded, &mut factors, plan);
        apply_sharp_corners(&p, &pts, cp, &turns, &rounded, &mut factors, &mut inserts, plan);
        apply_curve_sections(&p, &pts, cp, &turns, &mut factors, plan);

        for (s, f) in factors.iter().enumerate() {
            if *f < 1.0 - 1e-9 {
                // A junction factor may already sit on this line (see
                // `plan::analyze_with`); the stronger reduction wins.
                let e = plan.factors.entry(lines[s]).or_insert(1.0);
                *e = e.min(*f);
            }
        }
        for (s, list) in inserts.iter_mut().enumerate() {
            if list.is_empty() {
                continue;
            }
            list.sort_by(|a, b| a.t.total_cmp(&b.t));
            // A corner exactly at a run boundary is judged by both this loop
            // and the break's junction rule: same point, one block boundary —
            // `add_insert` keeps the lower feed.
            for ins in list.drain(..) {
                plan.add_insert(lines[s], ins);
            }
        }
    }
}

/// Stage B — see the module doc. Marks the chain's vertices in `rounded` so
/// stage C does not treat the same turn as a chain of sharp corners.
fn apply_rounded_chains(
    p: &Path,
    pts: &[(f64, f64, f64)],
    cp: &CornerParams,
    turns: &Turns,
    rounded: &mut [bool],
    factors: &mut [f64],
    plan: &mut CornerPlan,
) {
    let d3 = p.d3;
    let n = p.g.len();
    let mut i = 1;
    while i < n - 1 {
        if !turns.cand[i] {
            i += 1;
            continue;
        }
        // The chain runs through consecutive corner candidates and stops at an
        // arc vertex or once the turn has spanned more than one window (then
        // the next candidate belongs to the next feature, not this one).
        let mut last = i;
        let mut k = i + 1;
        while k < n - 1 {
            if turns.cand[k] {
                last = k;
            } else if turns.curve[k] || p.cum[k] - p.cum[last] >= cp.window_mm {
                break; // an arc vertex, or a straight that ends the turn
            }
            k += 1;
        }
        let (max_step, total) = turns.raw[i..k]
            .iter()
            .fold((0.0f64, 0.0f64), |(m, s), &r| (m.max(r.abs()), s + r.abs()));
        let arc = p.cum[k - 1] - p.cum[i];
        // No single step turns more than `spike_ratio × min_turn` ⇒ the turn is
        // spread over the chain, so the chain is one rounded feature.
        if arc > 0.0 && total >= cp.min_turn_deg && max_step < cp.spike_ratio * cp.min_turn_deg {
            // shortcut: total counts only the steps inside the chain, so the
            // few degrees a tangent vertex adds are not in it; upgrade when a
            // measured file shows that difference matters.
            let f = factor_with(total, &cp.profile)
                .max(radius_factor(arc / total.to_radians(), cp.arc_full_radius_mm, cp.floor()));
            if f < 1.0 - MIN_REDUCTION {
                plan.arcs += 1;
                let lo = i.saturating_sub(1);
                for s in lo..=(k - 1).min(factors.len() - 1) {
                    let edge = s == lo || s == k - 1;
                    if edge && !cp.short_seg(segment_len(pts, s, d3)) {
                        continue;
                    }
                    factors[s] = factors[s].min(f);
                }
            }
            for m in i..k {
                rounded[m] = true;
            }
        }
        i = k.max(last + 1);
    }
}

/// Stage C — see the module doc. Only candidates stage B did not consume are
/// corners; a corner's own factor plus the half-way ramp on its neighbours.
fn apply_sharp_corners(
    p: &Path,
    pts: &[(f64, f64, f64)],
    cp: &CornerParams,
    turns: &Turns,
    rounded: &[bool],
    factors: &mut [f64],
    inserts: &mut [Vec<InsertPoint>],
    plan: &mut CornerPlan,
) {
    let d3 = p.d3;
    for i in 1..p.g.len() - 1 {
        if !turns.cand[i] || rounded[i] {
            continue;
        }
        // Near a short U-turn the window sees the reversal from a vertex on the
        // long straight either side of it: that vertex itself is collinear, so
        // slowing its segment is the whole-row slowdown (a raster row picked up
        // a 180 deg corner it never turns). Only a vertex whose own step turn
        // is real can be a corner; a degenerate neighbour leaves the step turn
        // undefined and is judged by the window alone.
        let adjacent_real = segment_len(pts, i - 1, d3) > TOL_MM
            && segment_len(pts, i, d3) > TOL_MM;
        if adjacent_real && turns.raw[i].abs() < cp.min_turn_deg {
            continue;
        }
        let f = factor_with(turns.t[i].abs(), &cp.profile);
        if f >= 1.0 - MIN_REDUCTION {
            continue;
        }
        // A turn with a step shorter than the analysis window beside it sits in
        // a dense feature (a raster step-over, a tip): the short step carries the
        // slow feed, and the long run next to it is split at its deceleration
        // zone instead of running a whole raster row at corner speed.
        plan.corners += 1;
        // The two segments meeting at the corner run at the corner feed; the
        // segments one further out climb back toward full feed by ramp_mix, so
        // the feed steps down and up instead of jumping.
        let half = 1.0 - (1.0 - f) * cp.ramp_mix;
        for (s, w, ramp) in [
            (i as isize - 2, half, true),
            (i as isize - 1, f, false),
            (i as isize, f, false),
            (i as isize + 1, half, true),
        ] {
            if s < 0 || s as usize >= factors.len() {
                continue;
            }
            let s = s as usize;
            let len = segment_len(pts, s, d3);
            let at_end = s as isize == i as isize - 1;
            if cp.short_seg(len) {
                factors[s] = factors[s].min(w);
                continue;
            }
            // A long segment cannot run a corner feed from end to end: that is
            // metres of straight slowed for a turn at its tip. It gets the
            // corner feed only across its deceleration zone, which needs a
            // block boundary — the point inserted here. The ramp slots of a long
            // segment get nothing (as before): the feed returns in one step.
            if ramp {
                continue;
            }
            // Zone off: the old rule, a corner between two ordinary segments
            // slows both end to end, but next to a fine step it slows neither.
            let fine = |l: f64| l > TOL_MM && l < cp.window_mm;
            if cp.decel_zone_mm <= 0.0
                && (fine(segment_len(pts, i - 1, d3)) || fine(segment_len(pts, i, d3)))
            {
                continue;
            }
            // The arriving side keeps the corner feed on its own line (the last
            // zone); the leaving side gives it to the inserted point instead, so
            // the rest of that segment returns to full feed.
            let ins = zone_insert(pts[s], pts[s + 1], at_end, cp.decel_zone_mm, if at_end { 1.0 } else { w });
            if at_end || ins.is_none() {
                factors[s] = factors[s].min(w);
            }
            if let Some(ins) = ins {
                inserts[s].push(ins);
            }
        }
    }
}

/// Stage D — see the module doc. One factor per maximal run of `curve`
/// vertices, from the section's own total turn and radius.
fn apply_curve_sections(
    p: &Path,
    pts: &[(f64, f64, f64)],
    cp: &CornerParams,
    turns: &Turns,
    factors: &mut [f64],
    plan: &mut CornerPlan,
) {
    let d3 = p.d3;
    let n = p.g.len();
    let mut i = 1;
    while i < n - 1 {
        if !turns.curve[i] {
            i += 1;
            continue;
        }
        let start = i;
        while i + 1 < n - 1 && turns.curve[i + 1] {
            i += 1;
        }
        let end = i;
        let mean = (start..=end).map(|k| turns.t[k].abs()).sum::<f64>() / (end - start + 1) as f64;
        // Two views of the same section: how sharp each window step is (the
        // angle profile), and how tight the whole turn is. The section's total
        // turn is the difference of its end headings — summing the per-vertex
        // window turns would count the same degrees three times over, since
        // those windows overlap.
        let len = p.cum[end] - p.cum[start];
        // XY: unwrap successive local headings — a closed circle turns 360
        // deg, which endpoint-only normalization aliases to zero. 3D: no
        // signed heading exists in space; the sum of raw step turns counts
        // each degree once and adds up a reversal in Z too.
        let total = if d3 {
            (start..=end).map(|k| turns.raw[k].abs()).sum::<f64>()
        } else {
            let headings: Vec<f64> = (start..=end).map(|k| p.heading(p.cum[k])).collect();
            let signed_total: f64 = headings
                .windows(2)
                .map(|w| ((w[1] - w[0] + 180.0).rem_euclid(360.0)) - 180.0)
                .sum();
            signed_total.abs()
        };
        let r = if total > 1e-6 { len / total.to_radians() } else { f64::INFINITY };
        // A curve never runs slower than a sharp corner that turns the same
        // total amount: rounding a corner must not make it slower than the
        // corner it replaced (a 90 deg turn spread over 0.1 mm steps is still
        // a 90 deg corner, and reads 0.40 here, not the radius floor).
        let f = factor_with(total, &cp.profile).max(
            factor_with(mean, &cp.profile).min(radius_factor(r, cp.arc_full_radius_mm, cp.floor())),
        );
        if f < 1.0 - MIN_REDUCTION {
            plan.arcs += 1;
            // The run's own segments, plus the one segment on each side that
            // carries the tangent point — but only when that segment is short:
            // a 12.6 mm straight leading into the arc keeps full feed.
            let lo = start.saturating_sub(1);
            for s in lo..=end.min(factors.len() - 1) {
                // Only a short segment can carry the slow feed: the section can
                // span the long straight between two curved row ends, and a
                // segment is never split, so slowing it would slow the whole
                // straight rather than the turn it leads into.
                if !cp.short_seg(segment_len(pts, s, d3)) {
                    continue;
                }
                factors[s] = factors[s].min(f);
            }
        }
        i += 1;
    }
}
