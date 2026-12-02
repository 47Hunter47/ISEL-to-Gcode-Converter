//! Optional adaptive corner feed reduction — G1 (MOVEABS) toolpath only.
//!
//! The analysis is read-only: it walks the same ISEL stream the converter
//! walks, groups continuous XY cutting moves, and returns a *relative* feed
//! factor per processed input line. No coordinate is moved, merged or dropped;
//! the converter still emits every original point of every original move — only
//! the F value on an existing line can differ.
//!
//! Direction estimation asks for the chord `window_mm` (a `CornerParams` knob)
//! of *arc length* behind and ahead of a point, interpolated along the path.
//! Both the coordinate quantum and
//! the CAM's own rounding are far below that, so they cannot be read as geometry;
//! and because the chord follows the path rather than the CAM's vertices, a
//! 100 mm straight and a 0.3 mm polyline step are measured the same way.
//!
//! The radius that decides a feed is the radius of the **commanded XY toolpath**,
//! not of the CAD contour. With cutter compensation a mirror pair of part edges
//! runs at two different radii — an outside corner at part radius + cutter
//! radius, an inside corner at part radius - cutter radius — so the concave side
//! of a pocket is legitimately slower than the convex side of the same part. The
//! analyser cannot reconstruct the nominal contour (it has no cutter diameter),
//! and the tests pin that it is orientation-blind: reflecting a path, or cutting
//! the same circle clockwise instead of counter-clockwise, changes no factor.
//!
//! A file whose cutting steps mostly travel in Z as steeply as they travel in
//! plane is a simultaneous-XYZ surface scan, not a contour program. Such a
//! run is measured in full 3D: turn, arc length and radius all include Z, a
//! steep short step is a cut rather than a plunge, and a curved section's
//! total comes from its raw step turns (a 3D bend has no single signed heading
//! to unwrap). The mode is detected per machining run — the MOVEABS stream
//! between rapids, arcs, spindle and pass-through commands — from that run's
//! own move statistics, so a program that scans one surface and mills another
//! gets 3D mode only where the scan is, and contour runs keep the XY-only
//! geometry, the plunge rule and the goldens exactly.
//!
//! A sharp corner and a polyline arc both turn the direction; at a 1 mm chord a
//! small arc turns as much as a corner does. What separates them is where the
//! turn sits: a corner concentrates it at one point (the path a window away is
//! straight), an arc spreads it (the path a window away turns the same amount).
//! Corners get the angle profile; an arc gets ONE factor from its mean turn, so
//! it runs at a steady feed instead of a different F on every point. A turn whose
//! steps each turn a few degrees is an arc even when the window walk flags every
//! one of them as a corner, and a short move that commits depth is a plunge rather
//! than a cut, so it ends a run instead of stitching two passes into one path.
//!
//! A run can also end where a short move commits depth while the tool keeps
//! cutting — a raster row reaching a wall, or a row ending where a narrow
//! contour turns back. That break hides a vertex: the per-run loops only visit
//! the points inside a run, so the reversal sat in the gap between two runs and
//! was never classified. It is judged from the finished run's tail into the
//! break and out of it, on the segments short enough to slow; the long rows that
//! meet a plain step-over keep their feed, because a segment is never split and
//! slowing a whole row for a pass-end U-turn is the straight-line slowdown that
//! was reported before.

use crate::convert::parse_coord;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Same-point threshold. Output coordinates carry 3 decimals.
const TOL_MM: f64 = 1e-3;
/// Reductions smaller than this are not worth an F command: they would litter
/// the file (and the machine) with 1 % feed steps.
const MIN_REDUCTION: f64 = 0.01;
/// Classification grid. Both the CAM's own coordinate rounding (0.001 mm) and the
/// cutter's practical resolution are far below this, so 0.01 mm is used as the
/// noise floor for classification — not as a claim about machine resolution.
/// Used for the analysis only — the emitted coordinates are untouched.
const SNAP_MM: f64 = 0.01;
/// The move that parks the tool over a dive point runs at half feed: a pass
/// must not enter a Z plunge at full speed. Only that one line; the dive
/// itself stays at the plunge feed the converter times in 3D.
const PLUNGE_PRE_FEED: f64 = 0.5;

/// The tunable policy of corner feed reduction: every number that used to be a
/// `const` in this file. They are policy, not physics — the defaults are what
/// measured well on real ISEL/CAM output. Serialized so the UI can edit each
/// one; whatever comes back goes through `cleaned()` before it is used.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default = "CornerParams::default", rename_all = "camelCase")]
pub struct CornerParams {
    /// Chord length for direction estimation, mm of arc length. Chosen at the
    /// same order as the output coordinate resolution (1 µm) times a thousand:
    /// noise of a few µm is then worth a few hundredths of a degree, while a
    /// real turn inside this distance is still measured in tens of degrees.
    pub window_mm: f64,
    /// A turn smaller than this is noise; a curved section's mean is measured
    /// with the same floor, so a gentle arc stays at full feed.
    pub min_turn_deg: f64,
    /// A corner turns this much more than the path one window away. An arc
    /// turns a similar amount there, so it never passes.
    pub spike_ratio: f64,
    /// The half-way feed step out of a corner only pays off on the dense
    /// geometry around it. Segments are never split, so on a long straight it
    /// would slow down metres of unrelated path; above this length the feed
    /// returns in one step.
    pub ramp_max_seg_mm: f64,
    /// How far the segments flanking a corner climb back toward full feed:
    /// 0.5 is the half-way step, 0 steps straight back, 1 keeps them at the
    /// corner feed.
    pub ramp_mix: f64,
    /// A curved section at or above this radius keeps full feed; below it the
    /// feed follows `sqrt(r / arc_full_radius_mm)`. The square root is the
    /// shape of an acceleration limit (v = sqrt(a·r)) but the machine's
    /// acceleration is unknown, so this radius is a policy value, not a machine
    /// parameter. It makes a tight rounded U-turn slow (r=0.6 mm -> 25 %) and a
    /// broad one keep speed (r=50 mm -> 100 %).
    pub arc_full_radius_mm: f64,
    /// Angle profile: (turn degrees, feed factor) stops, linearly interpolated
    /// between them; the reversal floor is its sharpest factor.
    pub profile: Vec<(f64, f64)>,
}

impl Default for CornerParams {
    fn default() -> Self {
        CornerParams {
            window_mm: 1.0,
            min_turn_deg: 12.0,
            spike_ratio: 1.7,
            ramp_max_seg_mm: 4.0,
            ramp_mix: 0.5,
            arc_full_radius_mm: 15.0,
            profile: PROFILE.to_vec(),
        }
    }
}

fn num(v: f64, def: f64, lo: f64, hi: f64) -> f64 {
    if v.is_finite() {
        v.clamp(lo, hi)
    } else {
        def
    }
}

impl CornerParams {
    /// Clamp UI input to ranges the classifier survives: a non-finite or
    /// out-of-range number must not blind detection, and the profile always
    /// keeps a 0° head and a 180° tail so no lookup extrapolates above 1.
    pub fn cleaned(&self) -> CornerParams {
        let d = CornerParams::default();
        let mut profile: Vec<(f64, f64)> = self
            .profile
            .iter()
            .filter(|(a, f)| a.is_finite() && f.is_finite())
            .map(|(a, f)| (a.clamp(0.0, 180.0), f.clamp(0.01, 1.0)))
            .collect();
        profile.sort_by(|a, b| a.0.total_cmp(&b.0));
        profile.dedup_by(|a, b| a.0 == b.0);
        if profile.first().map_or(true, |r| r.0 > 0.0) {
            profile.insert(0, (0.0, 1.0));
        }
        if profile.last().map_or(true, |r| r.0 < 180.0) {
            let tail = profile.last().map_or(1.0, |r| r.1);
            profile.push((180.0, tail));
        }
        CornerParams {
            window_mm: num(self.window_mm, d.window_mm, 0.05, 20.0),
            min_turn_deg: num(self.min_turn_deg, d.min_turn_deg, 1.0, 90.0),
            spike_ratio: num(self.spike_ratio, d.spike_ratio, 1.0, 10.0),
            ramp_max_seg_mm: num(self.ramp_max_seg_mm, d.ramp_max_seg_mm, 0.0, 100.0),
            ramp_mix: num(self.ramp_mix, d.ramp_mix, 0.0, 1.0),
            arc_full_radius_mm: num(self.arc_full_radius_mm, d.arc_full_radius_mm, 0.05, 1000.0),
            profile,
        }
    }

    /// Sharpest factor the profile can hand out: the floor every rule shares.
    fn floor(&self) -> f64 {
        self.profile.iter().fold(1.0f64, |m, &(_, f)| m.min(f))
    }
}

/// Feed factor for a curved section of radius `r`: never above 1, never below
/// the sharpest stop of the angle profile.
fn radius_factor(r: f64, full_radius_mm: f64, floor: f64) -> f64 {
    if r >= full_radius_mm {
        1.0
    } else {
        (r / full_radius_mm).sqrt().clamp(floor, 1.0)
    }
}

/// Direction change (degrees) -> feed factor. 0 = straight, 180 = reversal.
/// Values below 10° are treated as noise, hence the flat 100 % head. The
/// frozen default profile the golden tests pin; conversions run on the
/// user-edited copy in `CornerParams`.
const PROFILE: [(f64, f64); 9] = [
    (0.0, 1.0),
    (10.0, 1.0),
    (30.0, 0.9),
    (45.0, 0.75),
    (60.0, 0.6),
    (90.0, 0.4),
    (120.0, 0.3),
    (150.0, 0.25),
    (180.0, 0.25),
];

/// Feed factor for a direction change of `deg` degrees against the frozen
/// default profile, linearly interpolated between the stops (so 89.7° and
/// 90.3° stay within ~0.3 % of 0.40). Pinned by the tests; conversions use
/// `factor_with` with the user-edited profile.
pub fn factor_for(deg: f64) -> f64 {
    factor_with(deg, &PROFILE)
}

fn factor_with(deg: f64, profile: &[(f64, f64)]) -> f64 {
    let d = deg.clamp(0.0, 180.0);
    for w in profile.windows(2) {
        let ((d0, f0), (d1, f1)) = (w[0], w[1]);
        if d <= d1 {
            return f0 + (f1 - f0) * (d - d0) / (d1 - d0);
        }
    }
    profile.last().map(|w| w.1).unwrap_or(1.0)
}

/// Feed factors keyed by processed input line (the 1-based ordinal of a
/// non-blank, non-comment line, i.e. the same `processed` counter the converter
/// uses), plus how many corners and curved sections were found.
pub struct CornerPlan {
    pub factors: HashMap<u64, f64>,
    pub corners: usize,
    pub arcs: usize,
    /// True when the file was planned as a simultaneous-XYZ surface scan (see
    /// `is_scan`): the factors come from the 3D path, not the XY projection.
    pub scan3d: bool,
}

/// One continuous machining run (XY, or XYZ in scan mode). `pts[0]` is the
/// position before the first cutting move, so `lines[s]` is the input line of
/// the move `pts[s] -> pts[s+1]`.
#[derive(Default)]
struct Group {
    pts: Vec<(f64, f64, f64)>,
    lines: Vec<u64>,
}

/// A depth-committing short move ends a run, but the tool keeps cutting
/// through it, so both ends of that break are real corners — a raster row
/// ending in a step-over at a wall, a row ending where a narrow contour turns
/// back. The per-run loops only visit points `1..n-1`, so neither end would
/// ever be classified; kept until the next run's first segment supplies the
/// outgoing direction.
struct Break {
    /// Unit direction of the finished run's last segment (run's own mode: Z is
    /// zero in XY mode).
    dir: (f64, f64, f64),
    /// Input line of that segment, its length, and the depth-committing move's line.
    tail_line: u64,
    tail_len: f64,
    gap_line: u64,
    /// Where the finished run ended — the start of the break.
    start: (f64, f64, f64),
}

/// Turn between two unit directions, degrees. 3D is unsigned (a bend in space
/// has no side); XY is signed in the classifier's convention, so the magnitude
/// is what a feed decision reads.
fn turn_deg(a: (f64, f64, f64), b: (f64, f64, f64), d3: bool) -> f64 {
    if d3 {
        let (cx, cy, cz) = (
            a.1 * b.2 - a.2 * b.1,
            a.2 * b.0 - a.0 * b.2,
            a.0 * b.1 - a.1 * b.0,
        );
        cx.hypot(cy).hypot(cz).atan2(a.0 * b.0 + a.1 * b.1 + a.2 * b.2).to_degrees()
    } else {
        (a.0 * b.1 - a.1 * b.0).atan2(a.0 * b.0 + a.1 * b.1).to_degrees().abs()
    }
}

/// The run as a path parameterised by arc length, so a direction can be asked
/// for at any distance along it — not only at the CAM's own vertices. That is
/// what makes a 100 mm straight and a 0.3 mm polyline step comparable: "1 mm
/// back" then always lands on the geometry itself. In 3D mode the arc length,
/// the chords and the turn all include Z; in XY mode Z is carried but never
/// enters a formula.
struct Path {
    g: Vec<(f64, f64, f64)>,
    /// cum[i] = arc length from the run's start to vertex i.
    cum: Vec<f64>,
    /// Chord half-length for turn/heading, from CornerParams.
    window: f64,
    d3: bool,
}

impl Path {
    fn new(g: Vec<(f64, f64, f64)>, window: f64, d3: bool) -> Self {
        let mut cum = Vec::with_capacity(g.len());
        cum.push(0.0);
        for i in 1..g.len() {
            let d = (g[i].0 - g[i - 1].0).hypot(g[i].1 - g[i - 1].1);
            let d = if d3 { (g[i].2 - g[i - 1].2).hypot(d) } else { d };
            cum.push(cum[i - 1] + d);
        }
        Path { g, cum, window, d3 }
    }

    fn total(&self) -> f64 {
        *self.cum.last().unwrap_or(&0.0)
    }

    /// Point at arc length `s` (clamped to the run).
    fn at(&self, s: f64) -> (f64, f64, f64) {
        let s = s.clamp(0.0, self.total());
        if s <= 0.0 {
            return self.g[0];
        }
        // last vertex whose arc length is <= s (clamped, so s == total is legal)
        let i = (self.cum.partition_point(|&c| c <= s) - 1).min(self.g.len() - 2);
        let (a, b) = (self.g[i], self.g[i + 1]);
        let seg = self.cum[i + 1] - self.cum[i];
        let f = if seg > 0.0 { (s - self.cum[i]) / seg } else { 0.0 };
        (
            a.0 + (b.0 - a.0) * f,
            a.1 + (b.1 - a.1) * f,
            if self.d3 { a.2 + (b.2 - a.2) * f } else { 0.0 },
        )
    }

    /// Direction change (degrees) at arc length `s`, from the chord `window`
    /// behind to the chord `window` ahead. XY mode: signed (+ = left). 3D mode:
    /// unsigned — a spatial bend has no single side, and every classifier use
    /// takes |turn| anyway, which is also what keeps the 3D plan orientation-
    /// blind (mirror and reversal produce the same angles).
    fn turn(&self, s: f64) -> f64 {
        let b = self.at(s - self.window);
        let p = self.at(s);
        let a = self.at(s + self.window);
        let (ax, ay) = (p.0 - b.0, p.1 - b.1);
        let (bx, by) = (a.0 - p.0, a.1 - p.1);
        let (la, lb) = (ax.hypot(ay), bx.hypot(by));
        if self.d3 {
            let (az, bz) = (p.2 - b.2, a.2 - p.2);
            let (la, lb) = (la.hypot(az), lb.hypot(bz));
            if la <= TOL_MM || lb <= TOL_MM {
                return 0.0; // no direction on one side: run end or a degenerate point
            }
            let (cx, cy, cz) = (ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx);
            return cx.hypot(cy).hypot(cz).atan2(ax * bx + ay * by + az * bz).to_degrees();
        }
        if la <= TOL_MM || lb <= TOL_MM {
            return 0.0; // no direction on one side: run end or a degenerate point
        }
        (ax * by - ay * bx).atan2(ax * bx + ay * by).to_degrees()
    }

    /// Heading (degrees) at arc length `s`, over a short chord. The difference
    /// between two headings is the turn of the path between them — counted once,
    /// unlike summing per-vertex window turns, whose windows overlap. XY mode
    /// only: 3D sections total their raw step turns instead (no signed heading
    /// exists in space).
    fn heading(&self, s: f64) -> f64 {
        let b = self.at(s - self.window);
        let a = self.at(s + self.window);
        (a.1 - b.1).atan2(a.0 - b.0).to_degrees()
    }
}

/// Classification copy of the run: quantised to the machine's step, so CAM
/// rounding (0.001 mm) cannot show up as geometry. The output never sees this.
fn snap(g: &[(f64, f64, f64)], d3: bool) -> Vec<(f64, f64, f64)> {
    g.iter()
        .map(|&(x, y, z)| {
            (
                (x / SNAP_MM).round() * SNAP_MM,
                (y / SNAP_MM).round() * SNAP_MM,
                if d3 { (z / SNAP_MM).round() * SNAP_MM } else { 0.0 },
            )
        })
        .collect()
}

impl Group {
    fn push(&mut self, from: (f64, f64, f64), to: (f64, f64, f64), line: u64) {
        if self.pts.is_empty() {
            self.pts.push(from);
        }
        self.pts.push(to);
        self.lines.push(line);
    }

    /// Analyse the finished run. Only whole runs reach here: a corner is never
    /// decided from a fragment, whatever the file size, because there is no
    /// chunking at all (the run itself is the look-ahead window).
    ///
    /// A corner and a polyline arc both show a direction change, and at a 1 mm
    /// chord a small arc turns as sharply as a corner (this file's r=2.7 mm
    /// arcs read 22° per window). What separates them is *where* the turn sits:
    /// a corner is concentrated at one vertex, so the path a window away is
    /// straight; an arc turns a similar amount at the window point too.
    fn flush(&mut self, plan: &mut CornerPlan, cp: &CornerParams, d3: bool) {
        let pts = std::mem::take(&mut self.pts);
        let lines = std::mem::take(&mut self.lines);
        if pts.len() < 3 || lines.len() < 2 {
            return;
        }
        let p = Path::new(snap(&pts, d3), cp.window_mm, d3);
        let n = p.g.len();
        let t: Vec<f64> = (0..n).map(|i| p.turn(p.cum[i])).collect();
        let mut factors = vec![1.0f64; lines.len()];
        let mut curve = vec![false; n];
        let mut cand = vec![false; n];
        for i in 1..n - 1 {
            // A repeated point is the same corner again: the window walk looks
            // through it, so it must not be counted (or applied) twice.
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
        // A corner candidate that has neighbours is not one corner: the window
        // walk looks from each of them into the same turn, so a chain of them is
        // one turn seen many times. What tells a rounded turn from a sharp corner
        // cut into fine steps is the turn of a single step (no window): a 90 deg
        // corner cut in 0.1 mm steps turns 90 deg in one step, Mert's tip
        // (r=0.59 mm, 0.13 mm steps) turns 6 deg per step. A chain with no such
        // step is one curved section: it gets one factor from its own arc and its
        // own total turn, and the long straight tangent to it keeps its feed —
        // that straight is not part of the turn, it only touches it.
        let raw = step_turns(&p.g, d3);
        let mut rounded = vec![false; n];
        let mut i = 1;
        while i < n - 1 {
            if !cand[i] {
                i += 1;
                continue;
            }
            let mut last = i;
            let mut k = i + 1;
            while k < n - 1 {
                if cand[k] {
                    last = k;
                } else if curve[k] || p.cum[k] - p.cum[last] >= cp.window_mm {
                    break; // an arc vertex, or a straight that ends the turn
                }
                k += 1;
            }
            let (max_step, total) = raw[i..k]
                .iter()
                .fold((0.0f64, 0.0f64), |(m, s), &r| (m.max(r.abs()), s + r.abs()));
            let arc = p.cum[k - 1] - p.cum[i];
            if arc > 0.0
                && total >= cp.min_turn_deg
                && max_step < cp.spike_ratio * cp.min_turn_deg
            {
                // shortcut: total counts only the steps inside the chain, so the
                // few degrees a tangent vertex adds are not in it; upgrade when a
                // measured file shows that difference matters.
                let f = factor_with(total, &cp.profile)
                    .max(radius_factor(
                        arc / total.to_radians(),
                        cp.arc_full_radius_mm,
                        cp.floor(),
                    ));
                if f < 1.0 - MIN_REDUCTION {
                    plan.arcs += 1;
                    let lo = i.saturating_sub(1);
                    for s in lo..=(k - 1).min(factors.len() - 1) {
                        let edge = s == lo || s == k - 1;
                        if edge && segment_len(&pts, s, d3) > cp.ramp_max_seg_mm {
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
        for i in 1..n - 1 {
            if !cand[i] || rounded[i] {
                continue;
            }
            let f = factor_with(t[i].abs(), &cp.profile);
            if f >= 1.0 - MIN_REDUCTION {
                continue;
            }
            plan.corners += 1;
            // The two segments meeting at the corner run at the corner feed;
            // the segments one further out climb back toward full feed by
            // ramp_mix, so the feed steps down and up instead of jumping.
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
                if ramp && segment_len(&pts, s, d3) > cp.ramp_max_seg_mm {
                    continue;
                }
                factors[s] = factors[s].min(w);
            }
        }
        // A curved section gets ONE factor from its mean turn, applied to the
        // segments the curve actually owns: a polyline arc then runs at a steady
        // feed instead of a different F on every 0.3 mm point, and the straight
        // that leads into it keeps full feed (its segment is not in the run).
        let mut i = 1;
        while i < n - 1 {
            if !curve[i] {
                i += 1;
                continue;
            }
            let start = i;
            while i + 1 < n - 1 && curve[i + 1] {
                i += 1;
            }
            let end = i;
            let mean = (start..=end).map(|k| t[k].abs()).sum::<f64>() / (end - start + 1) as f64;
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
                (start..=end).map(|k| raw[k].abs()).sum::<f64>()
            } else {
                let headings: Vec<f64> = (start..=end)
                    .map(|k| p.heading(p.cum[k]))
                    .collect();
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
            let f = factor_with(total, &cp.profile)
                .max(factor_with(mean, &cp.profile).min(radius_factor(r, cp.arc_full_radius_mm, cp.floor())));
            if f < 1.0 - MIN_REDUCTION {
                plan.arcs += 1;
                // The run's own segments, plus the one segment on each side that
                // carries the tangent point — but only when that segment is short:
                // a 12.6 mm straight leading into the arc keeps full feed.
                let lo = start.saturating_sub(1);
                for s in lo..=end.min(factors.len() - 1) {
                    let edge = s == lo || s == end;
                    if edge && segment_len(&pts, s, d3) > cp.ramp_max_seg_mm {
                        continue;
                    }
                    factors[s] = factors[s].min(f);
                }
            }
            i += 1;
        }
        for (s, f) in factors.iter().enumerate() {
            if *f < 1.0 - 1e-9 {
                // A junction factor may already sit on this line (see
                // `junction` in `analyze_with`); the stronger reduction wins.
                let e = plan.factors.entry(lines[s]).or_insert(1.0);
                *e = e.min(*f);
            }
        }
    }

    /// Direction of the run's last segment, in the run's own mode (Z is zero
    /// in XY mode), with that segment's input line — together with the next
    /// run's first segment it is the vertex a run break hides.
    fn tail_dir(&self, d3: bool) -> Option<((f64, f64, f64), u64, f64)> {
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
}

/// Plan the whole file before any G-code is written, with the default policy.
pub fn analyze(text: &str) -> CornerPlan {
    analyze_with(text, &CornerParams::default())
}

/// Plan with `params` instead of the defaults; they are `cleaned()` here, so
/// callers may pass anything the UI produced.
pub fn analyze_with(text: &str, params: &CornerParams) -> CornerPlan {
    let p = params.cleaned();
    let floor = p.floor();
    let runs = scan_runs(text, &p);
    let mut plan = CornerPlan {
        factors: HashMap::new(),
        corners: 0,
        arcs: 0,
        scan3d: runs.values().any(|v| *v),
    };
    let mut group = Group::default();
    // A depth-committing short move ends a run, but the tool keeps cutting: on
    // a raster pass the row ends in a 0.1-0.4 mm step-over (usually with a Z
    // step) and the tool reverses into the next row, and at a narrow tip the
    // row ends where the contour turns back. The per-run loops only visit the
    // points 1..n-1, so that vertex would never be classified and the machine
    // would take the reversal at full feed. Keep the closed run's tail
    // direction so the junction can be judged when the next run's first
    // segment appears; a rapid or any other command clears it, because there
    // the tool does not continue along the path.
    let mut junction: Option<Break> = None;
    // XY mode: Z never participates in the geometry, it can only end a run.
    // Scan mode (see `scan_runs`, or the module doc) measures the full 3D
    // path — per run, never for the whole file at once. `run_key` marks the
    // run the group belongs to and `d3` is that run's flag.
    let mut pos = WorkPos::new();
    let mut run_key: u64 = 0;
    let mut d3 = false;
    let mut active_wcs: Option<f64> = None;
    let mut processed: u64 = 0;
    // Close the group and the run it was accumulating: any command boundary
    // ends both, so the next MOVEABS starts a fresh run and re-reads the mode.
    macro_rules! end_run {
        () => {
            group.flush(&mut plan, &p, d3);
            run_key = 0;
            d3 = false;
            junction = None;
        };
    }
    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with(';') {
            continue;
        }
        processed += 1;
        if line.starts_with("MOVEABS") {
            if run_key == 0 {
                run_key = processed;
                d3 = *runs.get(&processed).unwrap_or(&false);
            }
            let cc = parse_coord(line, &['X', 'Y', 'Z']);
            let target = (
                cc.get(&'X').copied().unwrap_or(pos.xyz.0),
                cc.get(&'Y').copied().unwrap_or(pos.xyz.1),
                cc.get(&'Z').copied().unwrap_or(pos.xyz.2),
            );
            match move_deltas(&pos, &cc) {
                // The move starts from a point the analyser cannot place
                // (a G53 block or an offset switch that no move has
                // re-established yet): no segment may bridge onto it, so the
                // run picks up from the move that starts at this endpoint.
                None => {
                    group.flush(&mut plan, &p, d3);
                    junction = None;
                }
                Some((xy_step, dz)) => {
                    if xy_step > TOL_MM
                        && ((d3 && pos.ok[2])
                            || xy_step >= p.window_mm
                            || dz.map_or(false, |dz| dz.abs() * 2.0 <= xy_step))
                    {
                        // First segment of a run that follows a depth-committing
                        // break: judge both ends of the break — the finished
                        // run's tail into the step-over, and the step-over into
                        // this segment. Both are corners the per-run loops
                        // cannot see (see `junction`).
                        if group.pts.is_empty() {
                            if let Some(b) = junction.take() {
                                let gap = (
                                    pos.xyz.0 - b.start.0,
                                    pos.xyz.1 - b.start.1,
                                    pos.xyz.2 - b.start.2,
                                );
                                let mut e = (target.0 - pos.xyz.0, target.1 - pos.xyz.1, 0.0);
                                if d3 {
                                    e.2 = target.2 - pos.xyz.2;
                                }
                                let le = e.0.hypot(e.1).hypot(e.2);
                                let lg = gap.0.hypot(gap.1).hypot(gap.2);
                                let short = |l: f64| l <= p.ramp_max_seg_mm;
                                // A pass end — two long rows meeting a step-over —
                                // is a reversal the controller makes on its own,
                                // and slowing the rows for it is the straight-line
                                // slowdown. Only a break whose vertex sits on a
                                // short segment (a wall lead-in, a narrow tip) is a
                                // cutting corner; even then a long segment keeps
                                // its feed, because a segment is never split.
                                if le > TOL_MM && (short(b.tail_len) || short(le)) {
                                    let unit = |v: (f64, f64, f64), l: f64| (v.0 / l, v.1 / l, v.2 / l);
                                    let head = unit(e, le);
                                    let mut corner = |deg: f64, a: (u64, f64), c: (u64, f64)| {
                                        let f = factor_with(deg, &p.profile);
                                        if deg > p.min_turn_deg && f < 1.0 - MIN_REDUCTION {
                                            plan.corners += 1;
                                            for (key, len) in [a, c] {
                                                if short(len) {
                                                    let e = plan.factors.entry(key).or_insert(1.0);
                                                    *e = e.min(f);
                                                }
                                            }
                                        }
                                    };
                                    if lg > TOL_MM {
                                        let g = unit(gap, lg);
                                        let (t1, t2) = (turn_deg(b.dir, g, d3), turn_deg(g, head, d3));
                                        corner(t1, (b.tail_line, b.tail_len), (b.gap_line, lg));
                                        corner(t2, (b.gap_line, lg), (processed, le));
                                    } else {
                                        // A gap that only plunges leaves no XY
                                        // direction: the runs meet head on.
                                        corner(turn_deg(b.dir, head, d3), (b.tail_line, b.tail_len), (processed, le));
                                    }
                                }
                            }
                        }
                        group.push(pos.xyz, target, processed);
                    } else if cc.contains_key(&'Z') && dz.map_or(true, |dz| dz.abs() > TOL_MM) {
                        // X/Y repeated with Z moving — or with a Z word whose
                        // step cannot even be measured (unknown start): that
                        // is a plunge, not a zero length cut. It must never
                        // inherit a corner feed (the converter times it in
                        // 3D), so the run ends here. An unchanged Z word is
                        // not a plunge: the same position written twice must
                        // not break the run (the segment it would add is zero
                        // length anyway). A downward plunge on a line that
                        // moves nothing but Z also halves the feed of the move
                        // that parks the tool over the dive point: the machine
                        // must not enter a new depth at full cutting speed.
                        // Only that one line. A jog carries XY motion and is a
                        // step-over, not a dive; a retract (Z up), a level
                        // change at a rapid (FASTABS reopens the run with no
                        // prior line), or a dive reached with the Z step
                        // unmeasurable never trigger the halving.
                        let diving = xy_step <= TOL_MM && dz.map_or(false, |dz| dz < 0.0);
                        let park_line = group.lines.last().copied();
                        if let Some((dir, tail_line, tail_len)) = group.tail_dir(d3) {
                            junction = Some(Break {
                                dir,
                                tail_line,
                                tail_len,
                                gap_line: processed,
                                start: pos.xyz,
                            });
                        }
                        group.flush(&mut plan, &p, d3);
                        if diving {
                            if let Some(line) = park_line {
                                let f = plan
                                    .factors
                                    .get(&line)
                                    .copied()
                                    .unwrap_or(1.0)
                                    .min(PLUNGE_PRE_FEED);
                                plan.factors.insert(line, f);
                            }
                        }
                    }
                    // A duplicate point with no Z change is neither: it is
                    // skipped and the run continues, so it cannot break a
                    // corner in two.
                }
            }
            pos.apply(&cc);
        } else if line.starts_with("FASTABS") {
            end_run!();
            let cc = parse_coord(line, &['X', 'Y', 'Z']);
            pos.apply(&cc);
        } else if line.starts_with("CWABS") || line.starts_with("CCWABS") {
            end_run!();
            // An arc is one input line but many G1 moves in linearised output, so
            // it gets a single factor of its own, keyed by that line: a tight
            // rounded U-turn must slow down even in G1 mode.
            let cc = parse_coord(line, &['X', 'Y', 'Z']);
            let ij = parse_coord(line, &['I', 'J']);
            let end = (
                cc.get(&'X').copied().unwrap_or(pos.xyz.0),
                cc.get(&'Y').copied().unwrap_or(pos.xyz.1),
            );
            let center = (
                ij.get(&'I').copied().unwrap_or(0.0),
                ij.get(&'J').copied().unwrap_or(0.0),
            );
            let start = pos.xyz;
            let r = (start.0 - center.0).hypot(start.1 - center.1);
            let r_end = (end.0 - center.0).hypot(end.1 - center.1);
            // The I/J centre has to be the centre of THIS block's arc. An
            // endpoint that is not on that circle is not a circular arc — the
            // engine draws the start-radius circle and then jumps to the
            // endpoint — so no curvature feed is claimed for it rather than a
            // plausible-looking factor invented from half the geometry.
            let circular = (r_end - r).abs() <= (r * 0.01).max(TOL_MM);
            // The same window turn every polyline arc is judged by: a chord of
            // `window_mm` on a circle of radius r turns w/r radians, and an arc
            // whose own sweep is shorter cannot turn more than it sweeps. Below
            // `min_turn_deg` the classifier calls it a straight line, so one
            // CWABS block must not be slowed where the same geometry linearised
            // into MOVEABS points stays at full feed.
            let sweep_deg = {
                let a0 = (start.1 - center.1).atan2(start.0 - center.0);
                let mut a1 = (end.1 - center.1).atan2(end.0 - center.0);
                if line.starts_with("CWABS") {
                    if a1 >= a0 {
                        a1 -= std::f64::consts::TAU;
                    }
                } else if a1 <= a0 {
                    a1 += std::f64::consts::TAU;
                }
                (a1 - a0).abs().to_degrees()
            };
            let turn_deg = if r > TOL_MM {
                (p.window_mm / r).to_degrees().min(sweep_deg)
            } else {
                0.0
            };
            // A start point invalidated by G53 or an offset switch makes the
            // radius (and with it the factor) a guess about geometry the
            // converter cannot place: claim nothing.
            if pos.ok[0] && pos.ok[1] && r > TOL_MM && circular && turn_deg > p.min_turn_deg {
                let f = radius_factor(r, p.arc_full_radius_mm, floor);
                if f < 1.0 - MIN_REDUCTION {
                    plan.factors.insert(processed, f);
                    plan.arcs += 1;
                }
            }
            pos.apply(&cc);
        } else if line.starts_with("SPINDLE ") {
            end_run!();
        } else if line.starts_with("VEL") {
            // VEL deliberately does not split: the factors are relative to whatever
            // feed is in force when the line is emitted, so the geometry (and the
            // corners on it) continues across a feed change.
        } else {
            // Any other command (tool change, plane, end of program, an ISEL code
            // this build does not know) ends the run: two XY moves are never
            // bridged across a command whose meaning is not understood. The
            // coordinate-state commands among them also move the work datum:
            // a G53 block voids the work value of the axes it moved, and
            // activating another G54-G59.9 offset voids the whole position.
            end_run!();
            if let Some(code) = line.strip_prefix('@') {
                if let Some(rest) = code.strip_prefix("G53") {
                    pos.invalidate(&parse_coord(&format!("G53{}", rest), &['X', 'Y', 'Z']));
                } else if let Some(g) = wcs_of(code) {
                    if active_wcs.replace(g) != Some(g) {
                        pos.ok = [false; 3];
                    }
                }
            }
        }
    }
    group.flush(&mut plan, &p, d3);
    plan
}

/// Minimum XY step length (mm) with real Z motion for a move to count as
/// simultaneous-XYZ travel. Above the CAM's 0.001 mm coordinate rounding.
const Z_SYNC_MIN: f64 = 0.003;

/// Minimum slope (dz per XY mm) for a step to count as simultaneous-XYZ
/// travel. ~5.7 deg: under it the XY projection already carries the path
/// direction within 6 deg and Z adds nothing the 2D geometry would miss.
const Z_SYNC_RATIO: f64 = 0.1;

/// Minimum simultaneous steps before a run may switch to 3D scan mode. Below
/// it a program is a test fixture or a short ramp, and its individual moves
/// must not flip the geometry of everything around it.
const SCAN_MIN_SYNC: usize = 200;

/// Work-position tracking for the analyser: a value per axis plus whether
/// that value still carries work-coordinate meaning. A G53 block leaves the
/// axes it moved outside the work system; switching to another G54-G59.9
/// offset loses every axis (the converter never sees the offset tables that
/// would carry a point from one system to the next). Only an explicit
/// command of the axis re-establishes it, and the analyser never builds
/// geometry out of an invalidated coordinate.
#[derive(Clone, Copy)]
struct WorkPos {
    xyz: (f64, f64, f64),
    ok: [bool; 3],
}

impl WorkPos {
    fn new() -> Self {
        WorkPos {
            xyz: (0.0, 0.0, 0.0),
            ok: [true; 3],
        }
    }
    /// MOVEABS/FASTABS semantics: a commanded axis lands at its value and is
    /// known again; an axis without a word is where the machine already was,
    /// known exactly as well as it was before the line.
    fn apply(&mut self, cc: &HashMap<char, f64>) {
        if let Some(v) = cc.get(&'X') {
            self.xyz.0 = *v;
            self.ok[0] = true;
        }
        if let Some(v) = cc.get(&'Y') {
            self.xyz.1 = *v;
            self.ok[1] = true;
        }
        if let Some(v) = cc.get(&'Z') {
            self.xyz.2 = *v;
            self.ok[2] = true;
        }
    }
    /// The axes a G53 block moved have left the work system.
    fn invalidate(&mut self, cc: &HashMap<char, f64>) {
        if cc.contains_key(&'X') {
            self.ok[0] = false;
        }
        if cc.contains_key(&'Y') {
            self.ok[1] = false;
        }
        if cc.contains_key(&'Z') {
            self.ok[2] = false;
        }
    }
}

/// The deltas of a MOVEABS/FASTABS line measured from `pos` as it was before
/// the move: an axis without a word does not move (delta 0, whatever its
/// value), an axis with a word needs a known start or its travel is
/// unknowable. Returns (xy_step, dz); dz is None when the Z step cannot be
/// measured, and the whole result is None when XY is.
fn move_deltas(pos: &WorkPos, cc: &HashMap<char, f64>) -> Option<(f64, Option<f64>)> {
    let dx = match cc.get(&'X') {
        Some(t) => {
            if pos.ok[0] {
                *t - pos.xyz.0
            } else {
                return None;
            }
        }
        None => 0.0,
    };
    let dy = match cc.get(&'Y') {
        Some(t) => {
            if pos.ok[1] {
                *t - pos.xyz.1
            } else {
                return None;
            }
        }
        None => 0.0,
    };
    let dz = match cc.get(&'Z') {
        Some(t) => {
            if pos.ok[2] {
                Some(*t - pos.xyz.2)
            } else {
                None
            }
        }
        None => Some(0.0),
    };
    Some((dx.hypot(dy), dz))
}

/// G54..G59.9 as a value read from a pass-through code ("G54", "G59.1");
/// G53 and everything else give None.
fn wcs_of(code: &str) -> Option<f64> {
    match code.strip_prefix("G5") {
        Some(r) => match r.parse::<f64>() {
            Ok(v) if (54.0..=59.9).contains(&(50.0 + v)) => Some(50.0 + v),
            _ => None,
        },
        None => None,
    }
}

/// Detect a simultaneous-XYZ surface scan per machining run, not per file.
/// A run is the MOVEABS stream between the commands that end an operation —
/// rapids, arc commands, spindle commands and every pass-through block
/// (@G43/G49/G53, G54-G59.9, tool changes, M codes, anything unimplemented);
/// a feed change does not end it. A scan step is a sub-window XY step that
/// also carries real Z motion (`xy < window` and `|dz| > max(Z_SYNC_MIN,
/// Z_SYNC_RATIO * xy)`); the run is a scan when at least `SCAN_MIN_SYNC`
/// such steps exist and they are at least 60 % of the run's XY-moving moves.
/// A step whose start axis was lost to a G53 block or an offset switch is
/// neither scan step nor contour move: it cannot be measured, and it is left
/// out of both counts. Contour runs stay XY-only: their rows cut at constant
/// Z (dz = 0), Z moves live in pure-Z dives or shallow ramps, and a depth
/// jog, even a steep one, is a minority against the rows it steps over — so
/// the XY geometry and the goldens are untouched.
/// Per-run detection is what keeps the two operations of a mixed program
/// apart: under the old file-wide rule one long scan put an unrelated planar
/// raster into 3D mode (its depth jogs stopped splitting the rows, and the
/// Z reversal of a neighbouring scan could bleed onto contour lines).
/// Returns each run's mode keyed by the processed line of its first MOVEABS.
fn scan_runs(text: &str, p: &CornerParams) -> HashMap<u64, bool> {
    let mut runs: HashMap<u64, bool> = HashMap::new();
    let mut pos = WorkPos::new();
    let mut active_wcs: Option<f64> = None;
    // processed line of the current run's first MOVEABS, 0 = between runs
    let mut key: u64 = 0;
    let (mut sync, mut xy_moves) = (0usize, 0usize);
    let mut processed: u64 = 0;
    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with(';') {
            continue;
        }
        processed += 1;
        if line.starts_with("MOVEABS") {
            if key == 0 {
                key = processed;
            }
            let cc = parse_coord(line, &['X', 'Y', 'Z']);
            if let Some((xy, dz)) = move_deltas(&pos, &cc) {
                if xy > TOL_MM {
                    xy_moves += 1;
                    if xy < p.window_mm
                        && dz.map_or(false, |dz| dz.abs() > Z_SYNC_MIN.max(Z_SYNC_RATIO * xy))
                    {
                        sync += 1;
                    }
                }
            }
            pos.apply(&cc);
            continue;
        }
        if line.starts_with("VEL") {
            continue; // a feed change does not end a run
        }
        // every other command ends the operation these statistics describe
        if key != 0 {
            runs.insert(key, sync >= SCAN_MIN_SYNC && sync * 5 >= xy_moves * 3);
            key = 0;
            (sync, xy_moves) = (0, 0);
        }
        if let Some(code) = line.strip_prefix('@') {
            if let Some(rest) = code.strip_prefix("G53") {
                pos.invalidate(&parse_coord(&format!("G53{}", rest), &['X', 'Y', 'Z']));
            } else if let Some(g) = wcs_of(code) {
                if active_wcs.replace(g) != Some(g) {
                    pos.ok = [false; 3];
                }
            }
        } else if line.starts_with("FASTABS") || line.starts_with("CWABS") || line.starts_with("CCWABS") {
            pos.apply(&parse_coord(line, &['X', 'Y', 'Z']));
        }
    }
    if key != 0 {
        runs.insert(key, sync >= SCAN_MIN_SYNC && sync * 5 >= xy_moves * 3);
    }
    runs
}

/// Turn (degrees) at each vertex between the two segments that meet there, with
/// no analysis window in it: a sharp edge turns its whole angle in one step, a
/// rounded turn spreads the same degrees over its steps. 3D mode: unsigned
/// angle between the two 3D segments (no signed side exists in space).
fn step_turns(g: &[(f64, f64, f64)], d3: bool) -> Vec<f64> {
    (0..g.len())
        .map(|i| {
            if i == 0 || i + 1 >= g.len() {
                return 0.0;
            }
            let a = (g[i].1 - g[i - 1].1).atan2(g[i].0 - g[i - 1].0);
            if d3 {
                let (ux, uy, uz) = (g[i].0 - g[i - 1].0, g[i].1 - g[i - 1].1, g[i].2 - g[i - 1].2);
                let (vx, vy, vz) = (g[i + 1].0 - g[i].0, g[i + 1].1 - g[i].1, g[i + 1].2 - g[i].2);
                let (cx, cy, cz) = (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
                return cx.hypot(cy).hypot(cz).atan2(ux * vx + uy * vy + uz * vz).to_degrees();
            }
            let b = (g[i + 1].1 - g[i].1).atan2(g[i + 1].0 - g[i].0);
            ((b - a).to_degrees() + 180.0).rem_euclid(360.0) - 180.0
        })
        .collect()
}

fn segment_len(pts: &[(f64, f64, f64)], s: usize, d3: bool) -> f64 {
    let d = (pts[s + 1].0 - pts[s].0).hypot(pts[s + 1].1 - pts[s].1);
    if d3 {
        (pts[s + 1].2 - pts[s].2).hypot(d)
    } else {
        d
    }
}
