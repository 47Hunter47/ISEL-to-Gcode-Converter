//! Stage 3 — the driver: walk the stream once, split it into runs, and give
//! every vertex exactly one chance to be classified.
//!
//! Responsibilities, in the order the code runs:
//!
//! 1. **Dispatch** on the command word. Only `MOVEABS` feeds a run; every other
//!    command is a boundary (`end_run!`) except `VEL`, which deliberately does
//!    not split: factors are relative to whatever feed is in force when the
//!    line is emitted, so the geometry continues across a feed change.
//! 2. **Run bookkeeping** — `run_key` marks the run a group belongs to, `d3`
//!    is that run's mode from `stream::scan_runs` (re-read per run, never for
//!    the whole file).
//! 3. **Segment admission** (`is_cut_step`) — a MOVEABS enters the run when it
//!    moves XY and is not a depth-committing stub: in 3D mode any XY step is a
//!    cut; in XY mode a sub-window step whose Z travel is more than half its XY
//!    travel is a plunge/step-over and ends the run instead.
//! 4. **The three special events** a run cannot express:
//!    * a **break** — the run ends on a depth-committing move while the tool
//!      keeps cutting; `judge_break` classifies the vertex the break hides
//!      (see `Break` in `run`);
//!    * a **dive** — X/Y repeated, Z down: the run ends and the line that
//!      parked the tool over the dive is halved (`PLUNGE_PRE_FEED`), but only
//!      while that park segment is short enough to carry the reduction;
//!    * a **native arc** (`CWABS`/`CCWABS`) — one input line, many G1 moves in
//!      linearised output, so it gets one factor keyed by its own line.
//! 5. **Emit** — `Group::flush` for the finished run; its factors merge with
//!    whatever the break/arc logic already wrote with MIN, never overwrite.
//!
//! Debugging aid: the three counters a reviewer should compare against the
//! file are `plan.corners`, `plan.arcs` (printed by the converter) and
//! `plan.factors.len()`. If a whole operation has no factors, the run never
//! formed (admission/boundary bug here); if one vertex is missing, it fell in a
//! gap (break) or a boundary (dispatch) — print the `processed` line of the
//! move before and after it.

use super::geometry::turn_deg;
use super::policy::{factor_with, radius_factor, CornerParams};
use super::run::{zone_insert, Break, Group, PLUNGE_PRE_FEED};
use super::stream::{move_deltas, scan_runs, wcs_of, WorkPos};
use super::{CornerPlan, MIN_REDUCTION, TOL_MM};
use crate::convert::parse_coord;
use std::collections::HashMap;

/// Plan the whole file before any G-code is written, with the default policy.
pub fn analyze(text: &str) -> CornerPlan {
    analyze_with(text, &CornerParams::default())
}

/// Where the profile's flat reversal band begins (150° reads the same feed as
/// 180°). `judge_break` classifies a head-on meeting only inside this band:
/// anything less is a vertex whose true turn belongs to the contour's window,
/// not to the raw meeting of two run ends.
const REVERSAL_DEG: f64 = 150.0;

/// Plan with `params` instead of the defaults; they are `cleaned()` here, so
/// callers may pass anything the UI produced.
pub fn analyze_with(text: &str, params: &CornerParams) -> CornerPlan {
    let p = params.cleaned();
    let floor = p.floor();
    let runs = scan_runs(text, &p);
    let mut plan = CornerPlan {
        factors: HashMap::new(),
        inserts: HashMap::new(),
        corners: 0,
        arcs: 0,
        scan3d: runs.values().any(|v| *v),
    };
    let mut group = Group::default();
    // The vertex a depth-committing break hides (see `Break`). Cleared by any
    // command boundary: across a rapid or an unknown command the tool does not
    // continue along the path, so there is no junction to judge.
    let mut junction: Option<Break> = None;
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
                    if is_cut_step(xy_step, dz, d3, &pos, p.window_mm) {
                        // The first segment of a new run may close a break the
                        // previous run ended on.
                        if group.pts_empty() {
                            if let Some(b) = junction.take() {
                                judge_break(&b, pos.xyz, target, d3, &p, processed, &mut plan);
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
                        // length anyway).
                        //
                        // A downward dive on a line that moves nothing but Z
                        // also halves the feed of the move that parks the tool
                        // over the dive point: the machine must not enter a new
                        // depth at full cutting speed. Only that one line, and
                        // only a dive — a retract (Z up), a level change at a
                        // rapid (FASTABS reopens the run with no prior line),
                        // or a dive reached with the Z step unmeasurable never
                        // trigger the halving.
                        let diving = xy_step <= TOL_MM && dz.map_or(false, |dz| dz < 0.0);
                        let mut park = None;
                        if let Some((dir, tail_line, tail_len)) = group.tail_dir(d3) {
                            junction = Some(Break {
                                dir,
                                tail_line,
                                tail_len,
                                gap_line: processed,
                                start: pos.xyz,
                            });
                            // Only a park that is itself short halves: a
                            // segment is never split, so halving a long
                            // approach slows the whole straight to pay for
                            // the arrival — the same failure `judge_break`
                            // refuses for the reversal at a row end.
                            if diving && p.short_seg(tail_len) {
                                park = Some(tail_line);
                            }
                        }
                        group.flush(&mut plan, &p, d3);
                        if let Some(line) = park {
                            // merge with whatever the run's own stages wrote:
                            // the stronger reduction wins
                            let e = plan.factors.entry(line).or_insert(1.0);
                            *e = e.min(PLUNGE_PRE_FEED);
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
            native_arc(line, &mut pos, &p, floor, processed, &mut plan);
        } else if line.starts_with("SPINDLE ") {
            end_run!();
        } else if line.starts_with("VEL") {
            // A feed change does not split the geometry: factors are relative
            // to whatever feed is in force when the line is emitted, so a
            // corner on either side of a VEL is still one corner.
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

/// Does this MOVEABS belong to the cutting path? It must move XY, and in XY
/// mode it must not commit depth: a sub-window step whose Z travel is more than
/// half its XY travel is a plunge/step-over, not a cut (see `run`'s module doc
/// for why that must not stitch two passes together). In 3D (scan) mode the
/// steep short step *is* the cut, so any XY step with a known Z start counts.
fn is_cut_step(xy_step: f64, dz: Option<f64>, d3: bool, pos: &WorkPos, window_mm: f64) -> bool {
    xy_step > TOL_MM
        && ((d3 && pos.ok[2])
            || xy_step >= window_mm
            || dz.map_or(false, |dz| dz.abs() * 2.0 <= xy_step))
}

/// A native `CWABS`/`CCWABS` block is one input line but many G1 moves in
/// linearised output, so it gets a single factor of its own, keyed by that
/// line: a tight rounded U-turn must slow down even in G1 mode.
///
/// The block is judged by the same rule as the same arc cut as points — the
/// window turn it actually makes must clear `min_turn_deg` before the radius
/// factor applies — or the two representations of one arc would disagree.
fn native_arc(
    line: &str,
    pos: &mut WorkPos,
    p: &CornerParams,
    floor: f64,
    processed: u64,
    plan: &mut CornerPlan,
) {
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
    // The I/J centre has to be the centre of THIS block's arc. An endpoint
    // that is not on that circle is not a circular arc — the engine draws the
    // start-radius circle and then jumps to the endpoint — so no curvature feed
    // is claimed for it rather than a plausible-looking factor invented from
    // half the geometry.
    let circular = (r_end - r).abs() <= (r * 0.01).max(TOL_MM);
    // The same window turn every polyline arc is judged by: a chord of
    // `window_mm` on a circle of radius r turns w/r radians, and an arc whose
    // own sweep is shorter cannot turn more than it sweeps. Below
    // `min_turn_deg` the classifier calls it a straight line, so one CWABS
    // block must not be slowed where the same geometry linearised into MOVEABS
    // points stays at full feed.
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
    // A start point invalidated by G53 or an offset switch makes the radius
    // (and with it the factor) a guess about geometry the converter cannot
    // place: claim nothing.
    if pos.ok[0] && pos.ok[1] && r > TOL_MM && circular && turn_deg > p.min_turn_deg {
        let f = radius_factor(r, p.arc_full_radius_mm, floor);
        if f < 1.0 - MIN_REDUCTION {
            plan.factors.insert(processed, f);
            plan.arcs += 1;
        }
    }
    pos.apply(&cc);
}

/// Judge the vertex a depth-committing break hides: the finished run's tail
/// into the step-over (`t1`), and the step-over into the new run's first
/// segment (`t2`). The per-run loops only visit points `1..n-1`, so without
/// this both turns would run at full feed — the abrupt reversals reported where
/// the rows dip in and out of a narrow feature.
///
/// A gap at least one window wide is a step-over that really separates the
/// passes, and the pass end it makes — two long rows at the next pass — is a
/// reversal the controller makes on its own: slowing the rows for it is the
/// straight-line slowdown, so that junction is judged only when one of the two
/// neighbouring segments is short enough to slow (4141e56). A narrower gap
/// separates nothing — it is the vertex itself, whatever its spelling. A pure-Z
/// infeed at a row end carries no XY direction at all; the same infeed carrying
/// the lane shift (Mert's boru.ncp spells its reversal `MOVEABS X32 Z-245` where
/// `MOVEABS Z-146` says the same thing: 62 µm is CAM rounding of a lane no
/// window-wide step separates) is a step-over in spelling only. Both meetings
/// are judged when they are reversals — rows cut up and down one line,
/// antiparallel inside the profile's flat band (`REVERSAL_DEG`); the lane-shift
/// gap is judged as that head-on meeting on top of its step halves, the halves
/// because the shift itself is real travel between two slowed row ends. A long
/// neighbour then slows only inside the `decel_zone_mm` the zone insertion puts
/// on it, the row itself keeping its feed. A sub-window meeting that is not a
/// reversal (a jogged step-over at right angles) keeps the neighbour-pair
/// judgement, refused or not exactly as before.
fn judge_break(
    b: &Break,
    gap_end: (f64, f64, f64),
    head_end: (f64, f64, f64),
    d3: bool,
    p: &CornerParams,
    head_line: u64,
    plan: &mut CornerPlan,
) {
    // The gap, like the run's own tail and head, is measured in the run's mode:
    // in XY mode a gap that only moves Z carries no direction the turn could be
    // measured against — it is the vertex itself, not one of its neighbours.
    let mut gap = (gap_end.0 - b.start.0, gap_end.1 - b.start.1, 0.0);
    if d3 {
        gap.2 = gap_end.2 - b.start.2;
    }
    let mut e = (head_end.0 - gap_end.0, head_end.1 - gap_end.1, 0.0);
    if d3 {
        e.2 = head_end.2 - gap_end.2;
    }
    let le = e.0.hypot(e.1).hypot(e.2);
    let lg = gap.0.hypot(gap.1).hypot(gap.2);
    if le <= TOL_MM {
        return;
    }
    let unit = |v: (f64, f64, f64), l: f64| (v.0 / l, v.1 / l, v.2 / l);
    let head = unit(e, le);
    let head_deg = turn_deg(b.dir, head, d3);
    // The refusal below is for pass ends — gaps at least a window wide. A gap
    // under one window separates no passes, so a head-on meeting across it is
    // the row-end reversal itself, spelled with the lane shift on the infeed
    // line, and stays judged (see the rule above).
    let hidden = lg > TOL_MM && lg < p.window_mm && head_deg >= REVERSAL_DEG;
    if lg > TOL_MM && !hidden && !(p.short_seg(b.tail_len) || p.short_seg(le)) {
        return;
    }
    // The three segments around the break, in travel order: the run's tail, the
    // step-over, and the new run's head. `at_end` marks arrival: the segment
    // whose far end is the vertex, whose slow zone hands the feed back to the
    // line before the turn. The step-over and the head leave from their own
    // start, so their zone rides at the start and the line keeps its feed.
    let tail = Slot {
        line: b.tail_line,
        len: b.tail_len,
        from: (
            b.start.0 - b.dir.0 * b.tail_len,
            b.start.1 - b.dir.1 * b.tail_len,
            b.start.2 - b.dir.2 * b.tail_len,
        ),
        to: b.start,
        at_end: true,
    };
    let step = Slot { line: b.gap_line, len: lg, from: b.start, to: gap_end, at_end: false };
    let hd = Slot { line: head_line, len: le, from: gap_end, to: head_end, at_end: false };
    let mut corner = |deg: f64, a: Slot, c: Slot| {
        let f = factor_with(deg, &p.profile);
        if deg > p.min_turn_deg && f < 1.0 - MIN_REDUCTION {
            plan.corners += 1;
            for s in [a, c] {
                // A long neighbour keeps full feed up to its deceleration zone;
                // the point inserted there is where the feed is allowed to
                // change, so the row is not slowed end to end for a pass end.
                let ins = zone_insert(s.from, s.to, s.at_end, p.decel_zone_mm, if s.at_end { 1.0 } else { f });
                if p.short_seg(s.len) || ins.is_some() {
                    if let Some(ins) = &ins {
                        // The same point can be asked for twice: the run loop
                        // and the break see one row end from opposite sides,
                        // and a lane-shifted infeed is judged as its step
                        // halves and as the head-on meeting. One block
                        // boundary, one feed — the lower one wins.
                        plan.add_insert(s.line, ins.clone());
                    }
                    // The leaving side hands the feed to its inserted point, so
                    // the line itself keeps full feed for the rest of its length.
                    if s.at_end || ins.is_none() {
                        let e = plan.factors.entry(s.line).or_insert(1.0);
                        *e = e.min(f);
                    }
                }
            }
        }
    };
    if lg > TOL_MM {
        let g = unit(gap, lg);
        let (t1, t2) = (turn_deg(b.dir, g, d3), turn_deg(g, head, d3));
        corner(t1, tail, step);
        corner(t2, step, hd);
        if hidden {
            // The rows also meet head-on across the shift, and that meeting —
            // not the two halves — is the reversal: it brings the floor onto
            // both rows, while the halves price the shift itself.
            corner(head_deg, tail, hd);
        }
    } else {
        // A gap with no XY direction: the tool stopped, changed depth, and
        // left along a new direction. Judge it only as a REVERSAL — the tail
        // and head antiparallel within the profile's flat 150..180 band. Below
        // that the vertex is ambiguous: a closed contour split by a depth
        // change (Mert's slot program) reads a raw turn here too, but the
        // contour's true turn is spread over its own window and the run's
        // curve stages price it; only the antiparallel case — rows cut up and
        // down the same line — says "the path turns back", which no window
        // reading can explain away. The new run's first segment is the LEAVING
        // side of the meeting: its slow zone sits at its start.
        if head_deg >= REVERSAL_DEG {
            corner(head_deg, tail, hd);
        }
    }
}

/// One of the three segments around a run break, described so the same rule
/// (slow it, or insert a deceleration point on it) applies to all of them.
#[derive(Clone, Copy)]
struct Slot {
    line: u64,
    len: f64,
    from: (f64, f64, f64),
    to: (f64, f64, f64),
    at_end: bool,
}
