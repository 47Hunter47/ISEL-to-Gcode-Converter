//! Optional adaptive corner feed reduction — G1 (MOVEABS) toolpath only.
//!
//! The analysis never changes the path: no coordinate is moved, merged, rounded
//! or dropped, and the converter still emits every original point of every
//! original move. Two things can differ in the output — the F value of an
//! existing line, and, where a feed has to change on a long segment, one point
//! inserted *on* that segment (see the "never split" note below).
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
//! # Pipeline — read (and debug) in this order
//!
//! Every stage below names its own failure mode, so a wrong feed can be traced
//! to one stage instead of the whole file:
//!
//! 1. **`stream`** — the only place that knows ISEL commands. `WorkPos` keeps a
//!    value per axis *and* whether that value still carries work-coordinate
//!    meaning (a `@G53` or an offset switch takes it away). Nothing downstream
//!    may build geometry out of an invalidated axis.
//! 2. **`stream::scan_runs`** — decides, per machining run, whether the run is
//!    a simultaneous-XYZ surface scan (3D geometry) or a planar contour (XY
//!    projection). Wrong here means the wrong geometry for a whole operation:
//!    a contour read as 3D stops splitting its rows, a scan read as XY loses
//!    its depth turns.
//! 3. **`plan::analyze_with`** — the driver. Splits the stream into runs, hands
//!    each finished run to `Group::flush`, gives a native `CWABS`/`CCWABS`
//!    block its single factor, and judges the vertex a run *break* hides.
//!    Wrong here means a vertex nobody classified (a gap between runs) or a
//!    factor that crossed a command it should not have.
//! 4. **`geometry`** — the measurement layer: `Path` (arc-length
//!    parameterisation), `snap` (classification grid), `turn_deg` /
//!    `step_turns` (window turn and raw per-vertex turn). Wrong here means
//!    angles that no classifier constant can fix.
//! 5. **`run::Group::flush`** — the classify-and-assign stages A–D:
//!    A. `Turns::measure` — per-vertex window turn, then corner-candidate vs
//!       curve (`spike_ratio`), plus the raw step turns.
//!    B. `apply_rounded_chains` — a chain of corner candidates with no sharp
//!       step in it is one *rounded* turn (a fillet, a small arc): one factor
//!       from its own arc and total turn, and the long tangent keeps its feed.
//!    C. `apply_sharp_corners` — surviving candidates are real corners: the
//!       two segments at the vertex get the angle profile, the neighbours a
//!       half-way ramp (only when short).
//!    D. `apply_curve_sections` — a run of curve vertices is one curved section:
//!       ONE factor from its mean turn and radius, applied to the segments the
//!       section owns.
//!    Wrong here means one geometry class stealing another's factor — the
//!    usual symptom is a long straight running slow (B or D leaked) or a real
//!    corner running at the radius floor (C never fired).
//! 6. **`policy`** — every tunable number (`CornerParams`) and the angle
//!    profile. Policy, not physics: change one knob at a time and re-measure a
//!    real file, never "fix" a classification bug by moving a number here.
//!
//! # Where each geometry class is decided
//!
//! Use this table to jump straight to the code that owns a reported problem:
//!
//! | On the part                    | Detected as                    | Stage |
//! |--------------------------------|--------------------------------|-------|
//! | sharp edge / corner            | corner candidate, no chain     | A → C |
//! | edge cut into fine steps       | one candidate, one raw spike   | A → C |
//! | fillet / tip shorter than window | chain of candidates, no spike | A → B |
//! | polyline arc (partial arc)     | run of `curve` vertices        | A → D |
//! | full circle as points          | closed `curve` run, 360° total | A → D |
//! | native `CWABS`/`CCWABS` block  | its own input line             | `plan::native_arc` |
//! | reversal hidden by a run break | tail / step-over / head pair   | `plan::judge_break` |
//! | any of the above on a scan     | same stages, XYZ geometry      | A–D with `d3` |
//!
//! Two notes a reviewer needs before reading the stages:
//!
//! - A **full circle** is *not* a special case in this module. Arc fitting
//!   (`convert::try_arc_fit`, G2/G3 mode only) is the code that recognises a
//!   closed circle as an arc; corner feed reduction only sees its points, and a
//!   closed polyline circle is simply a curved section whose headings unwrap to
//!   360°. A native `CWABS`/`CCWABS` block is the other representation, and it
//!   is judged by the same window-turn rule so both forms of one arc agree.
//! - A file whose cutting steps mostly travel in Z as steeply as they travel in
//!   plane is a simultaneous-XYZ surface scan, not a contour program. Such a
//!   run is measured in full 3D: turn, arc length and radius all include Z, a
//!   steep short step is a cut rather than a plunge, and a curved section's
//!   total comes from its raw step turns (a 3D bend has no single signed
//!   heading to unwrap).
//!
//! # Two rules that hold in both modes
//!
//! - A sharp corner and a polyline arc both turn the direction; at a 1 mm chord
//!   a small arc turns as much as a corner does. What separates them is where
//!   the turn sits: a corner concentrates it at one point (the path a window
//!   away is straight), an arc spreads it (the path a window away turns the
//!   same amount).
//! - A short move that commits depth is a plunge rather than a cut, so it ends
//!   a run instead of stitching two passes into one path. A run can also end
//!   that way while the tool keeps cutting — a raster row reaching a wall, or a
//!   row ending where a narrow contour turns back. That break hides a vertex:
//!   the per-run loops only visit the points inside a run, so the reversal sat
//!   in the gap between two runs and was never classified. `plan::analyze_with`
//!   judges it from the finished run's tail into the break and out of it; the
//!   long rows that meet a plain step-over keep their feed except for the
//!   `decel_zone_mm` tail before the break, where an inserted point lets the
//!   feed drop without slowing metres of straight (see the last rule below).
//!
//! # One rule that overrides the old "never split" contract
//!
//! A feed can only change at a block boundary, so a corner whose neighbouring
//! segment is longer than `decel_zone_mm` gets **one point inserted** on that
//! segment, that far from the corner (`run::zone_insert`). The point lies
//! exactly on the segment: no coordinate moves, nothing is rounded, the corner
//! is not cut. Only the inserted block boundary and that stretch's F are new,
//! and with `decel_zone_mm = 0` nothing is inserted at all.
//!
//! # Debugging a wrong feed
//!
//! 1. Find the input line of the move (the converter prints `processed` line
//!    numbers in its log; the output N number is not the same counter).
//! 2. Ask which class the geometry should be (the table above) and which stage
//!    would have to fire. If the answer is "none of them", the geometry was
//!    never measured — look at run admission in `plan` (a boundary split it).
//! 3. Dump the stage input: `Turns` in `run` holds `t` (window turn), `raw`
//!    (step turn), `cand`, `curve`. A temporary `eprintln!` there answers
//!    "threshold chosen wrongly" vs "wrong geometry" in one run.
//! 4. Only then touch `policy`. A number moved to hide a misclassification
//!    blinds the detector for the next file.

use std::collections::HashMap;

mod geometry;
mod plan;
mod policy;
mod run;
mod stream;

pub use plan::{analyze, analyze_with};
pub use policy::{factor_for, CornerParams};

/// Same-point threshold. Output coordinates carry 3 decimals.
pub(super) const TOL_MM: f64 = 1e-3;
/// Reductions smaller than this are not worth an F command: they would litter
/// the file (and the machine) with 1 % feed steps.
pub(super) const MIN_REDUCTION: f64 = 0.01;
/// Classification grid. Both the CAM's own coordinate rounding (0.001 mm) and the
/// cutter's practical resolution are far below this, so 0.01 mm is used as the
/// noise floor for classification — not as a claim about machine resolution.
/// Used for the analysis only — the emitted coordinates are untouched.
pub(super) const SNAP_MM: f64 = 0.01;

/// A point inserted on an existing segment to give the deceleration zone a feed
/// boundary — the machine can only change feed at a block boundary. The point
/// lies exactly on the segment it splits (`t` of the way along it), so the
/// machined geometry is untouched: no coordinate moves, nothing is rounded and
/// no corner is cut.
#[derive(Clone, Debug)]
pub struct InsertPoint {
    pub p: (f64, f64, f64),
    /// Relative feed of the stretch that ends at this point.
    pub f: f64,
    /// Position along the segment, 0 at its start and 1 at its end; orders
    /// several points on one segment.
    pub t: f64,
}

/// Feed factors keyed by processed input line (the 1-based ordinal of a
/// non-blank, non-comment line, i.e. the same `processed` counter the converter
/// uses), the points to insert on those lines, plus how many corners and curved
/// sections were found.
pub struct CornerPlan {
    pub factors: HashMap<u64, f64>,
    /// Extra points on the segments of these input lines, in travel order. Each
    /// one is a new block purely so a feed can change there; the segment's own
    /// coordinates are still emitted, unchanged.
    pub inserts: HashMap<u64, Vec<InsertPoint>>,
    pub corners: usize,
    pub arcs: usize,
    /// True when the file was planned as a simultaneous-XYZ surface scan (see
    /// `stream::scan_runs`): at least one run came from 3D geometry.
    pub scan3d: bool,
}

impl CornerPlan {
    /// Record one deceleration point on a line. More than one judgement can ask
    /// for the same point: the run loop and the following break see one row end
    /// from opposite sides, and a sub-window infeed is judged once as its two
    /// step halves and once as the head-on meeting between them. A block ends at
    /// one point with one feed, so a repeat must not duplicate it — the lower of
    /// the two feeds wins, which is what the tighter of the two corners promises.
    pub(super) fn add_insert(&mut self, line: u64, ins: InsertPoint) {
        let list = self.inserts.entry(line).or_default();
        match list.iter_mut().find(|x| (x.t - ins.t).abs() < 1e-9) {
            Some(x) => x.f = x.f.min(ins.f),
            None => list.push(ins),
        }
    }
}
