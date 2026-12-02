//! Stage 4 — geometry: the measurement layer.
//!
//! Three measurements, each with one job:
//!
//! - `Path` re-parameterises a run by **arc length**, so "the direction 1 mm
//!   back" is a point on the geometry rather than "the previous CAM vertex".
//!   That is what makes a 100 mm straight and a 0.3 mm polyline step
//!   comparable, and it is why every window turn is interpolated, never read
//!   off a vertex.
//! - `snap` quantises a **copy** to the classification grid, so the CAM's own
//!   rounding cannot be read as geometry. Emitted coordinates never see it.
//! - `turn_deg` / `step_turns` produce the two angles the classifier compares:
//!   the *window* turn (does the path continue turning a window away?) and the
//!   *raw* step turn (did one vertex turn the whole angle?).
//!
//! XY mode is signed (+ = left) and 3D mode is unsigned (a bend in space has no
//! side). Every classifier use takes `|turn|`, which is also what makes the
//! plan orientation-blind: a mirrored path, the same circle cut the other way
//! and a reversed traversal produce identical factors.
//!
//! Debugging aid: print `t[i]` (window turn) and `raw[i]` (step turn) for the
//! vertices in question. A corner that looks sharp but reads a small `t` is a
//! window/arc-length fault (here); a chain that reads a huge `raw` is not a
//! rounded feature whatever the chain loop says.

use super::{SNAP_MM, TOL_MM};

/// The run as a path parameterised by arc length, so a direction can be asked
/// for at any distance along it — not only at the CAM's own vertices. In 3D
/// mode the arc length, the chords and the turn all include Z; in XY mode Z is
/// carried but never enters a formula.
pub(super) struct Path {
    pub g: Vec<(f64, f64, f64)>,
    /// cum[i] = arc length from the run's start to vertex i.
    pub cum: Vec<f64>,
    /// Chord half-length for turn/heading, from CornerParams.
    window: f64,
    pub d3: bool,
}

impl Path {
    pub(super) fn new(g: Vec<(f64, f64, f64)>, window: f64, d3: bool) -> Self {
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
    pub(super) fn at(&self, s: f64) -> (f64, f64, f64) {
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
    /// takes |turn| anyway.
    pub(super) fn turn(&self, s: f64) -> f64 {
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
    pub(super) fn heading(&self, s: f64) -> f64 {
        let b = self.at(s - self.window);
        let a = self.at(s + self.window);
        (a.1 - b.1).atan2(a.0 - b.0).to_degrees()
    }
}

/// Classification copy of the run: quantised to the classification grid, so CAM
/// rounding (0.001 mm) cannot show up as geometry. The output never sees this,
/// and in XY mode Z is zeroed so it cannot enter a formula.
pub(super) fn snap(g: &[(f64, f64, f64)], d3: bool) -> Vec<(f64, f64, f64)> {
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

/// Turn (degrees) at each vertex between the two segments that meet there, with
/// no analysis window in it: a sharp edge turns its whole angle in one step, a
/// rounded turn spreads the same degrees over its steps. This is the measurement
/// that separates a 90° corner cut into 0.1 mm steps (one step turns 90°) from a
/// fillet (each step turns a few degrees). 3D mode: unsigned angle between the
/// two 3D segments (no signed side exists in space).
pub(super) fn step_turns(g: &[(f64, f64, f64)], d3: bool) -> Vec<f64> {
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

/// Turn between two unit directions, degrees. Used where the neighbours are not
/// consecutive points of one `Path`: a run break's tail, step-over and head.
/// Same convention as `Path::turn` (signed in XY, unsigned in 3D).
pub(super) fn turn_deg(a: (f64, f64, f64), b: (f64, f64, f64), d3: bool) -> f64 {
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

/// Length of the segment that starts at point `s`, in the run's own mode.
pub(super) fn segment_len(pts: &[(f64, f64, f64)], s: usize, d3: bool) -> f64 {
    let d = (pts[s + 1].0 - pts[s].0).hypot(pts[s + 1].1 - pts[s].1);
    if d3 {
        (pts[s + 1].2 - pts[s].2).hypot(d)
    } else {
        d
    }
}
