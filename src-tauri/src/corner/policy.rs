//! Stage 6 — policy: every number that decides *how much* a feed is reduced.
//!
//! Nothing here knows about runs, paths or vertices; the classifier only asks
//! "a turn of N degrees — which factor?" and "a curved section of radius r —
//! which factor?". That is deliberate: when a factor looks wrong on a real
//! file, first establish *which* class the geometry got (stages A–D), then come
//! here to tune. Changing a number below to hide a misclassification blinds
//! the detector for the next file.

use serde::{Deserialize, Serialize};

/// The tunable policy of corner feed reduction: every number that used to be a
/// `const`. They are policy, not physics — the defaults are what measured well
/// on real ISEL/CAM output. Serialized so the UI can edit each one; whatever
/// comes back goes through `cleaned()` before it is used.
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
    /// A segment longer than this carries no ramp step of its own: the half-way
    /// feed only pays off on the dense geometry around a corner, and a long
    /// segment's deceleration is handled by `decel_zone_mm` instead.
    pub ramp_max_seg_mm: f64,
    /// Length of the slow zone on each side of a corner, mm. A block boundary is
    /// the only place the machine can change feed, so a segment longer than this
    /// gets one point inserted this far from the corner and only that last
    /// stretch runs at the corner feed. The distance is a fixed length, not a
    /// fraction of the segment: stopping distance comes from speed and
    /// acceleration (`v²/2a`), not from how long the straight happens to be — a
    /// percentage would slow kilometres of a long raster row and nothing at all
    /// on a fine step. 0 disables the insertion.
    pub decel_zone_mm: f64,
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
            decel_zone_mm: 2.0,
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
            decel_zone_mm: num(self.decel_zone_mm, d.decel_zone_mm, 0.0, 50.0),
            ramp_mix: num(self.ramp_mix, d.ramp_mix, 0.0, 1.0),
            arc_full_radius_mm: num(self.arc_full_radius_mm, d.arc_full_radius_mm, 0.05, 1000.0),
            profile,
        }
    }

    /// Sharpest factor the profile can hand out: the floor every rule shares.
    pub(super) fn floor(&self) -> f64 {
        self.profile.iter().fold(1.0f64, |m, &(_, f)| m.min(f))
    }

    /// A segment is short enough to carry a ramp / a corner at this length.
    /// A long one keeps full feed until its `decel_zone_mm` tail, which is
    /// where the feed is allowed to change.
    pub(super) fn short_seg(&self, len_mm: f64) -> bool {
        len_mm <= self.ramp_max_seg_mm
    }
}

/// Feed factor for a curved section of radius `r`: never above 1, never below
/// the sharpest stop of the angle profile.
pub(super) fn radius_factor(r: f64, full_radius_mm: f64, floor: f64) -> f64 {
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

pub(super) fn factor_with(deg: f64, profile: &[(f64, f64)]) -> f64 {
    let d = deg.clamp(0.0, 180.0);
    for w in profile.windows(2) {
        let ((d0, f0), (d1, f1)) = (w[0], w[1]);
        if d <= d1 {
            return f0 + (f1 - f0) * (d - d0) / (d1 - d0);
        }
    }
    profile.last().map(|w| w.1).unwrap_or(1.0)
}
