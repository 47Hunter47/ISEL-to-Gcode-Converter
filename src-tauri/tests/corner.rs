// Corner feed reduction: the toolpath is immutable, only F values may change.
use isel_to_gcode::convert::convert_file;
use isel_to_gcode::corner::{CornerPlan, CornerParams, analyze, analyze_with, factor_for};

/// Exact base feed of `VEL 16667`: the reference converter divides by 16.6667,
/// so the true value is 1000.018 — printed as F1000, and *time is the printed
/// value* in corner mode (the machine executes what the file says).
const FEED: f64 = 16667.0 / 16.6667;

/// ISEL program from an XY polyline (mm). Line 1 = FASTABS to the start point,
/// line 2 = VEL, line 3+ = one MOVEABS per point, so the move ending at
/// `pts[k+1]` (segment k) is processed line `k + 3`.
fn prog(pts: &[(f64, f64)]) -> String {
    let mut s = format!(
        "FASTABS X{:.0} Y{:.0}\nVEL 16667\n",
        pts[0].0 * 1000.0,
        pts[0].1 * 1000.0
    );
    for (x, y) in &pts[1..] {
        s.push_str(&format!("MOVEABS X{:.0} Y{:.0}\n", x * 1000.0, y * 1000.0));
    }
    s
}

/// Effective feed of an input line, deceleration point included.
fn line_feed(plan: &CornerPlan, line: u64) -> f64 {
    let mut f = plan.factors.get(&line).copied().unwrap_or(1.0);
    for i in plan.inserts.get(&line).into_iter().flatten() {
        f = f.min(i.f);
    }
    f
}

/// Feed written on segment `pts[s] -> pts[s+1]` itself. 1.0 means the segment
/// runs at full feed outside its deceleration zone (the zone's point carries
/// the reduction instead); below 1.0 means the whole segment was slowed.
fn line_f(plan: &CornerPlan, s: usize) -> f64 {
    plan.factors.get(&(s as u64 + 3)).copied().unwrap_or(1.0)
}

/// Slowest relative feed on segment `pts[s] -> pts[s+1]` (1.0 = untouched).
/// A long segment hands its corner feed to an inserted point, so both count.
fn seg(plan: &CornerPlan, s: usize) -> f64 {
    let line = s as u64 + 3;
    let mut f = plan.factors.get(&line).copied().unwrap_or(1.0);
    for i in plan.inserts.get(&line).into_iter().flatten() {
        f = f.min(i.f);
    }
    f
}

fn run(text: &str, arc: bool, corner: bool) -> (String, Vec<String>, f64) {
    static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let id = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir = std::env::temp_dir();
    let inp = dir.join(format!("isel_c_{}_{}.isel", std::process::id(), id));
    let outp = dir.join(format!("isel_c_{}_{}.ngc", std::process::id(), id));
    std::fs::write(&inp, text).unwrap();
    let mut logs: Vec<String> = vec![];
    let mut none: Option<Box<dyn FnMut(f64, &str)>> = None;
    let r = convert_file(
        inp.to_str().unwrap(),
        outp.to_str().unwrap(),
        arc,
        corner.then(CornerParams::default).as_ref(),
        &mut |m: &str| logs.push(m.to_string()),
        &mut none,
    );
    let ngc = std::fs::read_to_string(&outp).unwrap_or_default();
    std::fs::remove_file(&inp).ok();
    std::fs::remove_file(&outp).ok();
    (ngc, logs, r.unwrap_or(-1.0))
}

fn fixture(name: &str) -> String {
    std::fs::read_to_string(format!(
        "{}/../tests/fixtures/{}",
        env!("CARGO_MANIFEST_DIR"),
        name
    ))
    .unwrap()
}

/// G1 lines with any F suffix removed: every movement and coordinate.
fn g1_moves(ngc: &str) -> Vec<String> {
    ngc.lines()
        .filter(|l| l.contains(" G1"))
        .map(|l| match l.rsplit_once(" F") {
            Some((h, t)) if t.bytes().all(|b| b.is_ascii_digit()) => h.to_string(),
            _ => l.to_string(),
        })
        .collect()
}

/// A G1 movement line ("N00005 G17" must not count as one).
fn is_move(line: &str) -> bool {
    line.split_whitespace().any(|t| t == "G1")
}

/// Every movement endpoint in the file, in order, flagged G1 or G0: values are
/// carried forward the way the machine does for axes a block does not restate.
fn trace(ngc: &str) -> Vec<(bool, [f64; 3])> {
    let mut cur = [0.0f64; 3];
    let mut v = Vec::new();
    for line in ngc.lines() {
        let kind = if is_move(line) {
            Some(true)
        } else if line.split_whitespace().any(|t| t == "G0") {
            Some(false)
        } else {
            None
        };
        for t in line.split_whitespace() {
            let (axis, val) = t.split_at(1);
            let Ok(x) = val.parse::<f64>() else { continue };
            match axis {
                "X" => cur[0] = x,
                "Y" => cur[1] = x,
                "Z" => cur[2] = x,
                _ => {}
            }
        }
        if let Some(g1) = kind {
            v.push((g1, cur));
        }
    }
    v
}

fn dist_to_seg(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    let t = if len2 > 0.0 {
        ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (ap[0] - ab[0] * t).hypot(ap[1] - ab[1] * t).hypot(ap[2] - ab[2] * t)
}

/// The geometry contract: every original movement is still emitted, in order,
/// with its coordinates unchanged; anything extra is an inserted point that
/// lies exactly on the segment it splits. A feed may change, and a deceleration
/// zone may add a block boundary — nothing else, ever.
fn assert_same_geometry(off: &str, on: &str) {
    // Every line that is not a G1 move is identical once F and N are dropped.
    let keep = |ngc: &str| -> Vec<String> {
        ngc.lines()
            .filter(|l| !is_move(l))
            .map(|l| {
                l.split_whitespace()
                    .filter(|t| !t.starts_with('F') && !t.starts_with('N'))
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .collect()
    };
    assert_eq!(keep(off), keep(on), "a command other than G1/F changed");

    let plain = trace(off);
    let got = trace(on);
    // Walk both in order: every original movement must reappear unchanged, and
    // anything extra must sit on the straight from the previous emitted point
    // to the next original one (2 µm: the output grid is 1 µm).
    let mut j = 0;
    let mut prev: Option<[f64; 3]> = None;
    for (g1, p) in &got {
        if j < plain.len() && plain[j].0 == *g1 && plain[j].1 == *p {
            j += 1;
        } else {
            assert!(*g1, "a non-G1 movement changed: {:?}", p);
            let from = prev.expect("an inserted point before any movement");
            let to = plain.get(j).map(|x| x.1).expect("an inserted point past the path");
            let d = dist_to_seg(*p, from, to);
            assert!(
                d <= 2e-3,
                "an inserted point {:?} is {:.4} mm off the path ({:?} -> {:?})",
                p,
                d,
                from,
                to
            );
        }
        prev = Some(*p);
    }
    assert_eq!(j, plain.len(), "the corner output lost movements");
}

fn f_values(ngc: &str) -> Vec<f64> {
    ngc.lines()
        .filter_map(|l| l.rsplit_once(" F"))
        .filter_map(|(_, t)| t.parse::<f64>().ok())
        .collect()
}

// ── profile ────────────────────────────────────────────────────────────────
#[test]
fn profile_is_monotonic_and_smooth() {
    assert_eq!(factor_for(0.0), 1.0);
    assert_eq!(factor_for(10.0), 1.0);
    assert!((factor_for(90.0) - 0.4).abs() < 1e-12);
    assert!((factor_for(180.0) - 0.25).abs() < 1e-12);
    let mut prev = 1.0;
    for d in 0..=1800 {
        let f = factor_for(d as f64 / 10.0);
        assert!(f <= prev + 1e-12, "not monotonic at {} deg", d);
        assert!(prev - f < 0.02, "jump at {} deg", d);
        prev = f;
    }
    // 89.7 / 90.0 / 90.3 must be indistinguishable
    assert!((factor_for(89.7) - factor_for(90.3)).abs() < 0.005);
}

// ── geometric classification ───────────────────────────────────────────────
#[test]
fn straight_line_has_no_corners() {
    let p = analyze(&prog(&[(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (30.0, 0.0)]));
    assert_eq!(p.corners, 0);
    assert!(p.factors.is_empty());
}

#[test]
fn noisy_straight_line_has_no_corners() {
    // the spec's example: 10 mm segments with micrometre deviations
    let p = analyze(&prog(&[
        (0.0, 0.0),
        (10.0, 0.002),
        (20.0, -0.001),
        (30.0, 0.001),
        (40.0, 0.0),
    ]));
    assert_eq!(p.corners, 0);
}

#[test]
fn accumulated_rounding_error_has_no_corners() {
    // 400 dense steps with sub-micrometre wobble: no corner anywhere
    let pts: Vec<(f64, f64)> = (0..400)
        .map(|i| {
            let x = i as f64 * 0.25;
            (x, (x * 1.7).sin() * 0.0004)
        })
        .collect();
    assert_eq!(analyze(&prog(&pts)).corners, 0);
}

fn corner_factor(out_deg: f64) -> f64 {
    let a = out_deg.to_radians();
    let p = analyze(&prog(&[
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0 + 10.0 * a.cos(), 10.0 * a.sin()),
    ]));
    assert_eq!(p.corners, 1, "{} deg", out_deg);
    seg(&p, 0)
}

#[test]
fn corner_severity_follows_the_profile() {
    for (deg, want) in [
        (45.0, 0.75),
        (60.0, 0.6),
        (90.0, 0.4),
        (120.0, 0.3),
        (180.0, 0.25),
    ] {
        let f = corner_factor(deg);
        assert!((f - want).abs() < 0.03, "{} deg -> {} want {}", deg, f, want);
    }
}

#[test]
fn imperfect_right_angles_agree() {
    let f = |dx: f64| {
        let p = analyze(&prog(&[(0.0, 0.0), (10.0, 0.0), (10.0 + dx, 10.0)]));
        seg(&p, 0)
    };
    let (a, b, c) = (f(-0.3), f(0.0), f(0.3));
    let spread = a.max(b).max(c) - a.min(b).min(c);
    assert!(spread < 0.03, "{} {} {} spread {}", a, b, c, spread);
}

#[test]
fn corner_slows_the_incoming_and_the_outgoing_segment() {
    // one corner at (100,0): the 100 mm segment that arrives at it and the 10 mm
    // segment that leaves it are both cut; the 100 mm segment after that is not
    let p = analyze(&prog(&[(0.0, 0.0), (100.0, 0.0), (100.0, 10.0), (100.0, 110.0)]));
    assert_eq!(p.corners, 1);
    assert!((seg(&p, 0) - 0.4).abs() < 0.02, "incoming: {}", seg(&p, 0));
    assert!((seg(&p, 1) - 0.4).abs() < 0.02, "outgoing: {}", seg(&p, 1));
    assert_eq!(seg(&p, 2), 1.0, "feed restored past the influence region");
}

#[test]
fn short_segments_ramp_the_feed_back_up() {
    // 1 mm segments leaving a 90 deg corner: full corner feed on the two segments
    // that meet there, half way on the next, then untouched. A segment is never
    // split, so a long one is never given a half-way value (see the test above).
    let mut pts = vec![(0.0, 0.0), (10.0, 0.0)];
    pts.extend((1..=6).map(|i| (10.0, i as f64)));
    let p = analyze(&prog(&pts));
    assert_eq!(p.corners, 1);
    assert!((seg(&p, 1) - 0.4).abs() < 0.02, "meeting the corner");
    assert!((seg(&p, 2) - 0.7).abs() < 0.02, "ramp back");
    assert_eq!(seg(&p, 4), 1.0, "and then full feed");
}

#[test]
fn consecutive_corners_take_the_strongest_reduction() {
    let p = analyze(&prog(&[
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 10.0),
        (20.0, 10.0),
        (20.0, 20.0),
    ]));
    assert_eq!(p.corners, 3);
    // segment 2 sits between two 90 deg corners
    assert!(seg(&p, 2) < 0.45, "{}", seg(&p, 2));
}

#[test]
fn gentle_curve_stays_at_full_feed() {
    // r = 50 mm polyline, 0.25 mm steps: a curve, not a corner series
    let (r, n) = (50.0, 240);
    let pts: Vec<(f64, f64)> = (0..=n)
        .map(|i| {
            let a = i as f64 * 0.005;
            (r * a.sin(), r - r * a.cos())
        })
        .collect();
    assert_eq!(analyze(&prog(&pts)).corners, 0);
}

#[test]
fn small_feature_is_detected_not_erased() {
    // 1 mm square notch in a straight path: four right angles 1 mm apart. Pairs
    // of them turn the same way, so they may be reported as one curved section
    // instead of two corners — what matters is that every notch segment slows.
    let p = analyze(&prog(&[
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 1.0),
        (11.0, 1.0),
        (11.0, 0.0),
        (20.0, 0.0),
    ]));
    assert!(p.corners + p.arcs >= 2, "corners {} arcs {}", p.corners, p.arcs);
    for s in 1..=3 {
        assert!(seg(&p, s) <= 0.45, "notch segment {} runs at {}", s, seg(&p, s));
    }
}

#[test]
fn very_short_segments_still_form_a_corner() {
    let mut pts: Vec<(f64, f64)> = (0..=100).map(|i| (i as f64 * 0.1, 0.0)).collect();
    pts.extend((1..=100).map(|i| (10.0, i as f64 * 0.1)));
    let p = analyze(&prog(&pts));
    let near = (96..=104).map(|s| seg(&p, s)).fold(1.0f64, f64::min);
    assert!((near - 0.4).abs() < 0.03, "corner feed was {}", near);
}

#[test]
fn zero_length_and_repeated_points_are_harmless() {
    // A repeated point is the same corner again, and it gets no factor of its own:
    // a line that does not move in XY must never be a carrier of a reduced feed.
    let p = analyze(&prog(&[
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 0.0),
        (10.0, 10.0),
    ]));
    assert_eq!(p.corners, 1, "the duplicate is the same corner, counted once");
    assert_eq!(seg(&p, 0), 0.4, "segment into the corner");
    assert_eq!(seg(&p, 1), 1.0, "the duplicate line carries nothing");
    assert_eq!(seg(&p, 2), 0.4, "segment out of the corner");

    let rr = analyze(&prog(&[(5.0, 5.0), (5.0, 5.0), (5.0, 5.0)]));
    assert!(rr.factors.is_empty());
}

// ── global analysis: the same local geometry, wherever it sits ──────────────
/// A straight +X run of `n` 10 mm segments ending in a single 10 mm move up:
/// exactly one corner, on the last two segments (input lines n+2 and n+3).
fn corner_at(n: usize) -> CornerPlan {
    let mut pts: Vec<(f64, f64)> = (0..=n).map(|i| (i as f64 * 10.0, 0.0)).collect();
    pts.push((n as f64 * 10.0, 10.0));
    analyze(&prog(&pts))
}

#[test]
fn corner_decision_is_position_independent() {
    // the same corner after 8, after 4998 (lines 5000/5001) and after 12000
    // segments must give the same factors: there is no chunk boundary to split
    // a decision, the whole run is the analysis window
    for n in [8usize, 4998, 12000] {
        let p = corner_at(n);
        assert_eq!(p.corners, 1, "n={}", n);
        // both segments run at the corner feed: the arriving one on its own
        // line (its last zone), the leaving one on the inserted point
        assert!((seg(&p, n - 1) - 0.4).abs() < 1e-9, "n={} into: {:?}", n, p.factors);
        assert!((seg(&p, n) - 0.4).abs() < 1e-9, "n={} out of: {:?}", n, p.factors);
        // nothing per vertex: one factor and one deceleration point, wherever
        // the corner sits in the file
        assert_eq!(p.factors.len(), 1, "n={} {:?}", n, p.factors);
        assert_eq!(p.inserts.len(), 2, "n={} {:?}", n, p.inserts);
    }
}

#[test]
fn corner_straddling_line_5000_behaves_like_any_other() {
    let p = corner_at(4998);
    assert!(line_feed(&p, 5000) < 1.0 && line_feed(&p, 5001) < 1.0);
    let small = corner_at(8);
    // identical relative decision, not merely a similar one
    assert_eq!(p.factors.values().copied().fold(9.0f64, f64::min),
               small.factors.values().copied().fold(9.0f64, f64::min));
}

#[test]
fn corner_then_long_straight_returns_to_full_feed() {
    let p = analyze(&prog(&[
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 10.0),
        (10.0, 40.0),
    ]));
    assert_eq!(seg(&p, 2), 1.0, "a 30 mm straight is not corner territory");
}

#[test]
fn rapid_breaks_the_run() {
    let p = analyze(
        "FASTABS X0 Y0\nVEL 16667\nMOVEABS X10000 Y0\nFASTABS X10000 Y10000\nMOVEABS X20000 Y10000\n",
    );
    assert_eq!(p.corners, 0, "a rapid reposition is not a machining corner");
    assert!(p.factors.is_empty());
}

#[test]
fn spindle_command_ends_the_run() {
    let p = analyze(
        "VEL 16667\nMOVEABS X0 Y0\nMOVEABS X10000 Y0\nSPINDLE CW RPM1200\nMOVEABS X10000 Y10000\n",
    );
    assert_eq!(p.corners, 0);
}

#[test]
fn separate_runs_never_share_a_corner() {
    // run 1 has two right angles, run 2 is straight and inherits nothing
    let text = "VEL 16667\nMOVEABS X0 Y0\nMOVEABS X10000 Y0\nMOVEABS X10000 Y10000\n\
MOVEABS X30000 Y10000\nFASTABS Z4000\nFASTABS X60000 Y0\nMOVEABS X70000 Y0\nMOVEABS X80000 Y0\n";
    let p = analyze(text);
    assert_eq!(p.corners, 2);
    assert!(p.factors.keys().all(|k| (2..=5).contains(k)), "{:?}", p.factors);
}

#[test]
fn unknown_command_ends_the_run() {
    let p = analyze(
        "VEL 16667\nMOVEABS X0 Y0\nMOVEABS X10000 Y0\nGETTOOL 1\nMOVEABS X10000 Y10000\n",
    );
    assert_eq!(p.corners, 0);
}

// ── Z axis ────────────────────────────────────────────────────────────────
#[test]
fn z_only_moves_never_create_corners() {
    let p = analyze(
        "VEL 16667\nMOVEABS X0 Y0\nMOVEABS X10000 Y0 Z-1000\nMOVEABS Z-2000\nMOVEABS X10000 Y10000 Z-2000\n",
    );
    // A Z-only move is never a vertex inside a run. The head-on meeting it
    // leaves at the break is judged too (`judge_break`), but a 90 deg meeting
    // is not a reversal — see `a_head_on_reversal_at_a_pure_z_infeed_
    // slows_row_ends_not_rows` for the antiparallel case.
    assert_eq!(p.corners, 0);
}

#[test]
fn xyz_motion_is_judged_on_the_xy_projection() {
    let p = analyze(
        "VEL 16667\nMOVEABS X0 Y0 Z0\nMOVEABS X10000 Y0 Z-1000\nMOVEABS X10000 Y10000 Z-3000\n",
    );
    assert_eq!(p.corners, 1);
    assert!((seg(&p, 0) - 0.4).abs() < 0.02);
}

#[test]
fn repeated_xy_with_only_z_moving_is_never_a_corner_and_never_reduced() {
    // The regression: X/Y repeated on the line but only Z moves. It used to be a
    // zero-length XY segment that a nearby corner could hand a factor to, while
    // the converter times the move in 3D — so the plunge ran at corner feed.
    // The dive line itself is still never reduced; the dive-prep halving (user
    // rule) rides on the park line only while that park is short, and a 100 mm
    // straight is far beyond the gate (see `a_dive_at_the_end_of_a_long_row...`).
    let text = "VEL 16667\nMOVEABS X0 Y0 Z0\nMOVEABS X100000 Y0 Z0\n\
MOVEABS X100000 Y0 Z-500\nMOVEABS X100000 Y10000 Z-500\n";
    let p = analyze(text);
    assert_eq!(p.corners, 0, "the run ends at the plunge: {:?}", p.factors);
    assert!(p.factors.is_empty(), "the long park is not halved: {:?}", p.factors);

    let (on, _, _) = run(text, false, true);
    let (off, _, _) = run(text, false, false);
    assert_eq!(on, off, "no factor here, output untouched:\n{}", on);
}

#[test]
fn short_segment_straight_line_keeps_full_feed() {
    // 200 steps of 0.05 mm with a micrometre of wobble: dense, still straight
    let pts: Vec<(f64, f64)> = (0..200)
        .map(|i| (i as f64 * 0.05, if i % 3 == 0 { 0.001 } else { -0.001 }))
        .collect();
    let p = analyze(&prog(&pts));
    assert_eq!(p.corners, 0);
    assert!(p.arcs == 0, "no curved section either: {:?}", p.factors);
}

#[test]
fn cwabs_and_ccwabs_are_analysed() {
    // G1 mode linearises arcs; a tight rounded U-turn must slow down too.
    // r = 0.5 mm: sqrt(0.5/8) = 0.25 (the floor).
    let p = analyze("VEL 16667\nMOVEABS X0 Y0 Z-100\nCCWABS X1000 Y0 I500 J0\n");
    let f = p.factors.values().copied().next().expect("the arc is reduced");
    assert!((f - 0.25).abs() < 0.01, "tight arc factor {}", f);
    assert_eq!(p.factors.len(), 1, "one factor for the whole arc");

    // A broad arc keeps full feed: nothing to say.
    let wide = analyze("VEL 16667\nMOVEABS X0 Y0 Z-100\nCCWABS X100000 Y0 I50000 J0\n");
    assert!(wide.factors.is_empty(), "{:?}", wide.factors);
}

#[test]
fn tight_rounded_u_turn_slows_more_than_a_wide_one() {
    let u = |r: f64| {
        // half circle of radius r, cut as a polyline: 60 segments
        let n = 60;
        let pts: Vec<(f64, f64)> = (0..=n)
            .map(|i| {
                let a = std::f64::consts::PI * i as f64 / n as f64;
                (r * a.sin(), r * (1.0 - a.cos()))
            })
            .collect();
        let p = analyze(&prog(&pts));
        let f = p.factors.values().copied().fold(1.0f64, f64::min);
        (p, f)
    };
    let (tight, ft) = u(1.5);
    let (wide, fw) = u(40.0);
    assert_eq!(tight.arcs, 1, "one curved section");
    assert!(ft < 0.55, "tight r=1.5 U-turn at {}", ft);
    // Wide enough that no 1 mm window turns more than the noise floor: nothing
    // to reduce, which is the point (a broad U-turn keeps speed).
    assert!(wide.factors.is_empty(), "{:?}", wide.factors);
    assert_eq!(fw, 1.0);
}

#[test]
fn a_curve_is_never_slower_than_the_corner_it_rounds() {
    // Same 90 deg turn, three ways: sharp, rounded over 0.1 mm steps, rounded
    // over 10 mm steps. Rounding must not make the machine slower than the
    // sharp corner, so the sharp one is the floor.
    let sharp = analyze(&prog(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]));
    let fs = seg(&sharp, 0);
    assert!((fs - 0.4).abs() < 0.02, "sharp 90 deg {}", fs);

    let steps: Vec<(f64, f64)> = (0..=100).map(|i| (i as f64 * 0.1, 0.0)).collect();
    let mut rounded = steps.clone();
    rounded.extend((1..=100).map(|i| (10.0, i as f64 * 0.1)));
    let fr = (96..=104)
        .map(|s| seg(&analyze(&prog(&rounded)), s))
        .fold(1.0f64, f64::min);
    assert!(fr >= fs - 1e-9, "rounded {} slower than sharp {}", fr, fs);
    assert!(fr < 0.9, "still slowed: {}", fr);
}

/// The serpentine of Mert's 1.ncp, reduced to its shape: a 60 mm row, a 0.1 mm
/// jog that carries the 0.15 mm Z step to the next pass, then the next row back.
/// The jog is a pass end only in spelling: ten times narrower than the window
/// that separates passes, it is the vertex where the rows meet head-on, and the
/// reversal across it is judged (boru.ncp) — in the 2 mm zones only, the rows
/// keeping their feed for the rest (the 4141e56 refusal belongs to pass ends a
/// real step-over makes). The split itself stands (v2.10.1, 92860 Z step at
/// X300000 Y-97000): a jog means "the XY travel is positioning".
#[test]
fn a_jog_that_commits_depth_ends_the_run() {
    let text = "VEL 25005\nMOVEABS Z-50\nMOVEABS X0 Y0\nMOVEABS X60000 Y0\n\
                MOVEABS X60100 Y0 Z-150\nMOVEABS X0 Y-100\nMOVEABS X-2000 Y-100\n";
    let p = analyze(text);
    assert_eq!(p.factors.get(&4), Some(&0.25), "approach row: {:?}", p.factors);
    assert_eq!(p.factors.get(&5), Some(&0.25), "step into the reversal: {:?}", p.factors);
    assert_eq!(p.factors.len(), 2, "the head row keeps its line feed: {:?}", p.factors);
    assert_eq!(
        p.inserts.get(&6).map(|l| {
            l.iter()
                .map(|i| ((i.t * 1000.0).round() as i64, (i.f * 100.0).round() as i64))
                .collect::<Vec<(i64, i64)>>()
        }),
        Some(vec![(33, 25)]),
        "departure zone at the head row's start: {:?}",
        p.inserts
    );

    let (on, _, t_on) = run(text, false, true);
    let (off, _, t_off) = run(text, false, false);
    assert_same_geometry(&off, &on);
    // the rows themselves still run at full feed outside their zones: only the
    // 2 mm blocks around the vertex carry a reduced F
    assert!(t_on > t_off, "the hidden reversal costs time: {t_on} vs {t_off}");
}

/// A run ends where a short move commits depth, and the tool keeps cutting
/// through that break: a row that reaches a wall (or a narrow tip) reverses
/// back into the next row. The per-run loops only visit points `1..n-1`, so the
/// reversal sat in the gap between two runs and the machine took it at full
/// feed — the abrupt turns heard where the rows dip in and out of a small arc.
/// The vertex is classified from the run's tail into the break and out of it,
/// and only the short moves at the break are slowed: the rows keep their feed,
/// because a segment is never split.
#[test]
fn a_reversal_at_a_depth_committing_break_is_slowed_on_the_short_moves() {
    // 60 mm row up, 0.2 mm lead, a step-over that drops 0.65 mm (depth
    // committing, so the run ends), 0.2 mm lead, 60 mm row back. Lines:
    // 4 = row, 5 = lead in, 6 = step-over, 7 = lead out, 8 = row back.
    let f = |p: &CornerPlan, line: u64| p.factors.get(&line).copied().unwrap_or(1.0);

    // A narrow tip: the tool doubles back, ~166 deg at the row end.
    let tip = "FASTABS X0 Y0\nVEL 16667\nMOVEABS Z-500\n\
               MOVEABS X0 Y60000\nMOVEABS X0 Y60200\n\
               MOVEABS X150 Y59600 Z-1150\nMOVEABS X150 Y59400\nMOVEABS X150 Y0\n";
    let t = analyze(tip);
    assert!(f(&t, 5) < 0.5, "the lead into the reversal: {:?}", t.factors);
    assert!(f(&t, 6) < 0.5, "the step-over itself: {:?}", t.factors);
    assert_eq!(f(&t, 4), 1.0, "the 60 mm row keeps full feed");
    assert_eq!(f(&t, 8), 1.0, "the next 60 mm row keeps full feed");

    // A wall: 90 deg into the step-over and 90 deg out of it.
    let wall = "FASTABS X0 Y0\nVEL 16667\nMOVEABS Z-500\n\
                MOVEABS X0 Y60000\nMOVEABS X0 Y60200\n\
                MOVEABS X150 Y60200 Z-1150\nMOVEABS X150 Y60000\nMOVEABS X150 Y0\n";
    let w = analyze(wall);
    assert!(f(&w, 5) < 0.5, "the lead into the wall: {:?}", w.factors);
    assert!(f(&w, 7) < 0.5, "the lead out of it: {:?}", w.factors);
    assert_eq!(f(&w, 4), 1.0, "the row keeps full feed");
    assert_eq!(f(&w, 8), 1.0, "the row back keeps full feed");

    // The converter changes nothing but F: same moves, same coordinates.
    let (off, _, t_off) = run(tip, false, false);
    let (on, _, t_on) = run(tip, false, true);
    assert_same_geometry(&off, &on);
    assert!(t_on > t_off, "the reversal is slower: {} vs {}", t_on, t_off);
}

/// Mert's temizlik.ncp in miniature: up and down the SAME line, a deeper pass
/// at every reversal, the rows joined by a pure-Z infeed that carries no XY
/// direction. The rows meet head on, and that meeting is judged whatever the
/// lengths are: the 2 mm before a row end and the 2 mm after the next row
/// starts take the profile floor, the 60 mm between them keep full feed. The
/// long-row refusal (4141e56) stands for step-over pass ends, where slowing
/// the row itself is the straight-line slowdown; here the point insertion
/// added by 46b1751 slows the reversals without touching the rows.
#[test]
fn a_head_on_reversal_at_a_pure_z_infeed_slows_row_ends_not_rows() {
    // 4/6/8 are the rows (plunges on 3/5/7); row 8 ends at the program, not
    // at a reversal, so only its start slows.
    let text = "FASTABS X0 Y0\nVEL 10002\nMOVEABS Z-100\nMOVEABS X60000\nMOVEABS Z-300\nMOVEABS X0\nMOVEABS Z-500\nMOVEABS X60000\n";
    let p = analyze(text);
    let f = |line: u64| p.factors.get(&line).copied().unwrap_or(1.0);
    assert_eq!(f(4), 0.25, "row to +X: {:?}", p.factors);
    assert_eq!(f(6), 0.25, "row back: {:?}", p.factors);
    assert_eq!(f(8), 1.0, "a row ending at a retract is no reversal: {:?}", p.factors);
    assert_eq!(p.corners, 2);

    let ins = |line: u64| {
        let mut v: Vec<(i64, i64)> = p
            .inserts
            .get(&line)
            .map(|l| {
                l.iter()
                    .map(|i| ((i.t * 1000.0).round() as i64, (i.f * 100.0).round() as i64))
                    .collect()
            })
            .unwrap_or_default();
        v.sort();
        v
    };
    assert_eq!(ins(4), vec![(967, 100)], "arrival zone on row 4: {:?}", p.inserts);
    assert_eq!(ins(6), vec![(33, 25), (967, 100)], "both zones on row 6: {:?}", p.inserts);
    assert_eq!(ins(8), vec![(33, 25)], "departure zone on row 8: {:?}", p.inserts);

    let (on, _, t_on) = run(text, false, true);
    let (off, _, t_off) = run(text, false, false);
    assert_same_geometry(&off, &on);
    assert!(on.contains(" F150"), "the zones run at the floor of F600:\n{}", on);
    assert!(t_on > t_off, "the reversals cost time: {} vs {}", t_on, t_off);
}

/// Mert's boru.ncp: the same git-gel, but the infeed line at one end spells
/// the reversal as a step-over — `MOVEABS X32 Z-245` carries the 62 µm lane
/// shift on it while `MOVEABS Z-146` at the other end does not. A step that
/// no pass is actually separated by (a fraction of the analysis window) is
/// still the vertex, and the reversal hidden by its spelling must be judged
/// like the pure-Z one: both directions slow in their zones. Lines 4/6/8/10/
/// 12 are the rows; 5/9 are the in-run step-overs; 7/11 are the infeeds.
#[test]
fn a_sub_window_infeed_that_carries_the_lane_shift_slows_both_row_ends() {
    let text = "FASTABS X-30 Y300\nVEL 25005\nMOVEABS Z-46\n\
                MOVEABS X-32 Y-165300\nMOVEABS X30\nMOVEABS X32 Y300\n\
                MOVEABS Z-146\nMOVEABS X30 Y-165300\nMOVEABS X-32\n\
                MOVEABS X-30 Y300\nMOVEABS X32 Z-245\nMOVEABS X30 Y-165300\n";
    let p = analyze(text);
    let f = |line: u64| p.factors.get(&line).copied().unwrap_or(1.0);
    let ins = |line: u64| {
        let mut v: Vec<(i64, i64)> = p
            .inserts
            .get(&line)
            .map(|l| {
                l.iter()
                    .map(|i| ((i.t * 1000.0).round() as i64, (i.f * 100.0).round() as i64))
                    .collect()
            })
            .unwrap_or_default();
        v.sort();
        v
    };
    // row 6 ends at the pure-Z dive (7): judged before this rule existed, pin
    assert_eq!(f(6), 0.25, "the pure-Z spelling: {:?}", p.factors);
    // row 10 ends at the lane-shifted dive (11): the same reversal
    assert_eq!(f(10), 0.25, "the lane shift is not a pass end: {:?}", p.factors);
    assert_eq!(
        ins(10),
        vec![(12, 25), (988, 100)],
        "departure zone (run stage) + arrival zone (junction) on row 10: {:?}",
        p.inserts
    );
    // row 12 leaves the same vertex: zone at its start, line feed stays full
    assert_eq!(ins(12), vec![(12, 25)], "departure zone on row 12: {:?}", p.inserts);
    assert_eq!(f(12), 1.0, "the row ends at the program: {:?}", p.factors);
    // the shift itself is real travel at the corner — a 90 deg pair into and
    // out of it, and it must not cross at full feed between two slowed ends
    assert!(
        (f(11) - 0.4).abs() < 1e-3,
        "the shift line: {:?}",
        p.factors
    );

    let (on, _, t_on) = run(text, false, true);
    let (off, _, t_off) = run(text, false, false);
    assert_same_geometry(&off, &on);
    assert!(t_on > t_off, "the hidden reversal costs time: {t_on} vs {t_off}");
}

/// The same machine, the other purlin: every pass ends in a tip fillet of
/// r=0.59 mm built from 0.13 mm steps — 0.85 mm of path, shorter than the 1 mm
/// analysis window. Each step looked like its own sharp corner, so the corner
/// feed landed on the 62.8 mm row tangent to the tip (F859 on a row whose base
/// feed is F1500). A cluster that has a radius of its own is one curved feature:
/// the fillet runs slow at its arc feed. The rows touching the tip reverse
/// head-on across the 0.1 mm jog to the next pass — the boru reversal — so they
/// take the floor there too, but only inside their 2 mm zones; the row bodies
/// keep their feed. Lines are Mert's 1.ncp, jog included.
#[test]
fn a_tip_fillet_shorter_than_the_window_slows_zones_not_whole_rows() {
    let text = "FASTABS X-296946 Y82151\nVEL 25005\nMOVEABS Z-50\n\
        MOVEABS X-296946 Y82151\n\
        MOVEABS X-298558 Y92267\n\
        MOVEABS X-298583 Y92402\n\
        MOVEABS X-298618 Y92542\n\
        MOVEABS X-298658 Y92627\n\
        MOVEABS X-298718 Y92702\n\
        MOVEABS X-298798 Y92772\n\
        MOVEABS X-298903 Y92832\n\
        MOVEABS X-299041 Y92860\n\
        MOVEABS X-361850 Y92865\n\
        MOVEABS X-361750 Y92860 Z-150\n\
        MOVEABS X-299021 Y92855\n\
        MOVEABS X-298898 Y92827\n\
        MOVEABS X-298803 Y92772\n\
        MOVEABS X-298721 Y92705\n\
        MOVEABS X-298648 Y92607\n\
        MOVEABS X-298608 Y92507\n";
    let base = 25005.0 / 16.6667;
    let p = analyze(text);
    assert!(
        p.factors.values().all(|&f| f >= 0.25),
        "nothing drops below the reversal floor: the fillet keeps its arc feed \
         (0.506/0.545) and the rows take the floor only inside their zones: {:?}",
        p.factors
    );

    let (on, _, t_on) = run(text, false, true);
    let (off, _, t_off) = run(text, false, false);
    assert_same_geometry(&off, &on);
    // The feed a printed line executes: an omitted F word means the last printed
    // F word is still modal.
    let feed_at = |needle: &str| -> f64 {
        let mut active = base;
        for l in on.lines() {
            if let Some((_, f)) = l.rsplit_once(" F") {
                if f.bytes().all(|b| b.is_ascii_digit()) {
                    active = f.parse().unwrap();
                }
            }
            if l.contains(" G1") && l.contains(needle) {
                return active;
            }
        }
        panic!("no move for {needle}:\n{on}")
    };
    // Row bodies run at full feed: the arrival insert hands the feed back
    // before the row end. The reversal floor appears only in the 2 mm zones at
    // the tip — the row end and the first 2 mm out of the jog.
    for full in ["X-359.85", "X-299.021 Y92.855"] {
        assert!(
            feed_at(full) >= base - 0.5,
            "the 62.8 mm row {full} runs at F{}:\n{}",
            feed_at(full),
            on
        );
    }
    for zone in ["X-361.850 Y92.865", "X-359.750 Y92.860"] {
        assert!(
            feed_at(zone) <= base * 0.26,
            "the zone {zone} must run at the reversal floor (F375 on F1500): F{} \n{}",
            feed_at(zone),
            on
        );
    }
    assert!(
        feed_at("X-298.903 Y92.832") < base * 0.7,
        "the tip fillet itself runs slow:\n{}",
        on
    );
    assert!(t_on > t_off, "the fillet must still cost time: {t_on} vs {t_off}");
}

#[test]
fn pure_z_line_never_carries_a_reduced_feed() {
    // right angle, then a plunge (Z only), then the next XY cut
    let text = "VEL 16667\nMOVEABS X0 Y0 Z0\nMOVEABS X10000 Y0 Z-100\n\
MOVEABS X10000 Y10000 Z-100\nMOVEABS Z-500\nMOVEABS X10000 Y20000 Z-500\n";
    let (on, _, _) = run(text, false, true);
    // The plunge must run at the base feed — either printed on it or already
    // modal from the corner line that precedes it; never at a corner feed.
    let mut active = 0.0;
    let mut plunge = None;
    for l in on.lines() {
        if let Some((_, f)) = l.rsplit_once(" F") {
            active = f.parse().unwrap_or(active);
        }
        if l.split_whitespace().any(|t| t == "G1") && l.contains("Z-0.500") && !l.contains('X') {
            plunge = Some(active);
        }
    }
    assert_eq!(plunge, Some(1000.0), "the plunge runs at the base feed:\n{}", on);
    // base feed already in force, so the next cut carries no F at all
    let next = on.lines().find(|l| l.contains("X10.000 Y20.000")).unwrap();
    assert!(!next.contains(" F"), "{}", next);
}

// ── output: geometry untouched, only F changes ─────────────────────────────
const ZIGZAG: &str = "GETTOOL 0\nSPINDLE CW RPM1600\nFASTABS Z4000\nFASTABS X0 Y0\nFASTABS Z-500\n\
VEL 16667\nMOVEABS X30000 Y0\nMOVEABS X30000 Y20000\nMOVEABS Z-1500\nMOVEABS X0 Y20000\n\
VEL 25000\nMOVEABS X0 Y40000\nFASTABS Z4000\n";

#[test]
fn corner_off_is_byte_identical_to_the_original_converter() {
    // no corner in the program: the flag on must not change one byte either
    let flat = "VEL 16667\nMOVEABS X0 Y0\nMOVEABS X10000 Y0\nMOVEABS X20000 Y0\n";
    let (on, _, t_on) = run(flat, false, true);
    let (off, _, t_off) = run(flat, false, false);
    assert_eq!(on, off);
    assert_eq!(t_on, t_off);

    // and the flag off keeps the golden bytes
    let (off, _, _) = run(&fixture("sample.isel"), false, false);
    let want = std::fs::read(format!(
        "{}/../tests/fixtures/sample_expected.g1.ngc",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap();
    assert_eq!(off.into_bytes(), want);
}

#[test]
fn geometry_is_identical_with_and_without_corner_feed() {
    let (off, _, _) = run(ZIGZAG, false, false);
    let (on, logs, _) = run(ZIGZAG, false, true);
    assert_same_geometry(&off, &on);
    assert!(logs.iter().any(|l| l.starts_with("Corner feed reduction: 2 corner")));
}

#[test]
fn real_programs_keep_their_lines_and_coordinates() {
    for name in ["sample", "demo1", "demo2"] {
        let text = fixture(&format!("{}.isel", name));
        let (off, _, _) = run(&text, false, false);
        let (on, _, _) = run(&text, false, true);
        assert_same_geometry(&off, &on);
    }
}

#[test]
fn linearised_arcs_keep_their_geometry() {
    let text = fixture("sample.isel");
    let (off, _, _) = run(&text, false, false);
    let (on, _, _) = run(&text, false, true);
    assert_same_geometry(&off, &on);
}

#[test]
fn linearised_arc_after_a_corner_starts_at_base_feed() {
    // an arc polyline prints no F of its own: the restore rides on its first
    // line, so the whole arc cannot inherit the corner feed
    let text = "VEL 16667\nMOVEABS X0 Y0 Z-1000\nMOVEABS X10000 Y0 Z-1000\n\
MOVEABS X10000 Y10000 Z-1000\nCWABS X18000 Y10000 I14000 J10000\n";
    let (on, _, _) = run(text, false, true);
    let (off, _, _) = run(text, false, false);
    assert_same_geometry(&off, &on);

    let lines: Vec<&str> = on.lines().collect();
    let line_at = |needle: &str| *lines.iter().find(|l| l.contains(needle)).unwrap();
    // the block ending at the 90 deg corner runs at the corner feed
    assert!(line_at("X10.000 Y0.000").ends_with(" F400"), "corner line: {}", line_at("X10.000 Y0.000"));
    // the leaving leg restores the base feed before the arc starts
    assert!(line_at("X10.000 Y10.000").ends_with(" F1000"), "{}", line_at("X10.000 Y10.000"));
    // The arc (r = 4 mm) carries its own factor, sqrt(4/15) = 0.52, printed
    // once on its first G1 line; the corner's F400 must not leak into it.
    let first_arc = lines.iter().position(|l| l.ends_with(" F516")).unwrap();
    assert!(lines[first_arc].contains(" G1 X"), "{}", lines[first_arc]);
    assert_eq!(lines[first_arc].matches(" F").count(), 1, "one F for the whole arc");
    // every later arc line stays silent: the feed is already in force
    assert!(
        lines[first_arc + 1..].iter().take(20).all(|l| !l.contains(" F")),
        "no F per arc step"
    );
}

#[test]
fn feed_never_exceeds_the_vel_feed() {
    let (on, _, _) = run(ZIGZAG, false, true);
    let feeds = f_values(&on);
    assert!(!feeds.is_empty());
    assert!(feeds.iter().all(|f| *f <= 1500.0), "{:?}", feeds);
}

#[test]
fn rounded_slot_arcs_are_curves_not_corners() {
    // Mert's real slot program: two 12.6 mm straights joined by r≈2.7 mm end
    // arcs, cut twice. At a 1 mm chord a vertex on that arc reads ~22°, i.e.
    // more than the corner floor — the reported defect was exactly that: 128
    // "corners", an F on every line, feed wandering between F645 and F940.
    let p = analyze(&fixture("slot.isel"));
    assert_eq!(p.corners, 0, "a rounded slot has no sharp corner");
    assert!(p.arcs >= 2, "end arcs: {}", p.arcs);
    let mut vals: Vec<f64> = p.factors.values().copied().collect();
    vals.sort_by(|a, b| a.partial_cmp(b).unwrap());
    vals.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    // one factor per arc run (four here: two caps, cut twice), never one per vertex
    assert!(vals.len() <= p.arcs, "{} factors for {} arcs: {:?}", vals.len(), p.arcs, vals);
    assert!(
        vals.last().unwrap() - vals.first().unwrap() < 0.14,
        "the same geometry must give the same arc feed: {:?}",
        vals
    );
    // A 2.7 mm radius cap is a real U-turn: sqrt(2.7/15) = 0.42 is the curvature
    // ceiling, far below the ~6 % a per-window angle would give. The cap spread
    // is wider at 15 mm than at 8: sqrt maps the cap radii onto a broader band.
    assert!(
        vals.iter().all(|f| *f > 0.40 && *f < 0.60),
        "a 2.7 mm U-turn slows by radius, got {:?}",
        vals
    );
}

#[test]
fn rounded_slot_straights_keep_full_feed() {
    let text = fixture("slot.isel");
    let (on, logs, t_on) = run(&text, false, true);
    let (off_line, _, t_off) = run(&text, false, false);

    // 137 G1 moves; only the arcs' own segments and their restores carry an F
    let g1 = on.lines().filter(|l| l.contains(" G1")).count();
    let with_f = on.lines().filter(|l| l.contains(" G1") && l.contains(" F")).count();
    assert!(with_f > 0 && with_f < g1 / 5, "{} of {} G1 lines", with_f, g1);
    assert_eq!(g1, off_line.lines().filter(|l| l.contains(" G1")).count());

    // the straights are untouched; only the arcs' share of the path slows down
    assert!(t_on > t_off && t_on / t_off < 1.25, "{} vs {}", t_on, t_off);
    assert!(logs.iter().any(|l| l.contains("0 corner(s)")));
}

#[test]
fn corner_reduces_feed_and_restores_it() {
    // 100 mm approach, 10 mm exit, then a 40 mm straight
    let text = "VEL 16667\nMOVEABS X0 Y0\nMOVEABS X100000 Y0\nMOVEABS X100000 Y10000\nMOVEABS X100000 Y50000\n";
    let (on, _, t_on) = run(text, false, true);
    let (_, _, t_off) = run(text, false, false);
    assert_eq!(on.matches(" F400").count(), 1, "one reduced F, no repeats");
    assert_eq!(on.matches(" F1000").count(), 2, "VEL + restore");
    // Only the 2 mm zone on each side of the corner runs at the printed F400;
    // the other 146 mm keep the exact VEL feed.
    assert!((t_on - (146.0 / FEED + 4.0 / 400.0)).abs() < 1e-9, "{}", t_on);
    assert!((t_off - 150.0 / FEED).abs() < 1e-9, "{}", t_off);
}

#[test]
fn cycle_time_uses_the_effective_feed() {
    let text = "VEL 16667\nMOVEABS X0 Y0\nMOVEABS X100000 Y0\nMOVEABS X100000 Y100000\n";
    let (_, _, on) = run(text, false, true);
    let (_, _, off) = run(text, false, false);
    assert!((off - 200.0 / FEED).abs() < 1e-9, "{}", off);
    // 2 mm of slow zone on each side of the corner, 196 mm at the VEL feed
    assert!((on - (196.0 / FEED + 4.0 / 400.0)).abs() < 1e-9, "{}", on);
}

#[test]
fn vel_change_before_a_corner_sets_the_reference() {
    let text = "VEL 33333\nMOVEABS X0 Y0\nMOVEABS X10000 Y0\nMOVEABS X10000 Y10000\n";
    let (on, _, _) = run(text, false, true);
    assert!(on.contains(" F2000"), "{}", on); // base feed
    assert!(on.contains(" F800"), "{}", on); // 0.4 * 2000
}

#[test]
fn vel_change_after_a_corner_restores_the_new_feed() {
    // corner, then a 10 mm exit; VEL drops the feed before the next cut
    let text = "VEL 33333\nMOVEABS X0 Y0\nMOVEABS X10000 Y0\nMOVEABS X10000 Y5000\n\
VEL 16667\nMOVEABS X10000 Y15000\n";
    let (on, _, _) = run(text, false, true);
    assert!(on.contains(" F800"), "{}", on);
    assert!(on.contains("F1000"), "{}", on);
    let after: Vec<&str> = on.lines().filter(|l| l.contains("Y15.000")).collect();
    assert_eq!(after.len(), 1);
    assert!(
        !after[0].contains(" F"),
        "VEL already put the feed back: {}",
        after[0]
    );
}

#[test]
fn arc_mode_is_untouched_by_the_corner_flag() {
    let text = fixture("sample.isel");
    let (a, _, ta) = run(&text, true, false);
    let (b, logs, tb) = run(&text, true, true);
    assert_eq!(a, b, "G2/G3 output must not change");
    assert_eq!(ta, tb);
    assert!(logs.iter().any(|l| l.contains("not applied in G2/G3 arc mode")));
}

// ── CLI ───────────────────────────────────────────────────────────────────
#[test]
fn cli_keeps_its_flags() {
    let exe = env!("CARGO_BIN_EXE_ISEL_to_Gcode");
    let dir = std::env::temp_dir();
    let inp = format!("{}/../tests/fixtures/sample.isel", env!("CARGO_MANIFEST_DIR"));
    let golden = |tag: &str| {
        std::fs::read(format!(
            "{}/../tests/fixtures/sample_expected.{}.ngc",
            env!("CARGO_MANIFEST_DIR"),
            tag
        ))
        .unwrap()
    };
    let out = |tag: &str, flags: &[&str]| {
        let path = dir.join(format!("isel_cli_{}_{}.ngc", tag, std::process::id()));
        let st = std::process::Command::new(exe)
            .args(["convert", &inp, path.to_str().unwrap()])
            .args(flags)
            .output()
            .unwrap();
        assert!(st.status.success(), "{}: {:?}", tag, st);
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).ok();
        bytes
    };

    let plain = out("plain", &[]);
    assert_eq!(plain, golden("g1"), "default CLI output unchanged");
    assert_eq!(out("arcs", &["--arcs"]), golden("arcs"), "--arcs unchanged");
    // arc mode ignores corner reduction: identical bytes
    assert_eq!(out("both", &["--arcs", "--corners"]), golden("arcs"));

    let corners = String::from_utf8(out("corners", &["--corners"])).unwrap();
    let plain = String::from_utf8(plain).unwrap();
    assert_same_geometry(&plain, &corners);
    let reduced = |s: &str| {
        s.lines()
            .filter(|l| l.contains(" G1") && l.contains(" F"))
            .count()
    };
    assert_eq!(reduced(&plain), 0, "the original never puts F on a G1 line");
    assert!(reduced(&corners) > 0, "the sample's corners are reduced");
}

// ── review additions: noise amplitudes, dense genuine features, U-turn
// ordering and feed recovery. Algorithm constants untouched; every number
// below is what the current constants actually measure. ─────────────────────

fn straight_with_noise(n: usize, step: f64, amp: f64, drift: bool) -> Vec<(f64, f64)> {
    (0..n)
        .map(|i| {
            let x = i as f64 * step;
            let y = if drift {
                i as f64 * amp
            } else if i % 2 == 0 {
                amp
            } else {
                -amp
            };
            (x, y)
        })
        .collect()
}

/// A nominally straight line wobbled by up to 10 µm, at three segment
/// lengths: the deviation must never reach the 12° turn floor once averaged
/// over the 1 mm analysis window.
#[test]
fn alternating_noise_up_to_10_micron_keeps_full_feed() {
    for amp in [0.001, 0.003, 0.005, 0.010] {
        for step in [0.3, 2.0, 10.0] {
            let p = analyze(&prog(&straight_with_noise(60, step, amp, false)));
            assert_eq!(p.corners, 0, "amp {amp} step {step}: {:?}", p.factors);
            assert_eq!(p.arcs, 0, "amp {amp} step {step}: {:?}", p.factors);
        }
    }
}

/// A constant lateral drift (2% slope) is a straight line: each 1 mm window
/// turns 1.15°, under the floor, even after 100 mm of accumulated drift.
#[test]
fn slow_coordinate_drift_is_a_straight_line() {
    let p = analyze(&prog(&straight_with_noise(400, 0.25, 0.005, true)));
    assert_eq!(p.corners, 0, "{:?}", p.factors);
    assert_eq!(p.arcs, 0);
}

/// Dense 0.05 mm steps wobbled by exactly the 0.01 snap pitch read straight
/// everywhere except the two run ends: there the 1 mm window clamps short of
/// the path and alternating noise cannot cancel, so a small edge artifact is
/// pinned on purpose — the same clamp is what makes genuine run-start corners
/// detectable (very_short_segments).
#[test]
fn dense_10_micron_noise_is_clean_between_the_run_ends() {
    let pts = straight_with_noise(600, 0.05, 0.010, false);
    let p = analyze(&prog(&pts));
    assert!(p.corners <= 2, "dense noisy line found {} corners: {:?}", p.corners, p.factors);
    assert_eq!(p.arcs, 0);
    // the last three segments (pts.len()-4..pts.len()-1) are the clamped tail
    let inner = (3..pts.len() - 4).map(|s| seg(&p, s)).fold(1.0f64, f64::min);
    assert_eq!(inner, 1.0, "interior of a dense noisy straight was reduced: {:?}", p.factors);
    for s in 0..pts.len() - 1 {
        assert!(seg(&p, s) >= 0.93, "end artifact too strong at {s}");
    }
}

fn corner_pts(deg: f64, jitter: bool) -> Vec<(f64, f64)> {
    let a = deg.to_radians();
    let mut p = vec![(0.0, 0.0), (10.0, 0.0), (10.0 + 10.0 * a.cos(), 10.0 * a.sin())];
    if jitter {
        p[1] = (10.002, -0.001);
        p[2] = (p[2].0 - 0.003, p[2].1 + 0.002);
    }
    p
}

/// Corner reduction comes from geometry, not from the last digits of the
/// coordinates: microns of endpoint jitter move a 45°..180° factor at most a
/// hundredth, and every angle follows the published profile.
#[test]
fn jittered_corner_feeds_match_the_clean_profile() {
    for (deg, want) in [(45.0, 0.75), (60.0, 0.6), (90.0, 0.4), (120.0, 0.3), (150.0, 0.25), (180.0, 0.25)] {
        let clean = analyze(&prog(&corner_pts(deg, false)));
        let jit = analyze(&prog(&corner_pts(deg, true)));
        assert_eq!(jit.corners, 1, "{deg} degree corner lost to jitter");
        let fc = seg(&clean, 0);
        let fj = seg(&jit, 0);
        assert!((fc - want).abs() <= 0.03, "{deg} clean factor {fc}, want {want}");
        assert!((fj - fc).abs() <= 0.01, "{deg} jittered {fj} vs clean {fc}");
    }
}

/// The review's 0.2 mm staircase (review C): X and Y steps of 0.2 mm
/// alternating. Each vertex genuinely reverses 90° every 0.2 mm; read at the
/// 1 mm window it could masquerade as one 45° diagonal — it must not. Every
/// segment carries a reduction, and the toolpath bytes are identical.
#[test]
fn dense_staircase_turns_are_reduced_not_flattened() {
    let mut pts = vec![(0.0, 0.0)];
    for i in 1..=15 {
        let (x, y) = pts[i - 1];
        pts.push(if i % 2 == 1 { (x + 0.2, y) } else { (x, y + 0.2) });
    }
    let p = analyze(&prog(&pts));
    assert!(p.corners >= 5, "staircase classified with only {} corners", p.corners);
    for s in 0..15 {
        let f = seg(&p, s);
        assert!(f < 1.0 - 1e-9 && f >= 0.25 - 1e-9, "staircase segment {s} factor {f}");
    }
    let (on, _, _) = run(&prog(&pts), false, true);
    let (off, _, _) = run(&prog(&pts), false, false);
    assert_same_geometry(&off, &on);
    let fs = f_values(&on);
    assert!(fs.iter().all(|&v| v <= FEED + 0.5) && fs.iter().any(|&v| v < 1000.0), "{on}");
}

fn u_turn_pts(r: f64, n: usize, noise: f64, uneven: bool) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let mut seed: u32 = 12345;
    for i in 0..=n {
        // dropping interior even points alternates the segment lengths
        if uneven && i > 2 && i < n && i % 2 == 0 {
            continue;
        }
        let a = std::f64::consts::PI * i as f64 / n as f64;
        let mut x = r * a.sin();
        let mut y = r * (1.0 - a.cos());
        if noise > 0.0 {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            x += 2.0 * noise * ((seed >> 8) as f64 / 16777216.0 - 0.5);
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            y += 2.0 * noise * ((seed >> 8) as f64 / 16777216.0 - 0.5);
        }
        out.push((x, y));
    }
    out
}

fn u_min_factor(r: f64, n: usize, noise: f64, uneven: bool) -> f64 {
    let p = analyze(&prog(&u_turn_pts(r, n, noise, uneven)));
    p.factors.values().copied().fold(1.0f64, f64::min)
}

/// U-turns must separate by radius (1.5 mm cuts deeper than 4 mm), and the
/// 4 mm result must not move under 2 µm coordinate noise or uneven segment
/// lengths. The 40 mm case (no reduction at all) is pinned elsewhere.
#[test]
fn u_turn_reduction_tracks_radius_and_survives_noise() {
    let tight = u_min_factor(1.5, 60, 0.0, false);
    let medium = u_min_factor(4.0, 60, 0.0, false);
    assert!(tight < medium - 0.1, "tight {tight} must undercut medium {medium}");
    assert!(medium < 1.0 - 1e-9, "medium U-turn ran at full feed");
    let noisy = u_min_factor(4.0, 60, 0.002, false);
    assert!((noisy - medium).abs() <= 0.02, "2 micron noise moved feed {noisy} vs {medium}");
    let uneven = u_min_factor(4.0, 60, 0.0, true);
    assert!((uneven - medium).abs() <= 0.05, "uneven segments moved feed {uneven} vs {medium}");

    let (on, _, _) = run(&prog(&u_turn_pts(4.0, 60, 0.0, true)), false, true);
    let (off, _, _) = run(&prog(&u_turn_pts(4.0, 60, 0.0, true)), false, false);
    assert_same_geometry(&off, &on);
}

/// Long straights, a 90° corner, a tangent-blended r3 quarter arc and a 1 mm
/// square notch in one program: each feature reduces only its neighbourhood,
/// feed recovers to full between them, the geometry bytes are identical, and
/// the rapid stays a rapid.
#[test]
fn mixed_path_reduces_features_and_recovers_full_feed() {
    let mut pts = vec![(0.0, 0.0), (20.0, 0.0), (40.0, 0.0), (40.0, 15.0), (40.0, 30.0), (43.0, 30.0)];
    for k in 1..=6 {
        let a = k as f64 * 15.0f64.to_radians();
        pts.push((43.0 + 3.0 * a.sin(), 33.0 - 3.0 * a.cos()));
    }
    pts.extend([
        (56.0, 33.0),
        (66.0, 33.0),
        (67.0, 33.0),
        (67.0, 34.0),
        (68.0, 34.0),
        (68.0, 33.0),
        (78.0, 33.0),
        (88.0, 33.0),
        (98.0, 33.0),
    ]);
    let p = analyze(&prog(&pts));
    assert!((seg(&p, 0) - 1.0).abs() < 1e-9, "feed dropped 20 mm before any feature");
    for s in 1..=4 {
        assert!(seg(&p, s) <= 0.4 + 1e-6, "90 degree corner segment {s}: {}", seg(&p, s));
    }
    for s in 5..=10 {
        let f = seg(&p, s);
        assert!(f < 1.0 - 1e-9 && f >= 0.25 - 1e-6, "r3 arc segment {s}: {f}");
    }
    // The 10 mm straight leaving the arc runs at full feed: accelerating away
    // from a turn needs no distance, and a fine step at the turn carries the
    // slow feed (see `raster_row_keeps_its_feed...`).
    // The 10 mm straight leaving the arc keeps its whole-length feed: only the
    // first 2 mm (the acceleration out of the arc) is at the arc's feed.
    assert!((line_f(&p, 11) - 1.0).abs() < 1e-9, "exit straight: {}", line_f(&p, 11));
    assert!(seg(&p, 12) >= 0.98, "no feed recovery before the notch: {}", seg(&p, 12));
    for s in 13..=17 {
        assert!(seg(&p, s) <= 0.45, "notch segment {s}: {}", seg(&p, s));
    }
    assert!((line_f(&p, 18) - 1.0).abs() < 1e-9, "feed not restored after the notch");
    assert!((line_f(&p, 19) - 1.0).abs() < 1e-9, "feed not restored after the notch");

    let (on, _, _) = run(&prog(&pts), false, true);
    let (off, _, _) = run(&prog(&pts), false, false);
    assert_same_geometry(&off, &on);
    let fs = f_values(&on);
    assert!(fs.iter().all(|&v| v <= FEED + 0.5), "corner feature raised a feed: {on}");
    assert!(fs.iter().any(|&v| (v - 1000.0).abs() < 0.5), "output never restored base feed");
    assert!(
        on.lines().filter(|l| l.starts_with("G0")).all(|l| !l.contains('F')),
        "a rapid carries a feed word: {on}"
    );
}

/// Feed reductions compose with VEL: a corner scales against the feed active
/// for *its* lines. The path is a box — 90° corners at (10,0), (10,10),
/// (25,10) and (25,20) — so the corner at (25,10) sits after the VEL change
/// and slows against 2000 (0.4·2000 = 800), never 1000. The 3 mm ramp leaving
/// the first corner prints 700; the 10 mm final line is beyond the ramp
/// window (≤4 mm) and restores the active base feed.
#[test]
fn corner_after_a_vel_change_slows_relative_to_the_new_base() {
    let text = "VEL 16667\n\
                MOVEABS X0 Y0\nMOVEABS X10000 Y0\n\
                MOVEABS X10000 Y10000\n\
                MOVEABS X14000 Y10000\n\
                MOVEABS X17000 Y10000\n\
                VEL 33333\n\
                MOVEABS X25000 Y10000\n\
                MOVEABS X25000 Y20000\n\
                MOVEABS X28000 Y20000\n\
                MOVEABS X38000 Y20000\n";
    let (on, _, _) = run(text, false, true);
    let (off, _, _) = run(text, false, false);
    assert_same_geometry(&off, &on);
    let fs = f_values(&on);
    for want in [400.0, 700.0, 800.0] {
        assert!(fs.iter().any(|v| (*v - want).abs() < 0.5), "{want} missing: {on}");
    }
    assert!(fs.iter().all(|&v| v <= 2000.0 + 0.5), "{on}");
    assert!(
        on.matches(" F2000").count() >= 2,
        "the VEL line and at least one restore: {on}"
    );
}


/// A closed circular polyline accumulates a full 360-degree turn. It must not
/// alias to zero when the curve radius is estimated from endpoint headings.
#[test]
fn closed_circle_is_classified_by_its_radius() {
    let r = 2.0;
    let n = 240;
    let pts: Vec<(f64, f64)> = (0..=n)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            (r * a.cos(), r * a.sin())
        })
        .collect();
    let p = analyze(&prog(&pts));
    let min_factor = p.factors.values().copied().fold(1.0f64, f64::min);
    assert!(p.arcs > 0, "closed circle was not classified as a curved section");
    assert!(min_factor < 0.8, "R=2 mm circle did not receive meaningful reduction: {min_factor}");
}

// ── edited parameters ──────────────────────────────────────────────────────
#[test]
fn edited_profile_changes_the_corner_feed() {
    // A 90 deg corner reads 0.40 with the frozen profile; the same profile
    // written with 0.2 must run the two corner segments at 0.2. The rows are
    // given unsorted, so this also pins that the analysis cleans them.
    let mut p = CornerParams::default();
    p.profile = vec![(180.0, 0.2), (90.0, 0.2), (0.0, 1.0)];
    let plan = analyze_with(
        &prog(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (10.0, 20.0)]),
        &p,
    );
    assert!((seg(&plan, 0) - 0.2).abs() < 1e-12);
    assert!((seg(&plan, 1) - 0.2).abs() < 1e-12);
    // The segment after the corner is 10 mm, over the ramp limit: full feed.
    assert_eq!(seg(&plan, 2), 1.0);
}

#[test]
fn default_params_reproduce_the_frozen_analysis() {
    let t = prog(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (20.0, 10.0)]);
    assert_eq!(
        analyze(&t).factors,
        analyze_with(&t, &CornerParams::default()).factors
    );
}

#[test]
fn ramp_mix_moves_the_exit_step() {
    // 90 deg corner with a 2 mm exit segment: the default mix 0.5 puts the
    // half-way 0.7 there; mix 0.0 steps straight back to full feed while the
    // two corner segments stay at 0.4.
    let pts = [(0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (4.0, 4.0)];
    let d = analyze(&prog(&pts));
    assert!((seg(&d, 2) - 0.7).abs() < 1e-12);
    let mut p = CornerParams::default();
    p.ramp_mix = 0.0;
    let plan = analyze_with(&prog(&pts), &p);
    assert!((seg(&plan, 0) - 0.4).abs() < 1e-12);
    assert!((seg(&plan, 1) - 0.4).abs() < 1e-12);
    assert_eq!(seg(&plan, 2), 1.0);
}

#[test]
fn edited_parameters_are_clamped_to_survivable_values() {
    let bad = CornerParams {
        window_mm: 0.0,
        min_turn_deg: -5.0,
        spike_ratio: 0.1,
        ramp_max_seg_mm: -1.0,
        decel_zone_mm: -3.0,
        ramp_mix: 9.0,
        arc_full_radius_mm: 0.0,
        profile: vec![(180.0, 2.0)],
    }
    .cleaned();
    assert!((0.05..=20.0).contains(&bad.window_mm));
    assert!((1.0..=90.0).contains(&bad.min_turn_deg));
    assert!((1.0..=10.0).contains(&bad.spike_ratio));
    assert!(bad.ramp_max_seg_mm >= 0.0);
    assert!(bad.decel_zone_mm >= 0.0);
    assert!((0.0..=1.0).contains(&bad.ramp_mix));
    assert!(bad.arc_full_radius_mm >= 0.05);
    // The profile gets its 0 deg head and 180 deg tail back and never rises
    // above 1: an angle below the first stop must not extrapolate above 1.
    assert_eq!(bad.profile.first(), Some(&(0.0, 1.0)));
    assert_eq!(bad.profile.last().map(|r| r.0), Some(180.0));
    assert!(bad.profile.iter().all(|&(_, f)| f <= 1.0));
    // The clamped profile through a real analysis: a flat 100 % profile on a
    // 90 deg corner reduces nothing.
    let plan = analyze_with(&prog(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]), &bad);
    assert!(plan.factors.is_empty());
}

#[test]
fn ui_wire_shape_is_camel_case_with_defaults_filled_in() {
    // pins the contract with src/lib/types.ts: what the About editor sends
    // must deserialize, missing keys must fall back to the defaults
    let p: CornerParams = serde_json::from_str(
        r#"{"windowMm":2.0,"profile":[[0.0,1.0],[90.0,0.5],[180.0,0.5]]}"#,
    )
    .unwrap();
    assert_eq!(p.window_mm, 2.0);
    assert_eq!(p.min_turn_deg, 12.0);
    assert_eq!(p.spike_ratio, 1.7);
    let json = serde_json::to_string(&CornerParams::default()).unwrap();
    assert!(json.contains("\"windowMm\""));
    assert!(json.contains("\"arcFullRadiusMm\""));
    assert!(!json.contains("window_mm"));
}

// ── jitter / noise validation (CAM coordinate scatter) ────────────────────
// Measurement helpers: the matrices below were first run in a measure pass
// and the assertions now pin what the shipped constants actually do.

/// (corners, arcs, reduced-segment count, worst factor, mean factor) of a path.
fn scan(pts: &[(f64, f64)]) -> (usize, usize, usize, f64, f64) {
    let p = analyze(&prog(pts));
    let n = pts.len() - 1;
    let mut red = 0;
    let (mut fmin, mut fsum) = (1.0f64, 0.0f64);
    for s in 0..n {
        let f = seg(&p, s);
        if f < 1.0 {
            red += 1;
        }
        fmin = fmin.min(f);
        fsum += f;
    }
    (p.corners, p.arcs, red, fmin, fsum / n as f64)
}

/// Deterministic LCG uniform in [-amp, +amp), same flavour as `u_turn_pts`.
fn jitter(seed: u32, amp: f64, i: usize) -> f64 {
    let mut s = seed.wrapping_mul(1664525).wrapping_add(1013904223);
    for _ in 1..i {
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
    }
    2.0 * amp * ((s >> 8) as f64 / 16777216.0 - 0.5)
}

#[test]
fn perfect_straights_stay_unreduced_at_every_density() {
    // spec 2A: one 100 mm line cut at five segment lengths, plus the
    // 10/100/500/1000-segment sweep of spec 3
    for step in [0.1, 0.3, 0.5, 1.0, 2.0] {
        let n = (100.0 / step) as usize + 1;
        let pts: Vec<(f64, f64)> = (0..n).map(|i| (i as f64 * step, 0.0)).collect();
        let (c, a, red, _, _) = scan(&pts);
        assert_eq!((c, a, red), (0, 0, 0), "step {} mm: {:?}", step, (c, a, red));
    }
    for n in [11usize, 101, 501, 1001] {
        let step = 100.0 / (n - 1) as f64;
        let pts: Vec<(f64, f64)> = (0..n).map(|i| (i as f64 * step, 0.0)).collect();
        let (c, a, red, _, _) = scan(&pts);
        assert_eq!((c, a, red), (0, 0, 0), "{} segments: {:?}", n, (c, a, red));
    }
    // byte-identity through the converter on the densest and a coarse case
    for step in [0.1, 2.0] {
        let n = (100.0 / step) as usize + 1;
        let pts: Vec<(f64, f64)> = (0..n).map(|i| (i as f64 * step, 0.0)).collect();
        let (on, _, t_on) = run(&prog(&pts), false, true);
        let (off, _, t_off) = run(&prog(&pts), false, false);
        assert_eq!(on, off, "a straight changed bytes at step {}", step);
        assert_eq!(t_on, t_off);
    }
}

#[test]
fn alternating_jitter_matrix_is_measured_and_pinned() {
    // spec 2B: +/- amp alternating on every point, each level x each step.
    // Pinned here (and by alternating_noise_up_to_10_micron for 0.3/2/10):
    // up to 10 um never reduces a single segment at step >= 0.3.
    for amp in [0.001, 0.003, 0.005, 0.010] {
        for step in [0.1, 0.3, 0.5, 1.0, 2.0] {
            let (c, a, red, fmin, _) = scan(&straight_with_noise(
                ((100.0 / step) as usize).min(600), step, amp, false,
            ));
            assert_eq!((c, a, red), (0, 0, 0), "amp {} step {}: {:?}", amp, step, (c, a, red, fmin));
        }
    }
    // 50 um, measured: at a 0.1 mm step the sawtooth slope is atan(0.1/0.1)
    // = 45 deg per segment — genuine zigzag geometry, and every segment
    // slows. From 0.3 mm up the same amplitude averages out of the 1 mm
    // chords: only the clamped run ends touch the feed (<= 2 corners,
    // <= 8 edge segments, factor > 0.9). The boundary at a 1 mm step sits
    // where the vertex turn crosses the 12 deg floor: 2*atan(2a/1mm) = 12
    // deg -> a = 52 um. Measured pins: 50 um stays unreduced, 60 um forms
    // corners — the algorithm classifies DIRECTION, not deviation.
    let (c, a, red, fmin, _) = scan(&straight_with_noise(600, 0.1, 0.050, false));
    assert!(c > 100 && red > 400 && fmin > 0.25 && fmin < 0.9,
        "0.1 mm x 50 um read as a straight: {:?}", (c, a, red, fmin));
    for step in [0.3, 0.5, 1.0, 2.0] {
        let n = ((100.0 / step) as usize).min(600);
        let (c, a, red, fmin, _) = scan(&straight_with_noise(n, step, 0.050, false));
        assert!(c <= 2 && a == 0 && red <= 8 && fmin > 0.9,
            "50 um sawtooth at step {} slowed the line: {:?}", step, (c, a, red, fmin));
    }
    // 60 um at a 1 mm step crosses the floor: measured, the whole 100 mm
    // line becomes ONE curved section at 0.722 (arcs 1, corners 0), not a
    // corner series. The alternating +-6.8 deg slope feeds the curve
    // section mean; the number itself is pinned as measured.
    let (c, a, red, fmin, _) = scan(&straight_with_noise(101, 1.0, 0.060, false));
    assert!(a >= 1 && red == 100 && fmin < 0.99, "60 um at 1 mm step must slow the line: {:?}", (c, a, red, fmin));
}

#[test]
fn random_jitter_is_deterministic_and_measured() {
    // spec 2C: seeded LCG Y-scatter, three amplitudes. Determinism is a hard
    // requirement; the reduction numbers pin the measured behaviour.
    for amp in [0.005, 0.010, 0.020] {
        for step in [0.3, 1.0] {
            let n = (100.0 / step) as usize + 1;
            let pts: Vec<(f64, f64)> = (0..n)
                .map(|i| (i as f64 * step, jitter(42, amp, i)))
                .collect();
            let p1 = analyze(&prog(&pts));
            let p2 = analyze(&prog(&pts));
            assert_eq!(p1.factors, p2.factors, "random jitter not deterministic: amp {} step {}", amp, step);
            let (c, a, red, _, _) = scan(&pts);
            assert_eq!((c, a, red), (0, 0, 0), "amp {} step {}: {:?}", amp, step, (c, a, red));
            // measured: uniform scatter to +-20 um (worst-case 2 mm chord
            // tilt ~ 1.1 deg) also leaves every segment at full feed
        }
    }
}

#[test]
fn drift_and_broad_arc_are_indistinguishable_by_design() {
    // spec 2D: a small irregular random-walk drift and a genuine R20 mm
    // quarter arc. Measured facts pinned:
    // - the random walk (100 mm, +-2 um per 0.5 mm step) stays unreduced;
    // - the R20 arc turns 5.7 deg over the 1 mm window, under the 12 deg
    //   floor, and also stays unreduced: with the current constants the
    //   algorithm CANNOT tell these apart, and it also cannot tell the R20
    //   arc from the straight. This is reported, not hidden.
    let n = 201;
    let pts: Vec<(f64, f64)> = (0..n)
        .map(|i| (i as f64 * 0.5, jitter(7, 0.002, i)))
        .collect();
    let (c, a, red, fmin, _) = scan(&pts);
    assert_eq!((c, a, red), (0, 0, 0), "irregular drift reduced: {:?}", (c, a, red, fmin));
    let r = 20.0;
    let pts: Vec<(f64, f64)> = (0..=63)
        .map(|i| {
            let a = i as f64 * 0.02; // 0.4 mm chord steps, 1.26 rad ~ 72 deg
            (r * a.sin(), r - r * a.cos())
        })
        .collect();
    let (c, a, red, fmin, _) = scan(&pts);
    assert_eq!((c, a, red), (0, 0, 0), "R20 arc reduced: {:?}", (c, a, red, fmin));
    // and the R20 line is genuinely a curve: a flat 12 deg floor hides it.
    // Half the window (0.5 mm) would see ~11 deg; only the radius rule can.
}

#[test]
fn real_features_survive_jitter_at_their_clean_feed() {
    // spec 2E: clean vs jittered must agree. Sharp corners reuse corner_pts
    // (already jitter-pinned); this adds the dense 0.1 mm-step versions and
    // the arc ladder R1.5 / R2.7 / R4 / R8 / R20 with and without scatter.
    for deg in [45.0f64, 90.0, 180.0] {
        let a = deg.to_radians();
        // a leg out, a corner, a leg back at `deg`: three +/- 4 um scatter
        // points on each leg, the same construction clean and dirty so the
        // angle itself is identical and only the coordinates differ
        let mk = |jit: bool| {
            let jx = |k| if jit { jitter(11, 0.004, k) } else { 0.0 };
            let jy = |k| if jit { jitter(13, 0.004, k + 1) } else { 0.0 };
            let mut v = vec![(jx(0), jy(1))];
            for k in 1..=3 {
                v.push((k as f64 * 3.0 + jx(k), jy(k + 1)));
            }
            v.push((10.0 + jx(4), jy(5)));
            let (dx, dy) = (a.cos(), a.sin());
            for k in 1..=3 {
                let d = k as f64 * 3.0;
                v.push((10.0 + d * dx + jx(4 + k), d * dy + jy(8 + k)));
            }
            v.push((10.0 + 10.0 * dx + jx(8), 10.0 * dy + jy(9)));
            v
        };
        let clean = scan(&mk(false));
        let jit = analyze(&prog(&mk(true)));
        assert!(jit.corners >= 1, "{} deg corner lost among jitter points", deg);
        assert!(!jit.factors.is_empty(), "{} deg: jittered corner unreduced {:?}", deg, jit.factors);
        let fc = clean.3;
        let fj = jit.factors.values().copied().fold(1.0f64, f64::min);
        assert!((fj - fc).abs() <= 0.05, "{} deg: clean {:.3} jittered {:.3}", deg, fc, fj);
    }
    for r in [1.5, 2.7, 4.0, 8.0, 20.0] {
        let clean = u_min_factor(r, 60, 0.0, false);
        let jit = u_min_factor(r, 60, 0.002, false);
        assert!((jit - clean).abs() <= 0.05, "R{} U-turn moved by 2 um noise: {} vs {}", r, jit, clean);
        if r <= 4.0 {
            assert!(clean < 0.9, "R{} genuine U-turn ran at full feed", r);
            assert!(jit < 0.9, "R{} jittered U-turn ran at full feed", r);
        }
    }
}

#[test]
fn density_of_segments_does_not_move_the_feed_profile() {
    // spec 3: same geometry, many samplings. A 90 deg corner reached over
    // n steps of 100/n mm must land on the same 0.40 whatever n is; the
    // quarter arcs must give the same factor whatever the step length is.
    for n in [1usize, 10, 100, 1000] {
        let step = 100.0 / n as f64;
        let mut pts: Vec<(f64, f64)> = (0..=n).map(|i| (i as f64 * step, 0.0)).collect();
        pts.push((100.0, 10.0));
        let p = analyze(&prog(&pts));
        let f = p.factors.values().copied().fold(1.0f64, f64::min);
        assert!((f - 0.4).abs() <= 0.03, "90 deg reached in {} steps: {}", n, f);
    }
    // R4 quarter arc sampled at 5 different densities: same worst factor
    let mut fs = vec![];
    for n in [5usize, 10, 20, 40, 80] {
        let r = 4.0;
        let pts: Vec<(f64, f64)> = (0..=n)
            .map(|i| {
                let a = std::f64::consts::FRAC_PI_2 * i as f64 / n as f64;
                (r * a.sin(), r - r * a.cos())
            })
            .collect();
        let p = analyze(&prog(&pts));
        fs.push(p.factors.values().copied().fold(1.0f64, f64::min));
    }
    let fmin = fs.iter().copied().fold(1.0f64, f64::min);
    let fmax = fs.iter().copied().fold(0.0f64, f64::max);
    // sqrt(r/15) at r=4 is 0.516; coarse sampling reads the chord as a blunter
    // arc, so the arc's own turn profile lifts the coarse cases a little. The
    // band is the measured spread at R_FULL=15, it was 0.08 at R_FULL=8.
    assert!(fmax - fmin <= 0.12, "R4 quarter arc drifts with density: {:?}", fs);
    // R4 U-turn at 20/40/60/120/240 segments
    let mut fs = vec![];
    for n in [20usize, 40, 60, 120, 240] {
        fs.push(u_min_factor(4.0, n, 0.0, false));
    }
    let fmin = fs.iter().copied().fold(1.0f64, f64::min);
    let fmax = fs.iter().copied().fold(0.0f64, f64::max);
    assert!(fmax - fmin <= 0.08, "R4 U-turn drifts with density: {:?}", fs);
}

#[test]
fn jittered_programs_only_ever_change_feeds() {
    // spec 5 on the jitter corpus: geometry bytes identical, F never above
    // base, time never below the unreduced time
    for (name, pts, expect_untouched) in [
        ("alt 5um/0.3", straight_with_noise(334, 0.3, 0.005, false), true),
        ("rand 10um/1.0", (0..101).map(|i| (i as f64, jitter(42, 0.010, i))).collect::<Vec<_>>(), true),
        ("rand 20um/0.3", (0..334).map(|i| (i as f64 * 0.3, jitter(42, 0.020, i))).collect::<Vec<_>>(), true),
    ] {
        let (on, _, t_on) = run(&prog(&pts), false, true);
        let (off, _, t_off) = run(&prog(&pts), false, false);
        assert_same_geometry(&off, &on);
        let fs = f_values(&on);
        assert!(fs.iter().all(|&v| v <= FEED + 0.5), "{}: feed above base: {}", name, on);
        assert!(t_on >= t_off - 1e-9, "{}: reduced path faster", name);
        if expect_untouched {
            assert_eq!(on, off, "{}: expected byte-identical", name);
            assert_eq!(t_on, t_off);
        }
    }
}

#[test]
fn z_descent_with_xy_jitter_is_not_geometry() {
    // spec 5 (Z must not disturb the XY jitter math): a ramping cut, 0.5 mm
    // XY steps, 0.01 mm Z per step, +-3 um Y scatter. XY direction never
    // changes; the Z step stays far below the depth-commit line.
    let mut s = String::from("VEL 16667\n");
    for i in 0..200 {
        let y = jitter(23, 0.003, i);
        s.push_str(&format!(
            "MOVEABS X{:.0} Y{:.0} Z-{:.0}\n",
            i as f64 * 500.0,
            (y * 1000.0).round(),
            10.0 + i as f64 * 10.0
        ));
    }
    let p = analyze(&s);
    assert_eq!((p.corners, p.arcs), (0, 0), "z ramp created geometry: {:?}", p.factors);
    assert!(p.factors.is_empty(), "{:?}", p.factors);
}

// ── a repeated point with an unchanged Z is not a plunge ────────────────────
//
// Every Z-bearing MOVEABS used to end the analysis run, even when X, Y and Z
// were all unchanged: a post that repeats the position (with the height it is
// already at) then broke a corner in two. Only a Z that actually moves is a
// plunge; a repeated point is the same corner again (contract, pitfall 5).
fn z_prog(repeat: &str) -> String {
    // (0,0) -> (10,0) -> (20,0)   [the corner]   -> (20,20) -> (20,30)
    format!(
        "FASTABS X0 Y0\nVEL 16667\nMOVEABS X10000 Y0 Z0\nMOVEABS X20000 Y0 Z0\n{repeat}\
         MOVEABS X20000 Y20000 Z0\nMOVEABS X20000 Y30000 Z0\n"
    )
}

fn factor_values(plan: &CornerPlan) -> Vec<i64> {
    let mut v: Vec<i64> = plan.factors.values().map(|f| (f * 1000.0).round() as i64).collect();
    v.sort();
    v
}

#[test]
fn unchanged_z_on_a_duplicate_point_does_not_break_the_run() {
    let plain = analyze(&z_prog(""));
    let dup = analyze(&z_prog("MOVEABS X20000 Y0 Z0\n"));
    assert_eq!(
        factor_values(&dup),
        factor_values(&plain),
        "the repeated point changed the analysis:\nplain {:?}\ndup {:?}",
        plain.factors,
        dup.factors
    );
    assert_eq!(dup.corners, plain.corners, "the corner was lost");
    assert!(!dup.factors.is_empty(), "the corner must still be reduced");
    // the duplicate line itself (ordinal 5) carries no factor: it is a
    // zero-length move, and nothing may ever reduce one
    assert!(!dup.factors.contains_key(&5), "{:?}", dup.factors);
}

#[test]
fn factor_ordinals_stay_on_their_own_lines_after_the_repeat() {
    // one line inserted => every later factor moves exactly one ordinal
    let plain = analyze(&z_prog(""));
    let dup = analyze(&z_prog("MOVEABS X20000 Y0 Z0\n"));
    for (line, f) in &plain.factors {
        let shifted = if *line >= 5 { line + 1 } else { *line };
        assert_eq!(
            dup.factors.get(&shifted),
            Some(f),
            "factor for line {} did not follow the inserted line ({:?} vs {:?})",
            line,
            plain.factors,
            dup.factors
        );
    }
}

#[test]
fn a_real_z_plunge_still_ends_the_run() {
    let plunged = analyze(&z_prog("MOVEABS X20000 Y0 Z-1000\n"));
    assert_eq!(
        plunged.corners, 0,
        "a plunge must split the run, so the corner has no neighbour to be measured against: {:?}",
        plunged.factors
    );
    // the straight stays a straight: the dive-prep halving only rides on a
    // park that is short, and this 10 mm approach is beyond the gate; the
    // head-on meeting the dive leaves is a 90 deg turn, judged only inside
    // the profile's flat reversal band
    assert!(plunged.factors.is_empty(), "{:?}", plunged.factors);
}

#[test]
fn a_short_z_bearing_step_over_still_ends_the_run() {
    // 0.1 mm XY with a 0.1 mm Z step: commits depth, so it is not a cut
    let jogged = analyze(&z_prog("MOVEABS X20100 Y0 Z-100\n"));
    assert!(
        jogged.factors.is_empty(),
        "a Z-bearing step-over must split the run: {:?}",
        jogged.factors
    );
}

#[test]
fn corner_on_changes_only_feed_words_when_a_point_repeats() {
    let text = z_prog("MOVEABS X20000 Y0 Z0\n");
    let (off, _, _) = run(&text, false, false);
    let (on, _, _) = run(&text, false, true);
    assert_same_geometry(&off, &on);
    assert!(
        f_values(&on).iter().any(|f| *f < 999.0),
        "corner mode must still reduce the corner: {}",
        on
    );
    // the duplicate line is still emitted twice, unchanged (g1_moves strips the F)
    let dup = " G1 X20.000 Y0.000 Z0.000";
    assert_eq!(g1_moves(&off).iter().filter(|l| l.ends_with(dup)).count(), 2, "{}", off);
    assert_eq!(g1_moves(&on).iter().filter(|l| l.ends_with(dup)).count(), 2, "{}", on);
}

#[test]
fn the_move_parking_the_tool_over_a_dive_point_never_enters_at_full_feed() {
    // user rule: a pure-Z descent must not be entered at full cutting speed.
    // Only the line that parks the tool at the dive XY halves, and only while
    // that park is short enough to carry the reduction (see
    // `a_dive_at_the_end_of_a_long_row_slows_only_its_two_mm_zones` for the
    // gate). Where the dive reverses the run, the head-on meeting it leaves is
    // judged by the reversal rule and its floor out-rules the halving; the
    // dive line itself keeps the plunge feed (pure_z_line_never_carries_a_
    // reduced_feed pins that side), a jog (XY+Z step-over) is not a dive, and
    // a level change done at a rapid has no cut line before it to halve.
    let dive = "VEL 16667\nFASTABS X0 Y0\nMOVEABS X0 Y0 Z0\n\
                MOVEABS X2500 Y0 Z0\nMOVEABS Z-100\nMOVEABS X0 Y0 Z-100\n";
    let p = analyze(dive);
    assert_eq!(p.factors.get(&4), Some(&0.25), "the meeting floor out-rules the halving: {:?}", p.factors);
    assert_eq!(p.factors.len(), 1, "the reduction rides once: {:?}", p.factors);
    let (on, _, t_on) = run(dive, false, true);
    let (off, _, t_off) = run(dive, false, false);
    assert_same_geometry(&off, &on);
    let park = on.lines().find(|l| l.contains("X2.500 Y0.000 Z0.000")).unwrap();
    assert!(park.contains(" F250"), "the park runs at the meeting floor: {}", park);
    assert!(
        on.lines().any(|l| l.contains(" G1 ") && l.ends_with("Z-0.100 F1000")),
        "the dive restores the plunge feed:\n{}", on
    );
    assert!(t_on > t_off, "slowing the approach must cost time: {t_on} vs {t_off}");

    // the raw halving survives where the run continues through the dive (no
    // meeting turn to judge), and its gate owns it: the same dive reached on a
    // long straight approach leaves nothing behind.
    let fwd = "VEL 16667\nFASTABS X0 Y0\nMOVEABS X2500 Y0\nMOVEABS Z-100\nMOVEABS X3000 Y0 Z-100\n";
    assert_eq!(analyze(fwd).factors.get(&3), Some(&0.5), "a short park still halves");
    let long_fwd = "VEL 16667\nFASTABS X0 Y0\nMOVEABS X20000 Y0\nMOVEABS Z-100\nMOVEABS X22000 Y0 Z-100\n";
    assert!(
        analyze(long_fwd).factors.is_empty(),
        "a long approach at a straight dive keeps its feed: {:?}",
        analyze(long_fwd).factors
    );

    // a retract (Z up) is not a dive: nothing halves before it. The rows that
    // meet head-on across it are judged by the reversal rule — floor 0.25,
    // never the 0.5 halving.
    let back = "VEL 16667\nMOVEABS X0 Y0 Z-100\nMOVEABS X50000 Y0 Z-100\n\
                MOVEABS Z0\nMOVEABS X0 Y0 Z0\n";
    let back_p = analyze(back);
    assert_eq!(back_p.factors.get(&3), Some(&0.25), "{:?}", back_p.factors);
    assert!(
        back_p.factors.values().all(|&v| v != 0.5),
        "a retract is not a dive: {:?}",
        back_p.factors
    );

    // the dive after a rapid has no parked cut line: rapids carry no F
    let rapid = "FASTABS X50000 Y0\nVEL 16667\nMOVEABS Z-100\nMOVEABS X0 Y0 Z-100\n";
    assert!(analyze(rapid).factors.is_empty(), "approach was a rapid: {:?}", analyze(rapid).factors);

    // a jog carries XY motion: it is a step-over, not a dive (run split only)
    // — but its 0.1 mm step hides the rows' head-on reversal, which the
    // reversal rule judges (boru.ncp): the approach slows in its zone, the jog
    // itself enters at the corner feed, and the head row carries a zone at its
    // start while keeping its line feed.
    let jog = "VEL 16667\nMOVEABS X0 Y0 Z0\nMOVEABS X50000 Y0 Z0\n\
               MOVEABS X50100 Y0 Z-100\nMOVEABS X0 Y0 Z-100\n";
    let jog_p = analyze(jog);
    assert_eq!(jog_p.factors.get(&3), Some(&0.25), "{:?}", jog_p.factors);
    assert_eq!(jog_p.factors.get(&4), Some(&0.25), "{:?}", jog_p.factors);
    assert_eq!(jog_p.factors.len(), 2, "the head row keeps its line feed: {:?}", jog_p.factors);
}

#[test]
fn a_dive_at_the_end_of_a_long_row_slows_only_its_two_mm_zones() {
    // The serpentine raster of a cleaning pass (Mert's temizlik.ncp): rows
    // joined by a pure-Z infeed at their ends. The infeed carries no XY
    // direction, so each end is a head-on meeting — judged whatever the rows
    // are: the 2 mm before the dive and the 2 mm after it run at the meeting
    // floor, the 60 mm between them keep full feed. The zone insertion that
    // landed after this test was first pinned is exactly what makes that
    // possible without the straight-line slowdown 4141e56 had to refuse (a
    // segment that could not be split had to be slowed whole or not at all).
    let row = "VEL 25005\nFASTABS X0 Y0\nMOVEABS X60000 Y0\nMOVEABS Z-100\n\
               MOVEABS X0 Y0\nMOVEABS Z-200\nMOVEABS X60000 Y0\n";
    let p = analyze(row);
    let f = |line: u64| p.factors.get(&line).copied().unwrap_or(1.0);
    assert_eq!(f(3), 0.25, "row to +X: {:?}", p.factors);
    assert_eq!(f(5), 0.25, "row back: {:?}", p.factors);
    assert_eq!(f(7), 1.0, "the last row ends at the program, not at a meeting: {:?}", p.factors);
    let (on, _, t_on) = run(row, false, true);
    let (off, _, t_off) = run(row, false, false);
    assert_same_geometry(&off, &on);
    assert!(on != off, "the dive ends slow now:\n{}", on);
    assert!(on.contains(" F375"), "the zones run at the floor of F1500:\n{}", on);
    assert!(t_on > t_off, "the zones must cost time: {t_on} vs {t_off}");

    // The halving gate survives where the meeting rule cannot out-rule it:
    // `the_move_parking_the_tool_over_a_dive_point_never_enters_at_full_feed`
    // pins both its sides there.
}

// ── arc symmetry, arc representation, and 180° turns ───────────────────────
//
// The analyser sees the commanded XY toolpath, never the nominal CAD contour:
// an arc cut with cutter compensation appears at its *toolpath* radius (outer
// corner: part radius + cutter radius, inner corner: part radius - cutter
// radius), so a mirror pair of part edges has two different radii and two
// different factors. That is geometry, not orientation — the tests below pin
// that the algorithm itself is orientation-blind.

/// Mirrored across y = 0. Reflection keeps every segment length, so any factor
/// difference between a path and its reflection is the algorithm's, not the
/// geometry's.
fn reflect(pts: &[(f64, f64)]) -> Vec<(f64, f64)> {
    pts.iter().map(|&(x, y)| (x, -y)).collect()
}

/// Semicircle (0,0) -> (2r,0) bulging +y, `n` segments.
fn semi(r: f64, n: usize) -> Vec<(f64, f64)> {
    (0..=n)
        .map(|i| {
            let a = std::f64::consts::PI * i as f64 / n as f64;
            (r - r * a.cos(), r * a.sin())
        })
        .collect()
}

/// Quarter arc of radius r from the origin heading +x, turning left (or right),
/// with 10 mm straights exactly tangent at both ends: points and tangents come
/// from one parametrisation, so nothing here is an accidental corner.
fn quarter_with_tangents(r: f64, n: usize, left: bool) -> Vec<(f64, f64)> {
    let s = if left { 1.0 } else { -1.0 };
    let p = |t: f64| (r * t.sin(), s * (r - r * t.cos()));
    let d = |t: f64| (t.cos(), s * t.sin());
    let mut v = vec![(-10.0, 0.0), (0.0, 0.0)];
    for i in 1..=n {
        v.push(p(std::f64::consts::FRAC_PI_2 * i as f64 / n as f64));
    }
    let (ex, ey) = *v.last().unwrap();
    let (dx, dy) = d(std::f64::consts::FRAC_PI_2);
    v.push((ex + 10.0 * dx, ey + 10.0 * dy));
    v
}

/// Every segment's factor, in path order.
fn factor_seq(p: &CornerPlan, n: usize) -> Vec<f64> {
    (0..n).map(|s| seg(p, s)).collect()
}

fn max_diff(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len(), "paths must have the same segment count");
    a.iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0.0f64, f64::max)
}

/// The feed factor the radius rule gives a curve of radius r.
fn radius_rule(r: f64) -> f64 {
    let cp = CornerParams::default();
    let floor = cp.profile.iter().map(|&(_, f)| f).fold(1.0f64, f64::min);
    if r >= cp.arc_full_radius_mm {
        1.0
    } else {
        (r / cp.arc_full_radius_mm).sqrt().clamp(floor, 1.0)
    }
}

/// Native arc: one CWABS/CCWABS block drawing a semicircle of radius r from
/// (0,0), centre (r,0), ending at (2r,0).
fn native_arc(r: f64, cw: bool) -> String {
    format!(
        "VEL 16667\nMOVEABS X0 Y0 Z-100\n{}ABS X{:.0} Y0 I{:.0} J0\n",
        if cw { "CW" } else { "CCW" },
        r * 2000.0,
        r * 1000.0
    )
}

#[test]
fn mirrored_paths_get_identical_factors() {
    // polyline semicircles, both traversal directions
    for r in [0.5, 1.5, 4.0, 8.0, 20.0] {
        let up = semi(r, 40);
        let down = reflect(&up);
        let (a, b) = (analyze(&prog(&up)), analyze(&prog(&down)));
        let d = max_diff(&factor_seq(&a, 40), &factor_seq(&b, 40));
        assert!(d < 1e-12, "r={} mirror changed a factor by {}", r, d);
        // reversed traversal: same factors at the same places
        let mut rev = up.clone();
        rev.reverse();
        let c = analyze(&prog(&rev));
        // reversing changes only the order the arc lengths are summed in, so
        // a few 1e-16 of float difference is expected and harmless
        let d = max_diff(&factor_seq(&a, 40), &factor_seq(&c, 40));
        assert!(d < 1e-4, "r={} reversal changed a factor by {}", r, d);
        assert_eq!((a.corners, a.arcs), (c.corners, c.arcs), "r={}", r);
    }

    // quarter arcs with tangent straights: left turn vs right turn vs reflection
    for r in [1.5, 3.0, 8.0] {
        let left = quarter_with_tangents(r, 30, true);
        let right = quarter_with_tangents(r, 30, false);
        let flipped = reflect(&left);
        let n = left.len() - 1;
        let (a, b, c) = (analyze(&prog(&left)), analyze(&prog(&right)), analyze(&prog(&flipped)));
        let fa = factor_seq(&a, n);
        assert!(max_diff(&fa, &factor_seq(&b, n)) < 1e-12, "r={} left/right differ", r);
        assert!(max_diff(&fa, &factor_seq(&c, n)) < 1e-12, "r={} reflection differs", r);
        // and the tangents keep full feed on both sides of the arc
        assert_eq!(fa[0], 1.0, "r={} entry straight slowed", r);
        assert_eq!(fa[n - 1], 1.0, "r={} exit straight slowed", r);
    }
}

#[test]
fn native_cw_and_ccw_arcs_are_symmetric() {
    // the same circle, both directions: one factor, the radius rule's, and
    // never a direction-dependent one
    for r in [1.5, 3.0, 4.0] {
        let want = radius_rule(r);
        for cw in [false, true] {
            let p = analyze(&native_arc(r, cw));
            let f = p.factors.get(&3).copied().expect("the arc is reduced");
            assert!((f - want).abs() < 1e-9, "r={} cw={}: {} vs {}", r, cw, f, want);
            assert_eq!(p.factors.len(), 1, "one factor for the whole arc");
            assert_eq!((p.corners, p.arcs), (0, 1));
        }
    }
    let a = analyze(&native_arc(3.0, false));
    let b = analyze(&native_arc(3.0, true));
    assert_eq!(a.factors.get(&3), b.factors.get(&3));
}

#[test]
fn native_and_polyline_arcs_agree_where_both_are_reduced() {
    // Same toolpath radius, two representations. Above the noise floor the two
    // must land on the same factor: the polyline's discretisation may only
    // shift it slightly (measured: 0.548 vs 0.549 at the boundary).
    for r in [1.5, 2.7, 3.0, 4.0, 4.5] {
        let nat = analyze(&native_arc(r, false));
        let poly = analyze(&prog(&semi(r, 60)));
        let nf = nat.factors.values().copied().fold(1.0f64, f64::min);
        let pf = poly.factors.values().copied().fold(1.0f64, f64::min);
        // Below r = 2 the polyline's 0.16 mm steps sit close to the 0.01 mm
        // classification grid, so it reads the curvature a few percent high
        // (0.316 vs 0.354). The agreement is what matters, not the last digit.
        assert!(
            (nf - pf).abs() < 0.05,
            "r={}: native {:.3} vs polyline {:.3} — same geometry, two answers",
            r, nf, pf
        );
    }
}

#[test]
fn arc_reduction_stops_at_the_window_turn_floor_in_both_representations() {
    // `min_turn_deg` is a property of the *geometry*, so it must decide for a
    // CWABS block exactly as it decides for the same arc linearised. A window
    // chord of w on a circle of radius r turns w/r radians; the first radius
    // that falls under the floor keeps full feed in both representations.
    let cp = CornerParams::default();
    let boundary = cp.window_mm / cp.min_turn_deg.to_radians();
    assert!(boundary > 4.0 && boundary < 6.0, "boundary {}", boundary);

    for (r, reduced) in [(boundary - 0.5, true), (boundary + 0.5, false)] {
        let nat = analyze(&native_arc(r, false));
        let poly = analyze(&prog(&semi(r, 60)));
        let nf = nat.factors.values().copied().fold(1.0f64, f64::min);
        let pf = poly.factors.values().copied().fold(1.0f64, f64::min);
        if reduced {
            assert!(nf < 1.0 && pf < 1.0, "r={} must be reduced ({} / {})", r, nf, pf);
        } else {
            assert_eq!(nf, 1.0, "r={} is under the floor: native still slowed it", r);
            assert_eq!(pf, 1.0, "r={} is under the floor: polyline slowed it", r);
        }
    }
    // a broad semicircle stays at full feed in both representations
    for r in [8.0, 10.0, 20.0, 40.0] {
        let nat = analyze(&native_arc(r, false));
        let poly = analyze(&prog(&semi(r, 60)));
        assert!(nat.factors.is_empty(), "r={}: native has factors", r);
        assert!(poly.factors.is_empty(), "r={}: polyline has factors", r);
    }
}

#[test]
fn non_circular_and_degenerate_arc_blocks_get_no_curvature_factor() {
    // endpoint not on the I/J circle: the engine draws the start-radius circle
    // and then jumps to the endpoint, so claiming a curvature feed for it would
    // be inventing geometry. No factor, and no arc counted.
    let mismatch = analyze("VEL 16667\nMOVEABS X0 Y0 Z-100\nCCWABS X8000 Y3000 I4000 J0\n");
    assert!(mismatch.factors.is_empty(), "{:?}", mismatch.factors);
    assert_eq!(mismatch.arcs, 0);
    // zero radius: nothing to measure
    let zero = analyze("VEL 16667\nMOVEABS X0 Y0 Z-100\nCCWABS X0 Y0 I0 J0\n");
    assert!(zero.factors.is_empty(), "{:?}", zero.factors);
    // the same block with the endpoint on the circle is still reduced
    let ok = analyze("VEL 16667\nMOVEABS X0 Y0 Z-100\nCCWABS X8000 Y0 I4000 J0\n");
    assert_eq!(ok.factors.len(), 1);
    // an arc turns no more than it sweeps: a 5 deg fillet is a straight line to
    // the classifier, exactly as the same fillet linearised into points is
    let short = analyze("VEL 16667\nMOVEABS X0 Y0 Z-100\nCCWABS X349 Y15 I0 J2000\n");
    assert!(short.factors.is_empty(), "5 deg fillet: {:?}", short.factors);
}

#[test]
fn sharp_180_reversals_reach_the_profile_floor_in_both_directions() {
    let floor = factor_for(180.0);
    assert!((floor - 0.25).abs() < 1e-12);
    let cases: Vec<(&str, Vec<(f64, f64)>)> = vec![
        ("forward then back", vec![(0.0, 0.0), (20.0, 0.0), (18.0, 0.0)]),
        ("back then forward", vec![(20.0, 0.0), (0.0, 0.0), (2.0, 0.0)]),
        ("short leg first", vec![(0.0, 0.0), (2.0, 0.0), (-18.0, 0.0)]),
        ("long leg first", vec![(0.0, 0.0), (20.0, 0.0), (18.0, 0.0)]),
        ("vertical", vec![(0.0, 0.0), (0.0, 10.0), (0.0, 8.0)]),
        ("negative X", vec![(0.0, 0.0), (-20.0, 0.0), (-18.0, 0.0)]),
        ("1 um noise", vec![(0.0, 0.0), (20.0, 0.001), (18.0005, -0.0005)]),
    ];
    for (name, pts) in cases {
        let p = analyze(&prog(&pts));
        assert_eq!(p.corners, 1, "{}: counted {} corners", name, p.corners);
        let f = p.factors.values().copied().fold(1.0f64, f64::min);
        assert!((f - floor).abs() < 1e-9, "{}: factor {} not the 180 floor {}", name, f, floor);
        // both legs of the reversal carry it
        for s in 0..pts.len() - 1 {
            assert!((seg(&p, s) - floor).abs() < 1e-9, "{}: segment {} not reduced", name, s);
        }
    }
}

#[test]
fn reversal_after_a_long_straight_keeps_the_straight_at_full_feed() {
    // 42.5 mm in, 1 mm legs: the ramp must not slow a segment that long
    let p = analyze(&prog(&[(0.0, 0.0), (50.0, 0.0), (100.0, 0.0), (99.0, 0.0), (98.0, 0.0)]));
    // Segments are never split, so the 50 mm segment ENDING at the corner runs
    // at the corner feed in full; the ramp rule spares the one before it.
    assert_eq!(seg(&p, 0), 1.0, "the segment two back from the corner was slowed");
    assert!((seg(&p, 1) - 0.25).abs() < 1e-9, "the segment into the corner {}", seg(&p, 1));
    assert!((seg(&p, 2) - 0.25).abs() < 1e-9, "reversal leg {}", seg(&p, 2));
    // short segment leaving the reversal: the half-way ramp step (1-(1-0.25)*0.5)
    assert!((seg(&p, 3) - 0.625).abs() < 1e-9, "ramp out of the reversal {}", seg(&p, 3));
}

#[test]
fn dense_reversal_never_leaks_past_one_analysis_window() {
    // 0.1 mm CAM points: the window overlap flags several vertices of the same
    // reversal. The feed region must stay inside one window of it (no leak onto
    // the straight on either side), which is the machine-visible part of "the
    // same reversal is not slowed twice".
    let pts: Vec<(f64, f64)> = (0..=40)
        .map(|i| {
            let x = if i <= 20 { i as f64 * 0.1 } else { (40 - i) as f64 * 0.1 };
            (x, 0.0)
        })
        .collect();
    let p = analyze(&prog(&pts));
    let f = factor_seq(&p, 40);
    assert!((f[19] - 0.25).abs() < 1e-9 && (f[20] - 0.25).abs() < 1e-9, "{:?}", f);
    // 1 mm away at both ends is already back at full feed
    assert_eq!(f[9], 1.0, "leaked 1 mm before the reversal: {:?}", f);
    assert_eq!(f[30], 1.0, "leaked 1 mm after the reversal: {:?}", f);
}

#[test]
fn rounded_u_turns_are_radius_sensitive_and_mirror_safe() {
    // A smooth U-turn is curvature, not a corner: tighter radii cut deeper and
    // a broad one keeps full feed. Nothing here may depend on orientation.
    // A radius far below the analysis window is sampled at ~0.026 mm steps,
    // where the 0.01 mm classification grid flattens the measured curvature: it
    // reads 0.398 where 1.5 mm reads 0.354. Still reduced, still above the
    // floor — pinned as a known limit, not corrected here.
    let tiny = u_min_factor(0.5, 60, 0.0, false);
    assert!(tiny < 1.0 && tiny >= factor_for(180.0), "r=0.5: {}", tiny);

    let mut prev = 0.0f64; // factors only ever rise as the radius grows
    for r in [1.5, 2.7, 4.0, 8.0, 10.0, 20.0, 40.0] {
        let up = semi(r, 60);
        let down = reflect(&up);
        let (a, b) = (analyze(&prog(&up)), analyze(&prog(&down)));
        let fa = a.factors.values().copied().fold(1.0f64, f64::min);
        let fb = b.factors.values().copied().fold(1.0f64, f64::min);
        assert!((fa - fb).abs() < 1e-9, "r={}: {:.4} vs mirrored {:.4}", r, fa, fb);
        assert!(fa >= prev - 1e-9, "r={}: {:.3} is slower than the tighter radius ({:.3})", r, fa, prev);
        prev = fa;
    }
    // the broad end keeps full feed: a 180 deg sweep is not "a 180 corner"
    assert_eq!(u_min_factor(20.0, 60, 0.0, false), 1.0);
    assert_eq!(u_min_factor(40.0, 60, 0.0, false), 1.0);
    // dense points, noise and uneven spacing do not move the answer
    for r in [1.5, 4.0] {
        let base = u_min_factor(r, 60, 0.0, false);
        for (noise, uneven) in [(0.0, true), (0.002, false), (0.002, true)] {
            let f = u_min_factor(r, 60, noise, uneven);
            assert!(
                (f - base).abs() <= 0.05,
                "r={} noise={} uneven={}: {:.3} vs {:.3}",
                r, noise, uneven, f, base
            );
        }
    }
}

#[test]
fn tangent_s_curves_never_turn_an_inflection_into_a_corner() {
    // A smooth S changes curvature sign with no corner. Neither the inflection
    // nor the two gentle lobes may be classified as a sharp corner, mirroring
    // and reversal may not change anything, and a real corner inside the same
    // run must still be found.
    for amp in [3.0, 8.0] {
        let s: Vec<(f64, f64)> = (0..=80)
            .map(|i| {
                let x = i as f64 * 0.5;
                (x, amp * (std::f64::consts::TAU * x / 40.0).sin())
            })
            .collect();
        let p = analyze(&prog(&s));
        assert_eq!(p.corners, 0, "amp={}: inflection read as a corner: {:?}", amp, p.factors);
        assert_eq!(p.arcs, 0, "amp={}: gentle lobes claimed as curved sections", amp);
        assert!(p.factors.is_empty(), "amp={}: {:?}", amp, p.factors);

        let mut rev = s.clone();
        rev.reverse();
        let m = reflect(&s);
        for other in [rev, m] {
            let q = analyze(&prog(&other));
            assert_eq!((q.corners, q.arcs), (0, 0), "amp={}: orientation changed the class", amp);
            assert_eq!(max_diff(&factor_seq(&p, 80), &factor_seq(&q, 80)), 0.0);
        }
    }

    // the same run with one real 90 deg corner in it: the corner is found, the
    // smooth part around it stays untouched
    let mut with_corner: Vec<(f64, f64)> = (0..=40)
        .map(|i| {
            let x = i as f64 * 0.5;
            (x, 3.0 * (std::f64::consts::TAU * x / 40.0).sin())
        })
        .collect();
    let (ex, ey) = *with_corner.last().unwrap();
    with_corner.push((ex, ey + 10.0));
    let p = analyze(&prog(&with_corner));
    assert_eq!(p.corners, 1, "the 90 deg corner must still be found: {:?}", p.factors);
    assert!(seg(&p, 39) < 1.0, "the corner segment is not reduced");
    assert_eq!(seg(&p, 10), 1.0, "the smooth part was touched: {:?}", p.factors);
}

#[test]
fn reversal_program_only_changes_feed_words() {
    // end to end: a 180 reversal cut with corner mode on differs from off in
    // the F words of existing lines and nothing else
    let text = "VEL 16667\nMOVEABS X0 Y0 Z-1000\nMOVEABS X20000 Y0 Z-1000\nMOVEABS X18000 Y0 Z-1000\n";
    let (off, _, t_off) = run(text, false, false);
    let (on, _, t_on) = run(text, false, true);
    assert_same_geometry(&off, &on);
    assert!(t_on > t_off, "the slowed reversal must cost time: {} vs {}", t_on, t_off);
    let feeds = f_values(&on);
    assert!(feeds.iter().any(|f| (*f - 1000.0 * 0.25).abs() < 1.0), "{:?}", feeds);
}

// ── 3D surface-scan mode ──────────────────────────────────────────────────

/// ISEL program from an XYZ polyline (mm): line 1 = FASTABS to the start,
/// line 2 = VEL, line 3+ = one MOVEABS per point, so segment s (pts[s] ->
/// pts[s+1]) is input line s + 3, like prog().
fn prog3(pts: &[(f64, f64, f64)]) -> String {
    let mut s = format!(
        "FASTABS X{:.0} Y{:.0} Z{:.0}\nVEL 16667\n",
        pts[0].0 * 1000.0,
        pts[0].1 * 1000.0,
        pts[0].2 * 1000.0
    );
    for (x, y, z) in &pts[1..] {
        s.push_str(&format!("MOVEABS X{:.0} Y{:.0} Z{:.0}\n", x * 1000.0, y * 1000.0, z * 1000.0));
    }
    s
}

/// A Z ridge walked with 0.2 mm steps: 200 steps up-slope then 200 down at
/// dz/dxy = 0.75, so every step is simultaneous XYZ travel. The reversal
/// lives entirely in Z: the XY projection is a straight line, so 2D mode
/// slows nothing here and 3D mode must.
fn ridge(dz: f64) -> Vec<(f64, f64, f64)> {
    let mut v = vec![(0.0, 0.0, 0.0)];
    for k in 1..=400 {
        let x = k as f64 * 0.2;
        let z = if k <= 200 { x * dz } else { (400.0 - k as f64) * 0.2 * dz };
        v.push((x, 0.0, z));
    }
    v
}

#[test]
fn a_steep_xyz_scan_is_planned_in_3d_and_its_z_reversal_slows() {
    let p = analyze(&prog3(&ridge(0.75)));
    assert!(p.scan3d, "400 simultaneous-XYZ steps must read as a scan");
    // ridge vertex = pts[200]: segments 199 and 200 meet there
    assert!(seg(&p, 199) < 0.9, "the Z reversal was not slowed (before): {:?}", seg(&p, 199));
    assert!(seg(&p, 200) < 0.9, "the Z reversal was not slowed (after): {:?}", seg(&p, 200));

    let text = prog3(&ridge(0.75));
    let (on, logs, t_on) = run(&text, false, true);
    let (off, _, t_off) = run(&text, false, false);
    assert_same_geometry(&off, &on);
    assert!(t_on > t_off, "slowing the reversal must cost time: {} vs {}", t_on, t_off);
    assert!(logs.iter().any(|l| l.contains("3D surface-scan mode")), "{:?}", logs);

    // the same ridge with Z moving only 2 um per step (under Z_SYNC_MIN):
    // effectively a 2.5D cut at constant depth — stays XY-only, and its XY
    // projection is a straight line, so nothing slows.
    let q = analyze(&prog3(&ridge(0.01)));
    assert!(!q.scan3d, "constant-Z travel is not a scan");
    assert!(q.factors.is_empty(), "flat Z slowed in XY: {:?}", q.factors);
}

#[test]
fn a_scan_plan_is_orientation_blind() {
    // one parametrisation, transformed in code: three sine periods walked at
    // 0.2 mm steps, amplitude 1.5, wavelength 10 -> crest radius ~1.7 mm.
    let scan: Vec<(f64, f64, f64)> = (0..=300)
        .map(|i| {
            let x = i as f64 * 0.2;
            (x, 0.0, 1.5 * (std::f64::consts::TAU * x / 10.0).sin())
        })
        .collect();
    let p = analyze(&prog3(&scan));
    assert!(p.scan3d, "simultaneous-XYZ steps must read as a scan");
    assert!(!p.factors.is_empty(), "a wavy surface must slow down: {:?}", p.factors);
    assert!(p.factors.values().all(|&f| f < 1.0), "{:?}", p.factors);

    // flip the surface in Z (mirror), and walk it backwards: same factors.
    let m: Vec<(f64, f64, f64)> = scan.iter().map(|&(x, y, z)| (x, y, -z)).collect();
    let q = analyze(&prog3(&m));
    assert_eq!(q.scan3d, true);
    let a = factor_seq(&p, 299);
    let b = factor_seq(&q, 299);
    assert!(max_diff(&a, &b) < 1e-12, "z-mirror changed the plan: {:?}", max_diff(&a, &b));

    let mut rev = scan.clone();
    rev.reverse();
    let r = analyze(&prog3(&rev));
    let c = factor_seq(&r, 299);
    assert!(max_diff(&a, &c) < 1e-4, "reversal changed the plan: {:?}", max_diff(&a, &c));
}

#[test]
fn a_contour_raster_with_depth_jogs_stays_xy_only() {
    // 120 rows of 60 mm, each ending in the 1.ncp-style jog: 0.1 mm XY with a
    // 0.15 mm Z step. Depth jogs are simultaneous-XYZ moves, but they are a
    // minority (120 of 240) under the scan gate: this is a contour raster, and
    // its XY behaviour (including the jog rule of v2.10.1) must not change.
    let mut pts = vec![(0.0, 0.0, 0.0)];
    for k in 0..120 {
        let y = k as f64 * 0.2;
        let zf = -(k as f64) * 0.15;
        let (xa, xb) = if k % 2 == 0 { (60.0, 60.1) } else { (0.1, 0.0) };
        pts.push((xa, y, zf));
        pts.push((xb, y, zf - 0.15));
    }
    let p = analyze(&prog3(&pts));
    assert!(!p.scan3d, "a jogged raster is not a scan");
    // The jogs are sub-window (0.1 mm): every row end is a head-on reversal
    // hidden by the jog's spelling and judged (boru.ncp). Nothing may drop
    // below the reversal floor, and no row is slowed end to end — every line
    // that takes a factor does so through zone points, with the body carried
    // by the arrival insert that hands the feed back before the row end.
    assert!(
        p.factors.values().all(|&v| v >= 0.25 - 1e-9),
        "below the reversal floor: {:?}",
        p.factors
    );
    assert!(!p.factors.is_empty(), "the hidden reversals are judged");
    // A short line may carry its factor whole (it fits inside one zone); a
    // line that got zone points must hand the feed back, not run slowed to
    // its end.
    for (line, f) in &p.factors {
        if let Some(l) = p.inserts.get(line) {
            assert!(
                l.iter().any(|i| (i.f - 1.0).abs() < 1e-9 && i.t > 0.9)
                    || l.iter().any(|i| i.f <= 0.25 + 1e-9 && i.t < 0.1),
                "line {} runs slowed end to end at {:?}: {:?}",
                line,
                f,
                l
            );
        }
    }
    // every 60 mm row is one of them: an arrival zone hands the feed back
    assert!(
        p.inserts
            .values()
            .filter(|l| l.iter().any(|i| (i.f - 1.0).abs() < 1e-9 && i.t > 0.9))
            .count()
            >= 119,
        "rows without an arrival zone: {:?}",
        p.inserts.len()
    );
}

// ── coordinate state: G53 and work-offset switches ────────────────────────
// The analyser flushes at every pass-through line, but flushing is not
// enough: after a machine-coordinate move or an offset switch the old X/Y
// belongs to a different system, and a chord bridged across it would read
// as a fictitious corner that exists in no work coordinates at all.
// ISEL coordinates are microns: 20000 = 20 mm.

#[test]
fn no_false_corner_across_a_machine_coordinate_move() {
    let with_g53 = "\
FASTABS X0 Y0 Z0
MOVEABS X20000 Y0 Z0
MOVEABS X40000 Y0 Z0
@G53 G0 X145000 Y24000
MOVEABS X40000 Y10000 Z0
MOVEABS X40000 Y30000 Z0
MOVEABS X20000 Y30000 Z0
M30
";
    let without = analyze(&with_g53.replace("@G53 G0 X145000 Y24000\n", ""));
    // Without the block the program is one continuous path: right-angle
    // turns at (40, 0) - its MOVEABS is line 3 - and at (40, 30) - line 5.
    assert_eq!(without.corners, 2, "{:?}", without.factors);
    assert!(
        without.factors.contains_key(&3) && without.factors.contains_key(&5),
        "{:?}",
        without.factors
    );

    let p = analyze(with_g53);
    // The run before the G53 block ends there, the first MOVEABS after it
    // starts from an unknown work X/Y so no chord bridges onto the machine
    // point, and only once (40, 10) re-establishes XY does analysis resume:
    // the genuine corner at (40, 30) - line 6 - is still found.
    assert!(!p.factors.contains_key(&3), "fictitious corner across G53: {:?}", p.factors);
    assert!(p.factors.contains_key(&6), "corner after re-establishment lost: {:?}", p.factors);
    assert_eq!(p.corners, without.corners - 1, "{:?}", p.factors);
}

#[test]
fn no_false_corner_across_a_work_offset_switch() {
    let with_switch = "\
@G54
FASTABS X0 Y0 Z0
MOVEABS X20000 Y0 Z0
MOVEABS X40000 Y0 Z0
@G55
MOVEABS X40000 Y10000 Z0
MOVEABS X40000 Y30000 Z0
MOVEABS X20000 Y30000 Z0
M30
";
    let without = analyze(&with_switch.replace("@G55\n", ""));
    assert_eq!(without.corners, 2, "{:?}", without.factors);
    assert!(
        without.factors.contains_key(&4) && without.factors.contains_key(&6),
        "{:?}",
        without.factors
    );

    let p = analyze(with_switch);
    // G55 moves the datum: (40, 0) means something else under G55, so no
    // chord may end there, and the incoming chord of the next right-angle
    // turn is unknowable too. The turn at (40, 30) - line 7 - is the one
    // corner the machine can still be told about.
    assert!(!p.factors.contains_key(&4), "fictitious corner across the switch: {:?}", p.factors);
    assert!(p.factors.contains_key(&7), "corner after re-establishment lost: {:?}", p.factors);
    assert_eq!(p.corners, without.corners - 1, "{:?}", p.factors);
}

#[test]
fn an_unknown_z_blocks_the_plunge_feed_halving() {
    // the dive-prep rule halves the feed of the move that parks the tool
    // over a dive. That rule is a claim about depth: with the work Z
    // invalidated by a G53 block the dive depth is unknown, and the
    // halving may not fire on an invented distance. (The park here is 2.5 mm
    // so the length gate is open: the test pins the depth-claim guard alone.)
    let blocked = "\
FASTABS X0 Y0 Z0
MOVEABS X20000 Y0 Z0
MOVEABS X22500 Y0 Z0
@G53 G0 Z25000
MOVEABS X25000 Y0
MOVEABS X25000 Y0 Z-5000
M30
";
    let known = blocked.replace("@G53 G0 Z25000\n", "");
    let k = analyze(&known);
    assert!(
        k.factors.contains_key(&4),
        "the dive with a known Z must still halve the parking move: {:?}",
        k.factors
    );
    let p = analyze(blocked);
    assert!(p.factors.is_empty(), "unknown dive depth invented a feed change: {:?}", p.factors);
}

// ── per-operation classification of mixed 2D/3D programs ──────────────────

/// The 400-step Z ridge as its own machining operation: FASTABS to the
/// start, then the ridge steps (the same points `prog3` writes).
fn scan_region() -> Vec<String> {
    let pts = ridge(0.75);
    let mut v = vec![String::from("FASTABS X0 Y0 Z0"), String::from("VEL 16667")];
    for (x, y, z) in &pts[1..] {
        v.push(format!("MOVEABS X{:.0} Y{:.0} Z{:.0}", x * 1000.0, y * 1000.0, z * 1000.0));
    }
    v
}

/// A planar raster: rows of 1.2 mm cuts at constant depth, each ending in
/// the 0.15 mm XY / 0.15 mm Z depth jog, and one genuine right-angle turn
/// with 1.2 mm legs inside row 2 at (2.7, 0.3).
fn contour_region() -> Vec<String> {
    let mut v = vec![String::from("FASTABS X0 Y0 Z0"), String::from("VEL 16667")];
    let mut add = |x: f64, y: f64, z: f64| {
        v.push(format!("MOVEABS X{:.0} Y{:.0} Z{:.0}", x * 1000.0, y * 1000.0, z * 1000.0));
    };
    for i in 1..=4 {
        add(1.2 * i as f64, 0.0, -1.0);
    }
    add(4.95, 0.15, -1.15);
    for i in (0..=3).rev() {
        add(0.15 + 1.2 * i as f64, 0.15, -1.15);
    }
    add(0.3, 0.3, -1.3);
    add(1.5, 0.3, -1.3);
    add(2.7, 0.3, -1.3);
    add(2.7, 1.5, -1.3);
    add(2.85, 1.65, -1.45);
    add(1.65, 1.65, -1.45);
    add(0.45, 1.65, -1.45);
    add(0.6, 1.8, -1.6);
    add(1.8, 1.8, -1.6);
    add(3.0, 1.8, -1.6);
    add(4.2, 1.8, -1.6);
    add(4.35, 1.95, -1.75);
    for i in (0..=2).rev() {
        add(0.75 + 1.2 * i as f64, 1.95, -1.75);
    }
    v
}

#[test]
fn a_mixed_scan_contour_scan_file_is_classified_per_operation() {
    let regions = vec![
        scan_region(),
        contour_region(),
        vec![
            String::from("FASTABS X50000 Y50000 Z3000"),
            String::from("MOVEABS X50000 Y50000 Z-1000"),
        ],
        scan_region(),
    ];
    let mut mixed = String::new();
    let mut shifts: Vec<u64> = Vec::new();
    let mut lines_before = 0u64;
    for r in &regions {
        shifts.push(lines_before);
        for l in r {
            mixed.push_str(l);
            mixed.push('\n');
            lines_before += 1;
        }
    }
    mixed.push_str("M30\n");

    // The ground truth: every region analysed as its own program. The mixed
    // file factors must be exactly these maps shifted by each region line
    // offset - nothing invented at the boundaries, nothing bled from one
    // operation into the next. Under the old file-wide mode the contour ran
    // in 3D: its depth jogs stopped splitting the rows, row reversals gained
    // corner feeds, and the scan factors followed.
    let mut want: std::collections::HashMap<u64, f64> = std::collections::HashMap::new();
    let mut corners = 0;
    for (i, (r, sh)) in regions.iter().zip(&shifts).enumerate() {
        let solo = analyze(&format!("{}\n", r.join("\n")));
        if i == 1 {
            assert!(!solo.scan3d, "a jogged raster must plan XY-only on its own");
            // The genuine right-angle corner plus the corners at each pass-end
            // step-over: a break no longer hides them (see
            // `a_reversal_at_a_depth_committing_break_is_slowed_on_the_short_moves`).
            assert!(solo.corners >= 1, "the contour real corner: {:?}", solo.factors);
            assert!(solo.factors.values().all(|f| *f < 0.95), "{:?}", solo.factors);
        }
        if i == 0 || i == 3 {
            assert!(solo.scan3d, "a 400-step ridge is a scan on its own");
            assert!(!solo.factors.is_empty(), "a ridge scan must slow: {:?}", solo.factors);
            assert!(solo.factors.values().all(|f| *f < 0.9), "{:?}", solo.factors);
        }
        corners += solo.corners;
        for (k, f) in &solo.factors {
            want.insert(*k + sh, *f);
        }
    }

    let p = analyze(&mixed);
    assert!(p.scan3d, "two scan runs make this a scanned file");
    assert_eq!(
        p.corners, corners,
        "false corners between operations, or lost ones: {} vs {}",
        p.corners, corners
    );
    assert_eq!(p.arcs, 0);
    let mut diffs: Vec<(u64, Option<f64>, Option<f64>)> = Vec::new();
    let mut keys: Vec<u64> = p.factors.keys().chain(want.keys()).copied().collect();
    keys.sort_unstable();
    keys.dedup();
    for k in keys {
        let a = p.factors.get(&k).copied();
        let b = want.get(&k).copied();
        if a != b {
            diffs.push((k, a, b));
        }
    }
    let n = diffs.len();
    diffs.truncate(12);
    assert!(n == 0, "map differs ({} entries): {:?}", n, diffs);
}

/// Serpentine raster: 200 mm rows joined by 0.2 mm step-overs (a real mould
/// program, see the raster report). The step-over is the turn's carrier; the
/// row next to it keeps full feed, or every row of the raster runs at corner
/// speed for a turn at its very end.
#[test]
fn raster_row_keeps_its_feed_when_a_fine_step_carries_the_turn() {
    let mut pts = vec![(0.0, 0.0), (0.0, 200.0)];
    for i in 1..=6 {
        let x = i as f64 * 0.2;
        let (from, to) = if i % 2 == 1 { (200.0, 0.0) } else { (0.0, 200.0) };
        pts.push((x, from));
        pts.push((x, to));
    }
    let p = analyze(&prog(&pts));
    assert!(p.corners >= 4, "row ends not classified: {}", p.corners);
    let zone = CornerParams::default().decel_zone_mm;
    for s in 0..pts.len() - 1 {
        let len = (pts[s + 1].0 - pts[s].0).hypot(pts[s + 1].1 - pts[s].1);
        if len <= 1.0 {
            continue;
        }
        // A row is never slowed end to end: the slow stretch is one
        // deceleration zone, at the row end where the turn is.
        // An arriving zone (t near 1) slows the stretch after the point; a
        // leaving zone (t near 0) slows the stretch before it.
        let slow = match p.inserts.get(&(s as u64 + 3)).and_then(|v| v.first()) {
            Some(i) => len * i.t.min(1.0 - i.t),
            None => {
                if line_feed(&p, s as u64 + 3) < 1.0 {
                    len
                } else {
                    0.0
                }
            }
        };
        assert!(
            slow <= zone + 1e-6,
            "row {} of {} mm was slowed over {} mm",
            s,
            len,
            slow
        );
    }
    assert!(
        (1..pts.len() - 1).step_by(2).any(|s| seg(&p, s) < 1.0),
        "the step-overs at the row ends did not slow"
    );
}

#[test]
fn zz_debug_plan() {
    let mut pts = vec![(0.0, 0.0), (20.0, 0.0), (40.0, 0.0), (40.0, 15.0), (40.0, 30.0), (43.0, 30.0)];
    for k in 1..=6 {
        let a = k as f64 * 15.0f64.to_radians();
        pts.push((43.0 + 3.0 * a.sin(), 33.0 - 3.0 * a.cos()));
    }
    pts.extend([
        (56.0, 33.0),
        (66.0, 33.0),
        (67.0, 33.0),
        (67.0, 34.0),
        (68.0, 34.0),
        (68.0, 33.0),
        (78.0, 33.0),
        (88.0, 33.0),
        (98.0, 33.0),
    ]);
    let p = analyze(&prog(&pts));
    let mut keys: Vec<u64> = p.factors.keys().copied().collect();
    keys.sort_unstable();
    println!("corners={} arcs={}", p.corners, p.arcs);
    for k in keys {
        let ins = p.inserts.get(&k).map(|v| v.iter().map(|i| ((i.p.0*1000.0).round()/1000.0, (i.p.1*1000.0).round()/1000.0, i.f, (i.t*1000.0).round()/1000.0)).collect::<Vec<_>>());
        println!("line {} f={:.4} ins={:?}", k, p.factors[&k], ins);
    }
    println!("insert-only lines: {:?}", p.inserts.keys().filter(|k| !p.factors.contains_key(k)).collect::<Vec<_>>());
}
