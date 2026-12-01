use isel_to_gcode::convert::{convert_file, convert_file_with_ratio, fit_circle, parse_coord, try_arc_fit, RAPID_FEED};

// ── parse_coord ─────────────────────────────────────────────────────────────
#[test] fn fast_int() { assert_eq!(parse_coord("MOVEABS X328495 Z-103460", &['X','Y','Z'])[&'X'], 328.495); }
#[test] fn bare_axis_ignored() { assert!(parse_coord("MOVEABS X", &['X','Y','Z']).is_empty()); }
#[test] fn first_occurrence_wins() { assert_eq!(parse_coord("MOVEABS X1000 X2000", &['X','Y','Z'])[&'X'], 1.0); }
#[test] fn guarded_float() { assert_eq!(parse_coord("MOVEABS X1.5", &['X','Y','Z'])[&'X'], 0.0015); }
#[test] fn fallback_dot_start() { let c = parse_coord("MOVEABS X.5 Y1000", &['X','Y','Z']);
    assert!(!c.contains_key(&'X')); assert_eq!(c[&'Y'], 1.0); }
#[test] fn fallback_no_space() { let c = parse_coord("FASTABS X123Y45", &['X','Y','Z']);
    assert_eq!(c[&'X'], 0.123); assert_eq!(c[&'Y'], 0.045); }
#[test] fn ij_axes() { let c = parse_coord("CWABS X1000 I500 J-250", &['I','J']);
    assert_eq!(c[&'I'], 0.5); assert_eq!(c[&'J'], -0.25); }

// ── circle fit ──────────────────────────────────────────────────────────────
#[test] fn fit_circle_lt3() { assert!(fit_circle(&[(0., 0.), (1., 0.)]).is_none()); }
#[test] fn fit_circle_collinear() { assert!(fit_circle(&[(0., 0.), (1., 1.), (2., 2.)]).is_none()); }
#[test] fn fit_circle_unit() {
    let (cx, cy, r) = fit_circle(&[(1., 0.), (0., 1.), (-1., 0.)]).unwrap();
    assert!((cx * cx + cy * cy + (r - 1.).powi(2)).abs() < 1e-3);
}
#[test] fn arc_fit_half_rejected() {
    // ~160° sweep: fewer than 355° => not a full circle
    let mut buf: Vec<(f64, f64, f64)> = vec![];
    for i in 1..=8 {
        let a = std::f64::consts::PI * i as f64 / 9.0;
        buf.push((a.cos() * 10., a.sin() * 10., 0.));
    }
    assert!(try_arc_fit(&buf, (10., 0., 0.)).is_none());
}

// ── flow tests through convert_file ────────────────────────────────────────
fn run(text: &str, arc: bool) -> (String, Vec<String>, f64) {
    static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let id = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir = std::env::temp_dir();
    let inp = dir.join(format!("isel_t_{}_{}.isel", std::process::id(), id));
    let outp = dir.join(format!("isel_t_{}_{}.ngc", std::process::id(), id));
    std::fs::write(&inp, text).unwrap();
    let mut logs: Vec<String> = vec![];
    let mut none: Option<Box<dyn FnMut(f64, &str)>> = None;
    let r = convert_file(inp.to_str().unwrap(), outp.to_str().unwrap(), arc, None,
                         &mut |m: &str| logs.push(m.to_string()), &mut none);
    // ngc comes back CRLF (python writes text-mode on Windows); tests compare logical lines
    let ngc = std::fs::read_to_string(&outp).unwrap_or_default();
    std::fs::remove_file(&inp).ok(); std::fs::remove_file(&outp).ok();
    (ngc, logs, r.unwrap_or(-1.0))
}

#[test] fn empty_input_error() {
    let dir = std::env::temp_dir();
    let inp = dir.join("isel_t_empty.isel"); let outp = dir.join("isel_t_eo.ngc");
    std::fs::write(&inp, "; only a comment\n\n").unwrap();
    let mut none: Option<Box<dyn FnMut(f64, &str)>> = None;
    let r = convert_file(inp.to_str().unwrap(), outp.to_str().unwrap(), false, None,
                         &mut |_: &str| {}, &mut none);
    assert_eq!(r.unwrap_err(), "Input file contains no processable commands.");
}

#[test] fn moveabs_vel_flow() {
    let (ngc, logs, t) = run("MOVEABS X10000 Y10000 Z-1000\nVEL 16667\nMOVEABS X20000 Y10000 Z-1000\n", false);
    let l: Vec<&str> = ngc.lines().collect();
    assert_eq!(l[6], "N00007 F1000"); // default feed before any VEL
    assert!(logs.iter().any(|s| s.starts_with("Warning: No VEL found")));
    assert_eq!(l[7], "N00008 G1 X10.000 Y10.000 Z-1.000");
    assert_eq!(l[8], "N00009 F1000"); // 16667 / 16.6667 formats as 1000
    assert!(logs.iter().any(|s| s == "Feed: F1000"));
    assert_eq!(l[9], "N00010 G1 X20.000 Y10.000 Z-1.000");
    assert!(l[10].ends_with("M05")); assert!(l[11].ends_with("M30"));
    assert!(t > 0.02 && t < 0.03); // 14.14mm at 1000 + 10mm at 1000 mm/min
}

#[test] fn spindle_defer_then_immediate() {
    // python semantics: first SPINDLE defers; while pending exists the next
    // SPINDLE emits immediately; the (older) pending flushes after first Z.
    let (ngc, logs, _) = run("SPINDLE CW RPM1200\nSPINDLE CW RPM1800\nFASTABS X10000 Y10000 Z4000\n", false);
    let iz = ngc.lines().position(|s| s.contains("Z4.000")).unwrap();
    let i1800 = ngc.lines().position(|s| s.contains("S1800 M03")).unwrap();
    let i1200 = ngc.lines().position(|s| s.contains("S1200 M03")).unwrap();
    assert!(i1800 < iz, "second spindle must emit immediately");
    assert!(i1200 > iz, "deferred first spindle flushes after the Z line");
    assert!(logs.iter().any(|s| s.contains("deferred until first Z retract")));
    assert!(logs.iter().any(|s| s == "Spindle: 1800 RPM"));
}

#[test] fn bare_fastabs_emits_g0() {
    let (ngc, _, _) = run("FASTABS\n", false);
    assert!(ngc.lines().any(|s| s.ends_with(" G0")));
}

#[test] fn spindle_no_rpm_warning() {
    let (_, logs, _) = run("SPINDLE CW\n", false);
    assert!(logs.iter().any(|s| s.starts_with("Warning: Could not parse RPM from: SPINDLE CW")));
}

#[test] fn linearize_arc_396_steps() {
    // (20,20)->(30,30) center (26,24): r=sqrt(52)=7.2111, span=2.7468rad
    // arc_len 19.807mm / 0.05mm = 396 steps
    let (ngc, _, _) = run("FASTABS X20000 Y20000 Z-1000\nCWABS X30000 Y30000 I26000 J24000\n", false);
    let arc_lines: Vec<&str> = ngc.lines().filter(|s| s.contains(" G1 X")).collect();
    assert_eq!(arc_lines.len(), 396);
    let last = arc_lines.last().unwrap();
    assert!(last.contains("X30.000") && last.contains("Y30.000") && last.contains("Z-1.000"));
}

#[test] fn g2_line_format() {
    let (ngc, _, _) = run("FASTABS X20000 Y20000 Z-1000\nCWABS X30000 Y30000 I26000 J24000\n", true);
    assert!(ngc.contains("G2 X30.000 Y30.000 R7.211")); // span<pi => positive R
}

#[test] fn zero_radius_arc_skipped() {
    let (_, logs, _) = run("FASTABS X20000 Y20000 Z-1000\nCWABS X20000 Y20000 I20000 J20000\n", true);
    assert!(logs.iter().any(|s| s.contains("zero-radius arc skipped")));
}

#[test] fn duplicate_moveabs_mode_quirk() {
    // G1 mode: direct path re-emits axes that are merely PRESENT;
    // arcs mode: buffered path skips axes that are UNCHANGED.
    let dup = "G1 X20.000 Y10.000 Z-1.000";
    let input = "VEL 16667\nMOVEABS X20000 Y10000 Z-1000\nMOVEABS X20000 Y10000 Z-1000\n";
    let (ngc_g1, _, _) = run(input, false);
    let (ngc_arc, _, _) = run(input, true);
    assert_eq!(ngc_g1.matches(dup).count(), 2);
    assert_eq!(ngc_arc.matches(dup).count(), 1);
}

// Full-circle fit must run: a buffered run of MOVEABS forming a closed circle
// becomes two G3 semicircles (R = chord/2 + 0.001). Regression pin for the
// python bug where the MOVEABS branch flushed its own buffer (fit never ran).
#[test] fn full_circle_fit_two_semicircles() {
    let fixture = include_str!("../../tests/fixtures/sample.isel");
    let (ngc, logs, _) = run(fixture, true);
    assert!(logs.iter().any(|s| s.starts_with("  Arc fit: full circle")));
    assert!(logs.iter().any(|s| s.contains("1 circle(s) converted to G2/G3")));
    assert!(ngc.contains("G3 X15.000 Y25.000 R10.001 F500"), "first semicircle");
    assert!(ngc.contains("G3 X35.000 Y25.000 R10.001 F500"), "second semicircle");
    assert!(!ngc.contains("G1 X33.090"), "polyline points consumed by the fit");
    assert!(ngc.contains("G3 X20.000 Y20.000 R7.211 F500")); // CWABS/CCWABS arcs still work
}

// ── arc Z semantics ─────────────────────────────────────────────────────────
// ISEL NCP circle interpolation is planar (isel RemoteWin manual §3.3/3.4: arcs
// run in the active interpolation plane; helical motion has no NCP command).
// A CWABS/CCWABS whose Z differs from the current height is unsupported input
// and is skipped with a warning in *both* output modes; the height change then
// survives as its own MOVEABS Z instead of being lost inside the arc.

/// Half circle (10,0)->(10,10) r≈11.18 around (0,5) climbing to Z-2.
const ARC_Z_UP: &str = "VEL 16667\n\
MOVEABS X0 Y0 Z-1000\nMOVEABS X10000 Y0 Z-1000\n\
CWABS X10000 Y10000 I0 J5000 Z-2000\n\
MOVEABS X20000 Y10000 Z-2000\n";

#[test]
fn arc_with_z_change_is_skipped_with_a_warning_in_g1_mode() {
    let (ngc, logs, _) = run(ARC_Z_UP, false);
    assert!(logs.iter().any(|l| l.contains("arc with Z change skipped")), "{:?}", logs);
    // skipped means "nothing of it is emitted": the output equals the same
    // program with the arc line deleted — no phantom geometry, and the climb
    // to Z-2 survives as its own move instead of riding on arc endpoints
    let without = ARC_Z_UP.replace("CWABS X10000 Y10000 I0 J5000 Z-2000\n", "");
    let (want, _, _) = run(&without, false);
    assert_eq!(ngc, want, "skipped arc must contribute no lines:\n{}", ngc);
    assert!(ngc.contains("G1 X20.000 Y10.000 Z-2.000"), "Z lost:\n{}", ngc);
}

#[test]
fn arc_with_z_change_is_skipped_with_a_warning_in_arc_mode() {
    let (ngc, logs, _) = run(ARC_Z_UP, true);
    assert!(logs.iter().any(|l| l.contains("arc with Z change skipped")), "{:?}", logs);
    assert!(!ngc.contains("G2 ") && !ngc.contains("G3 "), "no G2/G3 from a skipped arc (G21 header excluded):\n{}", ngc);
    assert!(ngc.contains("G1 X20.000 Y10.000 Z-2.000"), "Z lost:\n{}", ngc);
}

/// Repeating the current height on the arc is the isel manual's own example
/// form: it must run and produce exactly the output of the arc without Z, in
/// both modes, with no warning — byte-for-byte, cycle time included.
#[test]
fn arc_carrying_the_current_height_runs_unchanged() {
    let with_z = "VEL 16667\nMOVEABS X0 Y0 Z-1000\nCWABS X10000 Y0 I5000 J0 Z-1000\n";
    let bare = "VEL 16667\nMOVEABS X0 Y0 Z-1000\nCWABS X10000 Y0 I5000 J0\n";
    let (a, logs_a, ta) = run(with_z, false);
    let (b, _, tb) = run(bare, false);
    assert_eq!(a, b, "redundant Z changed the output");
    assert_eq!(ta, tb);
    assert!(!logs_a.iter().any(|l| l.contains("Z change")), "{:?}", logs_a);
    let (a2, _, _) = run(with_z, true);
    let (b2, _, _) = run(bare, true);
    assert_eq!(a2, b2, "arc mode too");
}


#[test]
fn direct_full_circle_arc_is_emitted_as_two_semicircles() {
    let (ngc, _, time) = run(
        "VEL 16667\nFASTABS X20000 Y20000 Z-1000\nCWABS X20000 Y20000 I26000 J20000\n",
        true,
    );
    let arcs: Vec<&str> = ngc.lines().filter(|line| line.contains(" G2 ")).collect();
    assert_eq!(arcs.len(), 2, "full circle must be two controller-safe arcs: {ngc}");
    assert!(arcs[0].contains("G2 X32.000 Y20.000 R6.000"), "{ngc}");
    assert!(arcs[1].contains("G2 X20.000 Y20.000 R6.000"), "{ngc}");
    let expected = (20.0f64 * 20.0 + 20.0 * 20.0 + 1.0).sqrt() / RAPID_FEED
        + 2.0 * std::f64::consts::PI * 6.0 / (16667.0 / 16.6667);
    assert!((time - expected).abs() < 1e-6, "cycle time {time}, expected {expected}");
}

// ── vel_ratio variable (convert_file_with_ratio) ────────────────────────────
#[test] fn vel_ratio_override_and_guard() {
    // The divisor is a Variables-page value: VEL 25005 prints F1500 with the
    // shipped 16.6667, F1000 when the ratio is overridden to 25.0, and the
    // engine warns instead of trusting an unusable override.
    let src = "VEL 25005\nMOVEABS X10000 Y10000 Z-1000\n";
    let dir = std::env::temp_dir();
    let conv = |ratio: Option<f64>, tag: &str| -> (Vec<String>, Vec<String>) {
        let inp = dir.join(format!("isel_ratio_{}.isel", tag));
        let outp = dir.join(format!("isel_ratio_{}.ngc", tag));
        std::fs::write(&inp, src).unwrap();
        let mut logs: Vec<String> = vec![];
        let mut none: Option<Box<dyn FnMut(f64, &str)>> = None;
        convert_file_with_ratio(inp.to_str().unwrap(), outp.to_str().unwrap(), false, None, ratio,
                                &mut |m: &str| logs.push(m.to_string()), &mut none).unwrap();
        let ngc: Vec<String> = std::fs::read_to_string(&outp).unwrap().lines().map(String::from).collect();
        std::fs::remove_file(&inp).ok(); std::fs::remove_file(&outp).ok();
        (ngc, logs)
    };
    let (ngc, logs) = conv(None, "def");
    assert!(ngc.iter().any(|l| l.ends_with("F1500")), "{ngc:?}");
    assert!(logs.iter().all(|l| !l.contains("unusable")), "{logs:?}");
    let (ngc, logs) = conv(Some(25.0), "ok");
    assert!(ngc.iter().any(|l| l.ends_with("F1000")), "{ngc:?}");
    assert!(logs.iter().all(|l| !l.contains("unusable")), "{logs:?}");
    let (ngc, logs) = conv(Some(-3.0), "bad");
    assert!(ngc.iter().any(|l| l.ends_with("F1500")), "{ngc:?}");
    assert!(logs.iter().any(|l| l.contains("unusable")), "{logs:?}");
}

// ── coordinate-state and cycle time (G53 / G54-G59.9) ───────────────────────
// A movement may enter the time estimate only when the start of every axis
// its words name is known; unknown travel is left out, never invented.
// FASTABS already honored this after G53; MOVEABS must too, and axis by axis.
fn g53_time(text: &str) -> f64 {
    run(&format!("VEL 16667\n{}\n", text), false).2
}

#[test]
fn moveabs_after_g53_is_untimed_until_its_start_is_known_again() {
    let feed = 16667.0 / 16.6667;
    // X/Y start unknown: the move that re-establishes them has no
    // measurable length; the next move does.
    let t = g53_time("@G53 G0 X145.000 Y24.000\nMOVEABS X12000 Z10500\nMOVEABS X20000");
    assert!((t - 8.0 / feed).abs() < 1e-9, "{} != {}", t, 8.0 / feed);
    // Y only, then X only: each move re-establishes only its own axis, so
    // the X move from the still-unknown machine X is untimed as well.
    let t = g53_time("@G53 G0 X145.000 Y24.000\nMOVEABS Y10000\nMOVEABS X5000\nMOVEABS Y20000");
    assert!((t - 10.0 / feed).abs() < 1e-9, "{}", t);
    // Z was untouched by that G53: a pure-Z move keeps its known start and
    // its time even while X/Y are still unknown.
    let t = g53_time("@G53 G0 X145.000 Y24.000\nMOVEABS Z10500");
    assert!((t - 10.5 / feed).abs() < 1e-9, "{}", t);
    // a full XY move: untimed itself, it makes the following move measurable.
    let t = g53_time("@G53 G0 X145.000 Y24.000\nMOVEABS X12000 Y10000\nMOVEABS X20000 Y10000");
    assert!((t - 8.0 / feed).abs() < 1e-9, "{}", t);
    // G53 Z only: XY never went unknown, so XY moves keep their time.
    let t = g53_time("@G53 G1 Z-60000\nMOVEABS X12000\n");
    assert!((t - 12.0 / feed).abs() < 1e-9, "{}", t);
}

#[test]
fn fastabs_after_g53_times_only_known_starts() {
    // Z-only machine move: the rapid's XY start is still known.
    let t = g53_time("@G53 G0 Z-60.000\nFASTABS X12000 Y10000");
    let want = 12f64.hypot(10.0) / RAPID_FEED;
    assert!((t - want).abs() < 1e-9, "{} != {}", t, want);
    // XY machine move: the rapid that re-establishes XY is untimed, the
    // next rapid is measured from it.
    let t = g53_time("@G53 G0 X145.000 Y24.000\nFASTABS X12000 Y10000\nFASTABS X20000 Y10000");
    assert!((t - 8.0 / RAPID_FEED).abs() < 1e-9, "{}", t);
}

#[test]
fn work_offset_change_invalidates_time_until_the_axes_are_commanded() {
    let feed = 16667.0 / 16.6667;
    // G54 makes every axis unknown (no offset table); the moves that command
    // X/Y, then Z, pay their own unknown starts; then everything times again.
    let t = g53_time("@G54\nMOVEABS X10000 Y10000\nMOVEABS X20000 Y10000 Z-5000\nMOVEABS Y20000");
    assert!((t - 10.0 / feed).abs() < 1e-9, "{}", t);
    // restating the SAME offset does not cost the knowledge a move restored.
    let t = g53_time("@G54\nMOVEABS X10000\n@G54\nMOVEABS X20000");
    assert!((t - 10.0 / feed).abs() < 1e-9, "{}", t);
    // switching to a DIFFERENT offset costs it again.
    let t = g53_time("@G54\nMOVEABS X10000\n@G55\nMOVEABS X20000");
    assert!((t - 0.0).abs() < 1e-9, "{}", t);
}

#[test]
fn arcs_reject_unknown_starts_and_place_known_ones() {
    let feed = 16667.0 / 16.6667;
    // run() maps a failed conversion to -1.0: an arc that would have to read
    // a half-unknown start must fail, not guess.
    let (ngc, _, t) = run("VEL 16667\nMOVEABS X0 Y0 Z5000\n@G53 G0 X145.000 Y24.000\nMOVEABS X12000\nCWABS X20000 Y10000 I16000 J10000\n", false);
    assert_eq!(t, -1.0, "arc from a half-known start must be refused: {}", ngc);
    // the error itself names the line (drive rewrite_to_isel upstream; here
    // the engine must refuse a hand-written @ stream too):
    let err = {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static N: AtomicUsize = AtomicUsize::new(0);
        let id = N.fetch_add(1, Ordering::Relaxed);
        let inp = std::env::temp_dir().join(format!("isel_t_g53arc_{}.isel", id));
        let outp = std::env::temp_dir().join(format!("isel_t_g53arco_{}.ngc", id));
        std::fs::write(&inp, "VEL 16667\n@G53 G0 X145.000 Y24.000\nMOVEABS X12000\nCWABS X20000 Y10000 I16000 J10000\n").unwrap();
        let mut none: Option<Box<dyn FnMut(f64, &str)>> = None;
        let r = convert_file(inp.to_str().unwrap(), outp.to_str().unwrap(), false, None,
                             &mut |_: &str| {}, &mut none);
        std::fs::remove_file(&inp).ok(); std::fs::remove_file(&outp).ok();
        r.unwrap_err()
    };
    assert!(err.contains("line 4") && err.contains("unknown") && err.contains("CWABS"), "{}", err);
    // fully re-positioned: the arc is timed from its TRUE start (r=4 semicircle)
    let (_, _, t) = run("VEL 16667\n@G53 G0 X145.000 Y24.000\nMOVEABS X12000 Y10000\nCWABS X20000 Y10000 I16000 J10000\n", false);
    assert!((t - 4.0 * std::f64::consts::PI / feed).abs() < 1e-5, "{}", t);
    // Z-only G53: XY arcs stay placeable and their polyline carries no Z word
    // (the machine holds its own height, as the source's modal Z did). The
    // dive, the XY move and the arc all time normally: only Z went unknown.
    let (ngc, _, t) = run("VEL 16667\nMOVEABS X0 Y0 Z5000\n@G53 G0 Z-60.000\nMOVEABS X12000 Y10000\nCWABS X20000 Y10000 I16000 J10000\n", false);
    let want = (5.0 + 12f64.hypot(10.0) + 4.0 * std::f64::consts::PI) / feed;
    assert!((t - want).abs() < 1e-5, "{} != {}", t, want);
    assert!(ngc.contains(" Y14.000\n") || ngc.contains(" Y14.000\r\n"), "{}", ngc);
    let arc_part = ngc.split("G1 X12.000 Y10.000\r\n").last().unwrap_or_default();
    assert!(!arc_part.contains("Z"), "stale Z leaked into the arc:\n{}", arc_part);
    // an arc that DOES command Z against an unknown start height is refused
    let (_, _, t) = run("VEL 16667\n@G53 G0 Z-60.000\nCWABS X10000 Y0 I5000 J0 Z-60000\n", false);
    assert_eq!(t, -1.0);
}

// ── buffered G1 output (arcs mode): axis-aware re-establishment ───────────
// The buffered emitter prints only CHANGED axes. That shortcut is a claim
// that the machine is where the stale coordinate says it is; after G53 or an
// offset switch it is not, so an axis re-established there must be printed
// even at its old number, and only segments whose every moving axis has a
// known start may enter the time estimate.

#[test]
fn buffered_run_reprints_a_re_commanded_equal_value_axis() {
    let (ngc, _, t) = run(
        "FASTABS X10000 Y10000 Z0\n@G53 G0 X145000\nMOVEABS X10000\nMOVEABS X20000\n",
        true,
    );
    // The machine moved to X145; X10000 is a re-establishment, not a no-op:
    // the G1 line must be there or the next move starts from 145.
    assert_eq!(ngc.matches("G1 X10.000\r\n").count(), 1, "{}", ngc);
    assert_eq!(ngc.matches("G1 X20.000\r\n").count(), 1, "{}", ngc);
    assert!(ngc.contains("G53 G0 X145000\r\n"), "{}", ngc);
    // FASTABS measured (start known); the forced X10 move starts from the
    // unknown machine point (untimed); only X10->X20 is real distance.
    let want = ((10.0f64).powi(2) + 10.0f64.powi(2)).sqrt() / RAPID_FEED + 10.0 / 1000.0;
    assert!((t - want).abs() < 1e-12, "{} != {}", t, want);
}

#[test]
fn buffered_run_reopens_axes_one_line_at_a_time_after_offset_switch() {
    // the same program on every offset the pass-through layer knows
    for wcs in ["@G54", "@G55", "@G59.9"] {
        let (ngc, _, t) = run(
            &format!(
                "FASTABS X10000 Y10000 Z0\n{}\nMOVEABS X10000\nMOVEABS Y20000\nMOVEABS X20000 Y20000\n",
                wcs
            ),
            true,
        );
        let a = ngc.find("G1 X10.000\r\n");
        let b = ngc.find("G1 Y20.000\r\n");
        let c = ngc.find("G1 X20.000\r\n");
        assert!(a.is_some() && b.map_or(false, |b| a.unwrap() < b), "{}: X then Y", ngc);
        assert!(c.map_or(false, |c| b.unwrap() < c), "{}: then XY", ngc);
        // X10 and Y20 each start from an unknown axis; only the last XY move
        // (X10->X20, both known) is timed. Y's stale value (10 -> 20 = 10 mm)
        // must NOT show up as distance.
        let want = ((10.0f64).powi(2) + 10.0f64.powi(2)).sqrt() / RAPID_FEED + 10.0 / 1000.0;
        assert!((t - want).abs() < 1e-12, "{} {} != {}", wcs, t, want);
    }
    // restating the ACTIVE offset costs nothing: nothing moved, and the axes
    // the previous move already commanded stay known across the line.
    let (ngc, _, t) = run(
        "FASTABS X10000 Y10000 Z0\n@G54\nMOVEABS X10000 Y10000\n@G54\nMOVEABS X20000 Y20000\n",
        true,
    );
    assert_eq!(ngc.matches("G1 X10.000 Y10.000\r\n").count(), 1, "{}", ngc);
    assert_eq!(ngc.matches("G1 X20.000 Y20.000\r\n").count(), 1, "{}", ngc);
    let want = ((10.0f64).powi(2) + 10.0f64.powi(2)).sqrt() / RAPID_FEED
        + ((10.0f64).powi(2) + 10.0f64.powi(2)).sqrt() / 1000.0;
    assert!((t - want).abs() < 1e-12, "{} != {}", t, want);
}

#[test]
fn partial_g53_keeps_the_axes_it_did_not_move_measurable() {
    let (ngc, _, t) = run(
        "FASTABS X10000 Y10000 Z0\n@G53 G0 X145000\nMOVEABS X10000\nMOVEABS Y5000\nMOVEABS Z-5000\n",
        true,
    );
    assert_eq!(ngc.matches("G1 X10.000\r\n").count(), 1, "{}", ngc);
    assert_eq!(ngc.matches("G1 Y5.000\r\n").count(), 1, "{}", ngc);
    assert_eq!(ngc.matches("G1 Z-5.000\r\n").count(), 1, "{}", ngc);
    // only X went machine-coordinate: the Y move (10->5) and the Z move
    // (0->-5) start from still-valid work values and time normally; the
    // forced X reprint is not timed.
    let want = ((10.0f64).powi(2) + 10.0f64.powi(2)).sqrt() / RAPID_FEED + 5.0 / 1000.0 + 5.0 / 1000.0;
    assert!((t - want).abs() < 1e-12, "{} != {}", t, want);
}

#[test]
fn plain_buffered_runs_keep_output_and_time() {
    // byte-exact golden for the buffered path itself (arc mode ON, every
    // coordinate known): goldens pin the CWABS direct-arc road, nothing
    // pinned MOVEABS-buffered G1 output until now. The Z-only line also
    // pins the mid-run flush and the direct G1 it emits.
    let (ngc, _, t) = run(
        "FASTABS X0 Y0 Z0\nMOVEABS X10000 Y10000 Z0\nMOVEABS X20000 Y10000 Z0\n\
         MOVEABS Y20000\nMOVEABS Z-5000\nMOVEABS X30000 Y30000 Z-5000\n",
        true,
    );
    let want = concat!(
        "N00001 G21\r\n",
        "N00002 G17\r\n",
        "N00003 G40\r\n",
        "N00004 G49\r\n",
        "N00005 G90\r\n",
        "N00006 G94\r\n",
        "N00007 G0 X0.000 Y0.000 Z0.000\r\n",
        "N00008 F1000\r\n",
        "N00009 G1 X10.000 Y10.000\r\n",
        "N00010 G1 X20.000\r\n",
        "N00011 G1 Y20.000\r\n",
        "N00012 G1 Z-5.000\r\n",
        "N00013 G1 X30.000 Y30.000\r\n",
        "N00014 M05\r\n",
        "N00015 M30\r\n",
    );
    assert_eq!(ngc, want);
    let want_t = (200f64).sqrt() / 1000.0 + 0.01 + 0.01 + 0.005 + (200f64).sqrt() / 1000.0;
    assert!((t - want_t).abs() < 1e-12, "{} != {}", t, want_t);
}

#[test]
fn buffered_circle_fits_only_when_the_start_is_fully_known() {
    let mut text = String::from("FASTABS X10000 Y0 Z0\n");
    let mut unknown = String::from("FASTABS X10000 Y0 Z0\n@G54\n");
    for i in 1..=12 {
        let a = std::f64::consts::FRAC_PI_6 * i as f64;
        let p = format!(
            "MOVEABS X{:.0} Y{:.0}\n",
            (a.cos() * 10.0 * 1000.0).round(),
            (a.sin() * 10.0 * 1000.0).round()
        );
        text.push_str(&p);
        unknown.push_str(&p);
    }
    // a full loop fits and comes out as two semicircular G3 arcs
    let (fit, _, _) = run(&text, true);
    assert_eq!(fit.matches(" G2 ").count() + fit.matches(" G3 ").count(), 2, "{}", fit);

    // After the switch the start axes are stale numbers: the fit must not run
    // (it would read the stale start as one of its circle points), and every
    // point comes out as G1 - the first one re-printed at equal numbers.
    let (poly, _, _) = run(&unknown, true);
    assert_eq!(poly.matches(" G2 ").count() + poly.matches(" G3 ").count(), 0, "{}", poly);
    assert_eq!(poly.matches("G1 X").count(), 12, "{}", poly);
    assert_eq!(poly.matches("G1 X8.660 Y5.000\r\n").count(), 1, "{}", poly);
    // no Z word leaks out of the X/Y-only run against an unknown Z
    assert!(!poly.split("G54\r\n").last().unwrap().contains("Z"), "{}", poly);
}
