use isel_to_gcode::convert::convert_file;
use isel_to_gcode::fanuc::{looks_like_fanuc, rewrite_to_isel, rewrite_to_isel_with_ratio};

const FIX: &str = include_str!("../../tests/fixtures/fanuc_demo.nc");

fn fx(name: &str) -> String {
    format!("{}/../tests/fixtures/{}", env!("CARGO_MANIFEST_DIR"), name)
}

fn convert(src: &str, arc: bool) -> (String, f64) {
    use std::sync::atomic::{AtomicUsize, Ordering};
    // tests run in parallel in one process: a pid-based name would be clobbered
    static N: AtomicUsize = AtomicUsize::new(0);
    let id = N.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir();
    let inp = dir.join(format!("isel_fanuc_t_{}_{}_{}.nc", std::process::id(), arc, id));
    let out = dir.join(format!("isel_fanuc_t_{}_{}_{}_o.ngc", std::process::id(), arc, id));
    std::fs::write(&inp, src).unwrap();
    let mut none: Option<Box<dyn FnMut(f64, &str)>> = None;
    let t = convert_file(inp.to_str().unwrap(), out.to_str().unwrap(), arc, None,
                         &mut |_: &str| {}, &mut none).unwrap();
    let ngc = std::fs::read_to_string(&out).unwrap();
    std::fs::remove_file(&inp).ok(); std::fs::remove_file(&out).ok();
    (ngc, t)
}

// ── detection ───────────────────────────────────────────────────────────────
#[test] fn fanuc_fixture_detected() { assert!(looks_like_fanuc(FIX)); }

#[test] fn isel_fixtures_not_fanuc() {
    for f in ["sample.isel", "demo1.isel", "demo2.isel", "slot.isel"] {
        let text = std::fs::read_to_string(fx(f)).unwrap();
        assert!(!looks_like_fanuc(&text), "{} must stay ISEL", f);
    }
}

#[test] fn bare_g_state_words_are_not_fanuc() {
    // G17/G21/G90 alone carry no motion signal; an ISEL file quoting them in a
    // comment line is skipped by the detector.
    assert!(!looks_like_fanuc("IMF_PBL_V1.0\n; uses G17 and G21\nMOVEABS X1000\n"));
}

// ── rewrite: hand-computed expectation (each line maps one command) ─────────
#[test] fn rewrite_matches_hand_computed_isel() {
    let want = [
        "@T1 M06",                         // N0003 tool change, preserved verbatim
        "SPINDLE CW RPM1200",              // N0004 S+M03
        "@G54",                            // N0005 work offset, preserved verbatim
        "FASTABS X25000 Y20000",           // N0006 G90 G00 X Y
        "@G43 H1",                         // N0007 tool-length offset + H, preserved
        "FASTABS Z5000",                   // N0007 G43 Z.. H.. rides modal G0
        "VEL 4166.6750",                   // N0008 F250. -> 250 * VEL_RATIO
        "MOVEABS Z-1500",                  // N0008 G01 Z-1.5
        "MOVEABS X20000 Z-1750",           // N0009 modal G1, omitted Y stays
        "MOVEABS Y15000",                  // N0010 modal continuation
        "VEL 8333.3500",                   // N0011 feed-only block
        "MOVEABS X15000 Y10000",           // N0012 modal G1
        "CWABS X15000 Y20000 I15000 J15000", // N0013 G02 R5 chord=diameter: center = midpoint
        "MOVEABS X10000",                  // N0014 G01 restated
        "CCWABS X5000 Y15000 I10000 J15000", // N0015 G03, I/J incremental from (10,20)
        "FASTABS Z5000",                   // N0016 G00 Z5.
        "FASTABS X5000 Y5000",             // N0017 modal G0
    ].join("\n");
    // N0018/N0019 home runs close the program (dropped: a home move is not part
    // of the program the converter emits), everything after M30 is ignored.
    assert_eq!(rewrite_to_isel(FIX).unwrap(), want);
}

// ── parity: the Fanuc rewrite converts to the same program as the ISEL text ──
// Only the translated commands take part: the fixture's tool change, work
// offset and tool-length offset have no ISEL equivalent (they pass through as
// G-code), so they are covered by their own tests below.
#[test] fn fanuc_input_converts_identical_to_isel_equivalent() {
    // the fixture without N0003 T01 M06, N0005 G54 and N0007's G43 H01
    let fanuc = "O0002\nN0001 G17 G21 G40 G80\nN0004 S1200 M03\nN0006 G90 G00 X25. Y20.\n\
        N0007 Z5.\nN0008 G01 Z-1.5 F250.\nN0009 X20. Z-1.75\nN0010 Y15.\nN0011 F500.\n\
        N0012 X15. Y10.\nN0013 G02 X15. Y20. R5.\nN0014 G01 X10.\n\
        N0015 G03 X5. Y15. I0. J-5.\nN0016 G00 Z5.\nN0017 X5. Y5.\nN0020 M30\n";
    let isel = "IMF_PBL_V1.0 - TEST\nPLANE XY\nSPINDLE CW RPM1200\nFASTABS X25000 Y20000\n\
        FASTABS Z5000\nVEL 4166.6750\nMOVEABS Z-1500\nMOVEABS X20000 Z-1750\nMOVEABS Y15000\n\
        VEL 8333.3500\nMOVEABS X15000 Y10000\nCWABS X15000 Y20000 I15000 J15000\nMOVEABS X10000\n\
        CCWABS X5000 Y15000 I10000 J15000\nFASTABS Z5000\nFASTABS X5000 Y5000\n";
    for arc in [false, true] {
        let (a, ta) = convert(fanuc, arc);
        let (b, tb) = convert(isel, arc);
        assert_eq!(a, b, "ngc differs (arc={})", arc);
        assert_eq!(ta, tb, "cycle time differs (arc={})", arc);
    }
}

// ── unsupported constructs fail loudly, naming the line ─────────────────────
fn must_err(src: &str, needle: &str) {
    let e = rewrite_to_isel(&format!("O1\n{}\\nM30\n", src)).unwrap_err();
    assert!(e.contains(needle), "expected {:?} in {:?}", needle, e);
}

#[test] fn loud_errors() {
    must_err("G17 G20\nG00 X1.", "inch");
    must_err("G01 X1. F100.\nG81 X5. Y5. Z-3. R1.", "canned drilling cycle");
    must_err("G41 X5. Y5. D01", "cutter compensation");
    must_err("G41 X5. Y5.", "cutter compensation");
    must_err("G91 G01 X5.", "incremental");
    must_err("G00 X1.\nM06", "M6 tool change without a T word");
    must_err("G01 X1. F100.\nG04 P2.", "G04");
    must_err("G65 P1 L2", "not supported");
    must_err("X5. Y5.", "coordinates before any motion");
    must_err("G01 X1. F100.\nG02 X5. Y5. I2.", "partial I/J");
    // Full-circle blocks have no endpoint, but I/J must still be a complete pair.
    must_err("G01 X10. Y0. F100.\nG02 I-5.", "partial I/J");
    must_err("G01 X1. F100.\nG18 G02 X5. Y5. I2. J2.", "interpolation plane");
    must_err("G92 X10.", "G92");
    must_err("G95 G01 X1. F2.", "per revolution");
}

#[test] fn unknown_words_and_codes_never_fall_through() {
    must_err("G01 X1. F100.\nM123", "M123 is not supported");
    must_err("G01 X1. F100.\nG123", "G123 is not supported");
    must_err("G01 X1. F100.\nD2", "D word");
    must_err("G01 X1. F100.\nQ5", "Q word");
    must_err("G43", "G43 without an H word");
    must_err("G01 X1. H1", "H word without G43");
    must_err("T2\nG01 X1. F100.", "no M6 changed to it");
    must_err("T1\nT2\nM06", "a second T word before M6");
}

#[test]
fn tool_preselect_on_its_own_block_reaches_the_change() {
    // Fanuc posts write "T1" then "M06" on the next line as often as "T1 M06"
    let got = rewrite_to_isel("O1\nG00 X0.\nT1\nM06\nG01 X1. F100.\nM30\n").unwrap();
    assert!(got.contains("@T1 M06"), "{}", got);
    // and the change still happens before the cut that follows it
    assert!(got.find("@T1 M06").unwrap() < got.find("MOVEABS X1000").unwrap(), "{}", got);
}

// ── Stage 1A: motion / coordinate commands ──────────────────────────────────
#[test] fn g53_is_one_machine_block_and_the_next_move_is_work_absolute() {
    let got = rewrite_to_isel(
        "O1\nG54\nG90 G00 X10. Y10.\nG53 G0 X145. Y24.\nG1 X12. Z10.5 F300.\nG0 X0. Y0.\nM30\n",
    ).unwrap();
    let lines: Vec<&str> = got.lines().collect();
    assert_eq!(lines[0], "@G54");
    assert_eq!(lines[1], "FASTABS X10000 Y10000");
    // machine coordinates stay machine coordinates, in one block, never FASTABS
    assert_eq!(lines[2], "@G53 G0 X145.000 Y24.000");
    // the following move is a normal work-coordinate move again
    assert_eq!(lines[3], "VEL 5000.0100");
    assert_eq!(lines[4], "MOVEABS X12000 Z10500");
    assert_eq!(lines[5], "FASTABS X0 Y0");
    // exactly one G53 in the output: it must not become modal
    assert_eq!(got.matches("G53").count(), 1);
}

#[test] fn g53_arc_is_rejected() {
    must_err("G00 X0. Y0.\nG53 G2 X5. Y5. R5.", "G53 with an arc");
}

#[test] fn g53_output_keeps_the_following_move_distinct() {
    let (ngc, _) = convert("O1\nG90 G0 X0. Y0.\nG53 G0 X145. Y24.\nG1 X12. Y10. F300.\nM30\n", false);
    assert!(ngc.contains("G53 G0 X145.000 Y24.000"), "{}", ngc);
    assert!(ngc.contains("G1 X12.000 Y10.000"), "{}", ngc);
    // the machine move must never be printed as a plain work-coordinate G0
    for l in ngc.lines().filter(|l| l.contains("X145.000")) {
        assert!(l.contains("G53 "), "machine point without G53: {}", l);
    }
}

#[test] fn work_offsets_are_preserved_including_decimals() {
    for g in ["G54", "G55", "G59", "G59.1", "G59.9"] {
        let got = rewrite_to_isel(&format!("O1\n{}\\nG00 X1.\\nM30\n", g)).unwrap();
        assert_eq!(got.lines().next().unwrap(), format!("@{}", g), "{} not preserved", g);
    }
    // G59.1 must not be read as G59 plus junk
    let got = rewrite_to_isel("O1\nG59.1\nG00 X1.\nM30\n").unwrap();
    assert_eq!(got.lines().next().unwrap(), "@G59.1");
}

// ── Stage 1A: axis-aware position validity after G53 ────────────────────────
// A G53 block or a work-offset change leaves the work coordinates of the axes
// it touched unknown. A later move may re-establish only the axes it commands;
// an arc must never be resolved from a stale coordinate.
#[test]
fn a_z_move_after_g53_does_not_re_establish_xy_for_an_arc() {
    // G1 Z10.5 restores Z only: the arc start XY was lost with the G53 block.
    let e = rewrite_to_isel(
        "O1\nG90 G0 X0. Y0.\nG53 G0 X145. Y24.\nG1 Z10.5 F300.\nG2 X20. Y20. I5. J0.\nM30\n",
    )
    .unwrap_err();
    assert!(
        e.contains("line 5") && e.contains("arc start position unknown") && e.contains("X and Y"),
        "{}",
        e
    );
    assert!(e.contains("G2 X20. Y20. I5. J0."), "block not quoted: {}", e);
}

#[test]
fn an_x_only_move_after_g53_leaves_y_unknown() {
    let e = rewrite_to_isel(
        "O1\nG90 G0 X0. Y0.\nG53 G0 X145. Y24.\nG1 X12. F300.\nG2 X20. Y20. I5. J0.\nM30\n",
    )
    .unwrap_err();
    assert!(
        e.contains("line 5") && e.contains("arc start position unknown") && e.contains("Y"),
        "{}",
        e
    );
}

#[test]
fn a_full_xy_move_after_g53_re_establishes_the_arc_start() {
    // the valid program is not rejected for containing a G53: only the
    // operation that needed the lost knowledge is.
    let got = rewrite_to_isel(
        "O1\nG90 G0 X0. Y0.\nG53 G0 X145. Y24.\nG1 X12. Y10. F300.\nG2 X20. Y20. I5. J0.\nM30\n",
    )
    .unwrap();
    assert!(got.contains("CWABS X20000 Y20000 I17000 J10000"), "{}", got);
}

#[test]
fn g53_invalidates_only_the_axes_it_moves() {
    // Z-only machine move: the XY knowledge survives, the arc resolves.
    let got = rewrite_to_isel("O1\nG00 X10. Y10.\nG53 G0 Z-60.\nG2 X20. Y20. I15. J10.\nM30\n")
        .unwrap();
    assert!(got.contains("CWABS X20000 Y20000 I25000 J20000"), "{}", got);
    // X/Y machine move: the arc is rejected even though X/Y reappear in it —
    // they are the arc's ENDPOINT, its start is the machine point.
    must_err("G00 X10. Y10.\nG53 G0 X145. Y24.\nG2 X20. Y20. I15. J10.", "arc start position unknown");
    // X/Y/Z machine move: even the arc's own Z word cannot be checked against
    // the (unknown) start height.
    must_err(
        "G00 X10. Y10. Z5.\nG53 G1 X145. Y24. Z-60. F300.\nG2 X20. Y20. I15. J10. Z-60.",
        "arc start position unknown",
    );
    // ... while the same machine move followed by a commanded XY keeps going:
    rewrite_to_isel("O1\nG00 X10. Y10. Z5.\nG53 G1 X145. Y24. Z-60. F300.\nG0 X0. Y0.\nG2 X20. Y20. I15. J10.\nM30\n")
        .unwrap();
}

// ── Stage 1B: work-offset changes and coordinate validity ───────────────────
// The converter owns no offset table, so switching the active work system
// relocates the physical position out of its reach: every axis goes unknown
// until an absolute move commands it. The G54-G59.9 line itself always
// survives, repeated or not.
#[test]
fn work_offset_change_invalidates_position_until_re_established() {
    // full XY move: the arc resolves again
    rewrite_to_isel("O1\nG00 X10. Y10.\nG55\nG1 X12. Y10. F300.\nG2 X20. Y20. I5. J0.\nM30\n")
        .unwrap();
    // X only: Y stays unknown
    must_err("G00 X10. Y10.\nG55\nG1 X12. F300.\nG2 X20. Y20. I5. J0.", "arc start position unknown");
    // Z only: XY stay unknown
    must_err("G00 X10. Y10.\nG55\nG1 Z-1. F300.\nG2 X20. Y20. I5. J0.", "arc start position unknown");
    // switching between two offsets costs the XY knowledge again
    let e = rewrite_to_isel(
        "O1\nG55\nG00 X10. Y10.\nG54\nG00 X10. Y10.\nG56\nG2 X20. Y20. I15. J10.\nM30\n",
    )
    .unwrap_err();
    assert!(e.contains("arc start position unknown"), "{}", e);
    // restating the SAME offset is not a change and costs nothing
    rewrite_to_isel("O1\nG54\nG00 X10. Y10.\nG54\nG2 X20. Y20. I15. J10.\nM30\n").unwrap();
    // both G5x lines of the switch survive in source order
    let got = rewrite_to_isel("O1\nG00 X10. Y10.\nG54\nG01 X12. F300.\nG55\nG01 X13.\nM30\n").unwrap();
    assert!(got.contains("@G54") && got.contains("@G55"), "{}", got);
    assert!(got.find("@G54").unwrap() < got.find("@G55").unwrap(), "{}", got);
}

#[test] fn g43_h_and_g49_survive_in_order() {
    let got = rewrite_to_isel(
        "O1\nG90 G00 X0. Y0.\nG49\nG1 Z-1. F200.\nG43 H1\nG1 Z-2.\nG49\nG1 Z-3.\nM30\n",
    ).unwrap();
    let lines: Vec<&str> = got.lines().collect();
    let at = |s: &str| {
        lines
            .iter()
            .position(|l| *l == s)
            .unwrap_or_else(|| panic!("{} missing from {:?}", s, lines))
    };
    // source order: G49, its move, G43 H1, its move, G49, its move
    assert!(at("@G49") < at("MOVEABS Z-1000"));
    assert!(at("MOVEABS Z-1000") < at("@G43 H1"));
    assert!(at("@G43 H1") < at("MOVEABS Z-2000"));
    assert!(at("MOVEABS Z-2000") < at("MOVEABS Z-3000"));
    assert_eq!(lines.iter().filter(|l| **l == "@G49").count(), 2);
}

#[test] fn g43_h_never_reaches_the_output_without_its_offset_block() {
    // the converter's own header carries G49; a source G43 H1 must still be in
    // the program after it (H is never dropped)
    let (ngc, _) = convert("O1\nG90 G0 X0. Y0.\nG43 H1\nG1 Z-1. F200.\nM30\n", false);
    let header_g49 = ngc.find("G49").expect("header G49");
    let src_g43 = ngc.find("G43 H1").expect("source G43 H1");
    assert!(header_g49 < src_g43, "source G43 must come after the header's G49:\n{}", ngc);
}

#[test] fn home_runs_at_program_start_and_end_are_dropped() {
    // the post's own homing before and after the part is not program geometry
    let got = rewrite_to_isel(
        "O1\nG91 G28 Z0.\nG28 X0. Y0.\nG90 G00 X1. Y1.\nG1 Z-1. F100.\nG1 X2.\nG91 G28 Z0.\nG28 X0. Y0.\nM30\n",
    ).unwrap();
    assert!(!got.contains("G28") && !got.contains("G30"), "{}", got);
    assert_eq!(got.lines().count(), 4, "{}", got);
}

#[test] fn home_run_between_cuts_is_an_error_with_its_line() {
    let e = rewrite_to_isel("O1\nG00 X0. Y0.\nG1 Z-1. F100.\nG1 X5.\nG28 Z0.\nG1 X6.\nM30\n")
        .unwrap_err();
    assert!(e.contains("line 5"), "{}", e);
    assert!(e.contains("G28"), "{}", e);
}

// ── Stage 1B: M codes ───────────────────────────────────────────────────────
#[test] fn spindle_direction_and_rpm_are_preserved() {
    let got = rewrite_to_isel(
        "O1\nG00 X0.\nS1200 M03\nG00 Z5.\nG01 X1. F100.\nS800 M04\nG01 X2.\nM05\nG01 X3.\nM30\n",
    ).unwrap();
    assert!(got.contains("SPINDLE CW RPM1200"));
    assert!(got.contains("SPINDLE CCW RPM800"));
    assert!(got.contains("SPINDLE STOP"));
    // order: CW, then CCW, then stop
    let cw = got.find("SPINDLE CW").unwrap();
    let ccw = got.find("SPINDLE CCW").unwrap();
    let stop = got.find("SPINDLE STOP").unwrap();
    assert!(cw < ccw && ccw < stop, "{}", got);
}

#[test] fn spindle_ccw_reaches_the_gcode() {
    let (ngc, _) = convert("O1\nG00 X0.\nS500 M04\nG00 Z5.\nG01 X1. F100.\nM30\n", false);
    assert!(ngc.contains("S500 M04"), "{}", ngc);
    assert!(!ngc.contains("S500 M03"), "{}", ngc);
}

#[test] fn pauses_coolant_and_tool_change_are_preserved() {
    let got = rewrite_to_isel(
        "O1\nT1 M06\nG00 X0.\nG01 X1. F100.\nM08\nG01 X2.\nM07\nG01 X3.\nM09\nM00\nM01\nT2 M06\nM30\n",
    ).unwrap();
    for want in ["@T1 M06", "@M08", "@M07", "@M09", "@M00", "@M01", "@T2 M06"] {
        assert!(got.contains(want), "{} missing from {}", want, got);
    }
    // source order survives
    let seq: Vec<usize> = ["@M08", "@M07", "@M09", "@M00", "@M01", "@T2 M06"]
        .iter().map(|s| got.find(s).unwrap()).collect();
    assert!(seq.windows(2).all(|w| w[0] < w[1]), "{}", got);
}

#[test] fn machine_output_and_parameter_codes_need_their_exact_number() {
    let got = rewrite_to_isel("O1\nG00 X0.\nM64 P3\nG01 X1. F100.\nM65 P3\nM32 P2\nM30\n").unwrap();
    for want in ["@M64 P3", "@M65 P3", "@M32 P2"] {
        assert!(got.contains(want), "{} missing from {}", want, got);
    }
    must_err("G01 X1. F100.\nM64", "M64 needs a P word");
    must_err("G01 X1. F100.\nM64 P2.5", "not an output/parameter number");
}

#[test] fn subprogram_calls_are_rejected_not_ignored() {
    must_err("G01 X1. F100.\nM98 P1000", "subprogram");
    must_err("G01 X1. F100.\nM99", "subprogram");
    must_err("G01 X1. F100.\nM97 P100", "subprogram");
}

// ── Stage 3: arcs ───────────────────────────────────────────────────────────
#[test] fn helical_arc_is_rejected_with_the_line() {
    // must_err wraps the snippet after "O1\n", so the G02 block is source line 3
    let e = rewrite_to_isel("O1\nG01 X10. Y0. Z0. F100.\nG02 X0. Y0. Z-2. R5.\nM30\n").unwrap_err();
    assert!(e.contains("helical arc") && e.contains("line 3"), "{}", e);
}

#[test] fn constant_z_arc_still_converts() {
    // a Z word equal to the arc's own height is the documented ISEL form
    let got = rewrite_to_isel("O1\nG01 X10. Y0. Z0. F100.\nG02 X0. Y0. Z0. R5.\nM30\n").unwrap();
    assert!(got.contains("CWABS X0 Y0 Z0 I5000 J0"), "{}", got);
}

// ── number shapes a post emits ──────────────────────────────────────────────
#[test] fn post_number_shapes() {
    // ".02" without leading digit, "25." with trailing dot, signed values
    let got = rewrite_to_isel("O1\nG00 X.02 Y25. Z-3.\nM30\n").unwrap();
    assert_eq!(got, "FASTABS X20 Y25000 Z-3000");
}

#[test] fn spindle_after_m_word_and_feed_roundtrip() {
    let got = rewrite_to_isel("O1\nM03 S900\nG00 X0.\nG01 X1. F333.33\nM30\n").unwrap();
    assert_eq!(got, "SPINDLE CW RPM900\nFASTABS X0\nVEL 5555.5111\nMOVEABS X1000");
    // the engine's VEL/16.6667 division must print the F the post wrote
    let (ngc, _) = convert("O1\nG00 X0.\nG01 X1. F333.33\nM30\n", false);
    assert!(ngc.contains("F333"), "F must round-trip: {}", ngc);
}

// ── modal arcs: Fanuc semantics (R sign = minor/major; continuation repeats) ──
#[test] fn modal_arc_repeats_radius_and_vector() {
    let got = rewrite_to_isel(
        "O1\nG01 X10. Y0. F100.\nG02 X0. Y0. R5.\nX-10.\nG03 X10. Y0. I0. J5.\nM30\n").unwrap();
    let lines: Vec<&str> = got.lines().collect();
    assert_eq!(lines[2], "CWABS X0 Y0 I5000 J0"); // semicircle, center = midpoint (5,0)
    assert_eq!(lines[3], "CWABS X-10000 Y0 I-5000 J0"); // modal repeat of R5: center (-5,0)
    assert_eq!(lines[4], "CCWABS X10000 Y0 I-10000 J5000"); // incremental I/J from (-10,0): center (-10,5)
}

#[test] fn r_sign_selects_minor_or_major() {
    // G2 (0,0)->(0,6) with R+5: Fanuc minor arc, center to the right of travel
    let minor = rewrite_to_isel("O1\nG00 X0. Y0.\nG02 X0. Y6. R5.\nM30\n").unwrap();
    assert_eq!(minor.lines().last().unwrap(), "CWABS X0 Y6000 I4000 J3000");
    // R-5: Fanuc major arc, the other center
    let major = rewrite_to_isel("O1\nG00 X0. Y0.\nG02 X0. Y6. R-5.\nM30\n").unwrap();
    assert_eq!(major.lines().last().unwrap(), "CWABS X0 Y6000 I-4000 J3000");
    // mirrored for G3
    let ccw = rewrite_to_isel("O1\nG00 X0. Y0.\nG03 X0. Y6. R5.\nM30\n").unwrap();
    assert_eq!(ccw.lines().last().unwrap(), "CCWABS X0 Y6000 I-4000 J3000");
}

#[test] fn full_circle_bare_ij_line() {
    // Fanuc full circle: modal G2 with only I/J, no endpoint
    let got = rewrite_to_isel("O1\nG01 X10. Y0. F100.\nG02 I-5. J0.\nM30\n").unwrap();
    assert_eq!(got.lines().last().unwrap(), "CWABS X10000 Y0 I5000 J0");
}

#[test] fn g90_1_absolute_center() {
    let got = rewrite_to_isel("O1\nG90.1\nG01 X10. Y0. F100.\nG02 X0. Y0. I5. J0.\nM30\n").unwrap();
    assert_eq!(got.lines().last().unwrap(), "CWABS X0 Y0 I5000 J0"); // I/J is the center itself
}

#[test] fn feed_multiplies_by_the_edited_ratio() {
    // F->VEL uses the same divisor the engine later divides by, so a Fanuc
    // round-trip lands on the source F at any ratio: 100 * 25.0 -> VEL 2500.
    let src = "O1\nG00 X0.\nT1\nM06\nG01 X1. F100.\nM30\n";
    assert!(rewrite_to_isel(src).unwrap().contains("VEL 1666.6700"));
    assert!(rewrite_to_isel_with_ratio(src, 25.0).unwrap().contains("VEL 2500.0000"));
}
