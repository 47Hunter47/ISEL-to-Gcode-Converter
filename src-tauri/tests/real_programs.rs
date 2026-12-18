// Parity against Mert's real CAM programs (demo1.ncp / demo2.ncp sent
// 2026-11-12, temizlik.ncp sent 2026-12-16, boru.ncp sent 2026-12-18). The g1
// goldens are the .ngc files he converted with the shipped python app, so this
// is byte-parity against published output, not a re-run. demo2 has 100 arc
// commands and linearises to 314k lines; demo1 has none, so both modes produce
// the same bytes.
use isel_to_gcode::convert::convert_file;
use isel_to_gcode::corner::CornerParams;

fn fx(name: &str) -> String {
    format!("{}/../tests/fixtures/{}", env!("CARGO_MANIFEST_DIR"), name)
}

fn run(name: &str, arc: bool, corner: bool, golden: &str, want_time: f64) {
    let out = std::env::temp_dir().join(format!(
        "isel_real_{}_{}_{}_{}.ngc",
        name,
        if arc { "arcs" } else { "g1" },
        if corner { "corners" } else { "plain" },
        std::process::id()
    ));
    let mut none: Option<Box<dyn FnMut(f64, &str)>> = None;
    let mut silent = |_: &str| {};
    let t = convert_file(
        &fx(&format!("{}.isel", name)),
        out.to_str().unwrap(),
        arc,
        corner.then(CornerParams::default).as_ref(),
        &mut silent,
        &mut none,
    )
    .unwrap_or_else(|e| panic!("{} convert failed: {}", name, e));

    let got = std::fs::read(&out).unwrap();
    let want = std::fs::read(fx(golden)).unwrap();
    assert_eq!(got.len(), want.len(), "{} ngc size differs", name);
    assert_eq!(
        String::from_utf8_lossy(&got),
        String::from_utf8_lossy(&want),
        "{} ngc bytes differ",
        name
    );
    // libm last-ULP drift; 1e-9 min = 0.06 s of program time
    assert!((t - want_time).abs() < 1e-9, "{} time: rust {} want {}", name, t, want_time);
    std::fs::remove_file(&out).ok();
}

#[test]
fn demo1_g1_matches_published() {
    run("demo1", false, false, "demo1_expected.g1.ngc", 13.363929830118765);
}

#[test]
fn demo1_arcs_matches_published() {
    // no CWABS/CCWABS in this program: arc mode must emit the same bytes
    run("demo1", true, false, "demo1_expected.g1.ngc", 13.363929830118765);
}

#[test]
fn demo2_g1_matches_published() {
    run("demo2", false, false, "demo2_expected.g1.ngc", 10.496234448475477);
}

#[test]
fn demo2_arcs_matches_python_reference() {
    run("demo2", true, false, "demo2_expected.arcs.ngc", 10.49623488494);
}

#[test]
fn temizlik_g1_matches_published() {
    run("temizlik", false, false, "temizlik_expected.g1.ngc", 83.77683736600646);
}

// The hole this program caught: 100 rows cut up and down the same line, each
// end a head-on meeting hidden by a pure-Z infeed. With corner reduction the
// 2 mm before and after every row end run at the reversal floor (F150 on the
// F600 rows) and nothing else moves — the golden IS that output.
#[test]
fn temizlik_g1_corners_slows_every_row_end() {
    run("temizlik", false, true, "temizlik_expected.g1.corners.ngc", 85.75696801987593);
}

// The second shape of the same complaint (boru.ncp): a git-gel of ~220 passes
// whose infeed line at the top end spells the reversal as a 62 um lane shift
// (`MOVEABS X32 Z-245`) while the first pass says it plainly (`MOVEABS Z-146`).
// A step no window-wide pass separation explains is the vertex itself, so the
// reversal is judged whatever its spelling: both directions slow in their 2 mm
// zones (436 zone points at that end) and the shift line enters at the corner
// feed. The goldens are the converter's own output either side of the rule —
// boru.ncp came in without a published conversion of its plain mode.
#[test]
fn boru_g1_is_the_plain_conversion() {
    run("boru", false, false, "boru_expected.g1.ngc", 48.383774710206964);
}

#[test]
fn boru_g1_corners_slows_reversals_at_both_end_spellings() {
    // +3.5 % of cycle time buys the deceleration into and out of every turn
    run("boru", false, true, "boru_expected.g1.corners.ngc", 51.932630141396054);
}
