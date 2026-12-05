// The preview paints a corner-reduced cut block green: convert with corner
// feed reduction, then follow the real path (parse -> gl_stream) and check the
// slow range and its colour. The geometry itself must not change.
use isel_to_gcode::convert::convert_file;
use isel_to_gcode::corner::CornerParams;
use isel_to_gcode::gcode::parse_gcode;
use isel_to_gcode::preview::{gl_stream, PAYLOAD_HEADER_BYTES};

/// Serpentine raster: 200 mm rows joined by 0.2 mm step-overs, the shape of the
/// mould program that reported a whole-row slowdown.
fn raster() -> String {
    let mut s = String::from("FASTABS X0 Y0\nVEL 16667\n");
    let mut y = 0.0;
    for i in 0..=6 {
        let x = i as f64 * 0.2;
        if i > 0 {
            s.push_str(&format!("MOVEABS X{:.0} Y{:.0}\n", x * 1000.0, y * 1000.0));
        }
        y = if i % 2 == 0 { 200.0 } else { 0.0 };
        s.push_str(&format!("MOVEABS X{:.0} Y{:.0}\n", x * 1000.0, y * 1000.0));
    }
    s
}

fn convert(corners: bool, tag: &str) -> Vec<u8> {
    let dir = std::env::temp_dir();
    let inp = dir.join(format!("isel_slow_{}_{}.isel", tag, std::process::id()));
    let outp = dir.join(format!("isel_slow_{}_{}.ngc", tag, std::process::id()));
    std::fs::write(&inp, raster()).unwrap();
    let mut none: Option<Box<dyn FnMut(f64, &str)>> = None;
    let params = corners.then(CornerParams::default);
    convert_file(
        inp.to_str().unwrap(),
        outp.to_str().unwrap(),
        false,
        params.as_ref(),
        &mut |_: &str| {},
        &mut none,
    )
    .unwrap();
    let parsed = parse_gcode(outp.to_str().unwrap()).unwrap();
    let _ = std::fs::remove_file(&inp);
    let _ = std::fs::remove_file(&outp);
    gl_stream(&parsed)
}

fn u32_at(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes(b[off..off + 4].try_into().unwrap())
}

#[test]
fn reduced_cut_blocks_land_in_the_green_range() {
    let on = convert(true, "on");
    let off = convert(false, "off");
    // ranges: rapid 92, cut 100, slow 108, arc 116 (see preview::gl_stream)
    assert!(u32_at(&off, 108 + 4) == 0, "corners off drew slow blocks");
    assert!(u32_at(&on, 108 + 4) > 0, "corner blocks are not green");
    // the palette carries the green at offset 8 + 2*12
    let want = [
        0x00 as f32 / 255.0,
        0xD0u8 as f32 / 255.0,
        0x60u8 as f32 / 255.0,
    ];
    for (i, w) in want.iter().enumerate() {
        let got = f32::from_le_bytes(on[32 + i * 4..36 + i * 4].try_into().unwrap());
        assert_eq!(got, *w, "slow colour channel {}", i);
    }
    // The drawn path must not change. Groups are ordered by movement type, so
    // compare as a set: every vertex of the plain preview is still drawn, and
    // anything extra is an inserted deceleration point lying on a plain
    // segment (12 bytes per xyz vertex).
    let verts = |b: &[u8]| -> Vec<[f64; 3]> {
        (PAYLOAD_HEADER_BYTES..b.len())
            .step_by(12)
            .map(|o| {
                let f = |k: usize| f32::from_le_bytes(b[o + k..o + k + 4].try_into().unwrap()) as f64;
                [f(0), f(1), f(2)]
            })
            .collect()
    };
    let plain = verts(&off);
    let mut left = plain.clone();
    for p in verts(&on) {
        if let Some(k) = left.iter().position(|q| q == &p) {
            left.remove(k);
            continue;
        }
        let d = plain
            .windows(2)
            .map(|w| dist_to_seg(p, w[0], w[1]))
            .fold(f64::INFINITY, f64::min);
        assert!(d <= 2e-3, "an inserted vertex {:?} is {:.4} mm off the path", p, d);
    }
    assert!(left.is_empty(), "corner mode dropped drawn geometry: {:?}", left);
}

fn dist_to_seg(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    let t = if l2 > 0.0 {
        ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (ap[0] - ab[0] * t).hypot(ap[1] - ab[1] * t).hypot(ap[2] - ab[2] * t)
}
