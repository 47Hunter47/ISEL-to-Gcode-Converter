// Toolpath preview data: the projection math python `open_preview()` used
// (isel_to_gcode_gui.py lines 216-490) survives here as plain data, so it
// stays testable headless and the preview window only draws what it is given.
// What it is given: the toolpath as raw f32 bytes, ONCE (gl_stream below) —
// world-space GL-ready vertices the window uploads to the GPU and thereafter
// drives with a client-side camera matrix. The old contract (a projected,
// JSON-serialized scene per view event) cost 42 MB of serialization per
// orbit event on a million-line program and is what froze the preview window.
// The camera math stays here and the front end mirrors it: view_basis + the
// exact -90 preset stop are pinned by the tests below, the fit by the same
// tests' fit assertions, and the JS mirror needs nothing fancier than asking
// the server for a camera on open/resize/Fit/orbit-land.
// The grid step rule and the label anchors from the old draw_grid now live
// as the front end's mirror; the palette never leaves this file (COLOR_*
// constants ride into the binary header, so canvas and legend paint one source).

use crate::gcode::{GcodeParsed, Mt};
use serde::{Deserialize, Serialize};

// Rapid red, cut cyan, arc orange. Cut keeps python's cyan; python's amber
// rapid and mint arc were too close in tone to tell apart next to the cyan,
// so those two moved to clearly separated hues. Everything else recedes so
// the toolpath is the only loud thing on screen.
pub const COLOR_CUT: &str = "#00C0E0";
pub const COLOR_RAPID: &str = "#E04040";
pub const COLOR_ARC: &str = "#F08818";
/// Cut blocks the converter slowed down (corner feed reduction, a dive park):
/// the green says "reduced feed" without changing the cyan of the rest.
pub const COLOR_SLOW: &str = "#00D060";
pub const COLOR_BG: &str = "#000E1A";
pub const COLOR_GRID: &str = "#10374F";
pub const COLOR_AXIS: &str = "#1C5A78";
const PADDING: f32 = 48.0;

/// Screen transform (python `project`'s ox/oy/scale), egui-free.
#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct Camera {
    pub ox: f32,
    pub oy: f32,
    pub scale: f32,
}

/// View direction: yaw about Z and tilt out of the XY plane, in degrees.
/// One formula family covers both python presets exactly: tilt -90 is the top
/// view byte-for-byte, (45, atan(1/sqrt(2))) is python's isometric up to the
/// uniform 1/cos(tilt) = 1.224745 that `fit` absorbs into scale. A middle-drag
/// orbit interpolates freely between and beyond them (front end owns the drag;
/// each landed angle asks `fit` for a fresh camera, like the old iso checkbox).
#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct ViewDir {
    pub yaw_deg: f32,
    pub tilt_deg: f32,
}

pub const VIEW_TOP: ViewDir = ViewDir { yaw_deg: 0.0, tilt_deg: -90.0 };
pub const VIEW_ISO: ViewDir = ViewDir { yaw_deg: 45.0, tilt_deg: 35.264389682751755 };

/// Orthographic basis rows (sx_x, sx_y, sy_x, sy_y, sy_z): screen x/y per
/// world axis. At the pinned top preset use exact -1/0 — f32 cos(-90deg) is a
/// 4e-8 residue that would give wz a weight the python top view never had.
fn view_basis(v: &ViewDir) -> (f32, f32, f32, f32, f32) {
    let (ya, ti) = (v.yaw_deg.to_radians(), v.tilt_deg.to_radians());
    let (syaw, cyaw) = (ya.sin(), ya.cos());
    let (st, ct) = if v.tilt_deg == -90.0 { (-1.0f32, 0.0f32) } else { (ti.sin(), ti.cos()) };
    (cyaw, -syaw, syaw * st, cyaw * st, -ct)
}

/// world -> screen origin-free (the python formula's scale-free core).
fn project_raw(b: &(f32, f32, f32, f32, f32), w: (f64, f64, f64)) -> [f32; 2] {
    let (wx, wy, wz) = (w.0 as f32, w.1 as f32, w.2 as f32);
    [wx * b.0 + wy * b.1, wx * b.2 + wy * b.3 + wz * b.4]
}

/// world -> screen (python `project`). The live window does this math in the
/// GPU shader; this fn survives as the test-side reference the JS mirror and
/// the fit are checked against.
#[cfg(test)]
fn project(cam: &Camera, v: &ViewDir, w: (f64, f64, f64)) -> [f32; 2] {
    let r = project_raw(&view_basis(v), w);
    [cam.ox + r[0] * cam.scale, cam.oy + r[1] * cam.scale]
}

/// Bounds of the projected shape, origin-free (python `projected_bounds`).
/// Every point lives in `data.groups` exactly once, so one walk covers all.
fn projected_bounds(data: &GcodeParsed, v: &ViewDir) -> (f32, f32, f32, f32) {
    let b = view_basis(v);
    let (mut min_px, mut max_px) = (f32::INFINITY, f32::NEG_INFINITY);
    let (mut min_py, mut max_py) = (f32::INFINITY, f32::NEG_INFINITY);
    for (_, pts) in &data.groups {
        for w in pts {
            let p = project_raw(&b, *w);
            min_px = min_px.min(p[0]);
            max_px = max_px.max(p[0]);
            min_py = min_py.min(p[1]);
            max_py = max_py.max(p[1]);
        }
    }
    (min_px, max_px, min_py, max_py)
}

/// Fit the shape into a (0,0,w,h) viewport, centered (python `fit`).
/// Degenerate data keeps the old default camera, like Preview::new left it.
pub fn fit(data: &GcodeParsed, v: &ViewDir, width: f32, height: f32) -> Camera {
    let (min_px, max_px, min_py, max_py) = projected_bounds(data, v);
    if !min_px.is_finite() {
        return Camera { ox: 0.0, oy: 0.0, scale: 1.0 };
    }
    let span_x = (max_px - min_px).max(1e-6);
    let span_y = (max_py - min_py).max(1e-6);
    let s = ((width - 2.0 * PADDING) / span_x).min((height - 2.0 * PADDING) / span_y);
    Camera {
        ox: (width - span_x * s) / 2.0 - min_px * s,
        oy: (height - span_y * s) / 2.0 - min_py * s,
        scale: s,
    }
}

/// Header length of the binary toolpath payload (see gl_stream). The front
/// end's parser (src/lib/glpayload.ts) re-derives the offsets; the wire test
/// below pins this side.
pub const PAYLOAD_HEADER_BYTES: usize = 8 + 7 * 12 + 4 * 8;

fn nib(b: u8) -> u32 {
    match b {
        b'0'..=b'9' => (b - b'0') as u32,
        b'a'..=b'f' => (b - b'a') as u32 + 10,
        b'A'..=b'F' => (b - b'A') as u32 + 10,
        _ => 0, // never for our own constants; a bad literal shows up in the test
    }
}

/// "#RRGGBB" -> 0..1 rgb for the GPU; the palette's single source stays the
/// COLOR_* constants above.
fn hex_rgb(hex: &str) -> [f32; 3] {
    let d = hex.as_bytes();
    let c = |i: usize| ((nib(d[i]) << 4 | nib(d[i + 1])) as f32) / 255.0;
    [c(1), c(3), c(5)]
}

/// GL-ready toolpath in one flat little-endian buffer: world-space f32 xyz
/// triples with every polyline pre-expanded into independent GL_LINES pairs,
/// grouped by move type in the old draw order (rapid -> cut -> slow -> arc).
/// Header:
///   u32 version(2) | u32 vertex_count |
///   7 x [f32 r, g, b] in order rapid, cut, slow, arc, bg, grid, axis |
///   4 x [u32 start, u32 count] in order rapid, cut, slow, arc |
/// then vertex_count * 3 f32 xyz. A group of fewer than 2 points contributes
/// nothing (python drew no line from a lone point).
pub fn gl_stream(data: &GcodeParsed) -> Vec<u8> {
    // build the vertex body first (the exact count is only known after the
    // zero-length skip), then prepend the header that reports that count
    let mut body: Vec<u8> = Vec::new();
    let mut vert = 0u32;
    let order = [Mt::Rapid, Mt::Cut, Mt::Slow, Mt::Arc];
    let mut ranges = [(0u32, 0u32); 4];
    for (i, mt) in order.iter().enumerate() {
        let start = vert;
        for (gmt, pts) in &data.groups {
            if *gmt != *mt || pts.len() < 2 {
                continue;
            }
            for pair in pts.windows(2) {
                // consecutive moves share their junction (python pushed both
                // endpoints of each move), so equal-neighbour pairs are the
                // zero-length segment between them; a GL line of zero length
                // antialiases to a dot the real segments already cover
                if pair[0] == pair[1] {
                    continue;
                }
                for p in pair {
                    for f in [p.0 as f32, p.1 as f32, p.2 as f32] {
                        body.extend_from_slice(&f.to_le_bytes());
                    }
                    vert += 1;
                }
            }
        }
        ranges[i] = (start, vert - start);
    }
    let mut out: Vec<u8> = Vec::with_capacity(PAYLOAD_HEADER_BYTES + body.len());
    out.extend_from_slice(&2u32.to_le_bytes()); // version
    out.extend_from_slice(&vert.to_le_bytes()); // vertex_count
    for c in [
        COLOR_RAPID, COLOR_CUT, COLOR_SLOW, COLOR_ARC, COLOR_BG, COLOR_GRID, COLOR_AXIS,
    ] {
        for f in hex_rgb(c) {
            out.extend_from_slice(&f.to_le_bytes());
        }
    }
    for (start, count) in ranges {
        out.extend_from_slice(&start.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
    }
    debug_assert_eq!(out.len(), PAYLOAD_HEADER_BYTES);
    out.extend_from_slice(&body);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::{Bounds, Counts, Mt};

    fn sample() -> GcodeParsed {
        GcodeParsed {
            groups: vec![
                (Mt::Rapid, vec![(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)]),
                (Mt::Cut, vec![(0.0, 0.0, 0.0), (100.0, 0.0, 0.0), (100.0, 50.0, 0.0)]),
                (Mt::Slow, vec![(100.0, 50.0, 0.0), (100.0, 60.0, 0.0)]),
            ],
            counts: Counts { rapid: 1, cut: 2, arc: 0 },
            bounds: Bounds { min_x: 0.0, max_x: 100.0, min_y: 0.0, max_y: 60.0 },
        }
    }

    fn u32_at(b: &[u8], off: usize) -> u32 {
        u32::from_le_bytes(b[off..off + 4].try_into().unwrap())
    }
    fn f32_at(b: &[u8], off: usize) -> f32 {
        f32::from_le_bytes(b[off..off + 4].try_into().unwrap())
    }

    #[test]
    fn gl_stream_wire_layout_matches_the_documented_offsets() {
        let b = gl_stream(&sample());
        assert_eq!(u32_at(&b, 0), 2, "version");
        // the rapid group is one zero-length segment (both points equal) ->
        // skipped, exactly as canvas drew nothing for it; the cut group's two
        // real segments give 4 vertices, the slow group's one segment 2 more
        assert_eq!(u32_at(&b, 4), 6, "no zero-length lines");
        // header colors, in the documented order: rapid #E04040 at offset 8
        assert_eq!(
            (f32_at(&b, 8), f32_at(&b, 12), f32_at(&b, 16)),
            (0xE0 as f32 / 255.0, 0x40 as f32 / 255.0, 0x40 as f32 / 255.0)
        );
        // slow #00D060 is the 3rd color -> offset 8 + 2*12
        assert_eq!(
            (f32_at(&b, 32), f32_at(&b, 36), f32_at(&b, 40)),
            (0.0, 0xD0 as f32 / 255.0, 0x60 as f32 / 255.0)
        );
        // bg #000E1A is the 5th color -> offset 8 + 4*12
        assert_eq!(
            (f32_at(&b, 56), f32_at(&b, 60), f32_at(&b, 64)),
            (0.0, 0x0E as f32 / 255.0, 0x1A as f32 / 255.0)
        );
        // ranges: rapid (0,0), cut (0,4), slow (4,2), arc (6,0) at 92/100/108/116
        assert_eq!((u32_at(&b, 92), u32_at(&b, 96)), (0, 0));
        assert_eq!((u32_at(&b, 100), u32_at(&b, 104)), (0, 4));
        assert_eq!((u32_at(&b, 108), u32_at(&b, 112)), (4, 2));
        assert_eq!((u32_at(&b, 116), u32_at(&b, 120)), (6, 0));
        assert_eq!(b.len(), PAYLOAD_HEADER_BYTES + 6 * 12);
        // cut segment pairs: (0,0,0)->(100,0,0) then (100,0,0)->(100,50,0)
        assert_eq!(
            (f32_at(&b, 124), f32_at(&b, 128), f32_at(&b, 132)),
            (0.0, 0.0, 0.0)
        );
        assert_eq!(
            (f32_at(&b, 136), f32_at(&b, 140), f32_at(&b, 144)),
            (100.0, 0.0, 0.0)
        );
        assert_eq!(
            (f32_at(&b, 124 + 3 * 12), f32_at(&b, 124 + 3 * 12 + 4), f32_at(&b, 124 + 3 * 12 + 8)),
            (100.0, 50.0, 0.0)
        );
        // the slow segment follows the cut vertices
        assert_eq!(
            (f32_at(&b, 124 + 4 * 12), f32_at(&b, 124 + 4 * 12 + 4), f32_at(&b, 124 + 4 * 12 + 8)),
            (100.0, 50.0, 0.0)
        );
        assert_eq!(
            (f32_at(&b, 124 + 5 * 12), f32_at(&b, 124 + 5 * 12 + 4), f32_at(&b, 124 + 5 * 12 + 8)),
            (100.0, 60.0, 0.0)
        );
    }

    #[test]
    fn gl_stream_skips_groups_without_a_line() {
        let data = GcodeParsed {
            groups: vec![(Mt::Cut, vec![(1.0, 2.0, 3.0)]), (Mt::Rapid, vec![])],
            counts: Counts { rapid: 0, cut: 1, arc: 0 },
            bounds: Bounds { min_x: 1.0, max_x: 1.0, min_y: 2.0, max_y: 2.0 },
        };
        let b = gl_stream(&data);
        assert_eq!(b.len(), PAYLOAD_HEADER_BYTES, "a lone point draws no line");
        assert_eq!(u32_at(&b, 4), 0);
    }

    #[test]
    fn fit_centers_and_scales_to_rect() {
        // port of preview.rs's test of the same name (egui Rect -> plain w/h)
        let cam = fit(&sample(), &VIEW_TOP, 500.0, 200.0);
        // height-limited: 200 - 2*48 padding = 104 px for 60 world units
        assert!((cam.scale - 104.0 / 60.0).abs() < 1e-3, "scale {}", cam.scale);
        let c0 = project(&cam, &VIEW_TOP, (50.0, 30.0, 0.0)); // world center
        assert!((c0[0] - 250.0).abs() < 1.0 && (c0[1] - 100.0).abs() < 1.0, "{:?}", c0);
    }

    #[test]
    fn top_preset_is_the_python_formula_exactly() {
        // pinned preset: bit-for-bit python top view; wz must carry no weight
        // (the exact -1/0 basis stop, not f32 cos(-90deg)'s 4e-8 residue)
        let cam = Camera { ox: 7.0, oy: 9.0, scale: 2.0 };
        assert_eq!(project(&cam, &VIEW_TOP, (1.5, -2.0, 12345.0)), [7.0 + 1.5 * 2.0, 9.0 + 2.0 * 2.0]);
        assert_eq!(project(&cam, &VIEW_TOP, (1.5, -2.0, -999.0)), [10.0, 13.0]);
    }

    #[test]
    fn iso_basis_is_python_up_to_uniform_scale() {
        // python's iso (px=(wx-wy)cos30, py=(wx+wy)sin30-wz) is this exact
        // orthographic family at VIEW_ISO, uniformly scaled by
        // 1/cos(atan(1/sqrt(2))) = 1.2247448; fit() absorbs that into
        // cam.scale, so the rendered iso view is unchanged. The axis chirality
        // asserts guard against a mirror flip: python puts +Z up-screen and
        // world +(x+y) down-screen.
        let cam = Camera { ox: 0.0, oy: 0.0, scale: 1.0 };
        let k = 1.2247448f32;
        let q = project(&cam, &VIEW_ISO, (100.0, 50.0, 10.0));
        assert!((q[0] * k - (100.0 - 50.0) * 30f32.to_radians().cos()).abs() < 1e-2, "{}", q[0]);
        assert!((q[1] * k - ((100.0 + 50.0) * 30f32.to_radians().sin() - 10.0)).abs() < 1e-2, "{}", q[1]);
        let b = view_basis(&VIEW_ISO);
        let ax = project_raw(&b, (1.0, 0.0, 0.0));
        let ay = project_raw(&b, (0.0, 1.0, 0.0));
        let az = project_raw(&b, (0.0, 0.0, 1.0));
        let len = |p: [f32; 2]| p[0].hypot(p[1]);
        assert!(
            (len(ax) - len(ay)).abs() < 1e-4 && (len(ay) - len(az)).abs() < 1e-4,
            "iso must foreshorten all three axes equally: {} {} {}",
            len(ax),
            len(ay),
            len(az)
        );
        assert!(ax[0] > 0.0 && ax[1] > 0.0 && ay[0] < 0.0 && ay[1] > 0.0 && az[1] < 0.0, "{:?} {:?} {:?}", ax, ay, az);
    }

    #[test]
    fn zoom_anchor_math_mirror_keeps_world_point_under_cursor() {
        // The front end implements pan/zoom client-side with the same anchor
        // math the old zoom_at used (ox' = c.x + (ox-c.x)*f). This test pins
        // that formula against the projection it drives, so the JS mirror has
        // a Rust-verified reference.
        let cam = fit(&sample(), &VIEW_TOP, 500.0, 200.0);
        let anchor_world = (20.0, 40.0, 0.0);
        let before = project(&cam, &VIEW_TOP, anchor_world);
        let f = 1.15f32;
        let zoomed = Camera {
            ox: before[0] + (cam.ox - before[0]) * f,
            oy: before[1] + (cam.oy - before[1]) * f,
            scale: cam.scale * f,
        };
        let after = project(&zoomed, &VIEW_TOP, anchor_world);
        assert!((after[0] - before[0]).abs() < 0.01 && (after[1] - before[1]).abs() < 0.01);
    }
}

// geometry checks run against the real golden G-code, not hand-made points
#[cfg(test)]
mod scene_tests {
    use super::*;

    fn u32_at(b: &[u8], off: usize) -> u32 {
        u32::from_le_bytes(b[off..off + 4].try_into().unwrap())
    }

    fn load(golden: &str) -> GcodeParsed {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../tests/fixtures/").to_string() + golden;
        crate::gcode::parse_gcode(&path).expect("parse golden")
    }

    #[test]
    fn topdown_golden_fits_inside_canvas() {
        let data = load("/sample_expected.g1.ngc");
        let cam = fit(&data, &VIEW_TOP, 800.0, 600.0);
        let mut n_pts = 0;
        for (_, pts) in &data.groups {
            for pt in pts {
                let p = project(&cam, &VIEW_TOP, *pt);
                assert!(p[0] >= -1.0 && p[0] <= 801.0, "x {}", p[0]);
                assert!(p[1] >= -1.0 && p[1] <= 601.0, "y {}", p[1]);
                n_pts += 1;
            }
        }
        assert!(n_pts > 1000, "points {}", n_pts);
    }

    #[test]
    fn arcs_golden_yields_arc_vertices() {
        // g1 golden: the arc range is empty; arcs golden populates it, and the
        // arc file carries far fewer points than its linearised twin
        let g1 = gl_stream(&load("/sample_expected.g1.ngc"));
        let arcs = gl_stream(&load("/sample_expected.arcs.ngc"));
        assert_eq!(u32_at(&g1, 120), 0, "g1 has no arc vertices");
        assert!(u32_at(&arcs, 120) > 0, "arcs file must produce arc vertices");
        assert!(arcs.len() < g1.len());
    }
}
