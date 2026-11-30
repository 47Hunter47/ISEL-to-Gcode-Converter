// TEMPORARY measurement probe for the convex/concave + 180 deg audit (round 2).
use isel_to_gcode::corner::{analyze, CornerPlan, CornerParams};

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

fn seg(p: &CornerPlan, s: usize) -> f64 {
    p.factors.get(&(s as u64 + 3)).copied().unwrap_or(1.0)
}

fn dump(name: &str, pts: &[(f64, f64)]) {
    let p = analyze(&prog(pts));
    let f: Vec<String> = (0..pts.len() - 1).map(|s| format!("{:.3}", seg(&p, s))).collect();
    println!(
        "{:<30} corners={} arcs={} min={:.3} [{}]",
        name,
        p.corners,
        p.arcs,
        f.iter().map(|x| x.parse::<f64>().unwrap()).fold(1.0f64, f64::min),
        f.join(" ")
    );
}

fn semi(r: f64, n: usize, up: bool, rev: bool) -> Vec<(f64, f64)> {
    let mut v: Vec<(f64, f64)> = (0..=n)
        .map(|i| {
            let a = std::f64::consts::PI * i as f64 / n as f64;
            (r - r * a.cos(), r * a.sin() * if up { 1.0 } else { -1.0 })
        })
        .collect();
    if rev {
        v.reverse();
    }
    v
}

fn quarter_with_tangents(r: f64, n: usize, ccw: bool, up: bool) -> Vec<(f64, f64)> {
    let mut v = vec![(-10.0, 0.0), (0.0, 0.0)];
    for i in 1..=n {
        let a = std::f64::consts::FRAC_PI_2 * i as f64 / n as f64;
        let (x, y) = (r * a.sin(), r - r * a.cos());
        v.push((x, if up { y } else { -y }));
    }
    let (ex, ey) = *v.last().unwrap();
    v.push((ex + 10.0, ey));
    let _ = ccw;
    v
}

#[test]
fn probe_round2() {
    let d = CornerParams::default();
    println!(
        "\ndefaults: window={} min_turn={} spike={} ramp_max={} ramp_mix={} full_r={} floor={:?}",
        d.window_mm, d.min_turn_deg, d.spike_ratio, d.ramp_max_seg_mm, d.ramp_mix,
        d.arc_full_radius_mm, d.profile.iter().map(|p| p.1).fold(1.0f64, f64::min)
    );

    println!("\n--- A. sharp 180 reversals (correct geometry) ---");
    for (n, pts) in [
        ("fwd20 back2", vec![(0.0, 0.0), (20.0, 0.0), (18.0, 0.0)]),
        ("fwd2 back20", vec![(0.0, 0.0), (2.0, 0.0), (-18.0, 0.0)]),
        ("R->L back 2", vec![(20.0, 0.0), (0.0, 0.0), (2.0, 0.0)]),
        ("vertical reversal", vec![(0.0, 0.0), (0.0, 10.0), (0.0, 8.0)]),
        ("neg dir fwd20 back2", vec![(0.0, 0.0), (-20.0, 0.0), (-18.0, 0.0)]),
        ("noisy reversal", vec![(0.0, 0.0), (20.0, 0.001), (18.0005, -0.0005)]),
    ] {
        dump(n, &pts);
    }

    println!("\n--- B. tangent continuous S: y = 3 sin(2 pi x / 40), step 0.5 ---");
    let s: Vec<(f64, f64)> = (0..=80)
        .map(|i| {
            let x = i as f64 * 0.5;
            (x, 3.0 * (std::f64::consts::TAU * x / 40.0).sin())
        })
        .collect();
    dump("S sine amp3", &s);
    let mut rev = s.clone();
    rev.reverse();
    dump("S sine amp3 reversed", &rev);
    let mirrored: Vec<(f64, f64)> = s.iter().map(|&(x, y)| (x, -y)).collect();
    dump("S sine amp3 mirrored", &mirrored);

    println!("\n--- C. big amplitude S y=8 sin, step 0.5 ---");
    let s8: Vec<(f64, f64)> = (0..=80)
        .map(|i| {
            let x = i as f64 * 0.5;
            (x, 8.0 * (std::f64::consts::TAU * x / 40.0).sin())
        })
        .collect();
    dump("S sine amp8", &s8);
    let mut rev = s8.clone();
    rev.reverse();
    dump("S sine amp8 reversed", &rev);

    println!("\n--- D. quarter arc r3 with 10mm tangents, mirrored ---");
    for up in [true, false] {
        dump(&format!("quarter r3 up={}", up), &quarter_with_tangents(3.0, 30, true, up));
    }

    println!("\n--- E. native vs polyline by radius (semicircle) ---");
    for r in [0.5, 1.5, 2.7, 3.0, 4.0, 4.5, 5.0, 6.0, 8.0, 10.0, 15.0, 20.0] {
        let native = analyze(&format!(
            "VEL 16667\nMOVEABS X0 Y0 Z-100\nCCWABS X{:.0} Y0 I{:.0} J0\n",
            r * 2000.0, r * 1000.0
        ));
        let poly = analyze(&prog(&semi(r, 60, true, false)));
        let nf = native.factors.values().copied().fold(1.0f64, f64::min);
        let pf = poly.factors.values().copied().fold(1.0f64, f64::min);
        println!(
            "r={:<5} native={:.3}(n={}) polyline={:.3}(n={})",
            r, nf, native.factors.len(), pf, poly.factors.len()
        );
    }

    println!("\n--- F. native arc geometry edge cases ---");
    for (n, l) in [
        ("endpoint r 5 vs start 4", "CCWABS X8000 Y3000 I4000 J0"),
        ("endpoint r 4 vs start 4", "CCWABS X8000 Y0 I4000 J0"),
        ("2 semicircles = full circle", "CCWABS X8000 Y0 I4000 J0\nCCWABS X0 Y0 I-4000 J0"),
        ("zero radius", "CCWABS X0 Y0 I0 J0"),
        ("major arc (I on far side)", "CCWABS X0 Y0 I-4000 J0"),
        ("quarter, r=3", "CCWABS X3000 Y3000 I0 J3000"),
    ] {
        let p = analyze(&format!("VEL 16667\nMOVEABS X0 Y0 Z-100\n{}\n", l));
        println!("{:<38} {:?} corners={} arcs={}", n, p.factors, p.corners, p.arcs);
    }

    println!("\n--- G. noise / mirrored pair (r=2.7) ---");
    for noise in [0.0, 0.002, 0.005] {
        for up in [true, false] {
            let mut seed: u32 = 7;
            let pts: Vec<(f64, f64)> = semi(2.7, 40, up, false)
                .into_iter()
                .map(|(x, y)| {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    let dx = 2.0 * noise * ((seed >> 8) as f64 / 16777216.0 - 0.5);
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    let dy = 2.0 * noise * ((seed >> 8) as f64 / 16777216.0 - 0.5);
                    (x + dx, y + dy)
                })
                .collect();
            let p = analyze(&prog(&pts));
            println!(
                "noise={:<6} up={:<5} min={:.3} arcs={} corners={}",
                noise, up,
                p.factors.values().copied().fold(1.0f64, f64::min), p.arcs, p.corners
            );
        }
    }
}
