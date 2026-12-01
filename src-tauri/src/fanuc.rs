// Fanuc-dialect G-code input (e.g. a SolidWorks CAM export): rewrite program lines
// into the equivalent ISEL NCP commands, then hand them to the untouched converter
// engine. This module never emits coordinates the source did not program: it maps
// words only — modal motion, modal axis omission, inline modal F, R/I-J arcs.
//
// The target controller is Logosol CNC, so its documented G/M behaviour decides
// what may be rewritten and what must survive as a G-code block of its own:
//
//   1. Translated into ISEL: G0/G1 motion, G2/G3 arcs (constant Z), F,
//      M03/M04/M05 spindle (RPM and order preserved), M02/M30 program end
//      (the engine's own M05/M30 footer).
//   2. Passed through verbatim (`@` lines, emitted with an N number in source
//      order): G43/G49 with H, G53 (one block, machine coordinates), G54-G59.9,
//      Tn M06, M00/M01, M07/M08/M09, M32/M64/M65 with P.
//   3. Rejected with the source line and the exact block: anything whose meaning
//      the converter cannot preserve — G18/G19 planes, G20 inch, G26/G27 RTCP,
//      G38.2 probing, G41/G42 cutter compensation, G61/G64, G73/G81-G89 cycles,
//      G91, G92/G92.x, G93, G95, G04, G10, G98/G99, M97/M98/M99 subprograms,
//      helical arcs, unknown G/M words and unknown letters.
//
// A home run (G28/G30) is never part of the output program: before the first
// cutting move and after the last one it is dropped, and between cutting moves it
// is an error, because the converter cannot place a machine home move inside its
// absolute work-coordinate stream.
//
// shortcut: one spindle, XY plane, mm, absolute only; upgrade to per-operation
// state when a real multi-spindle, inch or incremental export appears.

enum Modal {
    None,
    Rapid,
    Cut,
    Cw,
    Ccw,
}

/// The engine's command words must never be reinterpreted: any ISEL signal in a
/// non-comment line makes the file ISEL, no matter what else it contains.
pub fn looks_like_fanuc(text: &str) -> bool {
    const ISEL_WORDS: [&str; 10] = [
        "MOVEABS", "FASTABS", "CWABS", "CCWABS", "VEL", "SPINDLE", "IMF_PBL", "PLANE",
        "GETTOOL", "WPZERO",
    ];
    let mut fanuc = false;
    for raw in text.lines() {
        let t = raw.trim();
        if t.is_empty() || t.starts_with(';') || t.starts_with('(') {
            continue;
        }
        for kw in ISEL_WORDS {
            if t.starts_with(kw) {
                return false;
            }
        }
        if (t.starts_with('O') && t[1..].starts_with(|c: char| c.is_ascii_digit())) || has_motion_g(t)
        {
            fanuc = true;
        }
    }
    fanuc
}

/// G0..G3 motion words, token-grepped: G17/G21/G90 are state words, not motion.
fn has_motion_g(t: &str) -> bool {
    let b = t.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'G' && i + 1 < b.len() && b[i + 1].is_ascii_digit() {
            let mut j = i + 1;
            let mut v = 0u32;
            while j < b.len() && b[j].is_ascii_digit() {
                v = v * 10 + (b[j] - b'0') as u32;
                j += 1;
            }
            // G04 prints as "G4" and G0 as "G0"/"G00": accept bare digits 0..3 only
            // when the next char cannot continue the number.
            if v <= 3 && (j >= b.len() || !(b[j].is_ascii_digit() || b[j] == b'.')) {
                return true;
            }
            i = j;
        } else {
            i += 1;
        }
    }
    false
}

/// Split a block into (letter, value) words, tolerating the number shapes a post
/// emits: ".02" without a leading digit, "Z25." with a trailing dot, signed values.
/// A bare letter (no value) is skipped: it carries no target.
fn words(line: &str) -> Vec<(char, f64)> {
    let b = line.as_bytes();
    let mut out = vec![];
    let mut i = 0;
    while i < b.len() {
        if !b[i].is_ascii_alphabetic() {
            i += 1;
            continue;
        }
        let letter = (b[i] as char).to_ascii_uppercase();
        let mut j = i + 1;
        let num = j;
        if j < b.len() && (b[j] == b'-' || b[j] == b'+') {
            j += 1;
        }
        let digits0 = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        let mut dot = false;
        if j < b.len() && b[j] == b'.' {
            dot = true;
            j += 1;
            while j < b.len() && b[j].is_ascii_digit() {
                j += 1;
            }
        }
        if j > digits0 || (dot && j > digits0 + 1) {
            if let Ok(v) = line[num..j].parse::<f64>() {
                out.push((letter, v));
            }
            i = j;
        } else {
            i += 1;
        }
    }
    out
}

/// Drop the trailing `;` comment and every `(...)` span, like the preview parser
/// does; an unclosed `(` drops the rest of the line (posts never nest comments).
fn clean(raw: &str) -> String {
    let t = match raw.find(';') {
        Some(p) => &raw[..p],
        None => raw,
    };
    let mut out = String::with_capacity(t.len());
    let mut rest = t;
    while let Some(o) = rest.find('(') {
        out.push_str(&rest[..o]);
        rest = match rest[o + 1..].find(')') {
            Some(c) => &rest[o + c + 2..],
            None => "",
        };
    }
    out.push_str(rest);
    out.trim().to_string()
}

/// Pick the arc center for an R-format move by FANUC semantics: R > 0 is the
/// arc of <= 180 deg, R < 0 the major arc; the commanded direction fixes which
/// side the center lies on. (Note: gcode.rs's preview parser keeps the python
/// reference's side rule, which is the inverse for non-semicircles; input here
/// follows the controller, not the preview.)
fn arc_center(x0: f64, y0: f64, x1: f64, y1: f64, r_signed: f64, cw: bool) -> Option<(f64, f64)> {
    let r = r_signed.abs();
    let (dx, dy) = (x1 - x0, y1 - y0);
    let d = dx.hypot(dy);
    if d < 1e-9 {
        return None;
    }
    let h2 = r * r - (d / 2.0) * (d / 2.0);
    if h2 < -1e-9 {
        return None;
    }
    let h = h2.max(0.0).sqrt();
    let (mx, my) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let (px, py) = (-dy / d, dx / d);
    let (cx1, cy1) = (mx + h * px, my + h * py);
    let (cx2, cy2) = (mx - h * px, my - h * py);
    // cross > 0 means c1 lies left of the travel direction. A CW arc keeps its
    // center right (minor) or left (major); a CCW arc mirrors that.
    let cross = dx * (cy1 - y0) - dy * (cx1 - x0);
    let want_left = cw == (r_signed < 0.0);
    if want_left {
        if cross > 0.0 {
            Some((cx1, cy1))
        } else {
            Some((cx2, cy2))
        }
    } else if cross > 0.0 {
        Some((cx2, cy2))
    } else {
        Some((cx1, cy1))
    }
}

fn axis_word(out: &mut String, letter: char, v_mm: f64) {
    // ISEL coordinates are thousandths of mm; CAM emits <= 3 decimals, so the
    // rounding below is exact for every real value.
    out.push_str(&format!(" {}{:.0}", letter, (v_mm * 1000.0).round()));
}

/// A pass-through block: `@` marks a G-code line the engine writes verbatim with
/// an N number. Used for commands whose Logosol meaning the ISEL stream cannot
/// carry; the numbers stay in mm, exactly as the post programmed them.
fn pass(out: &mut Vec<String>, code: &str) {
    out.push(format!("@{}", code));
}

fn mm_word(out: &mut String, letter: char, v: f64) {
    out.push_str(&format!(" {}{:.3}", letter, v));
}

/// Tool slots and output numbers are whole numbers in the controller's tables.
fn whole(v: f64) -> Option<i64> {
    if v.fract() == 0.0 && v >= 0.0 {
        Some(v as i64)
    } else {
        None
    }
}

/// G54 prints as "G54", G59.1 as "G59.1".
fn g_label(g: f64) -> String {
    if g.fract() == 0.0 {
        format!("{}", g as i64)
    } else {
        format!("{}", g)
    }
}

/// Rewrite a Fanuc-dialect program into ISEL command lines ("\n"-joined), the
/// exact lines the engine then converts, plus `@`-marked pass-through blocks.
/// Errors name the 1-based source line and quote the block.
pub fn rewrite_to_isel(text: &str) -> Result<String, String> {
    rewrite_to_isel_with_ratio(text, crate::convert::VEL_RATIO)
}

/// Same rewrite with the F->VEL multiplier set to the divisor the engine
/// divides by (the Variables page), so a round-tripped F lands on the same feed.
pub fn rewrite_to_isel_with_ratio(text: &str, vel_ratio: f64) -> Result<String, String> {
    let mut out: Vec<String> = vec![];
    let (mut x, mut y, mut z) = (0f64, 0f64, 0f64);
    let mut feed: Option<f64> = None;
    let mut modal = Modal::None;
    let mut last_ij = (0f64, 0f64); // center vector of the last arc, modal repeats it
    let mut last_r: Option<f64> = None; // modal repeat after an R arc repeats the R word
    let mut last_style_ij = true;
    let mut abs_ij = false; // G90.1 makes I/J an absolute center instead
    let mut last_rpm: Option<f64> = None;
    // A cutting move has been emitted: a home run from here on is either the
    // program's last block or a mid-program one.
    let mut cut_seen = false;
    // A home run seen after cutting started. Any later cutting move makes it a
    // mid-program home run, which the converter cannot place; at the program's
    // end it is dropped.
    let mut pending_home: Option<(usize, String)> = None;
    // Per-axis work-coordinate validity. A G53 block leaves the work value of
    // every axis it moved unknowable, and so does activating a different
    // G54-G59.9 offset (no axis carries work meaning under another system
    // without the machine's offset table, which this converter never sees).
    // Only an absolute command of the axis itself restores it; an arc may
    // read only established coordinates.
    let (mut x_ok, mut y_ok, mut z_ok) = (true, true, true);
    let mut active_wcs: Option<f64> = None;
    // A T word on a block of its own (Fanuc's preselect) waits for the M6 that
    // spends it; a selection that never reaches an M6 is an error at the end.
    let mut pending_tool: Option<(f64, usize)> = None;

    for (idx, raw) in text.lines().enumerate() {
        let line_no = idx + 1;
        let line = clean(raw);
        if line.is_empty() || line.starts_with('%') || line.starts_with('$') {
            continue;
        }
        if line.starts_with('O') && line[1..].starts_with(|c: char| c.is_ascii_digit()) {
            continue; // program header, O0001
        }
        let w = words(&line);
        let err = |m: String| format!("Fanuc line {}: {} [{}]", line_no, m, line.trim());

        // Pre-scan: a homing return (G28/G30) is not a word the loop may read —
        // the G91 a post puts on the same line must not reach its error arm, and
        // the block's axes are homing targets, not part geometry.
        if w.iter().any(|(l, v)| *l == 'G' && (*v == 28.0 || *v == 30.0)) {
            if cut_seen && pending_home.is_none() {
                pending_home = Some((line_no, line.clone()));
            }
            continue;
        }

        let (mut gx, mut gy, mut gz) = (None, None, None);
        let (mut gi, mut gj, mut gr, mut gf) = (None, None, None, None);
        let mut gh: Option<f64> = None;
        let mut g43 = false;
        let mut g49 = false;
        let mut g5x: Option<f64> = None;
        let mut g53 = false;
        let mut program_end = false;
        // M words land here in source order; the engine writes them after the
        // block's motion, so "G1 X5 M08" keeps its order.
        let mut aux: Vec<String> = vec![];
        let mut saw_m6 = false;
        // S, T and P are read before the word loop: "M03 S1200" must behave like
        // "S1200 M03", and "M06 T1" like "T1 M06".
        let spindle_rpm = w.iter().find(|(l, _)| *l == 'S').map(|(_, v)| *v);
        let tool = w.iter().find(|(l, _)| *l == 'T').map(|(_, v)| *v);
        let p_word = w.iter().find(|(l, _)| *l == 'P').map(|(_, v)| *v);
        for (letter, v) in &w {
            match letter {
                'X' => gx = Some(*v),
                'Y' => gy = Some(*v),
                'Z' => gz = Some(*v),
                'I' => gi = Some(*v),
                'J' => gj = Some(*v),
                'R' => gr = Some(*v),
                'F' => gf = Some(*v),
                'S' | 'T' | 'P' => {} // consumed with their M word
                'H' => gh = Some(*v), // consumed by G43
                'M' => {
                    let m = whole(*v).ok_or_else(|| err(format!("M{} is not a whole number", v)))?;
                    match m {
                        0 => aux.push("@M00".to_string()),
                        1 => aux.push("@M01".to_string()),
                        2 | 30 => program_end = true,
                        3 | 4 => {
                            let rpm = spindle_rpm
                                .or(last_rpm)
                                .ok_or_else(|| err(format!("M{} without an S word", m)))?;
                            // RPM and direction stay as programmed; the engine
                            // holds the very first start back to the first Z
                            // retract, which is the python reference's rule.
                            let dir = if m == 3 { "CW" } else { "CCW" };
                            aux.push(format!("SPINDLE {} RPM{:.0}", dir, rpm));
                        }
                        5 => aux.push("SPINDLE STOP".to_string()),
                        6 => {
                            // "M06 T1" and a post that writes "T1" then "M06" on
                            // the next block both reach the documented M6 Tn form.
                            let t = tool.or(pending_tool.map(|(v, _)| v));
                            let n = t
                                .and_then(whole)
                                .ok_or_else(|| err("M6 tool change without a T word".to_string()))?;
                            // The machine's own tool table must hold this slot
                            // with its Get/Put sequence; nothing is invented here.
                            aux.push(format!("@T{} M06", n));
                            saw_m6 = true;
                            pending_tool = None;
                        }
                        7 => aux.push("@M07".to_string()),
                        8 => aux.push("@M08".to_string()),
                        9 => aux.push("@M09".to_string()),
                        32 | 64 | 65 => {
                            let name = if m == 32 { "M32" } else if m == 64 { "M64" } else { "M65" };
                            let p = p_word.ok_or_else(|| err(format!("{} needs a P word", name)))?;
                            let n = whole(p)
                                .ok_or_else(|| err(format!("{} P{} is not an output/parameter number", name, p)))?;
                            aux.push(format!("@{} P{}", name, n));
                        }
                        97 | 98 | 99 => {
                            return Err(err(format!(
                                "M{} subprogram call: the converter cannot verify that the subprogram exists on the controller (C:\\MCTL\\PARAMS); remove it from the post",
                                m
                            )));
                        }
                        other => return Err(err(format!("M{} is not supported by the converter", other))),
                    }
                }
                'G' => {
                    let g = *v;
                    match g {
                        0.0 => modal = Modal::Rapid,
                        1.0 => modal = Modal::Cut,
                        2.0 => modal = Modal::Cw,
                        3.0 => modal = Modal::Ccw,
                        // G80 cancels modal motion: a bare coordinate after it has
                        // no motion mode, which is an error, not a guess.
                        80.0 => modal = Modal::None,
                        // state the engine header already sets, or that means
                        // "as produced": nothing to rewrite. G40 cancels a
                        // compensation this converter never applies.
                        17.0 | 21.0 | 40.0 | 90.0 | 94.0 => {}
                        43.0 => g43 = true,
                        49.0 => g49 = true,
                        53.0 => g53 = true,
                        54.0..=59.9 => g5x = Some(g),
                        90.1 => abs_ij = true,
                        91.1 => abs_ij = false,
                        20.0 => return Err(err("G20 inch programming: export in mm".to_string())),
                        18.0 | 19.0 => {
                            return Err(err("G18/G19 interpolation plane: the converter is XY-only".to_string()));
                        }
                        26.0 | 27.0 => {
                            return Err(err(
                                "G26/G27 RTCP tool-length compensation: it depends on the machine's rotary-axis calibration, which the converter cannot verify"
                                    .to_string(),
                            ));
                        }
                        38.2 => {
                            return Err(err("G38.2 probing: the converter cannot preserve a probe cycle".to_string()));
                        }
                        41.0 | 42.0 => {
                            return Err(err(
                                "cutter compensation (G41/G42): it changes the cutter path, which the converter cannot model; bake the offset into the toolpath"
                                    .to_string(),
                            ));
                        }
                        61.0 | 64.0 => {
                            return Err(err(format!(
                                "G{} exact-stop/continuous mode is not documented by the Logosol manual; remove it from the post",
                                g_label(g)
                            )));
                        }
                        73.0 | 81.0..=89.0 => {
                            return Err(err("canned drilling cycle: turn cycles off in the post".to_string()));
                        }
                        91.0 => return Err(err("incremental programming (G91): export absolute".to_string())),
                        92.0..=92.3 => {
                            return Err(err(format!(
                                "G{} coordinate offset/shift is not supported by the converter",
                                g_label(g)
                            )));
                        }
                        93.0 => return Err(err("G93 inverse-time feed: export feed per minute (G94)".to_string())),
                        95.0 => return Err(err("G95 feed per revolution: export feed per minute".to_string())),
                        98.0 | 99.0 => {
                            return Err(err(
                                "G98/G99 canned-cycle retract level: cycles are not supported by the converter"
                                    .to_string(),
                            ));
                        }
                        10.0 => {
                            return Err(err("G10 work-offset setting is not supported by the converter".to_string()));
                        }
                        _ => return Err(err(format!("G{} is not supported by the converter", g_label(g)))),
                    }
                }
                'N' => {} // line number
                'K' => {
                    // K is an arc center offset off the XY plane (G18/G19), which
                    // this converter refuses; K0 is the posts' harmless filler.
                    if *v != 0.0 {
                        return Err(err("K arc center offset: only the XY plane is supported".to_string()));
                    }
                }
                'D' => {
                    return Err(err(
                        "D word (cutter radius for G41/G42) cannot be preserved: cutter compensation is not supported"
                            .to_string(),
                    ));
                }
                'Q' | 'L' | 'U' | 'V' | 'W' | 'E' => {
                    return Err(err(format!("{} word is not supported by the converter", letter)));
                }
                'A' | 'B' | 'C' => return Err(err(format!("{} rotary-axis word: 3-axis output only", letter))),
                _ => return Err(err(format!("{} is not a known word", letter))),
            }
        }
        if spindle_rpm.is_some() {
            last_rpm = spindle_rpm;
        }
        // A T word on a block of its own selects the tool the next M6 changes
        // to; the documented change form is still the M6 block it feeds.
        if let Some(t) = tool {
            if !saw_m6 {
                if whole(t).is_none() {
                    return Err(err(format!("T{} is not a tool number", t)));
                }
                if pending_tool.replace((t, line_no)).is_some() {
                    return Err(err("a second T word before M6: the machine must first change to the pending tool".to_string()));
                }
            }
        }
        if gh.is_some() && !g43 {
            return Err(err("H word without G43: the tool-length offset it names would be dropped".to_string()));
        }

        // Feed first: a changed F becomes a VEL line before the move of this block
        // (and on its own for a feed-only block). VEL_RATIO round-trips the printed
        // F through the engine's division.
        if let Some(f) = gf {
            if Some(f) != feed {
                out.push(format!("VEL {:.4}", f * vel_ratio));
                feed = Some(f);
            }
        }

        let moved = gx.is_some() || gy.is_some() || gz.is_some();
        // I/J is a pair even for full circles with no X/Y endpoint. Otherwise an
        // I-only full-circle block reaches gj.unwrap() below and panics.
        if gi.is_some() != gj.is_some() {
            return Err(err("partial I/J arc pair".to_string()));
        }
        let arc_words = gi.is_some() || gr.is_some();
        let cutting = moved || (arc_words && matches!(modal, Modal::Cw | Modal::Ccw));
        // A cutting move after a home run makes that home run mid-program.
        if cutting && matches!(modal, Modal::Cut | Modal::Cw | Modal::Ccw) {
            if let Some((home_line, home_text)) = pending_home.take() {
                return Err(format!(
                    "Fanuc line {}: G28/G30 machine home run sits between cutting moves and cannot be preserved [{}]",
                    home_line, home_text
                ));
            }
        }

        // State words the ISEL stream cannot express go out in front of the
        // block's motion, so the offset/reference is in force when it runs.
        if let Some(g) = g5x {
            pass(&mut out, &format!("G{}", g_label(g)));
            // Activating another offset relocates the current physical point
            // in work coordinates: nothing the converter tracked survives.
            // Restating the active offset changes nothing and must not.
            if active_wcs.replace(g) != Some(g) {
                x_ok = false;
                y_ok = false;
                z_ok = false;
            }
        }
        if g43 {
            let h = gh.ok_or_else(|| err("G43 without an H word: the tool-length offset cannot be guessed".to_string()))?;
            let n = whole(h).ok_or_else(|| err(format!("H{} is not a tool number", h)))?;
            if n == 0 {
                return Err(err("G43 H0: no tool is named, so no offset can be applied".to_string()));
            }
            pass(&mut out, &format!("G43 H{}", n));
        }
        if g49 {
            pass(&mut out, "G49");
        }

        if g53 {
            // One block, machine coordinates, never a FASTABS/MOVEABS: the
            // machine point is not a work-coordinate point, and G53 is not modal.
            if matches!(modal, Modal::Cw | Modal::Ccw) {
                return Err(err("G53 with an arc: only G0/G1 machine moves are documented".to_string()));
            }
            if moved {
                let word = match modal {
                    Modal::Rapid => "G0",
                    Modal::Cut => "G1",
                    _ => return Err(err("G53 without a G0/G1 motion mode".to_string())),
                };
                let mut l = format!("G53 {}", word);
                if let Some(v) = gx {
                    mm_word(&mut l, 'X', v);
                }
                if let Some(v) = gy {
                    mm_word(&mut l, 'Y', v);
                }
                if let Some(v) = gz {
                    mm_word(&mut l, 'Z', v);
                }
                pass(&mut out, &l);
                // The machine moved those axes outside the work system; the
                // values the converter tracked are no longer their work
                // coordinates. Axes this block did not name are untouched.
                if gx.is_some() {
                    x_ok = false;
                }
                if gy.is_some() {
                    y_ok = false;
                }
                if gz.is_some() {
                    z_ok = false;
                }
            }
        } else {
            match modal {
                Modal::Rapid if moved => {
                    let mut l = String::from("FASTABS");
                    if let Some(v) = gx {
                        axis_word(&mut l, 'X', v);
                        x = v;
                        x_ok = true;
                    }
                    if let Some(v) = gy {
                        axis_word(&mut l, 'Y', v);
                        y = v;
                        y_ok = true;
                    }
                    if let Some(v) = gz {
                        axis_word(&mut l, 'Z', v);
                        z = v;
                        z_ok = true;
                    }
                    out.push(l);
                }
                Modal::Cut if moved => {
                    let mut l = String::from("MOVEABS");
                    if let Some(v) = gx {
                        axis_word(&mut l, 'X', v);
                        x = v;
                        x_ok = true;
                    }
                    if let Some(v) = gy {
                        axis_word(&mut l, 'Y', v);
                        y = v;
                        y_ok = true;
                    }
                    if let Some(v) = gz {
                        axis_word(&mut l, 'Z', v);
                        z = v;
                        z_ok = true;
                    }
                    out.push(l);
                    cut_seen = true;
                }
                Modal::Cw | Modal::Ccw if moved || arc_words => {
                    let cw = matches!(modal, Modal::Cw);
                    // The arc's start point feeds its I/J centre and (in R
                    // mode) the endpoint solve: an axis the G53 move or the
                    // offset switch invalidated is not re-established by the
                    // block's own words, which name the ENDPOINT.
                    if !x_ok || !y_ok {
                        let lost = if !x_ok && !y_ok {
                            "X and Y"
                        } else if !x_ok {
                            "X"
                        } else {
                            "Y"
                        };
                        return Err(err(format!(
                            "arc start position unknown: {} was not re-established after the machine-coordinate move or work-offset change",
                            lost
                        )));
                    }
                    // The ISEL arc is planar in XY: a Z that changes along the
                    // helix has no NCP equivalent, so it is refused, not guessed.
                    if let Some(v) = gz {
                        if !z_ok {
                            return Err(err(
                                "arc start position unknown: Z was not re-established, so the arc's Z cannot be checked against the start height"
                                    .to_string(),
                            ));
                        }
                        if (v - z).abs() > 1e-9 {
                            return Err(err(format!(
                                "helical arc: endpoint Z{} differs from the arc's start Z{}; the converter interpolates XY only",
                                v, z
                            )));
                        }
                    }
                    let (ex, ey) = (gx.unwrap_or(x), gy.unwrap_or(y));
                    let center = if let Some(r) = gr {
                        last_r = Some(r);
                        last_style_ij = false;
                        arc_center(x, y, ex, ey, r, cw).ok_or_else(|| err("R arc: no center fits (zero chord or R below half the chord)".to_string()))?
                    } else if gi.is_some() {
                        last_style_ij = true;
                        let (di, dj) = if abs_ij {
                            (gi.unwrap() - x, gj.unwrap() - y)
                        } else {
                            (gi.unwrap(), gj.unwrap())
                        };
                        last_ij = (di, dj);
                        (x + di, y + dj)
                    } else if last_style_ij || last_r.is_none() {
                        // modal arc repeat: Fanuc reuses the previous center vector,
                        // an omitted endpoint means a full circle back to start
                        (x + last_ij.0, y + last_ij.1)
                    } else {
                        // modal repeat after an R arc: Fanuc repeats the R word
                        arc_center(x, y, ex, ey, last_r.unwrap(), cw).ok_or_else(|| err("modal R arc: no center fits".to_string()))?
                    };
                    let mut l = String::from(if cw { "CWABS" } else { "CCWABS" });
                    axis_word(&mut l, 'X', ex);
                    axis_word(&mut l, 'Y', ey);
                    if let Some(v) = gz {
                        axis_word(&mut l, 'Z', v);
                    }
                    axis_word(&mut l, 'I', center.0);
                    axis_word(&mut l, 'J', center.1);
                    out.push(l);
                    x = ex;
                    y = ey;
                    if let Some(v) = gz {
                        z = v;
                    }
                    cut_seen = true;
                }
                Modal::None if moved => return Err(err("coordinates before any motion command".to_string())),
                _ => {}
            }
        }

        out.extend(aux);

        if program_end {
            break;
        }
    }

    if let Some((t, line)) = pending_tool {
        return Err(format!(
            "Fanuc line {}: T{} was selected but no M6 changed to it, so the selection cannot be preserved",
            line, t as i64
        ));
    }
    if out.is_empty() {
        return Err("Fanuc-format input contains no machining commands.".to_string());
    }
    Ok(out.join("\n"))
}
