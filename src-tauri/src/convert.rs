// Literal port of isel_to_gcode_gui.py convert_file() (python lines 497-983).
// That reference file is no longer in the tree: git show 9b1fa1d^:isel_to_gcode_gui.py
// Arithmetic order and format strings are copied as-is: golden tests compare
// bytes against the python reference output.

use std::collections::HashMap;
use std::io::Write;
use std::sync::OnceLock;

pub const SCALE: f64 = 1000.0;
pub const VEL_RATIO: f64 = 16.6667;
pub const ARC_RESOLUTION: f64 = 0.05;
pub const DEFAULT_FEED: f64 = 1000.0;
pub const RAPID_FEED: f64 = 3000.0;
pub const ARC_FIT_MIN_DIAMETER: f64 = 5.0;
pub const ARC_FIT_RADIUS_TOL: f64 = 0.05;
pub const ARC_FIT_MIN_ARC_DEG: f64 = 355.0;
pub const ARC_FIT_MIN_POINTS: usize = 8;
pub const PROGRESS_STEP: u64 = 10000;

fn re(pat: &str) -> &'static regex::Regex {
    static CACHE: OnceLock<HashMap<&'static str, regex::Regex>> = OnceLock::new();
    CACHE
        .get_or_init(|| {
            [
                r"RPM(\d+)",
                r"VEL\s*(\d+(?:\.\d+)?)",
                r"X(-?\d+(?:\.\d+)?)",
                r"Y(-?\d+(?:\.\d+)?)",
                r"Z(-?\d+(?:\.\d+)?)",
                r"I(-?\d+(?:\.\d+)?)",
                r"J(-?\d+(?:\.\d+)?)",
            ]
            .iter()
            .map(|p| (*p, regex::Regex::new(p).unwrap()))
            .collect()
        })
        .get(pat)
        .unwrap_or_else(|| panic!("regex not preloaded: {}", pat))
}

/// python parse_coord(): fast int path, guarded float path, exact-regex fallback.
pub fn parse_coord(text: &str, axes: &[char]) -> HashMap<char, f64> {
    let mut coords: HashMap<char, f64> = HashMap::new();
    for token in text.split_whitespace().skip(1) {
        let axis = token.chars().next().unwrap();
        if !axes.contains(&axis) {
            continue;
        }
        let val = &token[axis.len_utf8()..];
        if val.is_empty() {
            continue;
        }
        // Fast path: plain integer. Python int()/SCALE == this f64 division.
        let neg = val.starts_with('-');
        let body = if neg { &val[1..] } else { val };
        // shortcut: ASCII digits only (python accepts unicode digits); ISEL files are ASCII.
        if !body.is_empty() && body.bytes().all(|b| b.is_ascii_digit()) {
            if let Ok(v) = body.parse::<i64>() {
                coords.entry(axis).or_insert((if neg { -v } else { v }) as f64 / SCALE);
                continue;
            }
        }
        // Guarded float path: must match the original regex -?\d+(?:\.\d+)?
        let bytes = val.as_bytes();
        let digit_start = bytes[0].is_ascii_digit()
            || (neg && bytes.len() > 1 && bytes[1].is_ascii_digit());
        if digit_start && !val.contains('e') && !val.contains('E') && val.matches('.').count() <= 1 {
            if let Ok(v) = val.parse::<f64>() {
                coords.entry(axis).or_insert(v / SCALE);
                continue;
            }
        }
        // Fallback: original per-axis regex on the whole line (first occurrence wins).
        coords.clear();
        for &a in axes {
            let pat = match a {
                'X' => r"X(-?\d+(?:\.\d+)?)",
                'Y' => r"Y(-?\d+(?:\.\d+)?)",
                'Z' => r"Z(-?\d+(?:\.\d+)?)",
                'I' => r"I(-?\d+(?:\.\d+)?)",
                _ => r"J(-?\d+(?:\.\d+)?)",
            };
            if let Some(cap) = re(pat).captures(text) {
                if let Ok(v) = cap[1].parse::<f64>() {
                    coords.insert(a, v / SCALE);
                }
            }
        }
        return coords;
    }
    coords
}

/// Least-squares circle through >=3 points (python fit_circle_to_points).
pub fn fit_circle(pts: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    let n = pts.len();
    if n < 3 {
        return None;
    }
    let (mut sum_x, mut sum_y, mut sum_x2, mut sum_y2, mut sum_xy) = (0f64, 0f64, 0f64, 0f64, 0f64);
    let (mut sum_x3, mut sum_y3, mut sum_xy2, mut sum_x2y) = (0f64, 0f64, 0f64, 0f64);
    for &(x, y) in pts {
        sum_x += x;
        sum_y += y;
        sum_x2 += x * x;
        sum_y2 += y * y;
        sum_xy += x * y;
        sum_x3 += x.powi(3);
        sum_y3 += y.powi(3);
        sum_xy2 += x * y.powi(2);
        sum_x2y += x.powi(2) * y;
    }
    let (a11, a12, a13) = (sum_x2, sum_xy, sum_x);
    let (a21, a22, a23) = (sum_xy, sum_y2, sum_y);
    let (a31, a32, a33) = (sum_x, sum_y, n as f64);
    let b1 = -(sum_x3 + sum_xy2);
    let b2 = -(sum_x2y + sum_y3);
    let b3 = -(sum_x2 + sum_y2);
    let det = a11 * (a22 * a33 - a23 * a32) - a12 * (a21 * a33 - a23 * a31)
        + a13 * (a21 * a32 - a22 * a31);
    if det.abs() < 1e-12 {
        return None;
    }
    let d = (b1 * (a22 * a33 - a23 * a32) - a12 * (b2 * a33 - a23 * b3)
        + a13 * (b2 * a32 - a22 * b3))
        / det;
    let e = (a11 * (b2 * a33 - a23 * b3) - b1 * (a21 * a33 - a23 * a31)
        + a13 * (a21 * b3 - b2 * a31))
        / det;
    let f = (a11 * (a22 * b3 - b2 * a32) - a12 * (a21 * b3 - b2 * a31)
        + b1 * (a21 * a32 - a22 * a31))
        / det;
    let cx = -d / 2.0;
    let cy = -e / 2.0;
    let r2 = cx * cx + cy * cy - f;
    if r2 <= 0.0 {
        return None;
    }
    Some((cx, cy, r2.sqrt()))
}

/// python try_arc_fit(): detects a full circle in a buffered polyline.
pub fn try_arc_fit(buffer: &[(f64, f64, f64)], start: (f64, f64, f64)) -> Option<(f64, f64, f64, bool)> {
    if buffer.len() < ARC_FIT_MIN_POINTS {
        return None;
    }
    let (mut zmin, mut zmax) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in buffer {
        if p.2 < zmin {
            zmin = p.2;
        }
        if p.2 > zmax {
            zmax = p.2;
        }
    }
    if zmax - zmin > 1e-4 {
        return None;
    }
    let mut all_pts: Vec<(f64, f64)> = Vec::with_capacity(buffer.len() + 1);
    all_pts.push((start.0, start.1));
    for p in buffer {
        all_pts.push((p.0, p.1));
    }
    let (cx, cy, radius) = fit_circle(&all_pts)?;
    if radius * 2.0 < ARC_FIT_MIN_DIAMETER {
        return None;
    }
    for &(x, y) in &all_pts {
        if ((x - cx).hypot(y - cy) - radius).abs() > ARC_FIT_RADIUS_TOL {
            return None;
        }
    }
    let angles: Vec<f64> = all_pts.iter().map(|p| (p.1 - cy).atan2(p.0 - cx)).collect();
    let (mut cw_votes, mut ccw_votes) = (0usize, 0usize);
    for i in 1..all_pts.len() - 1 {
        let ax = all_pts[i].0 - all_pts[i - 1].0;
        let ay = all_pts[i].1 - all_pts[i - 1].1;
        let bx = all_pts[i + 1].0 - all_pts[i].0;
        let by = all_pts[i + 1].1 - all_pts[i].1;
        let cross = ax * by - ay * bx;
        if cross < 0.0 {
            cw_votes += 1;
        } else {
            ccw_votes += 1;
        }
    }
    let cw = cw_votes > ccw_votes;
    let mut total_angle = 0f64;
    for i in 1..angles.len() {
        let mut da = angles[i] - angles[i - 1];
        while da > std::f64::consts::PI {
            da -= 2.0 * std::f64::consts::PI;
        }
        while da < -std::f64::consts::PI {
            da += 2.0 * std::f64::consts::PI;
        }
        if cw {
            if da > 0.0 {
                da -= 2.0 * std::f64::consts::PI;
            }
        } else if da < 0.0 {
            da += 2.0 * std::f64::consts::PI;
        }
        total_angle += da.abs();
    }
    if total_angle.to_degrees() < ARC_FIT_MIN_ARC_DEG {
        return None;
    }
    Some((cx, cy, radius, cw))
}

#[derive(Clone, Copy, Default)]
pub struct Pos {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

pub struct Conv {
    use_arc: bool,
    line_no: u32,
    total_time_min: f64,
    current_feed: Option<f64>,
    pending_spindle: Option<String>,
    last_pos: Pos,
    /// Buffered MOVEABS run: each point carries the axes its source line
    /// commanded, so the emitter can tell "value changed" from "value was
    /// re-established after a coordinate-state gap".
    buffer: Vec<(Pos, [bool; 3])>,
    buffer_start: Option<Pos>,
    arc_fit_converted: u32,
    arc_fit_skipped: u32,
    /// Some(..) only when corner feed reduction is on: the per-line feed
    /// factors and the points to insert for a deceleration zone. None keeps
    /// every code path on the original feed and the original line sequence.
    corner: Option<crate::corner::CornerPlan>,
    /// Feed value last written to the file (as printed), so a reduced feed is
    /// restored with one F line and never re-issued unchanged.
    active_f: Option<String>,
    /// Per-axis work-position validity: a G53 machine-coordinate move leaves
    /// the work value of every axis it moved unknowable, and so does
    /// activating a different G54-G59.9 offset (the offset table is outside
    /// the converter). A move may be timed only when the start of every axis
    /// its words name is known; an arc needs XY plus the named Z.
    unknown_x: bool,
    unknown_y: bool,
    unknown_z: bool,
    /// The axes whose start was unknowable when the buffered MOVEABS run
    /// (arc mode) opened, snapshotted before its opening line re-established
    /// the axes it commanded: a segment that moves an axis whose start it is
    /// covers an unknowable distance, and a full-circle fit must not read a
    /// stale start as one of its points.
    buffer_unknown_axes: [bool; 3],
    /// The last G54-G59.9 seen in the stream; restating it changes nothing.
    active_wcs: Option<f64>,
}

impl Conv {
    fn new(use_arc: bool) -> Self {
        Conv {
            use_arc,
            line_no: 1,
            total_time_min: 0.0,
            current_feed: None,
            pending_spindle: None,
            last_pos: Pos::default(),
            buffer: vec![],
            buffer_start: None,
            arc_fit_converted: 0,
            arc_fit_skipped: 0,
            corner: None,
            active_f: None,
            unknown_x: false,
            unknown_y: false,
            unknown_z: false,
            buffer_unknown_axes: [false, false, false],
            active_wcs: None,
        }
    }

    fn nline(&mut self) -> String {
        let s = format!("N{:05} ", self.line_no);
        self.line_no += 1;
        s
    }

    fn feed(&self) -> f64 {
        self.current_feed.unwrap_or(0.0)
    }

    /// Write the feed a corner wants onto a block, but only when the machine is
    /// not already running it; returns the feed the machine will actually use.
    /// 1.0 restores the VEL feed, so a reduced value never leaks past the
    /// corner's influence region. An unreduced block keeps the exact feed: with
    /// no corner at all, corner mode reports the original converter's time.
    fn corner_feed(&mut self, cmd: &mut String, feed: f64, f: f64) -> f64 {
        let txt = if f < 1.0 {
            format!("{:.0}", feed * f)
        } else {
            format!("{:.0}", feed)
        };
        if self.active_f.as_deref() != Some(txt.as_str()) {
            cmd.push_str(&format!(" F{}", txt));
            self.active_f = Some(txt.clone());
        }
        if f < 1.0 {
            txt.parse().unwrap_or(feed)
        } else {
            feed
        }
    }

    fn flush_spindle(&mut self) -> Vec<String> {
        match self.pending_spindle.take() {
            Some(sp) => vec![self.nline() + &sp],
            None => vec![],
        }
    }

    fn ensure_default_feed(&mut self, log: &mut dyn FnMut(&str)) -> Vec<String> {
        if self.current_feed.is_none() {
            self.current_feed = Some(DEFAULT_FEED);
            let line = self.nline() + &format!("F{:.0}", DEFAULT_FEED);
            self.active_f = Some(format!("{:.0}", DEFAULT_FEED));
            log("Warning: No VEL found, using default F1000");
            return vec![line];
        }
        vec![]
    }

    /// python arc_to_g2g3(): single G2/G3 with R (negative R for spans > 180 deg).
    fn arc_to_g2g3(&mut self, start: Pos, end: Pos, center: Pos, cw: bool) -> Vec<String> {
        let (cx, cy) = (center.x, center.y);
        let r = (start.x - cx).hypot(start.y - cy);
        // R-format G2/G3 cannot represent a full circle (identical start/end).
        // Split it into two exact semicircles so controllers receive valid arcs.
        if (end.x - start.x).hypot(end.y - start.y) < 1e-9 && r > 1e-9 {
            let mid = Pos {
                x: 2.0 * cx - start.x,
                y: 2.0 * cy - start.y,
                z: start.z,
            };
            let mut lines = self.arc_to_g2g3(start, mid, center, cw);
            lines.extend(self.arc_to_g2g3(mid, end, center, cw));
            return lines;
        }
        let a0 = (start.y - cy).atan2(start.x - cx);
        let mut a1 = (end.y - cy).atan2(end.x - cx);
        if cw {
            if a1 >= a0 {
                a1 -= 2.0 * std::f64::consts::PI;
            }
        } else if a1 <= a0 {
            a1 += 2.0 * std::f64::consts::PI;
        }
        let span = (a1 - a0).abs();
        let arc_len = span * r;
        let feed = self.feed();
        if feed != 0.0 {
            self.total_time_min += arc_len / feed;
        }
        let r_signed = if span <= std::f64::consts::PI { r } else { -r };
        let code = if cw { "G2" } else { "G3" };
        let f_str = if feed != 0.0 { format!(" F{:.0}", feed) } else { String::new() };
        vec![self.nline()
            + &format!(
                "{} X{:.3} Y{:.3} R{:.3}{}",
                code, end.x, end.y, r_signed, f_str
            )]
    }

    /// python fitted_arc_to_g2g3(): full circle as two semicircles.
    /// Reached from flush_moveabs_buffer when a buffered run closes a circle.
    fn fitted_arc_to_g2g3(
        &mut self,
        start: Pos,
        end: Pos,
        cx: f64,
        cy: f64,
        radius: f64,
        cw: bool,
    ) -> Vec<String> {
        let feed = self.feed();
        if feed != 0.0 {
            self.total_time_min += 2.0 * std::f64::consts::PI * radius / feed;
        }
        let a_start = (start.y - cy).atan2(start.x - cx);
        let a_mid = a_start + std::f64::consts::PI;
        let mx = cx + radius * a_mid.cos();
        let my = cy + radius * a_mid.sin();
        let chord = (mx - start.x).hypot(my - start.y);
        let r1 = chord / 2.0 + 0.001;
        let code = if cw { "G2" } else { "G3" };
        let f_str = if feed != 0.0 { format!(" F{:.0}", feed) } else { String::new() };
        let _ = end;
        vec![
            self.nline() + &format!("{} X{:.3} Y{:.3} R{:.3}{}", code, mx, my, r1, f_str),
            self.nline()
                + &format!(
                    "{} X{:.3} Y{:.3} R{:.3}{}",
                    code, start.x, start.y, r1, f_str
                ),
        ]
    }

    /// python linearize_arc_pure(): polyline at ARC_RESOLUTION mm steps.
    /// `factor` is the corner plan's factor for this arc's input line (1.0 when
    /// reduction is off): the whole polyline runs at that feed, and the F word is
    /// printed on its first line only — an arc must not change feed step by step,
    /// and its lines carry no F of their own in the original output.
    /// `z_known` = false after a Z-only machine move under G53: the work value
    /// of the arc's height is unknowable, so the polyline carries no Z words
    /// and the machine holds its own current height, exactly as the source
    /// program's modal Z did.
    fn linearize_arc(
        &mut self,
        start: Pos,
        end: Pos,
        center: Pos,
        cw: bool,
        factor: f64,
        z_known: bool,
    ) -> Vec<String> {
        let (cx, cy) = (center.x, center.y);
        let z = start.z;
        let r = (start.x - cx).hypot(start.y - cy);
        let a0 = (start.y - cy).atan2(start.x - cx);
        let mut a1 = (end.y - cy).atan2(end.x - cx);
        if cw {
            if a1 >= a0 {
                a1 -= 2.0 * std::f64::consts::PI;
            }
        } else if a1 <= a0 {
            a1 += 2.0 * std::f64::consts::PI;
        }
        let arc_len = (a1 - a0).abs() * r;
        let steps = ((arc_len / ARC_RESOLUTION) as i64).max(1);
        let da = (a1 - a0) / steps as f64;
        let base = self.feed();
        // The machine runs the printed value, so both the F word and the time
        // estimate use the same rounded feed.
        let mut eff = base;
        let mut f_word = String::new();
        if self.corner.is_some() && base != 0.0 {
            let txt = format!("{:.0}", base * factor);
            if self.active_f.as_deref() != Some(txt.as_str()) {
                f_word = format!(" F{}", txt);
                self.active_f = Some(txt.clone());
            }
            eff = txt.parse().unwrap_or(base);
        }
        let mut lines = Vec::with_capacity(steps as usize + 1);
        let (mut px, mut py) = (start.x, start.y);
        for i in 1..=steps {
            let a = a0 + da * i as f64;
            let tx = cx + r * a.cos();
            let ty = cy + r * a.sin();
            let mut code = if z_known {
                format!("G1 X{:.3} Y{:.3} Z{:.3}", tx, ty, z)
            } else {
                format!("G1 X{:.3} Y{:.3}", tx, ty)
            };
            if i == 1 {
                code.push_str(&f_word);
            }
            lines.push(self.nline() + &code);
            if base != 0.0 {
                self.total_time_min += (tx - px).hypot(ty - py) / eff;
            }
            px = tx;
            py = ty;
        }
        if (end.x - px).abs() > 0.001 || (end.y - py).abs() > 0.001 {
            let mut code = if z_known {
                format!("G1 X{:.3} Y{:.3} Z{:.3}", end.x, end.y, end.z)
            } else {
                format!("G1 X{:.3} Y{:.3}", end.x, end.y)
            };
            if steps == 0 {
                code.push_str(&f_word);
            }
            lines.push(self.nline() + &code);
            if base != 0.0 {
                self.total_time_min += (end.x - px).hypot(end.y - py) / eff;
            }
        }
        lines
    }

    /// python emit_g1_buffer(): one G1 per point, only CHANGED axes printed.
    /// `start_unknown` = the axes whose work value was unknowable when the run
    /// opened (G53 / offset change). An axis re-established by a buffered
    /// point is printed even when its number equals the stale value — after a
    /// machine-coordinate move an equal value says nothing about where the
    /// machine is — and a segment that moves an axis whose start is unknown
    /// covers an unknowable distance: only fully measurable segments enter the
    /// time estimate.
    fn emit_g1_buffer(&mut self, buffer: &[(Pos, [bool; 3])], start: Pos, start_unknown: [bool; 3]) -> Vec<String> {
        let mut lines = vec![];
        let mut known = [!start_unknown[0], !start_unknown[1], !start_unknown[2]];
        let feed = self.feed();
        let mut prev = [start.x, start.y, start.z];
        for (pt, cm) in buffer {
            let mut cmd = String::from("G1");
            let (mut commanded, mut measurable, mut d2) = (false, true, 0.0f64);
            for (k, (target, word)) in [(pt.x, 'X'), (pt.y, 'Y'), (pt.z, 'Z')].iter().enumerate() {
                let delta = target - prev[k];
                if delta.abs() > 1e-6 || (cm[k] && !known[k]) {
                    cmd.push_str(&format!(" {}{:.3}", word, *target));
                }
                if cm[k] {
                    commanded = true;
                    d2 += delta * delta;
                    if !known[k] {
                        measurable = false;
                    }
                    known[k] = true;
                }
            }
            if cmd != "G1" {
                lines.push(self.nline() + &cmd);
                if feed != 0.0 && commanded && measurable {
                    self.total_time_min += d2.sqrt() / feed;
                }
            }
            prev = [pt.x, pt.y, pt.z];
        }
        lines
    }

    /// python flush_moveabs_buffer(). Full-circle fit is live here: the MOVEABS
    /// branch no longer flushes at its top, so a run can reach ARC_FIT_MIN_POINTS
    /// points and try_arc_fit turns closed circles into two semicircles in arcs mode.
    fn flush_moveabs_buffer(&mut self, log: &mut dyn FnMut(&str)) -> Vec<String> {
        if self.buffer.is_empty() {
            return vec![];
        }
        let start_unknown = std::mem::take(&mut self.buffer_unknown_axes);
        // A run that opened with any axis unknown has no trustworthy circle to
        // fit: the stale start would be pulled into the point set.
        if self.use_arc && !start_unknown.iter().any(|u| *u) && self.buffer.len() >= ARC_FIT_MIN_POINTS {
            let pts: Vec<(f64, f64, f64)> = self.buffer.iter().map(|(p, _)| (p.x, p.y, p.z)).collect();
            let start = self.buffer_start.unwrap_or_default();
            if let Some((cx, cy, radius, cw)) = try_arc_fit(&pts, (start.x, start.y, start.z)) {
                let last = self.buffer.last().unwrap().0;
                let lines = self.fitted_arc_to_g2g3(start, last, cx, cy, radius, cw);
                self.last_pos = last;
                self.arc_fit_converted += 1;
                log(&format!(
                    "  Arc fit: full circle \u{f8}{:.2}mm \u{2192} {} R{:.3} (two semicircles)",
                    radius * 2.0,
                    if cw { "G2" } else { "G3" },
                    radius
                ));
                self.buffer.clear();
                return lines;
            }
        }
        let start = self.buffer_start.unwrap_or_default();
        let buffer = std::mem::take(&mut self.buffer);
        let lines = self.emit_g1_buffer(&buffer, start, start_unknown);
        if let Some(last) = buffer.last() {
            self.last_pos = last.0;
        }
        if self.use_arc && buffer.len() >= ARC_FIT_MIN_POINTS {
            self.arc_fit_skipped += 1;
        }
        self.buffer.clear();
        lines
    }
}

pub fn convert_file(
    in_path: &str,
    out_path: &str,
    use_arc: bool,
    corner: Option<&crate::corner::CornerParams>,
    log: &mut dyn FnMut(&str),
    progress: &mut Option<Box<dyn FnMut(f64, &str)>>,
) -> Result<f64, String> {
    convert_file_with_ratio(in_path, out_path, use_arc, corner, None, log, progress)
}

/// The same conversion with the VEL->F divisor overridden by the Variables
/// page. A non-finite or out-of-range value warns and falls back to `VEL_RATIO`,
/// so the CLI (which passes `None`) and the golden files are unaffected.
pub fn convert_file_with_ratio(
    in_path: &str,
    out_path: &str,
    use_arc: bool,
    corner: Option<&crate::corner::CornerParams>,
    vel_ratio: Option<f64>,
    log: &mut dyn FnMut(&str),
    progress: &mut Option<Box<dyn FnMut(f64, &str)>>,
) -> Result<f64, String> {
    let ratio = match vel_ratio {
        None => VEL_RATIO,
        Some(r) if r.is_finite() && (0.01..=1_000_000.0).contains(&r) => r,
        Some(r) => {
            log(&format!("Warning: VEL ratio {r} is unusable, using {:.4}", VEL_RATIO));
            VEL_RATIO
        }
    };
    let bytes = match std::fs::read(in_path) {
        Ok(b) => b,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            return Err(format!("Input file not found: {}", in_path));
        }
        Err(e) => return Err(format!("Error reading input file: {}", e)),
    };
    // python reads with errors="replace"; lossy bytes cannot form an ASCII
    // command token, so parse behaviour is identical.
    let text = String::from_utf8_lossy(&bytes).into_owned();
    // Fanuc-dialect input (e.g. a SolidWorks CAM export): rewritten into ISEL
    // commands here so the loop below never sees a G-code line. ISEL input
    // (any file with an engine command word) is untouched.
    let text = if crate::fanuc::looks_like_fanuc(&text) {
        let rewritten = crate::fanuc::rewrite_to_isel_with_ratio(&text, ratio)?;
        log("Fanuc-format input: rewritten to ISEL commands");
        rewritten
    } else {
        text
    };
    let total_lines = text
        .lines()
        .filter(|l| {
            let t = l.trim();
            !t.is_empty() && !t.starts_with(';')
        })
        .count() as u64;
    if total_lines == 0 {
        return Err("Input file contains no processable commands.".to_string());
    }
    if let Some(p) = progress {
        p(0.0, "Reading file\u{2026}");
    }

    // Corner feed reduction needs the whole XY toolpath before the first G-code
    // line is written, so it is planned here. Off (None) => nothing below changes.
    // G2/G3 mode is excluded: arc fitting consumes points and rewrites motion,
    // so the G1 corner geometry would no longer describe the emitted path.
    let plan = if corner.is_some() && use_arc {
        log("Corner feed reduction: not applied in G2/G3 arc mode (G1 only)");
        None
    } else if let Some(cp) = corner {
        if let Some(p) = progress {
            p(0.0, "Analyzing corner geometry\u{2026}");
        }
        let plan = crate::corner::analyze_with(&text, cp);
        log(&format!(
            "Corner feed reduction: {} corner(s), {} curved section(s), {} movement(s) at reduced feed",
            plan.corners,
            plan.arcs,
            plan.factors.len()
        ));
        if plan.scan3d {
            log("3D surface-scan mode: turns are measured on the XYZ path, not the XY projection");
        }
        Some(plan)
    } else {
        None
    };

    let file = std::fs::File::create(out_path)
        .map_err(|e| format!("Cannot open output file for writing: {}", e))?;
    // python writes text mode on Windows => CRLF; goldens pin that.
    let mut out = std::io::BufWriter::with_capacity(256 * 1024, file);
    let mut emit = |lines: Vec<String>| -> std::io::Result<()> {
        for l in lines {
            out.write_all(l.as_bytes())?;
            out.write_all(b"\r\n")?;
        }
        Ok(())
    };

    let mut c = Conv::new(use_arc);
    c.corner = plan;
    let mut header = vec![];
    for kw in ["G21", "G17", "G40", "G49", "G90", "G94"] {
        header.push(c.nline() + kw);
    }
    if let Err(e) = emit(header) {
        return Err(format!("Cannot open output file for writing: {}", e));
    }

    let mut processed: u64 = 0;
    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with(';') {
            continue;
        }
        processed += 1;
        if let Some(p) = progress {
            if processed % PROGRESS_STEP == 0 || processed == total_lines {
                let pct = (processed as f64 / total_lines as f64) * 95.0;
                p(pct, &format!("Processing line {}/{}", processed, total_lines));
            }
        }

        let mut batch: Vec<String> = vec![];
        if line.starts_with("SPINDLE CW") || line.starts_with("SPINDLE CCW") {
            batch.extend(c.flush_moveabs_buffer(log));
            // M03/M04 carry the direction the source programmed: dropping it
            // would reverse a left-hand cutter or a tapping direction.
            let ccw = line.starts_with("SPINDLE CCW");
            let dir = if ccw { "M04" } else { "M03" };
            let note = if ccw { " (CCW)" } else { "" };
            match re(r"RPM(\d+)").captures(line) {
                Some(cap) => {
                    let rpm = &cap[1];
                    if c.pending_spindle.is_none() {
                        c.pending_spindle = Some(format!("S{} {}", rpm, dir));
                        log(&format!("Spindle: {} RPM{} (deferred until first Z retract)", rpm, note));
                    } else {
                        batch.push(c.nline() + &format!("S{} {}", rpm, dir));
                        log(&format!("Spindle: {} RPM{}", rpm, note));
                    }
                }
                None => log(&format!("Warning: Could not parse RPM from: {}", line)),
            }
        } else if line.starts_with("SPINDLE STOP") {
            batch.extend(c.flush_moveabs_buffer(log));
            batch.extend(c.flush_spindle());
            batch.push(c.nline() + "M05");
            log("Spindle: stop");
        } else if let Some(code) = line.strip_prefix('@') {
            // A hand-written G/M command the ISEL stream cannot carry, written
            // with an N number, in source order, exactly as programmed. The
            // Fanuc adapter no longer produces these: it drops that category
            // (G43/G49, G53, G54-G59.9, Tn M06, M00/M01, M07-M09, M32/M64/M65)
            // because the ISEL conversion never emits them either.
            batch.extend(c.flush_moveabs_buffer(log));
            // The first spindle start is deliberately held back to the first Z
            // retract; a tool change or a program stop must not jump ahead of it.
            if code.starts_with('T') || code.starts_with("M00") || code.starts_with("M01") {
                batch.extend(c.flush_spindle());
            }
            if let Some(rest) = code.strip_prefix("G53") {
                // Only the axes this block moved leave the work system; the
                // rest of the position keeps its meaning.
                let cc = parse_coord(&format!("G53{}", rest), &['X', 'Y', 'Z']);
                if cc.contains_key(&'X') {
                    c.unknown_x = true;
                }
                if cc.contains_key(&'Y') {
                    c.unknown_y = true;
                }
                if cc.contains_key(&'Z') {
                    c.unknown_z = true;
                }
                log(&format!(
                    "Warning: machine-coordinate move [G53{}]: its travel is not in the time estimate, and neither is the move that starts from it",
                    rest
                ));
            } else if let Some(g) = code
                .strip_prefix("G5")
                .and_then(|r| r.parse::<f64>().ok())
                .map(|v| 50.0 + v)
                .filter(|g| (54.0..=59.9).contains(g))
            {
                // A different active offset relocates the physical point in
                // work coordinates; without the offset table no axis is known.
                // Restating the active offset changes nothing.
                if c.active_wcs.replace(g) != Some(g) {
                    c.unknown_x = true;
                    c.unknown_y = true;
                    c.unknown_z = true;
                }
            }
            batch.push(c.nline() + code);
        } else if line.starts_with("FASTABS") {
            batch.extend(c.flush_moveabs_buffer(log));
            let cc = parse_coord(line, &['X', 'Y', 'Z']);
            let (mut lx, mut ly, mut lz) = (c.last_pos.x, c.last_pos.y, c.last_pos.z);
            if let Some(v) = cc.get(&'X') {
                lx = *v;
            }
            if let Some(v) = cc.get(&'Y') {
                ly = *v;
            }
            if let Some(v) = cc.get(&'Z') {
                lz = *v;
            }
            let mut cmd = String::from("G0");
            if cc.contains_key(&'X') {
                cmd.push_str(&format!(" X{:.3}", lx));
            }
            if cc.contains_key(&'Y') {
                cmd.push_str(&format!(" Y{:.3}", ly));
            }
            if cc.contains_key(&'Z') {
                cmd.push_str(&format!(" Z{:.3}", lz));
            }
            batch.push(c.nline() + &cmd);
            // First Z move is the safe retract: spindle starts only after it.
            if cc.contains_key(&'Z') {
                batch.extend(c.flush_spindle());
            }
            let d = ((lx - c.last_pos.x).powi(2) + (ly - c.last_pos.y).powi(2)
                + (lz - c.last_pos.z).powi(2))
            .sqrt();
            // An axis this line commands but whose start is a machine point
            // has no measurable travel, so the whole move stays out of the
            // estimate; axes it does not command are unchanged and cost
            // nothing either way. The commanded values become known again.
            let measurable = !(cc.contains_key(&'X') && c.unknown_x)
                && !(cc.contains_key(&'Y') && c.unknown_y)
                && !(cc.contains_key(&'Z') && c.unknown_z);
            if cc.contains_key(&'X') {
                c.unknown_x = false;
            }
            if cc.contains_key(&'Y') {
                c.unknown_y = false;
            }
            if cc.contains_key(&'Z') {
                c.unknown_z = false;
            }
            if d > 0.0 && measurable {
                c.total_time_min += d / RAPID_FEED;
            }
            c.last_pos = Pos { x: lx, y: ly, z: lz };
        } else if line.starts_with("MOVEABS") {
            // No buffer flush here: a run of MOVEABS must stay buffered so the
            // full-circle fit can see >=8 points (python line 876 equivalent).
            // The non-buffered path flushes in its else branch.
            batch.extend(c.flush_spindle());
            let cc = parse_coord(line, &['X', 'Y', 'Z']);
            batch.extend(c.ensure_default_feed(log));
            // Same rule as the rapid branch: a commanded axis with an unknown
            // start has no measurable travel; everything else is unchanged.
            let measurable = !(cc.contains_key(&'X') && c.unknown_x)
                && !(cc.contains_key(&'Y') && c.unknown_y)
                && !(cc.contains_key(&'Z') && c.unknown_z);
            // snapshot BEFORE the commanded axes are cleared: the buffered
            // run's start is this line's predecessor, where these axes were
            // still unknown.
            let unknown_at_open = [c.unknown_x, c.unknown_y, c.unknown_z];
            if cc.contains_key(&'X') {
                c.unknown_x = false;
            }
            if cc.contains_key(&'Y') {
                c.unknown_y = false;
            }
            if cc.contains_key(&'Z') {
                c.unknown_z = false;
            }
            let mut target = c.last_pos;
            if let Some(v) = cc.get(&'X') {
                target.x = *v;
            }
            if let Some(v) = cc.get(&'Y') {
                target.y = *v;
            }
            if let Some(v) = cc.get(&'Z') {
                target.z = *v;
            }
            let has_xy = cc.contains_key(&'X') || cc.contains_key(&'Y');
            if c.use_arc && has_xy {
                if c.buffer.is_empty() {
                    c.buffer_start = Some(c.last_pos);
                    c.buffer_unknown_axes = unknown_at_open;
                }
                c.buffer.push((
                    target,
                    [
                        cc.contains_key(&'X'),
                        cc.contains_key(&'Y'),
                        cc.contains_key(&'Z'),
                    ],
                ));
                c.last_pos = target;
            } else {
                // python: a non-XY MOVEABS in arc mode ends the buffered run first
                if c.use_arc {
                    batch.extend(c.flush_moveabs_buffer(log));
                }
                // Direct G1: axes PRESENT on the line are printed even if unchanged.
                let feed = c.feed();
                let mut from = c.last_pos;
                // A feed can only change at a block boundary, so a corner whose
                // neighbour is longer than the deceleration zone has a point
                // inserted on that neighbour: the block ending there carries the
                // zone's feed and the rest of the segment keeps full speed. The
                // point lies on the segment, so no coordinate of the path moves.
                let inserts = c.corner.as_ref().and_then(|p| p.inserts.get(&processed)).cloned();
                if let Some(list) = inserts {
                    for i in list {
                        let mut icmd = String::from("G1");
                        if cc.contains_key(&'X') {
                            icmd.push_str(&format!(" X{:.3}", i.p.0));
                        }
                        if cc.contains_key(&'Y') {
                            icmd.push_str(&format!(" Y{:.3}", i.p.1));
                        }
                        if cc.contains_key(&'Z') {
                            icmd.push_str(&format!(" Z{:.3}", i.p.2));
                        }
                        let ief = c.corner_feed(&mut icmd, feed, i.f);
                        batch.push(c.nline() + &icmd);
                        let di = ((i.p.0 - from.x).powi(2)
                            + (i.p.1 - from.y).powi(2)
                            + (i.p.2 - from.z).powi(2))
                        .sqrt();
                        if feed != 0.0 && measurable {
                            c.total_time_min += di / ief;
                        }
                        from = Pos { x: i.p.0, y: i.p.1, z: i.p.2 };
                    }
                }
                let mut cmd = String::from("G1");
                if cc.contains_key(&'X') {
                    cmd.push_str(&format!(" X{:.3}", target.x));
                }
                if cc.contains_key(&'Y') {
                    cmd.push_str(&format!(" Y{:.3}", target.y));
                }
                if cc.contains_key(&'Z') {
                    cmd.push_str(&format!(" Z{:.3}", target.z));
                }
                let d = ((target.x - from.x).powi(2)
                    + (target.y - from.y).powi(2)
                    + (target.z - from.z).powi(2))
                .sqrt();
                // Corner mode: this movement may run at a reduced feed. F is written
                // only when the commanded value changes, so straight runs and
                // restored sections carry no extra F commands. Coordinates are
                // untouched — the factor only scales the feed.
                let mut eff = feed;
                if c.corner.is_some() {
                    // A move that only changes Z is never reduced: the geometry is
                    // XY, and the time here is 3D, so a plunge would otherwise run
                    // at a corner feed that belongs to the surrounding path.
                    let xy_moved = (target.x - from.x).abs() > 1e-9
                        || (target.y - from.y).abs() > 1e-9;
                    let f = if xy_moved {
                        c.corner
                            .as_ref()
                            .and_then(|p| p.factors.get(&processed))
                            .copied()
                            .unwrap_or(1.0)
                    } else {
                        1.0
                    };
                    if d > 0.0 {
                        eff = c.corner_feed(&mut cmd, feed, f);
                    }
                }
                batch.push(c.nline() + &cmd);
                if feed != 0.0 && measurable {
                    c.total_time_min += d / eff;
                }
                c.last_pos = target;
            }
        } else if line.starts_with("VEL") {
            batch.extend(c.flush_moveabs_buffer(log));
            batch.extend(c.flush_spindle());
            match re(r"VEL\s*(\d+(?:\.\d+)?)").captures(line) {
                Some(cap) => {
                    let f = cap[1].parse::<f64>().unwrap_or(0.0) / ratio;
                    c.current_feed = Some(f);
                    c.active_f = Some(format!("{:.0}", f));
                    batch.push(c.nline() + &format!("F{:.0}", f));
                    log(&format!("Feed: F{:.0}", f));
                }
                None => log(&format!("Warning: Could not parse VEL from: {}", line)),
            }
        } else if line.starts_with("CWABS") || line.starts_with("CCWABS") {
            batch.extend(c.flush_moveabs_buffer(log));
            batch.extend(c.flush_spindle());
            let cw = line.starts_with("CWABS");
            batch.extend(c.ensure_default_feed(log));
            let cc = parse_coord(line, &['X', 'Y', 'Z']);
            let ij = parse_coord(line, &['I', 'J']);
            // The arc's geometry (radius from start to centre, R solve) reads
            // the start point: a machine-coordinate move or offset change that
            // left XY unknowable must not be papered over with the stale
            // position. The Fanuc adapter rejects this upstream; only
            // hand-written @ streams can reach here.
            if c.unknown_x || c.unknown_y {
                return Err(format!(
                    "Arc on input line {} cannot be placed: the work start position is unknown after a machine-coordinate move or work-offset change [{}]",
                    processed, line
                ));
            }
            if cc.contains_key(&'Z') && c.unknown_z {
                return Err(format!(
                    "Arc on input line {} cannot be placed: its Z cannot be checked against the unknown start height [{}]",
                    processed, line
                ));
            }
            let mut end = c.last_pos;
            if let Some(v) = cc.get(&'X') {
                end.x = *v;
            }
            if let Some(v) = cc.get(&'Y') {
                end.y = *v;
            }
            // ISEL NCP circle interpolation is planar: the isel RemoteWin manual
            // (§3.3/3.4) runs CWABS/CCWABS "in the active interpolation plane"
            // (the converter always emits G17/XY), helical motion has no NCP
            // command at all, and no real program ever put a Z on an arc (0 of
            // 103 arcs across the fixtures). A Z that differs from the current
            // height is therefore unsupported input: skip the arc loudly rather
            // than guess between a helix and a silently dropped height change.
            // Z equal to the current height is the manual's own example form and
            // produces byte-identical output to omitting it.
            let z_change = cc.get(&'Z').is_some() && cc[&'Z'] != c.last_pos.z;
            if let Some(v) = cc.get(&'Z') {
                end.z = *v;
            }
            let center = Pos {
                x: ij.get(&'I').copied().unwrap_or(0.0),
                y: ij.get(&'J').copied().unwrap_or(0.0),
                z: 0.0,
            };
            let r_check = (c.last_pos.x - center.x).hypot(c.last_pos.y - center.y);
            if r_check < 1e-6 {
                log(&format!("Warning: zero-radius arc skipped on line [{}]", line));
            } else if z_change {
                log(&format!(
                    "Warning: arc with Z change skipped on line [{}]: circle interpolation is planar",
                    line
                ));
            } else {
                if c.use_arc {
                    batch.extend(c.arc_to_g2g3(c.last_pos, end, center, cw));
                } else {
                    // One factor for the whole arc: a tight rounded U-turn slows
                    // down, a broad one keeps speed. 1.0 also restores the base
                    // feed if a corner left a reduced value in force.
                    let f = c
                        .corner
                        .as_ref()
                        .map(|p| p.factors.get(&processed).copied().unwrap_or(1.0))
                        .unwrap_or(1.0);
                    batch.extend(c.linearize_arc(c.last_pos, end, center, cw, f, !c.unknown_z));
                }
                c.last_pos = end;
                // The endpoint is a work-coordinate command: XY is placed
                // again; Z only when the block carried a Z word (it must have
                // been known, or the arc was rejected above).
                c.unknown_x = false;
                c.unknown_y = false;
                if cc.contains_key(&'Z') {
                    c.unknown_z = false;
                }
            }
        }

        if let Err(e) = emit(batch) {
            return Err(format!("Cannot open output file for writing: {}", e));
        }
    }

    let mut tail = c.flush_moveabs_buffer(log);
    tail.extend(c.flush_spindle());
    tail.push(c.nline() + "M05");
    tail.push(c.nline() + "M30");
    if let Err(e) = emit(tail) {
        return Err(format!("Cannot open output file for writing: {}", e));
    }
    if let Err(e) = out.flush() {
        return Err(format!("Cannot open output file for writing: {}", e));
    }
    if let Some(p) = progress {
        p(100.0, "Complete!");
    }
    if c.use_arc && (c.arc_fit_converted > 0 || c.arc_fit_skipped > 0) {
        log(&format!(
            "Arc fitting summary: {} circle(s) converted to G2/G3, {} segment group(s) left as G1",
            c.arc_fit_converted, c.arc_fit_skipped
        ));
    }
    Ok(c.total_time_min)
}
