//! Stage 1 — the ISEL stream: work position, per-move deltas, and the
//! per-run 2D/3D decision.
//!
//! This is the only module that reads command words. Everything downstream sees
//! points and lines, never commands, so a new ISEL command can only ever need a
//! change here (and in the driver's dispatch in `plan`).
//!
//! Debugging aid: if a run's geometry looks shifted or a segment bridges across
//! a coordinate jump, the fault is here (`ok[]` / `move_deltas`), not in the
//! classifier — print `pos.ok` and the deltas for the offending line.

use super::policy::CornerParams;
use super::TOL_MM;
use crate::convert::parse_coord;
use std::collections::HashMap;

/// Minimum XY step length (mm) with real Z motion for a move to count as
/// simultaneous-XYZ travel. Above the CAM's 0.001 mm coordinate rounding.
const Z_SYNC_MIN: f64 = 0.003;

/// Minimum slope (dz per XY mm) for a step to count as simultaneous-XYZ
/// travel. ~5.7 deg: under it the XY projection already carries the path
/// direction within 6 deg and Z adds nothing the 2D geometry would miss.
const Z_SYNC_RATIO: f64 = 0.1;

/// Minimum simultaneous steps before a run may switch to 3D scan mode. Below
/// it a program is a test fixture or a short ramp, and its individual moves
/// must not flip the geometry of everything around it.
const SCAN_MIN_SYNC: usize = 200;

/// Share of a run's XY-moving steps that must be simultaneous before the run
/// is a scan: `sync * 5 >= xy_moves * 3` (60 %). A contour program has depth
/// jogs at its row ends — a minority — and must stay XY-only.
fn is_scan_run(sync: usize, xy_moves: usize) -> bool {
    sync >= SCAN_MIN_SYNC && sync * 5 >= xy_moves * 3
}

/// Work-position tracking for the analyser: a value per axis plus whether
/// that value still carries work-coordinate meaning. A G53 block leaves the
/// axes it moved outside the work system; switching to another G54-G59.9
/// offset loses every axis (the converter never sees the offset tables that
/// would carry a point from one system to the next). Only an explicit
/// command of the axis re-establishes it, and the analyser never builds
/// geometry out of an invalidated coordinate.
#[derive(Clone, Copy)]
pub(super) struct WorkPos {
    pub xyz: (f64, f64, f64),
    pub ok: [bool; 3],
}

impl WorkPos {
    pub(super) fn new() -> Self {
        WorkPos {
            xyz: (0.0, 0.0, 0.0),
            ok: [true; 3],
        }
    }
    /// MOVEABS/FASTABS semantics: a commanded axis lands at its value and is
    /// known again; an axis without a word is where the machine already was,
    /// known exactly as well as it was before the line.
    pub(super) fn apply(&mut self, cc: &HashMap<char, f64>) {
        if let Some(v) = cc.get(&'X') {
            self.xyz.0 = *v;
            self.ok[0] = true;
        }
        if let Some(v) = cc.get(&'Y') {
            self.xyz.1 = *v;
            self.ok[1] = true;
        }
        if let Some(v) = cc.get(&'Z') {
            self.xyz.2 = *v;
            self.ok[2] = true;
        }
    }
    /// The axes a G53 block moved have left the work system.
    pub(super) fn invalidate(&mut self, cc: &HashMap<char, f64>) {
        if cc.contains_key(&'X') {
            self.ok[0] = false;
        }
        if cc.contains_key(&'Y') {
            self.ok[1] = false;
        }
        if cc.contains_key(&'Z') {
            self.ok[2] = false;
        }
    }
}

/// The deltas of a MOVEABS/FASTABS line measured from `pos` as it was before
/// the move: an axis without a word does not move (delta 0, whatever its
/// value), an axis with a word needs a known start or its travel is
/// unknowable. Returns (xy_step, dz); dz is None when the Z step cannot be
/// measured, and the whole result is None when XY is.
pub(super) fn move_deltas(pos: &WorkPos, cc: &HashMap<char, f64>) -> Option<(f64, Option<f64>)> {
    let dx = match cc.get(&'X') {
        Some(t) => {
            if pos.ok[0] {
                *t - pos.xyz.0
            } else {
                return None;
            }
        }
        None => 0.0,
    };
    let dy = match cc.get(&'Y') {
        Some(t) => {
            if pos.ok[1] {
                *t - pos.xyz.1
            } else {
                return None;
            }
        }
        None => 0.0,
    };
    let dz = match cc.get(&'Z') {
        Some(t) => {
            if pos.ok[2] {
                Some(*t - pos.xyz.2)
            } else {
                None
            }
        }
        None => Some(0.0),
    };
    Some((dx.hypot(dy), dz))
}

/// G54..G59.9 as a value read from a pass-through code ("G54", "G59.1");
/// G53 and everything else give None.
pub(super) fn wcs_of(code: &str) -> Option<f64> {
    match code.strip_prefix("G5") {
        Some(r) => match r.parse::<f64>() {
            Ok(v) if (54.0..=59.9).contains(&(50.0 + v)) => Some(50.0 + v),
            _ => None,
        },
        None => None,
    }
}

/// Stage 2 — detect a simultaneous-XYZ surface scan per machining run, not per
/// file. A run is the MOVEABS stream between the commands that end an
/// operation — rapids, arc commands, spindle commands and every pass-through
/// block (@G43/G49/G53, G54-G59.9, tool changes, M codes, anything
/// unimplemented); a feed change does not end it. A scan step is a sub-window
/// XY step that also carries real Z motion (`xy < window` and `|dz| >
/// max(Z_SYNC_MIN, Z_SYNC_RATIO * xy)`); the run is a scan when at least
/// `SCAN_MIN_SYNC` such steps exist and they are at least 60 % of the run's
/// XY-moving moves. A step whose start axis was lost to a G53 block or an
/// offset switch is neither scan step nor contour move: it cannot be measured,
/// and it is left out of both counts. Contour runs stay XY-only: their rows cut
/// at constant Z (dz = 0), Z moves live in pure-Z dives or shallow ramps, and a
/// depth jog, even a steep one, is a minority against the rows it steps over —
/// so the XY geometry and the goldens are untouched.
///
/// Per-run detection is what keeps the two operations of a mixed program
/// apart: under the old file-wide rule one long scan put an unrelated planar
/// raster into 3D mode (its depth jogs stopped splitting the rows, and the
/// Z reversal of a neighbouring scan could bleed onto contour lines).
///
/// Returns each run's mode keyed by the processed line of its first MOVEABS.
/// A run with fewer than `SCAN_MIN_SYNC` simultaneous steps is absent-means-XY.
pub(super) fn scan_runs(text: &str, p: &CornerParams) -> HashMap<u64, bool> {
    let mut runs: HashMap<u64, bool> = HashMap::new();
    let mut pos = WorkPos::new();
    let mut active_wcs: Option<f64> = None;
    // processed line of the current run's first MOVEABS, 0 = between runs
    let mut key: u64 = 0;
    let (mut sync, mut xy_moves) = (0usize, 0usize);
    let mut processed: u64 = 0;
    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with(';') {
            continue;
        }
        processed += 1;
        if line.starts_with("MOVEABS") {
            if key == 0 {
                key = processed;
            }
            let cc = parse_coord(line, &['X', 'Y', 'Z']);
            if let Some((xy, dz)) = move_deltas(&pos, &cc) {
                if xy > TOL_MM {
                    xy_moves += 1;
                    if xy < p.window_mm
                        && dz.map_or(false, |dz| dz.abs() > Z_SYNC_MIN.max(Z_SYNC_RATIO * xy))
                    {
                        sync += 1;
                    }
                }
            }
            pos.apply(&cc);
            continue;
        }
        if line.starts_with("VEL") {
            continue; // a feed change does not end a run
        }
        // every other command ends the operation these statistics describe
        if key != 0 {
            runs.insert(key, is_scan_run(sync, xy_moves));
            key = 0;
            (sync, xy_moves) = (0, 0);
        }
        if let Some(code) = line.strip_prefix('@') {
            if let Some(rest) = code.strip_prefix("G53") {
                pos.invalidate(&parse_coord(&format!("G53{}", rest), &['X', 'Y', 'Z']));
            } else if let Some(g) = wcs_of(code) {
                if active_wcs.replace(g) != Some(g) {
                    pos.ok = [false; 3];
                }
            }
        } else if line.starts_with("FASTABS") || line.starts_with("CWABS") || line.starts_with("CCWABS") {
            pos.apply(&parse_coord(line, &['X', 'Y', 'Z']));
        }
    }
    if key != 0 {
        runs.insert(key, is_scan_run(sync, xy_moves));
    }
    runs
}
