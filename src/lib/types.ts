// Mirrors the serde shapes in src-tauri/src (field names identical on purpose:
// Rust is the single source, these types only describe the wire).

export type Mt = "rapid" | "cut" | "slow" | "arc";

export interface Camera {
  ox: number;
  oy: number;
  scale: number;
}

// commands::GcodeSummary — the stats bar's data only; geometry crosses as
// binary payload (see glpayload.ts), never as JSON.
export interface Bounds {
  min_x: number;
  max_x: number;
  min_y: number;
  max_y: number;
}

export interface GcodeSummary {
  counts: { rapid: number; cut: number; arc: number };
  bounds: Bounds;
}

// commands::preview_view request; view mirrors preview.rs ViewDir (degrees).
export interface ViewDir {
  yaw_deg: number;
  tilt_deg: number;
}

// commands::preview_fit request; the answer is the fitted Camera.
export interface FitReq {
  path: string;
  width: number;
  height: number;
  view: ViewDir;
}

// convert worker events (src-tauri/src/commands.rs)
export interface LogMsg {
  line: string;
}
export interface ProgressMsg {
  percent: number;
  text: string;
}
export interface DoneMsg {
  minutes: number;
  output: string;
}
export interface FailedMsg {
  error: string;
}

// Corner feed reduction policy — mirrors CornerParams in src-tauri/src/corner.rs
// (camelCase via serde rename). get_corner_defaults supplies the numbers; this
// file must not copy them, or the two copies would drift.
export interface CornerParams {
  windowMm: number;
  minTurnDeg: number;
  spikeRatio: number;
  rampMaxSegMm: number;
  decelZoneMm: number;
  rampMix: number;
  arcFullRadiusMm: number;
  profile: [number, number][];
}
