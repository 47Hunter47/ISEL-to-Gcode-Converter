// Typed wrappers over every invoke of the Rust command layer. Argument object
// keys are camelCase: tauri maps them to the snake_case command parameters.
import { invoke } from "@tauri-apps/api/core";
import type { Camera, CornerParams, DoneMsg, FailedMsg, FitReq, GcodeSummary, LogMsg, ProgressMsg } from "./types";

export const api = {
  checkInput: (path: string) => invoke<void>("check_input", { path }),
  pickFile: () => invoke<string | null>("pick_file"),
  saveFile: (defaultName: string) => invoke<string | null>("save_file", { defaultName }),
  convert: (input: string, output: string, arcs: boolean, corners: boolean, params: CornerParams | null, velRatio: number | null) =>
    invoke<void>("convert", { input, output, arcs, corners, params, velRatio }),
  getPrefill: () => invoke<string | null>("get_prefill"),
  getVersion: () => invoke<string>("get_version"),
  getCornerDefaults: () => invoke<CornerParams>("get_corner_defaults"),
  getVelRatioDefault: () => invoke<number>("get_vel_ratio_default"),
  openPreview: (path: string) => invoke<string | null>("open_preview_window", { path }),
  previewStats: (path: string) => invoke<GcodeSummary>("preview_stats", { path }),
  // raw f32 bytes: @tauri-apps/api delivers raw response bodies as ArrayBuffer
  previewData: (path: string) => invoke<ArrayBuffer>("preview_data", { path }),
  previewFit: (req: FitReq) => invoke<Camera>("preview_fit", { req }),
};

export type { DoneMsg, FailedMsg, LogMsg, ProgressMsg };
