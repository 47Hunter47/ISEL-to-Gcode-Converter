// The front end's mirror of preview.rs's camera math (view_basis + project,
// pinned by preview.rs's tests). Lives here instead of inline in the page so
// the browser bench (tools/preview-bench.html) exercises the shipped code.
import type { Camera, ViewDir } from "./types";

// Mirror of view_basis(): screen-x per world x/y, screen-y per world x/y/z.
// At the exact -90 stop use exact -1/0 — cos(-90 in radians) leaves a float
// residue that would give wz a weight the python top view never had.
export function viewBasis(v: ViewDir): [number, number, number, number, number] {
  const ya = (v.yaw_deg * Math.PI) / 180;
  const syaw = Math.sin(ya);
  const cyaw = Math.cos(ya);
  let st = -1;
  let ct = 0;
  if (v.tilt_deg !== -90) {
    const ti = (v.tilt_deg * Math.PI) / 180;
    st = Math.sin(ti);
    ct = Math.cos(ti);
  }
  return [cyaw, -syaw, syaw * st, cyaw * st, -ct];
}

// orthographic world->NDC: preview.rs's project folded into one column-major
// mat4 (css px cancel against the dpr-scaled viewport, so a high-dpi screen
// only buys sharper lines)
export function cameraMatrix(b: ReturnType<typeof viewBasis>, cam: Camera, w: number, h: number): Float32Array {
  const m = new Float32Array(16);
  m[0] = (2 * cam.scale * b[0]) / w;
  m[1] = (-2 * cam.scale * b[2]) / h;
  m[4] = (2 * cam.scale * b[1]) / w;
  m[5] = (-2 * cam.scale * b[3]) / h;
  m[9] = (-2 * cam.scale * b[4]) / h;
  m[12] = (2 * cam.ox) / w - 1;
  m[13] = 1 - (2 * cam.oy) / h;
  m[15] = 1;
  return m;
}
