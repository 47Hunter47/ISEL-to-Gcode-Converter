// The toolpath arrives once, as raw little-endian f32 bytes built by
// preview.rs's gl_stream: a fixed header (version, vertex count, palette as
// f32 rgb, one GL_LINES range per move type) followed by the vertex triples.
// Offsets here and in preview.rs are one contract described twice; the Rust
// test `gl_stream_header_and_ranges_match_the_wire` pins the Rust side.
// Colors come from preview.rs's COLOR_* constants — the palette never lives
// a second time in JS, the legend paints what the header carries.

export interface GLRange {
  start: number; // first vertex of the range
  count: number; // vertex count (GL_LINES pairs)
}

export type RGB = [number, number, number];

export interface GLPalette {
  rapid: RGB;
  cut: RGB;
  slow: RGB;
  arc: RGB;
  bg: RGB;
  grid: RGB;
  axis: RGB;
}

export interface GLPayload {
  xyz: Float32Array; // world-space vertex triples, view-independent
  vertices: number;
  ranges: { rapid: GLRange; cut: GLRange; slow: GLRange; arc: GLRange };
  colors: GLPalette;
}

const HEADER_BYTES = 124; // 8 + 7*12 (palette) + 4*8 (ranges)

export function parsePreviewPayload(buf: ArrayBuffer): GLPayload {
  const dv = new DataView(buf);
  const version = dv.getUint32(0, true);
  if (version !== 2) throw new Error(`Unsupported preview payload version ${version}`);
  const vertices = dv.getUint32(4, true);
  if (buf.byteLength !== HEADER_BYTES + vertices * 12) throw new Error("Truncated preview payload");
  let o = 8;
  const rgb = (): RGB => {
    const c: RGB = [dv.getFloat32(o, true), dv.getFloat32(o + 4, true), dv.getFloat32(o + 8, true)];
    o += 12;
    return c;
  };
  const colors: GLPalette = {
    rapid: rgb(),
    cut: rgb(),
    slow: rgb(),
    arc: rgb(),
    bg: rgb(),
    grid: rgb(),
    axis: rgb(),
  };
  const range = (): GLRange => {
    const r = { start: dv.getUint32(o, true), count: dv.getUint32(o + 4, true) };
    o += 8;
    return r;
  };
  const ranges = { rapid: range(), cut: range(), slow: range(), arc: range() };
  return { xyz: new Float32Array(buf, HEADER_BYTES, vertices * 3), vertices, ranges, colors };
}

export const rgbCss = (c: RGB) =>
  `#${c.map((v) => Math.round(v * 255).toString(16).padStart(2, "0")).join("")}`;
