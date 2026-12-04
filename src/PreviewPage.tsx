import { useCallback, useEffect, useRef, useState } from "react";
import { listen } from "@tauri-apps/api/event";
import { Button } from "@/components/ui/button";
import { api } from "./lib/api";
import { parsePreviewPayload, rgbCss, type GLPalette, type GLPayload } from "./lib/glpayload";
import { cameraMatrix, viewBasis } from "./lib/preview3d";
import type { Bounds, Camera, GcodeSummary, ViewDir } from "./lib/types";

// The toolpath crosses IPC exactly once, as raw f32 world-space bytes built
// by preview.rs's gl_stream. From then on every camera move — orbit, pan,
// zoom, resize refit — is a client-side matrix and a GPU redraw with no data
// traffic: no re-projection, no serialization, no IPC. The old design asked
// the server to re-project and JSON-serialize the whole path (42 MB on a
// million-line program) per event and repainted it with ~2M canvas lineTo
// calls — that is what froze the window mid-orbit.
//
// The per-frame projection is the JS mirror of preview.rs's view_basis +
// project (same exact -90 basis stop; the Rust test
// top_preset_is_the_python_formula_exactly pins that formula, as it pinned
// the old client-side zoom mirror). A 2D overlay canvas paints grid labels
// and the axis triad; everything path-shaped is GPU lines, 1px wide like the
// canvas strokes were. Colors ride in the payload header from preview.rs's
// COLOR_* constants. The label color mirrors preview.rs's python-side TEXT_FAINT (#2F5F73).
const LABEL_COLOR = "#2F5F73";
// the default view; the angle must match VIEW_ISO in preview.rs. The top
// view needs no preset: orbiting to tilt -90 lands on the pinned basis stop
const VIEW_ISO: ViewDir = { yaw_deg: 45.0, tilt_deg: 35.264389682751755 };
// mirrors preview.rs's old draw_grid rule: 50px step target snapped to
// 1/2/5*10^n, grown again so no axis exceeds 500 lines (at extreme zoom the
// 50px target alone iterates billions of grid lines)
const GRID_TARGET_PX = 50;
const GRID_LINE_CAP = 500;
const nf = new Intl.NumberFormat("en-US");

const pathFromUrl = () => new URLSearchParams(window.location.search).get("p") ?? "";

const VERT_SRC = `attribute vec3 a_pos; uniform mat4 u_m;
void main() { gl_Position = u_m * vec4(a_pos, 1.0); }`;
const FRAG_SRC = `precision mediump float; uniform vec3 u_color;
void main() { gl_FragColor = vec4(u_color, 1.0); }`;

interface GLRes {
  gl: WebGLRenderingContext;
  prog: WebGLProgram;
  uM: WebGLUniformLocation;
  uColor: WebGLUniformLocation;
  posLoc: number;
  pathVbo: WebGLBuffer;
  gridVbo: WebGLBuffer;
}

// grid geometry in WORLD coords (the old design rebuilt screen-space data per
// scene); rotation is then free — the same matrix moves grid and toolpath.
interface GridRes {
  verts: Float32Array; // (x1,y1,0, x2,y2,0) per line; grid lines, then the 2 axes
  nGrid: number;
  labels: { x1: number; y1: number; x2: number; y2: number; val: number; left: boolean }[];
}

interface Live {
  path: string;
  payload: GLPayload | null; // null until the first upload; drives the loading overlay
  gl: GLRes | null;
  grid: GridRes | null;
  gridDirty: boolean;
  bounds: Bounds | null;
  cam: Camera;
  view: ViewDir;
  w: number; // css px, kept fresh by the ResizeObserver (paint never touches layout)
  h: number;
  dpr: number;
  loadSeq: number; // latest-wins guards: a late answer for an old file/view is dropped
  fitSeq: number;
  raf: number;
  lastRaf: number;
  fpsEMA: number;
  fpsShown: number;
}

interface PreviewPageProps { path?: string; embedded?: boolean; }

export default function PreviewPage({ path: suppliedPath, embedded = false }: PreviewPageProps = {}) {
  const [path, setPath] = useState(() => suppliedPath ?? pathFromUrl());
  const [stats, setStats] = useState<GcodeSummary | null>(null);
  const [colors, setColors] = useState<GLPalette | null>(null);
  const [loading, setLoading] = useState(true);
  const [loadError, setLoadError] = useState<string | null>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const labelRef = useRef<HTMLCanvasElement>(null);
  const wrapRef = useRef<HTMLDivElement>(null);
  const fpsRef = useRef<HTMLSpanElement>(null);

  const live = useRef<Live>({
    path: "",
    payload: null,
    gl: null,
    grid: null,
    gridDirty: false,
    bounds: null,
    cam: { ox: 0, oy: 0, scale: 1 },
    view: { ...VIEW_ISO },
    w: 1,
    h: 1,
    dpr: 1,
    loadSeq: 0,
    fitSeq: 0,
    raf: 0,
    lastRaf: 0,
    fpsEMA: 0,
    fpsShown: 0,
  }).current;
  live.path = path;

  useEffect(() => {
    if (suppliedPath !== undefined) setPath(suppliedPath);
  }, [suppliedPath]);

  const rebuildGrid = useCallback(() => {
    const L = live;
    const b = L.bounds;
    if (!b) return;
    const s = Math.max(L.cam.scale, 1e-9);
    const rawStep = GRID_TARGET_PX / s;
    const magnitude = Math.pow(10, Math.floor(Math.log10(Math.max(rawStep, 1e-9))));
    let step = magnitude;
    for (const mult of [1, 2, 5, 10]) {
      if (magnitude * mult >= rawStep) {
        step = magnitude * mult;
        break;
      }
    }
    step = Math.max(step, (b.max_x - b.min_x) / GRID_LINE_CAP, (b.max_y - b.min_y) / GRID_LINE_CAP);
    const reach = (L.w + L.h) / s; // a world length whose projection spans the viewport
    const cyMid = (b.min_y + b.max_y) / 2;
    const cxMid = (b.min_x + b.max_x) / 2;
    const verts: number[] = [];
    const labels: GridRes["labels"] = [];
    for (let gx = Math.floor(b.min_x / step) * step; gx <= b.max_x + step; gx += step) {
      verts.push(gx, cyMid - reach, 0, gx, cyMid + reach, 0);
      labels.push({ x1: gx, y1: cyMid - reach, x2: gx, y2: cyMid + reach, val: gx, left: false });
    }
    for (let gy = Math.floor(b.min_y / step) * step; gy <= b.max_y + step; gy += step) {
      verts.push(cxMid - reach, gy, 0, cxMid + reach, gy, 0);
      labels.push({ x1: cxMid - reach, y1: gy, x2: cxMid + reach, y2: gy, val: gy, left: true });
    }
    const nGrid = verts.length / 6;
    verts.push(-reach, 0, 0, reach, 0, 0, 0, -reach, 0, 0, reach, 0);
    L.grid = { verts: new Float32Array(verts), nGrid, labels };
    L.gridDirty = true;
  }, [live]);

  // paint is a pure read of refs + GL — it never asks the server for anything
  const paint = useCallback(() => {
    const L = live;
    const canvas = canvasRef.current;
    const R = L.gl;
    if (!canvas || !R || !L.payload) return;
    const { w, h, dpr } = L;
    const cw = Math.round(w * dpr);
    const ch = Math.round(h * dpr);
    if (canvas.width !== cw || canvas.height !== ch) {
      canvas.width = cw;
      canvas.height = ch;
      R.gl.viewport(0, 0, cw, ch);
      const lc = labelRef.current;
      if (lc) {
        lc.width = cw;
        lc.height = ch;
      }
    }
    const gl = R.gl;
    const { tilt_deg } = L.view;
    const cam = L.cam;
    const basis = viewBasis(L.view);
    const m = cameraMatrix(basis, cam, w, h);

    gl.useProgram(R.prog);
    gl.uniformMatrix4fv(R.uM, false, m);
    const C = L.payload.colors;
    gl.clearColor(C.bg[0], C.bg[1], C.bg[2], 1);
    gl.clear(gl.COLOR_BUFFER_BIT);

    gl.bindBuffer(gl.ARRAY_BUFFER, R.pathVbo);
    gl.vertexAttribPointer(R.posLoc, 3, gl.FLOAT, false, 0, 0);
    for (const [r, c] of [
      [L.payload.ranges.rapid, C.rapid],
      [L.payload.ranges.cut, C.cut],
      [L.payload.ranges.slow, C.slow],
      [L.payload.ranges.arc, C.arc],
    ] as const) {
      if (!r.count) continue;
      gl.uniform3f(R.uColor, c[0], c[1], c[2]);
      gl.drawArrays(gl.LINES, r.start, r.count);
    }

    // grid lives only in the untilted view, exactly like python's iso rule;
    // no depth test anywhere: rapid -> cut -> arc in draw order, the painter
    // semantics canvas strokes had
    const G = L.grid;
    if (G && tilt_deg === -90) {
      gl.bindBuffer(gl.ARRAY_BUFFER, R.gridVbo);
      if (L.gridDirty) {
        gl.bufferData(gl.ARRAY_BUFFER, G.verts, gl.DYNAMIC_DRAW);
        L.gridDirty = false;
      }
      gl.vertexAttribPointer(R.posLoc, 3, gl.FLOAT, false, 0, 0);
      gl.uniform3f(R.uColor, C.grid[0], C.grid[1], C.grid[2]);
      gl.drawArrays(gl.LINES, 0, G.nGrid * 2);
      gl.uniform3f(R.uColor, C.axis[0], C.axis[1], C.axis[2]);
      gl.drawArrays(gl.LINES, G.nGrid * 2, 4);
    }

    // labels: positions projected in JS, text stays 7px (it is a world value,
    // not a world length); anchors reproduce python's bottom/left grid-label
    // interpolation in screen space
    const lc = labelRef.current;
    const ctx = lc?.getContext("2d");
    if (lc && ctx) {
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      if (G && tilt_deg === -90) {
        ctx.fillStyle = LABEL_COLOR;
        ctx.font = "7px monospace";
        ctx.textAlign = "left";
        ctx.textBaseline = "alphabetic";
        const proj = (x: number, y: number): [number, number] => [
          cam.ox + cam.scale * (basis[0] * x + basis[1] * y),
          cam.oy + cam.scale * (basis[2] * x + basis[3] * y), // wz is 0 on the grid plane
        ];
        for (const g of G.labels) {
          const p = g.left
            ? leftAnchor(proj(g.x1, g.y1), proj(g.x2, g.y2))
            : bottomAnchor(proj(g.x1, g.y1), proj(g.x2, g.y2), h);
          if (!p || p[0] < 0 || p[0] > w || p[1] < 0 || p[1] > h) continue;
          ctx.fillText(g.val.toFixed(0), p[0] + (g.left ? 4 : 2), p[1] + (g.left ? -2 : -12));
        }
      }
      // axis triad anchored bottom-left like a CAD view compass: the same
      // basis that projects the toolpath projects its directions, so it turns
      // with the camera and an axis viewed end-on foreshortens to a dot.
      // CAD convention X red / Y green / Z blue; these are view chrome, not
      // toolpath palette, so they stay out of preview.rs's COLOR_* set.
      const ARM = 22; // fixed css px: a compass, not a ruler — zoom leaves it alone
      const tx0 = 34;
      const ty0 = h - 30;
      ctx.font = "bold 9px monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.lineWidth = 1.5;
      for (const [ax, ay, az, color, name] of [
        [1, 0, 0, "#E05050", "X"],
        [0, 1, 0, "#3FC55A", "Y"],
        [0, 0, 1, "#4C8CF0", "Z"],
      ] as const) {
        const dx = basis[0] * ax + basis[1] * ay;
        const dy = basis[2] * ax + basis[3] * ay + basis[4] * az;
        const len = Math.hypot(dx, dy);
        ctx.strokeStyle = color;
        ctx.fillStyle = color;
        if (len < 1e-4) {
          ctx.beginPath();
          ctx.arc(tx0, ty0, 1.5, 0, 7);
          ctx.fill();
          ctx.fillText(name, tx0 + 8, ty0 - 8);
          continue;
        }
        const nx = dx / len;
        const ny = dy / len;
        const tipX = tx0 + nx * ARM;
        const tipY = ty0 + ny * ARM;
        ctx.beginPath();
        ctx.moveTo(tx0, ty0);
        ctx.lineTo(tipX - nx * 5, tipY - ny * 5);
        ctx.stroke();
        ctx.beginPath(); // arrowhead: tip plus two barbs
        ctx.moveTo(tipX, tipY);
        ctx.lineTo(tipX - nx * 6 - ny * 3, tipY - ny * 6 + nx * 3);
        ctx.lineTo(tipX - nx * 6 + ny * 3, tipY - ny * 6 - nx * 3);
        ctx.closePath();
        ctx.fill();
        ctx.fillText(name, tx0 + nx * (ARM + 8), ty0 + ny * (ARM + 8));
      }
    }

    const now = performance.now();
    if (L.fpsEMA > 0 && now - L.fpsShown > 1000 && fpsRef.current) {
      fpsRef.current.textContent = `${Math.round(1000 / L.fpsEMA)} fps`;
      L.fpsShown = now;
    }
  }, [live]);

  const schedulePaint = useCallback(() => {
    // one repaint per frame, however many wheel/move events arrive; the EMA
    // tracks the rAF cadence between frames, which is what the user feels
    const L = live;
    if (L.raf) return;
    L.raf = requestAnimationFrame((t) => {
      L.raf = 0;
      if (L.lastRaf && t - L.lastRaf < 500) {
        L.fpsEMA = L.fpsEMA * 0.9 + (t - L.lastRaf) * 0.1;
      }
      L.lastRaf = t;
      paint();
    });
  }, [live, paint]);

  // preview.rs draw_grid's label anchors, re-derived in screen space
  const bottomAnchor = (a: [number, number], b: [number, number], h: number): [number, number] | null => {
    const dx = b[0] - a[0];
    const dy = b[1] - a[1];
    const [lo, hi] = a[1] <= b[1] ? [a, b] : [b, a];
    if (hi[1] < h) return hi; // whole line above the bottom edge
    if (Math.abs(dy) < 1e-9 || lo[1] > h) return null;
    const t = Math.min(1, (h - lo[1]) / Math.abs(dy));
    return [lo[0] + Math.sign(dx) * Math.abs(dx) * t, h];
  };
  const leftAnchor = (a: [number, number], b: [number, number]): [number, number] | null => {
    const dx = b[0] - a[0];
    const dy = b[1] - a[1];
    const [lo, hi] = a[0] <= b[0] ? [a, b] : [b, a];
    if (hi[0] > 0) return hi; // whole line right of the left edge
    if (Math.abs(dx) < 1e-9 || lo[0] > 0) return null;
    const t = Math.min(1, -lo[0] / Math.abs(dx));
    return [0, lo[1] + dy * t];
  };

  // the server owns the fit formula (preview.rs, pinned by its tests); the
  // front end only asks for the camera that frames the current view.
  // One latest-wins counter for every fit request — the initial fit in load()
  // shares it, so a slow first answer can never overwrite a newer resize, Fit,
  // ISO or orbit result.
  const requestFit = useCallback(() => {
    const L = live;
    const seq = ++L.fitSeq;
    const v = { ...L.view };
    const p = L.path;
    const w = Math.max(1, Math.round(L.w));
    const h = Math.max(1, Math.round(L.h));
    api
      .previewFit({ path: p, width: w, height: h, view: v })
      .then((cam) => {
        if (L.fitSeq !== seq || L.path !== p) return;
        if (w !== Math.max(1, Math.round(L.w)) || h !== Math.max(1, Math.round(L.h))) {
          requestFit(); // resized while the answer was in flight: fit the new box
          return;
        }
        // a camera answers the view it was asked for; if orbit moved during
        // the flight, ask again rather than roll the framing back
        if (L.view.yaw_deg !== v.yaw_deg || L.view.tilt_deg !== v.tilt_deg) {
          requestFit();
          return;
        }
        L.cam = cam;
        rebuildGrid();
        schedulePaint();
      })
      .catch((e) => console.error("preview_fit failed:", e));
  }, [live, rebuildGrid, schedulePaint]);

  const load = useCallback(
    (p: string) => {
      const L = live;
      const seq = ++L.loadSeq;
      setLoading(true);
      setLoadError(null);
      L.payload = null;
      L.bounds = null;
      L.grid = null;
      L.view = { ...VIEW_ISO };
      Promise.all([api.previewData(p), api.previewStats(p)])
        .then(async ([buf, sum]) => {
          if (L.loadSeq !== seq || L.path !== p) return;
          const payload = parsePreviewPayload(buf);
          const canvas = canvasRef.current;
          if (!L.gl && canvas) L.gl = initGL(canvas);
          if (!L.gl) throw new Error("WebGL is not available in this window.");
          const gl = L.gl.gl;
          gl.bindBuffer(gl.ARRAY_BUFFER, L.gl.pathVbo);
          gl.bufferData(gl.ARRAY_BUFFER, payload.xyz, gl.STATIC_DRAW); // one upload, ever
          L.payload = payload;
          L.bounds = sum.bounds;
          setStats(sum);
          setColors(payload.colors);
          // The initial fit goes through the same latest-wins counter as every
          // other: a resize, Fit, ISO or orbit that happens while this answer is
          // in flight owns the camera, and this stale one is dropped.
          const fitSeq = ++L.fitSeq;
          const fw = Math.max(1, Math.round(L.w));
          const fh = Math.max(1, Math.round(L.h));
          const cam = await api.previewFit({ path: p, width: fw, height: fh, view: L.view });
          if (L.loadSeq !== seq || L.path !== p) return;
          if (L.fitSeq !== fitSeq) {
            // a newer fit owns the camera; the scene itself is ready
            setLoading(false);
            schedulePaint();
            return;
          }
          L.cam = cam;
          rebuildGrid();
          setLoading(false);
          schedulePaint();
        })
        .catch((e) => {
          if (L.loadSeq !== seq) return;
          setLoadError(String(e));
          setLoading(false);
        });
    },
    [live, rebuildGrid, schedulePaint],
  );

  useEffect(() => {
    load(path);
  }, [path, load]);

  // a reused preview window gets its new file through this event
  useEffect(() => {
    if (embedded) return;
    const un = listen<{ path: string }>("load-path", (e) => setPath(e.payload.path));
    return () => void un.then((u) => u());
  }, [embedded]);

  // refit when the window resizes, like the old rect-change refit
  useEffect(() => {
    const wrap = wrapRef.current;
    if (!wrap) return;
    const measure = () => {
      live.w = Math.max(1, wrap.clientWidth); // content box = the canvases' css size, no border math
      live.h = Math.max(1, wrap.clientHeight);
      live.dpr = window.devicePixelRatio || 1;
    };
    const ro = new ResizeObserver(() => {
      measure();
      rebuildGrid();
      requestFit();
      schedulePaint();
    });
    measure();
    ro.observe(wrap);
    return () => ro.disconnect();
  }, [live, rebuildGrid, requestFit, schedulePaint]);

  useEffect(() => () => cancelAnimationFrame(live.raf), [live]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const L = live;
      if (!L.payload) return;
      const rect = canvas.getBoundingClientRect();
      const cx = e.clientX - rect.left;
      const cy = e.clientY - rect.top;
      const f = e.deltaY > 0 ? 1 / 1.15 : 1.15; // wheel up = zoom in (python parity)
      // the 3-line anchor zoom — the formula pinned by preview.rs's test
      L.cam = { ox: cx + (L.cam.ox - cx) * f, oy: cy + (L.cam.oy - cy) * f, scale: L.cam.scale * f };
      rebuildGrid(); // the grid step tracks scale
      schedulePaint();
    };
    canvas.addEventListener("wheel", onWheel, { passive: false });
    return () => canvas.removeEventListener("wheel", onWheel);
  }, [live, rebuildGrid, schedulePaint]);

  const onMouseDown = (e: React.MouseEvent) => {
    const L = live;
    if (!L.payload) return;
    if (e.button === 1) {
      // middle drag orbits freely: yaw/tilt stay local and paint from refs
      // while dragging; only the landed angle asks the server for its fit
      // (pan/zoom resetting on rotation is the design, not a bug)
      e.preventDefault(); // WebView2 autoscroll/paste fights a middle drag
      let x = e.clientX;
      let y = e.clientY;
      const onMove = (ev: MouseEvent) => {
        L.view = {
          yaw_deg: L.view.yaw_deg + (ev.clientX - x) * 0.4,
          tilt_deg: Math.min(90, Math.max(-90, L.view.tilt_deg + (ev.clientY - y) * 0.4)),
        };
        x = ev.clientX;
        y = ev.clientY;
        schedulePaint();
      };
      const onUp = () => {
        window.removeEventListener("mousemove", onMove);
        window.removeEventListener("mouseup", onUp);
        requestFit(); // landed angle: refit like the old per-land behavior
      };
      window.addEventListener("mousemove", onMove);
      window.addEventListener("mouseup", onUp);
      return;
    }
    if (e.button !== 0) return; // left = pan, as before
    let x = e.clientX;
    let y = e.clientY;
    const onMove = (ev: MouseEvent) => {
      L.cam = { ...L.cam, ox: L.cam.ox + (ev.clientX - x), oy: L.cam.oy + (ev.clientY - y) };
      x = ev.clientX;
      y = ev.clientY;
      schedulePaint(); // client-side only: dragging is a canvas translation
    };
    const onUp = () => {
      window.removeEventListener("mousemove", onMove);
      window.removeEventListener("mouseup", onUp);
    };
    window.addEventListener("mousemove", onMove);
    window.addEventListener("mouseup", onUp);
  };

  const fit = () => {
    requestFit();
  };

  const b = stats?.bounds;
  const legend = (color: string, name: string) => (
    <span className="flex items-center gap-1.5">
      <span className="inline-block h-[2px] w-5" style={{ background: color }} />
      {name}
    </span>
  );
  // the palette comes from the payload header (preview.rs COLOR_*); until it
  // lands the legend waits with the overlay
  const lc = (c: keyof GLPalette) => (colors ? rgbCss(colors[c]) : "transparent");

  return (
    <div className={"toolpath-preview-root flex h-full min-h-0 flex-col select-none " + (embedded ? "toolpath-preview-embedded" : "")}>
      <div className="preview-toolbar flex shrink-0 flex-wrap items-center justify-between gap-2 px-3 py-2">
        <div className="flex min-w-0 flex-wrap items-center gap-x-4 gap-y-2">
          <span className="preview-kicker">LIVE TOOLPATH</span>
          <span className="flex items-center gap-3 text-[10px] text-slate-400">
            {legend(lc("cut"), "CUT")}
            {legend(lc("slow"), "SLOW")}
            {legend(lc("arc"), "ARC")}
            {legend(lc("rapid"), "RAPID")}
          </span>
        </div>
        <span className="flex items-center gap-3 font-mono text-[9px] text-slate-500">
          {stats && (
            nf.format(stats.counts.cut) + " CUT · " +
            nf.format(stats.counts.arc) + " ARC · " +
            nf.format(stats.counts.rapid) + " RAPID  |  W:" +
            (b!.max_x - b!.min_x).toFixed(1) + " H:" +
            (b!.max_y - b!.min_y).toFixed(1) + " mm"
          )}
          <span ref={fpsRef} className="text-cyan-300" />
        </span>
      </div>
      <div className="preview-controls flex shrink-0 items-center gap-2 px-3 pb-2">
        <Button size="sm" variant="secondary" onClick={fit} className="scada-button scada-button-muted h-7 px-2.5 text-[10px]">
          <span className="preview-control-icon">⌖</span> Fit
        </Button>
        <span className="ml-auto hidden text-[9px] tracking-wider text-slate-600 sm:inline">L-DRAG PAN · M-DRAG ORBIT · WHEEL ZOOM</span>
      </div>
      <div className="min-h-0 flex-1 px-3 pb-3">
        <div ref={wrapRef} className="toolpath-canvas-wrap relative h-full w-full overflow-hidden rounded-lg">
          <canvas ref={canvasRef} onMouseDown={onMouseDown} className="absolute inset-0 block h-full w-full cursor-crosshair" />
          <canvas ref={labelRef} className="pointer-events-none absolute inset-0 block h-full w-full" />
          {(loading || loadError) && (
            <div className="preview-loading pointer-events-none absolute inset-0 flex items-center justify-center">
              <span className="rounded-md border border-cyan-200/10 bg-slate-950/75 px-4 py-2 text-[11px] text-cyan-100/75">
                {loadError ?? "Loading toolpath data…"}
              </span>
            </div>
          )}
        </div>
      </div>
    </div>
  );
}

function initGL(canvas: HTMLCanvasElement): GLRes | null {
  const gl = canvas.getContext("webgl", { antialias: true, alpha: false });
  if (!gl) return null;
  const mk = (type: number, src: string) => {
    const sh = gl.createShader(type)!;
    gl.shaderSource(sh, src);
    gl.compileShader(sh);
    if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(sh) ?? "shader failed");
    return sh;
  };
  const prog = gl.createProgram()!;
  gl.attachShader(prog, mk(gl.VERTEX_SHADER, VERT_SRC));
  gl.attachShader(prog, mk(gl.FRAGMENT_SHADER, FRAG_SRC));
  gl.linkProgram(prog);
  if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog) ?? "link failed");
  gl.useProgram(prog);
  const uM = gl.getUniformLocation(prog, "u_m")!;
  const uColor = gl.getUniformLocation(prog, "u_color")!;
  const posLoc = gl.getAttribLocation(prog, "a_pos");
  gl.enableVertexAttribArray(posLoc);
  gl.disable(gl.DEPTH_TEST);
  return {
    gl,
    prog,
    uM,
    uColor,
    posLoc,
    pathVbo: gl.createBuffer()!,
    gridVbo: gl.createBuffer()!,
  };
}
