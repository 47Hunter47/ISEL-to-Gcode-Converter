import { useEffect, useRef, useState } from "react";
import { listen, type UnlistenFn } from "@tauri-apps/api/event";
import { getCurrentWebview } from "@tauri-apps/api/webview";
import { Button } from "@/components/ui/button";
import { Checkbox } from "@/components/ui/checkbox";
import { Progress } from "@/components/ui/progress";
import { Dialog, DialogContent, DialogHeader, DialogTitle, DialogFooter } from "@/components/ui/dialog";
import { Input } from "@/components/ui/input";
import {
  Activity, ArrowRight, Box, CheckCircle2, Cpu, FileCog, FolderOpen, Gauge, Info,
  Loader2, Radio, Settings2, ShieldCheck, Sparkles, Variable, Workflow, Zap,
} from "lucide-react";
import Titlebar from "./Titlebar";
import PreviewPage from "./PreviewPage";
import { api } from "./lib/api";
import type { CornerParams, DoneMsg, FailedMsg, LogMsg, ProgressMsg } from "./lib/types";

const SEP = "--------------------------------------------------";
const initialLog = [
  "ISEL to G-code Converter Ready",
  "Drag and drop a file or click Browse to start",
  SEP,
];

interface DialogMsg {
  title: string;
  body: string;
}

const stem = (path: string) => {
  const name = path.replace(/\\/g, "/").split("/").pop() ?? "";
  return name.replace(/\.[^.]*$/, "");
};

const modeLabel = (arcs: boolean) => (arcs ? "G2/G3 arc commands" : "G1 linearised");

const CORNER_FIELDS = [
  { key: "windowMm", label: "Direction window (mm)" },
  { key: "minTurnDeg", label: "Min turn angle (°)" },
  { key: "spikeRatio", label: "Corner concentration ratio" },
  { key: "rampMaxSegMm", label: "Max ramp segment (mm)" },
  { key: "rampMix", label: "Ramp-out mix (0–1)" },
  { key: "arcFullRadiusMm", label: "Full-feed arc radius (mm)" },
] as const;

const NAV = [
  { id: "converter", label: "Converter", icon: FileCog },
  { id: "variables", label: "Variables", icon: Variable },
  { id: "about", label: "About", icon: Info },
] as const;

type Page = (typeof NAV)[number]["id"];

export default function App() {
  const [input, setInput] = useState("");
  const [useArc, setUseArc] = useState(false);
  const [corner, setCorner] = useState(true);
  const [cornerParams, setCornerParams] = useState<CornerParams | null>(null);
  const [velRatio, setVelRatio] = useState<number | null>(null);
  const [log, setLog] = useState<string[]>(initialLog);
  const [progress, setProgress] = useState(0);
  const [status, setStatus] = useState("Ready");
  const [converting, setConverting] = useState(false);
  const [starting, setStarting] = useState(false);
  const [waitingDialog, setWaitingDialog] = useState(false);
  const [lastOutput, setLastOutput] = useState<string | null>(null);
  const [msg, setMsg] = useState<DialogMsg | null>(null);
  const [dropping, setDropping] = useState(false);
  const [version, setVersion] = useState("");
  const [page, setPage] = useState<Page>("converter");
  const [toolpathVisible, setToolpathVisible] = useState(true);

  const busy = starting || converting || waitingDialog;
  const vals = useRef({ input, useArc, corner, cornerParams, velRatio });
  vals.current = { input, useArc, corner, cornerParams, velRatio };
  const busyRef = useRef(false);
  busyRef.current = busy;
  const startingRef = useRef(false);
  const unlistens = useRef<UnlistenFn[]>([]);
  const logBox = useRef<HTMLDivElement>(null);

  const pushLog = (line: string) => setLog((l) => [...l, line]);

  const parseNum = (text: string): number | null => {
    if (text.trim() === "") return null;
    const n = Number(text);
    return Number.isFinite(n) ? n : null;
  };

  const setCornerScalar = (key: Exclude<keyof CornerParams, "profile">, text: string) => {
    const n = parseNum(text);
    if (n !== null) setCornerParams((p) => p && { ...p, [key]: n });
  };

  const setProfileRow = (i: number, col: 0 | 1, text: string) => {
    const n = parseNum(text);
    if (n === null) return;
    setCornerParams((p) =>
      p && {
        ...p,
        profile: p.profile.map((r, j): [number, number] =>
          j === i ? (col === 0 ? [n, r[1]] : [r[0], n]) : r,
        ),
      },
    );
  };

  const browse = async () => {
    setWaitingDialog(true);
    setStatus("Waiting for the file dialog...");
    try {
      const p = await api.pickFile();
      if (p) {
        setInput(p);
        pushLog(`File selected: ${p}`);
      }
    } catch (e) {
      setMsg({ title: "Error", body: String(e) });
    } finally {
      setWaitingDialog(false);
      setStatus("Ready");
    }
  };

  const cleanup = () => {
    unlistens.current.forEach((u) => u());
    unlistens.current = [];
  };

  const isTauri = "__TAURI_INTERNALS__" in window;

  const convert = async () => {
    if (startingRef.current) return;
    startingRef.current = true;
    setStarting(true);
    try {
      const v = vals.current;
      try {
        await api.checkInput(v.input);
      } catch (e) {
        setMsg({ title: "Error", body: String(e) });
        return;
      }

      setWaitingDialog(true);
      setStatus("Waiting for the file dialog...");
      let out: string | null = null;
      try {
        out = await api.saveFile(`${stem(v.input)}.ngc`);
      } catch (e) {
        setMsg({ title: "Error", body: String(e) });
      } finally {
        setWaitingDialog(false);
      }
      if (!out) {
        setStatus("Ready");
        return;
      }

      setLog([
        "Starting conversion...",
        `Input:   ${v.input}`,
        `Output:  ${out}`,
        `Mode:    ${v.useArc ? "G2/G3 arc commands + full-circle detection (R format)" : "G1 linearised"}`,
        `Corners:  ${v.corner ? (v.useArc ? "not applied in G2/G3 arc mode" : "adaptive feed reduction (G1 only, geometry unchanged)") : "off"}`,
        SEP,
      ]);
      setStatus("Starting conversion...");
      setProgress(0);
      setConverting(true);

      try {
        unlistens.current.push(await listen<LogMsg>("convert-log", (e) => pushLog(e.payload.line)));
        unlistens.current.push(
          await listen<ProgressMsg>("convert-progress", (e) => {
            setProgress(e.payload.percent / 100);
            setStatus(e.payload.text);
          }),
        );
        unlistens.current.push(
          await listen<DoneMsg>("convert-done", (e) => {
            const m = Math.floor(e.payload.minutes);
            const s = Math.floor((e.payload.minutes - m) * 60);
            setConverting(false);
            setLastOutput(e.payload.output);
            setToolpathVisible(true);
            setProgress(1);
            setStatus("Conversion complete!");
            setLog((l) => [
              ...l,
              SEP,
              `✓ Conversion completed  (${modeLabel(v.useArc)})`,
              `⏱ Estimated program time: ${m} min ${s} sec`,
              "⚠ Program time may change according to machine parameters",
            ]);
            setMsg({
              title: "Completed",
              body: `Conversion finished!\\nMode: ${modeLabel(v.useArc)}\\n\\nEstimated time: ${m} min ${s} sec`,
            });
            cleanup();
          }),
        );
        unlistens.current.push(
          await listen<FailedMsg>("convert-failed", (e) => {
            setConverting(false);
            setStatus("Error occurred");
            pushLog(`✗ Error: ${e.payload.error}`);
            setMsg({ title: "Error", body: e.payload.error });
            cleanup();
          }),
        );
      } catch (e) {
        setConverting(false);
        setStatus("Error occurred");
        pushLog(`✗ Error: ${e}`);
        setMsg({ title: "Error", body: String(e) });
        cleanup();
        return;
      }

      try {
        await api.convert(v.input, out, v.useArc, v.corner, v.corner ? v.cornerParams : null, v.velRatio);
      } catch (e) {
        setConverting(false);
        setStatus("Error occurred");
        pushLog(`✗ Error: ${e}`);
        setMsg({ title: "Error", body: String(e) });
        cleanup();
      }
    } finally {
      startingRef.current = false;
      setStarting(false);
    }
  };

  const showToolpath = () => {
    if (lastOutput) setToolpathVisible(true);
  };

  useEffect(() => {
    if (!isTauri) return;
    api.getVersion().then(setVersion).catch(() => setVersion("?"));
    api.getCornerDefaults().then(setCornerParams).catch(() => {});
    api.getVelRatioDefault().then(setVelRatio).catch(() => {});
    api.getPrefill().then((p) => {
      if (p) {
        setInput(p);
        pushLog(`File selected: ${p}`);
      }
    });
    let un: UnlistenFn | undefined;
    getCurrentWebview()
      .onDragDropEvent((e) => {
        if (busyRef.current) return;
        const p = e.payload;
        if (p.type === "enter" || p.type === "over") setDropping(true);
        else if (p.type === "leave") setDropping(false);
        else if (p.type === "drop") {
          setDropping(false);
          for (const path of p.paths) {
            api.checkInput(path).then(
              () => {
                setInput(path);
                pushLog(`File imported: ${path}`);
              },
              () => pushLog(`Error: Not a valid file: ${path}`),
            );
          }
        }
      })
      .then((u: UnlistenFn) => (un = u));
    return () => {
      un?.();
      unlistens.current.forEach((u) => u());
    };
  }, []);

  useEffect(() => {
    const box = logBox.current;
    if (box) box.scrollTop = box.scrollHeight;
  }, [log]);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const target = e.target instanceof HTMLElement ? e.target : null;
      const editing = !!target?.closest(
        'input, textarea, select, button, [role="button"], [contenteditable="true"]',
      );
      if (e.key === "Enter" && page === "converter" && !editing && !busy && !msg) {
        e.preventDefault();
        void convert();
      } else if (
        page === "converter" &&
        (e.ctrlKey || e.metaKey) &&
        (e.key === "b" || e.key === "o") &&
        !busy
      ) {
        e.preventDefault();
        void browse();
      }
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  });

  const statusColor =
    status === "Error occurred"
      ? "text-isel-err"
      : status === "Conversion complete!"
        ? "text-isel-ok"
        : "text-slate-300";

  return (
    <div className={"app-shell flex h-screen flex-col overflow-hidden text-[13px] text-slate-200 " + (dropping ? "drop-active" : "")}>
      <Titlebar version={version} />

      <div className="flex min-h-0 flex-1">
        <nav className="side-rail flex w-[184px] shrink-0 flex-col px-3 py-4 select-none">
          <div className="rail-kicker">WORKSPACE</div>
          <div className="flex flex-col gap-1.5">
            {NAV.map((item) => {
              const active = page === item.id;
              const Icon = item.icon;
              return (
                <button
                  key={item.id}
                  onClick={() => setPage(item.id)}
                  className={"nav-link flex items-center gap-3 rounded-lg px-3 py-3 text-left transition-all " + (active ? "nav-link-active" : "")}
                >
                  <Icon size={17} strokeWidth={1.7} />
                  <span>{item.label}</span>
                  {active && <span className="nav-active-mark" />}
                </button>
              );
            })}
          </div>

          <div className="mt-auto space-y-3">
            <div className="rail-kicker">SYSTEM LINK</div>
            <div className="connection-card">
              <div className="flex items-center gap-2">
                <span className="status-led" />
                <span className="text-[10px] font-semibold tracking-[0.16em] text-cyan-100">LOCAL ENGINE</span>
              </div>
              <div className="mt-2 flex items-center justify-between">
                <span className="text-[11px] text-slate-500">Runtime</span>
                <span className="font-mono text-[11px] text-emerald-300">{busy ? "BUSY" : "READY"}</span>
              </div>
              <div className="connection-rule mt-3" />
              <div className="mt-2 flex items-center justify-between text-[10px] text-slate-600">
                <span>DESKTOP MODE</span>
                <span>v{version}</span>
              </div>
            </div>
            <div className="px-2 text-[10px] leading-4 text-slate-600">
              PRECISION · CONTROL
              <br />
              PERFORMANCE
            </div>
          </div>
        </nav>

        <main className="workspace-main flex min-w-0 flex-1 flex-col overflow-y-auto px-4 py-4 md:px-5">
          <div className="workspace-header mb-4 flex shrink-0 items-center justify-between gap-3">
            <div className="min-w-0">
              <div className="eyebrow flex items-center gap-2">
                <span className="eyebrow-line" />
                ISIN / CNC SOFTWARE
                <span className="eyebrow-divider">/</span>
                {page === "converter" ? "CONVERSION DECK" : page === "variables" ? "MOTION PARAMETERS" : "SYSTEM INFORMATION"}
              </div>
              <h1 className="mt-1 text-[22px] font-semibold tracking-tight text-white">
                {NAV.find((n) => n.id === page)?.label}
              </h1>
              <p className="mt-0.5 text-[11px] text-slate-500">Precision. Control. Performance.</p>
            </div>
            {page === "converter" && (
              <div className="flex shrink-0 items-center gap-2">
                <Button variant="secondary" disabled={busy} onClick={browse} className="scada-button scada-button-muted h-9 px-3">
                  <FolderOpen size={15} />
                  <span className="hidden sm:inline">Browse</span>
                </Button>
                <Button disabled={busy} onClick={convert} className="scada-button scada-button-primary h-9 px-4 font-semibold">
                  {busy ? <Loader2 size={15} className="animate-spin" /> : <Zap size={15} />}
                  {converting ? "Converting..." : starting ? "Starting..." : "Convert"}
                </Button>
                <Button
                  variant="secondary"
                  disabled={!lastOutput || busy}
                  onClick={() => setToolpathVisible((visible) => !visible)}
                  className="scada-button scada-button-outline h-9 px-3"
                >
                  <Box size={15} />
                  <span className="hidden sm:inline">{toolpathVisible ? "Hide Preview" : "Show Preview"}</span>
                </Button>
              </div>
            )}
          </div>

          {page === "variables" ? (
            <div className="grid min-h-0 flex-1 content-start grid-cols-1 gap-3 overflow-y-auto xl:grid-cols-2">
              {cornerParams && (
                <section className="tech-panel select-text flex min-h-0 flex-col">
                  <div className="panel-heading">
                    <div className="flex items-center gap-2">
                      <Settings2 size={16} className="text-cyan-300" />
                      <span className="panel-title">CORNER FEED PARAMETERS</span>
                    </div>
                    <span className="panel-tag">G1 / ADAPTIVE</span>
                  </div>
                  <div className="min-h-0 flex-1 overflow-y-auto p-4">
                    <p className="mb-4 text-[11px] leading-5 text-slate-400">
                      Used when Corner Feed Reduction is enabled on the Converter page. Changes apply to the next conversion; values are clamped to a usable range by the converter.
                    </p>
                    <div className="grid grid-cols-1 gap-3 sm:grid-cols-2">
                      {CORNER_FIELDS.map((f) => (
                        <label key={f.key} className="block">
                          <span className="field-label">{f.label}</span>
                          <Input
                            type="number"
                            step="any"
                            className="tech-input mt-1.5 font-mono text-[12px]"
                            value={cornerParams[f.key]}
                            onChange={(e) => setCornerScalar(f.key, e.target.value)}
                          />
                        </label>
                      ))}
                    </div>
                    <div className="mt-5">
                      <div className="mb-2 flex items-center justify-between gap-2">
                        <span className="field-label">FEED PROFILE</span>
                        <span className="text-[10px] text-slate-600">TURN ANGLE → FEED FACTOR</span>
                      </div>
                      <div className="grid grid-cols-3 gap-2">
                        <span className="table-mini-head">ANGLE (°)</span>
                        <span className="table-mini-head">FACTOR</span>
                        <span className="table-mini-head">ROW</span>
                        {cornerParams.profile.map((row, i) => (
                          <div key={i} className="contents">
                            <Input
                              type="number"
                              step="any"
                              aria-label={"Turn angle row " + (i + 1)}
                              className="tech-input font-mono text-[12px]"
                              value={row[0]}
                              onChange={(e) => setProfileRow(i, 0, e.target.value)}
                            />
                            <Input
                              type="number"
                              step="any"
                              aria-label={"Feed factor row " + (i + 1)}
                              className="tech-input font-mono text-[12px]"
                              value={row[1]}
                              onChange={(e) => setProfileRow(i, 1, e.target.value)}
                            />
                            <span className="flex items-center px-2 font-mono text-[11px] text-slate-600">{String(i + 1).padStart(2, "0")}</span>
                          </div>
                        ))}
                      </div>
                    </div>
                  </div>
                </section>
              )}
              {velRatio !== null && (
                <section className="tech-panel select-text flex min-h-0 flex-col">
                  <div className="panel-heading">
                    <div className="flex items-center gap-2">
                      <Gauge size={16} className="text-cyan-300" />
                      <span className="panel-title">VELOCITY CONVERSION</span>
                    </div>
                    <span className="panel-tag">ISEL → G-CODE</span>
                  </div>
                  <div className="min-h-0 flex-1 overflow-y-auto p-4">
                    <p className="mb-4 text-[11px] leading-5 text-slate-400">
                      ISEL VEL values are divided by this number to produce the G-code F value in mm/min. 16.6667 matches the ISIN machine (VEL 25005 → F1500). Change only when your controller uses a different ratio.
                    </p>
                    <label className="block max-w-[240px]">
                      <span className="field-label">VEL → F DIVISOR</span>
                      <Input
                        type="number"
                        step="any"
                        className="tech-input mt-1.5 font-mono text-[13px]"
                        value={velRatio}
                        onChange={(e) => {
                          const n = parseNum(e.target.value);
                          if (n !== null) setVelRatio(n);
                        }}
                      />
                    </label>
                    <div className="parameter-note mt-5 flex items-start gap-2">
                      <ShieldCheck size={15} className="mt-0.5 shrink-0 text-emerald-300" />
                      <span>Applied to the next conversion. The built-in default remains owned by the Rust conversion engine.</span>
                    </div>
                  </div>
                </section>
              )}
            </div>
          ) : page === "about" ? (
            <div className="min-h-0 flex-1 overflow-y-auto">
              <section className="tech-panel max-w-3xl select-text">
                <div className="panel-heading">
                  <div className="flex items-center gap-2">
                    <Sparkles size={16} className="text-cyan-300" />
                    <span className="panel-title">SYSTEM OVERVIEW</span>
                  </div>
                  <span className="panel-tag">DESKTOP APPLICATION</span>
                </div>
                <div className="p-5">
                  <div className="flex items-start gap-4">
                    <div className="about-emblem"><Workflow size={28} /></div>
                    <div>
                      <h2 className="text-lg font-semibold text-white">ISEL to G-code Converter</h2>
                      <p className="mt-1 text-xs text-slate-400">Version {version || "—"} · Developed by ISIN Heaters Ltd.</p>
                      <p className="mt-4 max-w-2xl text-[12px] leading-6 text-slate-400">
                        Converts ISEL/CAM and Fanuc-format programs to G-code for CNC milling machines. Includes configurable corner feed reduction, G1 linearisation, optional G2/G3 output and a high-performance toolpath preview.
                      </p>
                    </div>
                  </div>
                  <div className="mt-5 rounded-lg border border-cyan-300/10 bg-cyan-300/[0.035] p-3">
                    <div className="field-label">COMMAND LINE INTERFACE</div>
                    <code className="mt-2 block overflow-x-auto font-mono text-[11px] text-cyan-100">ISEL_to_Gcode.exe convert in.isel out.ngc [--arcs] [--corners]</code>
                  </div>
                </div>
              </section>
            </div>
          ) : (
            <div className="dashboard-layout flex min-h-0 flex-1 flex-col gap-3">
              <div className="dashboard-grid grid min-h-0 flex-1 gap-3 md:grid-cols-[minmax(280px,0.78fr)_minmax(0,1.55fr)]">
                <div className="flex min-h-0 flex-col gap-3 overflow-y-auto">
                  <section className="tech-panel shrink-0">
                    <div className="panel-heading">
                      <div className="flex items-center gap-2">
                        <FolderOpen size={16} className="text-cyan-300" />
                        <span className="panel-title">INPUT SOURCE</span>
                      </div>
                      <span className="panel-tag">AUTO DETECT</span>
                    </div>
                    <div className="p-3.5">
                      <label className="field-label" htmlFor="source-file">ISEL / CAM / FANUC FILE</label>
                      <div className="mt-2 flex items-center gap-2">
                        <Input
                          id="source-file"
                          value={input}
                          onChange={(e) => setInput(e.target.value)}
                          disabled={busy}
                          spellCheck={false}
                          className="tech-input min-w-0 flex-1 font-mono text-[11px]"
                          placeholder="Drop a source file or browse..."
                        />
                        <Button
                          variant="secondary"
                          size="icon"
                          disabled={busy}
                          onClick={browse}
                          aria-label="Browse for input file"
                          className="scada-icon-button size-9"
                        >
                          <FolderOpen size={16} />
                        </Button>
                      </div>
                      <div className="mt-3 flex flex-wrap items-center justify-between gap-2">
                        <span className="text-[10px] text-slate-600">SUPPORTED: .ISEL · .NCP · .NC</span>
                        <span className="inline-flex items-center gap-1.5 text-[10px] font-medium tracking-wider text-cyan-200">
                          <span className="status-led status-led-blue" />
                          {input ? (input.split(".").pop()?.toUpperCase() || "FILE") + " SOURCE" : "AWAITING FILE"}
                        </span>
                      </div>
                    </div>
                  </section>

                  <section className="tech-panel shrink-0">
                    <div className="panel-heading">
                      <div className="flex items-center gap-2">
                        <Zap size={16} className="text-cyan-300" />
                        <span className="panel-title">MOTION OUTPUT</span>
                      </div>
                      <span className="panel-tag">CONVERSION OPTIONS</span>
                    </div>
                    <div className="space-y-2 p-3">
                      <label className={"option-row " + (useArc ? "option-row-active" : "") + (busy ? " option-row-disabled" : "")}>
                        <span className="option-icon"><Workflow size={16} /></span>
                        <span className="option-copy">
                          <span className="option-title">G2 / G3 ARC COMMANDS</span>
                          <span className="option-description">True arc output · smaller NC files · requires arc-capable controller</span>
                        </span>
                        <Checkbox
                          id="arcs"
                          checked={useArc}
                          disabled={busy}
                          onCheckedChange={(c) => setUseArc(c === true)}
                          className="scada-checkbox"
                        />
                      </label>
                      <label className={"option-row " + (corner ? "option-row-active" : "") + (busy ? " option-row-disabled" : "")}>
                        <span className="option-icon"><Activity size={16} /></span>
                        <span className="option-copy">
                          <span className="option-title">CORNER FEED REDUCTION</span>
                          <span className="option-description">Adaptive feed reduction at sharp G1 turns · geometry unchanged</span>
                          {useArc && <span className="mt-1 block text-[10px] text-amber-300/80">Not applied in G2/G3 arc mode</span>}
                        </span>
                        <Checkbox
                          id="corners"
                          checked={corner}
                          disabled={busy}
                          onCheckedChange={(c) => setCorner(c === true)}
                          className="scada-checkbox"
                        />
                      </label>
                    </div>
                    <div className="border-t border-cyan-100/[0.07] px-3 py-2">
                      <button className="text-[10px] font-semibold tracking-wider text-cyan-300 transition hover:text-cyan-100" onClick={() => setPage("variables")}>
                        EDIT CONVERSION PARAMETERS <ArrowRight size={12} className="ml-1 inline" />
                      </button>
                    </div>
                  </section>

                  <section className="tech-panel shrink-0 flex flex-col">
                    <div className="panel-heading">
                      <div className="flex items-center gap-2">
                        <Radio size={15} className="text-cyan-300" />
                        <span className="panel-title">ENGINE STATUS</span>
                      </div>
                      <span className={"panel-tag " + (status === "Error occurred" ? "panel-tag-error" : status === "Conversion complete!" ? "panel-tag-success" : "")}>
                        {busy ? "RUNNING" : status === "Conversion complete!" ? "COMPLETE" : status === "Error occurred" ? "FAULT" : "STANDBY"}
                      </span>
                    </div>
                    <div className="flex flex-1 flex-col justify-center p-3.5">
                      <div className="flex items-center gap-2">
                        <span className="status-led" />
                        <span className={"text-[12px] font-medium " + statusColor}>{status}</span>
                      </div>
                      <div className="mt-3 flex items-end justify-between">
                        <span className="field-label">CONVERSION PROGRESS</span>
                        <span className="font-mono text-[12px] text-cyan-100">{Math.round(progress * 100)}%</span>
                      </div>
                      <Progress
                        value={Math.round(progress * 100)}
                        className="scada-progress mt-2 [&_[data-slot=progress-track]]:bg-slate-900 [&_[data-slot=progress-indicator]]:bg-cyan-400"
                      />
                      <div className="mt-3 flex items-center justify-between text-[9px] tracking-wider text-slate-600">
                        <span>LOCAL RUST PROCESSING</span>
                        <span>{busy ? "IN PROGRESS" : "READY"}</span>
                      </div>
                    </div>
                  </section>
                </div>

                <section className="tech-panel preview-panel flex min-h-[300px] min-w-0 flex-col">
                  <div className="panel-heading">
                    <div className="flex items-center gap-2">
                      <Box size={16} className="text-cyan-300" />
                      <span className="panel-title">TOOLPATH PREVIEW</span>
                    </div>
                    <span className="panel-tag">{lastOutput ? "GENERATED G-CODE" : "AWAITING OUTPUT"}</span>
                  </div>
                  <div className="min-h-0 flex-1">
                    {lastOutput && toolpathVisible ? (
                      <PreviewPage key={lastOutput} path={lastOutput} embedded />
                    ) : (
                      <div className="preview-placeholder">
                        <div className="preview-placeholder-grid" />
                        <div className="preview-placeholder-crosshair" />
                        <div className="preview-placeholder-core">
                          {lastOutput ? <Box size={32} /> : <Cpu size={32} />}
                          <span>{lastOutput ? "TOOLPATH VIEW HIDDEN" : "AWAITING TOOLPATH DATA"}</span>
                          <small>{lastOutput ? "Select Preview to display the generated path" : "Convert an ISEL / CAM / NC file to inspect its toolpath here"}</small>
                          {lastOutput && (
                            <Button onClick={showToolpath} className="scada-button scada-button-primary mt-3 h-8 px-4 text-[10px]">
                              <Box size={13} /> Show Preview
                            </Button>
                          )}
                        </div>
                        <span className="preview-coordinate preview-coordinate-top">X / Y / Z AXIS</span>
                        <span className="preview-coordinate preview-coordinate-bottom">3D TOOLPATH VISUALISATION</span>
                      </div>
                    )}
                  </div>
                </section>
              </div>

              <div className="dashboard-bottom grid h-[142px] shrink-0 gap-3 md:grid-cols-[minmax(0,1.25fr)_minmax(240px,0.75fr)]">
                <section className="tech-panel event-panel flex min-h-0 flex-col">
                  <div className="panel-heading">
                    <div className="flex items-center gap-2">
                      <Activity size={15} className="text-cyan-300" />
                      <span className="panel-title">EVENT STREAM</span>
                    </div>
                    <span className="panel-tag">CONVERSION LOG</span>
                  </div>
                  <div
                    ref={logBox}
                    className={"event-log select-text min-h-0 flex-1 overflow-y-auto p-3 " + (dropping ? "event-log-drop" : "")}
                  >
                    {log.map((line, i) => (
                      <div key={i} className="event-log-line whitespace-pre-wrap">{line}</div>
                    ))}
                  </div>
                </section>

                <section className={"tech-panel progress-panel flex min-h-0 flex-col " + (status === "Conversion complete!" ? "progress-panel-success" : status === "Error occurred" ? "progress-panel-error" : "")}>
                  <div className="panel-heading">
                    <div className="flex items-center gap-2">
                      {status === "Conversion complete!" ? <CheckCircle2 size={15} className="text-emerald-300" /> : <ShieldCheck size={15} className="text-cyan-300" />}
                      <span className="panel-title">PROCESS RESULT</span>
                    </div>
                    <span className="panel-tag">{busy ? "ACTIVE" : "LOCAL"}</span>
                  </div>
                  <div className="flex min-h-0 flex-1 flex-col justify-center p-3">
                    <div className="flex items-center gap-2">
                      <span className={status === "Conversion complete!" ? "status-led" : status === "Error occurred" ? "status-led-error" : "status-led status-led-blue"} />
                      <span className={"truncate text-[12px] font-semibold " + statusColor}>{status}</span>
                    </div>
                    <p className="mt-2 truncate text-[10px] text-slate-500" title={lastOutput ?? ""}>
                      {lastOutput ? lastOutput.replace(/\\/g, "/").split("/").pop() : "Output file will appear here"}
                    </p>
                    <div className="mt-2 flex items-center justify-between text-[9px] tracking-wider text-slate-600">
                      <span>PROGRAM ESTIMATE</span>
                      <span className="font-mono text-slate-400">{Math.round(progress * 100)}%</span>
                    </div>
                  </div>
                </section>
              </div>
            </div>
          )}
        </main>
      </div>

      <footer className="app-footer flex h-7 shrink-0 items-center justify-between gap-3 px-4 text-[10px] select-none">
        <span className="truncate">
          <span className="text-cyan-200">ENTER</span> Convert
          <span className="mx-2 text-slate-700">·</span>
          <span className="text-cyan-200">CTRL+B</span> Browse
          <span className="mx-2 text-slate-700">·</span>
          Drag & drop source file
        </span>
        <span className="shrink-0 font-mono tracking-wider">ISIN HEATERS LTD. · v{version}</span>
      </footer>

      <Dialog open={msg !== null} onOpenChange={(o) => !o && setMsg(null)}>
        <DialogContent className="scada-dialog border-cyan-300/20 bg-[#0b1c2e] text-slate-100 backdrop-blur-xl">
          <DialogHeader>
            <DialogTitle>{msg?.title}</DialogTitle>
          </DialogHeader>
          <div className="select-text whitespace-pre-wrap text-[13px] leading-6 text-slate-300">{msg?.body}</div>
          <DialogFooter>
            <Button onClick={() => setMsg(null)} className="scada-button scada-button-primary">OK</Button>
          </DialogFooter>
        </DialogContent>
      </Dialog>
    </div>
  );
}
