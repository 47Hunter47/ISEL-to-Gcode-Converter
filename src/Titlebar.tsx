import { CircuitBoard, Minus, Square, X } from "lucide-react";
import { getCurrentWindow } from "@tauri-apps/api/window";

const control =
  "flex h-10 w-11 items-center justify-center text-slate-500 transition-colors duration-150 hover:bg-cyan-300/10 hover:text-cyan-100";

export default function Titlebar({ version }: { version: string }) {
  const w = "__TAURI_INTERNALS__" in window ? getCurrentWindow() : null;

  return (
    <div data-tauri-drag-region className="app-titlebar flex h-12 shrink-0 items-center justify-between pl-4 select-none">
      <div data-tauri-drag-region className="pointer-events-none flex items-center gap-3">
        <div className="titlebar-emblem">
          <CircuitBoard size={20} strokeWidth={1.6} />
        </div>
        <div className="flex flex-col gap-0.5">
          <span className="text-[13px] font-semibold tracking-wide text-slate-100">ISEL <span className="text-cyan-300">TO G-CODE</span></span>
          <span className="text-[9px] tracking-[0.19em] text-slate-500">PRECISION · CONTROL · PERFORMANCE <span className="ml-1 text-slate-600">v{version}</span></span>
        </div>
      </div>
      <div className="flex h-full items-center">
        <div className="mr-3 hidden items-center gap-2 sm:flex">
          <span className="status-led" />
          <span className="text-[9px] font-semibold tracking-[0.18em] text-cyan-100/75">LOCAL WORKSTATION</span>
        </div>
        <button aria-label="Minimize" className={control} onClick={() => w?.minimize()}>
          <Minus size={15} strokeWidth={1.6} />
        </button>
        <button aria-label="Maximize" className={control} onClick={() => w?.toggleMaximize()}>
          <Square size={11} strokeWidth={1.6} />
        </button>
        <button aria-label="Close" className={control + " hover:bg-rose-500/80 hover:text-white"} onClick={() => w?.close()}>
          <X size={15} strokeWidth={1.6} />
        </button>
      </div>
    </div>
  );
}
