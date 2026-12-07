# AGENTS.md — ISEL-to-Gcode

Converts ISEL/CAM programs into the G-code that cnc milling machines read.
Status, open work, bug history and test results are NOT kept here — they live in the
project owner's Obsidian note (`Projeler/ISEL_to_Gcode`). This file is the rule book only.

The repository is public: documentation, comments, commit messages and release notes are
written in English.

## What lives where
- `src-tauri/` is the whole Rust program: library + one executable, `ISEL_to_Gcode`.
  `src/convert.rs` conversion, `src/fanuc.rs` Fanuc-dialect detection and rewrite into
  ISEL lines before conversion (its F->VEL multiplier mirrors convert's divisor),
  `src/corner/` corner feed reduction (read-only geometry analysis; see the
  pipeline section below), `src/gcode.rs` G-code parser for the preview, `src/preview.rs` the
  preview camera math + the GL payload builder (egui-free, testable without a window),
  `src/commands.rs` the Tauri
  commands the UI calls, `src/app.rs` tauri window creation + startup diagnostics,
  `src/main.rs` a thin entry point (CLI first, GUI after).
- The web UI lives in `src/` (Vite + React + TS + Tailwind v4 + shadcn/ui);
  `npm run build` produces `dist/`, which the tauri build script embeds into the exe.
  Delivery stays a single file: never bundle an installer (`tauri build` bundlers off).
- `tests/fixtures/` holds the byte goldens (a synthetic fixture + two real customer
  programs). They are the contract; `src-tauri/tests/` runs them.
- The Python program that produced the goldens is not in the tree. "python line N"
  references in comments belong to it; recover with
  `git show 9b1fa1d^:isel_to_gcode_gui.py`.

### Corner module — one stage per file

`src/corner.rs` was split into a pipeline; keep the split when editing, and put a new
rule in the stage that owns it, not in the driver:

| File | Owns |
|---|---|
| `mod.rs` | contract, the stage map, the geometry-class table, shared constants |
| `stream.rs` | the only place that reads ISEL words: `WorkPos` (per-axis validity), `move_deltas`, `scan_runs` (per-run XY vs 3D) |
| `geometry.rs` | measurement only: `Path` (arc-length parameterisation), `snap`, `step_turns`, `turn_deg`, `segment_len` |
| `run.rs` | stages A–D on one finished run: measure → rounded chains → sharp corners → curve sections |
| `plan.rs` | the driver: command dispatch, run admission (`is_cut_step`), `native_arc` (CWABS/CCWABS), `judge_break` |
| `policy.rs` | `CornerParams`, the angle profile, `factor_with`, `radius_factor` |

Detection map — use it before "fixing" a missing slowdown:

- sharp edge / edge in fine steps → corner candidate, stage C
- fillet or tip shorter than the window → chain of candidates, stage B
- partial arc / polyline circle → run of `curve` vertices, stage D
- **full circle** is not detected here: `convert::try_arc_fit` does it, G2/G3 mode only
- native `CWABS`/`CCWABS` → `plan::native_arc`, one factor on the block's own line
- reversal hidden by a run break (row end at a wall or a narrow tip) → `plan::judge_break`
- 3D surface scan → the same stages with `d3` geometry

## Commands
- Local build/test: `export PATH="$HOME/tools/w64devkit/bin:$PATH"`;
  `npm install && npm run build` (dist/ must exist before the cargo steps), then
  `cd src-tauri && cargo test && cargo build --release`.
- Build artefacts are disposable and the C: drive is small: repeated `cargo test` grows
  `src-tauri/target/debug` to tens of GB (measured: 58 GB). Run tests with
  `CARGO_INCREMENTAL=0` and, after a heavy session, `rm -rf src-tauri/target/debug`;
  `target/release` stays (the exe is the deliverable and also lives on the GitHub release).
- Windows GNU only. Keep `-C link-self-contained=yes` in `src-tauri/.cargo/config.toml`.
- UI dev loop: `npm run tauri dev` (vite on port 1420 + hot reload).
- CLI: `ISEL_to_Gcode.exe convert <in.isel> <out.ngc> [--arcs] [--corners]` — flags come
  after the two paths.
- Finishing a change is `./tools/ship.sh "<conventional commit message>"`: it commits the
  work, bumps the version implied by the commits since the last bump (`feat` = minor,
  `fix` = patch, otherwise none), updates `Cargo.toml`/`Cargo.lock`/`tauri.conf.json`/the
  README badge in the same commit and pushes. A plain `git push` does not bump, and a
  pre-push hook cannot do it: git resolves the refs before the hook runs, so a commit
  made inside the hook is never pushed.
- Release: pushing to `main` publishes it. The `Release` workflow derives the version from
  `version` in `src-tauri/Cargo.toml` (never typed, so it cannot drift), builds the web
  front end, builds and attaches the exe at the pushed commit. If that version is already
  released the job stops before building, so a push without a bump publishes nothing.
  Publishing a release by hand still works: it only attaches the exe to it.

## Do
- Keep the output byte-for-byte identical to `tests/fixtures/*expected*`.
- User-editable numbers (the VEL->F divisor, corner parameters) keep their defaults on the
  Rust side (`Default` impls, `get_*_default` commands) and the UI is seeded from them;
  never restate a default in TS.
- Preserve the reference program's quirks (for example printing negative zero as
  `-0.000`); matching the reference beats being pretty.
- Run conversion and shell dialogs inside async Tauri commands (they execute on tauri's
  thread pool), never on the window thread; `rfd`'s modal IFileDialog runs on the
  calling thread, so calling it from a sync command freezes the window for as long as
  the shell needs (seconds on a network share).
- Check the result of the tauri builder in `app::run_with`; an ignored error means a
  silent exit with no window. The usual cause is a missing Edge WebView2 runtime — the
  error box names it.
- Keep the startup log (`%TEMP%\ISEL_to_Gcode_startup.log`), the panic hook and the error
  box; on a machine where the window never appears, they are the only evidence.
- The preview classifies a block by the **feed in force**, never by the block's own F
  word: F is modal, and the converter writes a reduced F only when the value changes
  (a linearised arc on its first line only, `corner_feed` on change), so one F word
  stands for a whole slowed region. `gcode.rs` tracks the last written F as `modal`;
  `base` (the VEL line) stays the reference a reduced feed is judged against. Falling
  back to `base` for a block without an F word paints a slowed arc or corner zone as
  full-feed cut — measure the Slow/Cut block split on a real corner-on program, not a
  screenshot.
- Define colours in two places: the toolpath palette is the `COLOR_*` constants in
  `preview.rs`, packed into the payload header as normalized RGB (the page paints them
  verbatim and adds nothing of its own except the grid label color, which mirrors
  TEXT_FAINT); the UI chrome palette is CSS custom properties in `src/styles.css`
  (`--isel-*`).
- The preview sends the toolpath once: `preview_data` returns raw f32 bytes
  (`tauri::ipc::Response` → ArrayBuffer) that go straight to a GPU vertex buffer; the
  shader does the projection and orbit/pan/zoom never wait on IPC. The server answers
  only `preview_fit` (on open, resize, Fit and orbit release).
- The payload layout is a two-sided contract: the header offsets are pinned by a
  `preview.rs` test and read by `src/lib/glpayload.ts`; the camera mirror lives in
  `src/lib/preview3d.ts`. Touch the layout or the camera on one side and you touch the
  other, then re-measure with `tools/preview-bench.html` (serve the repo through vite
  dev, feed it a payload dumped by `tests/preview_bench`-style code, watch frame cost
  and paint in chromium headless — `bringToFront` first or rAF never fires).
- The converter embeds `PreviewPage` in the main dashboard after a G-code output exists; it uses the same `preview_data`, `preview_stats` and `preview_fit` commands and GPU path renderer. The standalone `preview.html?p=<path>` entry and `load-path` event remain supported for diagnostics/compatibility. The normal user flow must keep the toolpath viewport inside the main window.
- The exe file icon and Win32 version resource come from the resource `tauri-build`
  embeds from `bundle.icon` in `tauri.conf.json` (assets/icon.ico); pure Rust, no windres.
- Conversion log/status strings shown to the user are the python port's wording, spacing
  included (see the byte-parity comments in `src/App.tsx`).
- The UI needs the WebView2 runtime (built into Windows 11, delivered with Edge updates
  on Windows 10). Keep the "could not open a window" error actionable.
- Keep the `.ngc`/`.isel`/`.ncp` CRLF pins in `.gitattributes`.
- After a code change refresh both graphs: codegraph `sync`, and for graphify the machine's
  update script. graphify lives in its own venv — running `python -m graphify` with the
  default interpreter reports "not installed" even when it is, so never conclude from that.
  `.codegraph/` is untracked, so `sync` produces no diff; `graphify-out/` is tracked, so a
  refresh shows up in the next commit.

## Don't
- In corner feed reduction the machined path must not change: no coordinate moves,
  nothing is rounded or smoothed, and a point inserted to give the deceleration zone a
  block boundary lies exactly on the segment it splits. Line count and line numbers may
  grow only for that reason (a feed can change only at a block boundary); with the
  option off the output stays byte-identical. The zone is a fixed distance
  (`decel_zone_mm`), never a percentage of the segment: stopping distance follows from
  speed and acceleration, not from how long the straight happens to be.
- Do not merge `src/corner/` back into one file, and do not add a classification rule to
  `plan.rs`: one geometry class belongs to exactly one stage (see the table above).
- Do not bring back a Python/.NET/Electron layer; delivery is a single exe with no
  installation. Tauri is the one allowed web stack because it embeds everything in the
  Rust exe.
- Never regenerate a golden from current Rust output just to make a test pass.
- Do not switch the local or CI build to MSVC `link.exe`; it crashes on this machine.
- Do not delete the synthetic fixture goldens (`sample_expected.*`); they cover paths the
  real programs never take (default feed when no VEL is present, R arcs, zero-length
  protection).
- Do not bundle an installer or ship `WebView2Loader.dll` next to the exe; CI's artifact
  stays the bare exe.
- `graphify-out/`, `graph_update.log`, `.codegraph/`, `src-tauri/target/`, `dist/` and
  `node_modules/` are not committed.
- Do not run `cargo fmt`: the code is hand-formatted, rustfmt rewrites the whole tree and
  buries the real change.
- Do not use subagents in this project.

## Codegraph + graphify — automatic use

- **Before opening project files** take a quick look at the architecture:
  ```bash
  read_file graphify-out/GRAPH_REPORT.md   # God Nodes + Communities (first 30 lines are enough)
  ```
- **Before a large refactor or multi-file change** query the graph:
  ```bash
  python -m graphify affected "module_or_function" --depth 2 --graph graphify-out/graph.json
  python -m graphify query "question" --graph graphify-out/graph.json
  ```
- Not needed for small single-file changes — `search_files` is enough.
