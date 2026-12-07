# ISEL to G-code Converter

Windows GUI application that converts ISEL CAM files and Fanuc-style G-code (for example
SolidWorks CAM post output) into standard G-code (NC) programs for CNC machines.

![version](https://img.shields.io/badge/version-2.16.1-blue)
![rust](https://img.shields.io/badge/rust-stable-orange)
![platform](https://img.shields.io/badge/platform-Windows%2010%2F11-lightgrey)

## Features

- **Dark futuristic SCADA-style GUI** with drag & drop, file browsing and an embedded toolpath preview
- **Coordinate conversion** — ISEL integer coordinates (×1000) to mm
- **Feed conversion** — ISEL `VEL` values to G-code `F` feed rates
- **Two output modes:**
  - `G1 linearised` — arcs expanded into short line segments
  - `G2/G3 arc commands` — true arc output with full-circle detection (R format, split into two semicircles for controller compatibility)
- **Spindle handling** — `S... M03` from `SPINDLE CW`, with `M05`/`M30` program end
- **Corner feed reduction** (on by default in the app; per file on the CLI with `--corners`) — analyses the whole XY toolpath and lowers the feed around genuine sharp corners, halves it on the move that parks the tool above the hole right before a straight Z plunge, then restores it. Curved sections are recognised as curves, not as a chain of corners, so each arc runs at one steady reduced feed and the straights keep full speed. On a raster the slowdown sits on the short step-over at the row end, where the turn actually is, so the long rows keep full speed. Programs whose fine steps move X, Y and Z together — 3D surface work such as scanning or sculptured moulds — are recognised automatically, and the same slowdowns then follow the real 3D path, including bends that only show up in Z; contour programs keep the XY behaviour exactly as before. Only the `F` word of existing movements changes, plus — where a feed has to drop on a long move — one extra point inserted on that same move, because a block boundary is the only place a machine can change feed. The machined path never changes: coordinates stay exactly the same and nothing is rounded or smoothed, so a few line numbers shift and the file grows by a handful of blocks; with the option off the output is byte-identical. In the toolpath preview the movements that run at a reduced feed are drawn green.
- **Fanuc-format input** — a `.nc` file printed by a Fanuc post processor (SolidWorks CAM and
  similar) is recognized automatically and converted like an ISEL program; the file format
  needs no setting. The export must be absolute, mm programming: inch (G20), canned drilling
  cycles, cutter compensation (G41/G42), spindle CCW and inch/incremental options stop the
  conversion with an error that names the line and what to turn off in the post
- **Toolpath preview** — 3D view that opens isometric with an X/Y/Z axis triad turning with the camera; orbit, pan, zoom, and a grid top view
- **Estimated cycle time** shown after conversion
- Single-file `.exe` — no installation required; renders with the Edge WebView2
  runtime that ships with Windows 11 (and arrives with Edge updates on Windows 10)

## Usage

1. Download the latest release (`ISEL_to_Gcode.exe`) from the [Releases](https://github.com/47Hunter47/ISEL-to-Gcode-Converter/releases) page.
2. Run the executable.
3. Drag & drop your ISEL file (`.isel`) or ISELCAM export (`.ncp`) onto the window, or a
   Fanuc-format `.nc` file from SolidWorks CAM or another post processor (or click **Browse**,
   or drop the file onto the `ISEL_to_Gcode.exe` icon). The format is detected from the file
   itself.
4. Optionally enable **Use G2/G3 arc commands** if your controller supports arcs.
5. **Corner Feed Reduction** is on by default: it slows the machine around sharp corners and halves the feed of the move that parks the tool above the hole just before a straight Z plunge. The slowdown is a fixed **Deceleration zone** (default 2 mm on each side of the corner, editable on the Variables page): on a long move one extra point is inserted that far from the corner so the machine can slow down just before it, and the rest of the move keeps full speed — the machined path is unchanged, only a few line numbers shift. If your parts are mostly short zig-zag passes — every turn is a corner there, so the program takes noticeably longer — switch it off. Programs whose fine steps move X, Y and Z together (3D surface scanning, sculptured moulds) are detected on their own: the slowdowns then follow the real 3D path and also cover bends that appear only in Z, which costs extra time on scan-type parts — the same trade-off as corner slowing, and switch it off the same way. Everything else keeps exactly its previous behaviour. Every slowdown distance and ratio is an editable field on the **Variables** page, together with the **VEL → F divisor** (the number the ISEL feed value is divided by to print `F`; 16.6667 matches the ISIN machines, change it only if your controller reads `VEL` differently). A change there applies to the next conversion; values outside the usable range are corrected automatically.
6. Click **Convert** and choose a save location (`.ngc`).
7. Inspect the generated toolpath in the embedded **Toolpath Preview** panel before running the program. Use Fit, pan, orbit and zoom to inspect it.

> ⚠ The estimated program time is an approximation and may differ from actual machine time depending on machine parameters.

> ℹ Antivirus programs that judge files by reputation (Avast and similar) may treat a
> freshly downloaded copy of `ISEL_to_Gcode.exe` as suspicious on the first launch and
> hold it for a scan. The exe arrives straight from GitHub with no installer, and its
> Authenticode signature is self-signed (`CN=ISIN Heaters Ltd.`) rather than issued by a
> commercial certificate authority, so no third party vouches for a brand-new build and
> the scanner has never seen it. The scan will come back clean. If your antivirus
> quarantined the file, restore or allow it; later launches run normally.

## Output format

Programs start with a standard header and end with spindle stop:

```
N00001 G21
N00002 G17
N00003 G40
N00004 G49
N00005 G90
N00006 G94
N00007 G0 Z...        ← first Z safe retract
N00008 S1200 M03      ← spindle starts after the tool is clear
...
M05
M30
```

The first spindle command is emitted **after** the first Z safe retract, so the spindle starts turning only once the tool is clear of the workpiece. Subsequent spindle speed changes are emitted immediately.

ISEL arcs are flat XY circles. If a `CWABS`/`CCWABS` line asks for a height (`Z`) different from the current one, the arc is skipped and a warning is shown in the log, so a height change is never lost silently inside an arc.

## Building from source

Requires Rust (the `src-tauri/rust-toolchain.toml` file pins the toolchain), on
Windows the GNU binutils that toolchain needs for linking (MSYS2/WinLibs or
`winget install BrechtSanders.WinLibs.POSIX.UCRT`), and Node.js 22+ for the UI.

```bat
npm install
npm run build
cd src-tauri
cargo build --release --features custom-protocol
```

`cargo build --release --features custom-protocol` embeds the built UI into the exe,
so the result stays a single file in `src-tauri/target/release/`. (Built without that
feature the exe looks for a dev server at `localhost:1420` instead and shows an empty
"page not found" window.) The same executable also runs
without the window for scripting: `ISEL_to_Gcode.exe convert in.isel out.ngc [--arcs] [--corners]`
(flags come after the two paths; `--corners` enables corner feed reduction).

`cargo test` compares the output byte-for-byte with reference conversions,
including two real customer programs in `tests/fixtures`, and checks that corner
feed reduction never changes a coordinate, a movement or a line number — only
the `F` values.
