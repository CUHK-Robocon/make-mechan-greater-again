# MechKit — CAD Automation & Fabrication Suite

**MechKit** (formerly *Tunpo*) is a native **C++20** desktop **CAD Automation & Fabrication Suite**, featuring direct SolidWorks COM integration (`2018-2027`), an OpenCASCADE B-Rep kernel, hardware-accelerated Dear ImGui + OpenGL rendering, multi-language UI (`English`, `简体中文`, `繁體中文`, `日本語`), and manufacturing-ready output generation.

> Current Release: **v0.0.3** (driven from [`VERSION`](VERSION))

---

## Key Features

- **SolidWorks-Style CommandManager & Modular Functions (`f1`, `f2`, ...)**
  - Quick Access bar (`Ctrl+O`, `Ctrl+S`, Temp Session, UI Scale `Ctrl+`/`-`/`0`, About & Updater) paired with a function-first ribbon architecture (`f1: Board TopOpt` + extensible Function Hub for upcoming engineering modules).
  - Scalable crisp vector icons with hover rich tooltips and adjustable font family / pixel size / UI scaling persisted across sessions.
- **Steps 1 & 2 — Multi-Body Extraction & Verification**
  - Reads `.SLDPRT` (via persistent SolidWorks COM) or `.STEP` / `.STP` files on background worker threads with live progress.
  - Classifies bodies into **Board**, **Tube**, **Shaft**, and **Other**, detects contact interfaces/aligned bolt holes, and stores editable temp sessions (`manifest.json`).
- **Step 3 — 2D & 2.5D Topology Optimization**
  - **Mode 1 (`2D` Through-Cut)** for laser, waterjet, and 2-axis CNC sheet stock.
  - **Mode 2 (`2.5D` Pocketing & Ribs)** (Double-Sided anti-warp or Single-Sided flat back) preserving continuous outer skin and pocket floors (`>= 1.5 mm`) for bending stiffness.
  - **Three Layout Algorithms**:
    - **Hole-to-Hole Truss** (Delaunay structural ribs, endmill fillet radius `R_min`, adjacent pocket combining, symmetry `C1 = C2`).
    - **Uniform 60-deg Isogrid Lattice** clipped cleanly to board contours and hole keep-in rings.
    - **1-Click Auto-SIMP FEA** (automatic anchor/load detection by touching neighbor group + scenario presets + manual `Fx/Fy/Fz` & mesh tuning).
  - **Smart Multi-Board Productivity**:
    - Auto-detects **Identical (`=`)** and **Mirror-Symmetric (`M`)** boards across the assembly and automatically propagates optimization layouts and pocket edits across matching siblings.
    - Live completion tracking (`DONE` / `Pending`), progress pills, `Next ->` navigation, **Eraser**, **Undo (`Ctrl+Z`)**, and **Clear Edits**.
    - **Fusion-style per-parameter `⋮` menu** (`Save as User Default`, `Reset to User Default`, `Reset to System Default`) plus locked preset material constants (`E`, `Poisson`, `Density`, `Yield`).
- **Step 4 — Non-Destructive Multi-Format Export**
  - Exports per-board `dxf/`, `step/`, optional `sldprt/` (with native cut-extrude sketches and `SaveAsPreviousVersion` support on SW 2024+), **Universal Parasolid (`.x_t`)**, optional full-assembly `.STEP`, and `report.html`.

---

## Quick Install (Windows x64)

Download `MechKit-<version>-win64-setup.exe` (or `MechKit-<version>-win64-portable.zip`) from **[Releases](https://github.com/CUHK-Robocon/make-mechan-greater-again/releases)** and run the installer.  
SolidWorks is optional: STEP import, 2D/2.5D optimization, `.DXF`, `.STEP`, `.x_t`, and HTML reports work standalone; SolidWorks COM enables direct `.SLDPRT` opening and native cut-feature writeback.

---

## Building from Source (Windows MSYS2 UCRT64)

### Prerequisites
Install [MSYS2](https://www.msys2.org/) with UCRT64 packages:
- `mingw-w64-ucrt-x86_64-toolchain`
- `mingw-w64-ucrt-x86_64-cmake` / `mingw-w64-ucrt-x86_64-ninja`
- `mingw-w64-ucrt-x86_64-opencascade`
- `mingw-w64-ucrt-x86_64-glfw`
- `mingw-w64-ucrt-x86_64-glew`
- `mingw-w64-ucrt-x86_64-eigen3`
- `mingw-w64-ucrt-x86_64-nlohmann-json`
- `mingw-w64-ucrt-x86_64-nsis` *(for building the setup executable)*

### Build & Package
Run either script from the project root:
- **`build_installer.bat`** — compiles Release targets (`MechKit.exe` + `mechkit_cli.exe`), runs standalone self-tests, and builds `dist\MechKit-<version>-win64-setup.exe`, portable ZIP, and `dist\latest.json`.
- **`update_version.bat`** — bumps semantic version (patch/minor/major or explicit) in `VERSION`, rebuilds, tests, and packages an upgrade-ready installer.

---

## License

Released under the [MIT License](LICENSE).
