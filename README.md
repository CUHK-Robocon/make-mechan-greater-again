# MechKit — CAD Automation & Fabrication Suite

<p align="center">
  <img src="resources/mechkit_icon.png" alt="MechKit Icon" width="128" />
</p>

> **Version:** `v0.0.6` (driven from [`VERSION`](VERSION)) · **Stack:** C++20 · OpenCASCADE (OCCT) · SolidWorks COM (`2018–2027`) · Dear ImGui + OpenGL · Eigen3 · nlohmann_json  
> **Languages:** `English` · `简体中文` · `繁體中文` · `日本語`

**MechKit** (formerly *Tunpo*) is a desktop CAD automation and fabrication suite that turns SolidWorks parts/assemblies into lightweighted, shop-floor-ready manufacturing files.

> **简体中文简介：** **MechKit** 是一款桌面端 CAD 自动化与制造导出套件，可将 SolidWorks 零件/装配体一键转换为轻量化、可直接加工的制造文件（`DXF` / `STL` / `STEP` / A4 管材 `PDF` / 优化后 `.SLDPRT`）。  
> **繁體中文簡介：** **MechKit** 是一款桌面端 CAD 自動化與製造匯出套件，可將 SolidWorks 零件／組裝體快速轉換為輕量化、可直接加工的製造檔案。

---

## End-to-End Workflow

```mermaid
flowchart LR
    A["Input CAD (.SLDPRT / .SLDASM / .STEP)"] --> B["Import CAD (Additive + Fast Cache)"]
    B --> C["Parts & Bodies (Inspect / Hide / Classify)"]
    C --> D["Board TopOpt (2D / 2.5D Lightening)"]
    C --> E["Auto-Fabricate (Sort & Deduplicate)"]
    D --> F["Unified Export (MechKit_Export/)"]
    E --> F

    F --> O1["Optimized .SLDPRT + report.html"]
    F --> O2["2D/ (STEP + 1:1 mm DXF)"]
    F --> O3["2.5D/ & 3D/ (STEP + STL)"]
    F --> O4["Tube/ (A4 4-View HLR PDF)"]
```

---

## System Architecture

```mermaid
flowchart TD
    subgraph UI["UI Layer (MechKit.exe — ImGui / GLFW / OpenGL)"]
        Shell["AppWindow (Top Bar, Ribbon, Async Worker, CJK Font Atlas)"]
        VP["Viewport3D & ViewportPanel (Scene, Thumbnails, Space+Tab Grid)"]
        WS1["Import CAD Workspace"]
        WS2["Parts & Bodies Workspace"]
        WS3["Board TopOpt Editor (2D Canvas & CNC Rules)"]
        WS4["Auto-Fabricate Workspace"]
        Modals["Export, STL Settings, Overwrite & Display Modals"]
    end

    CLI["Headless CLI (mechkit_cli.exe)"]

    subgraph Core["Core Library (bto_core)"]
        SM["SessionManager & Types (Manifest, Prefs, Paths)"]
        I18N["I18n & Utf8 (EN / zh-CN / zh-TW / ja-JP, STEP CJK)"]
        SW["SolidWorksBridge (Out-of-Process COM Dispatch)"]
        IMP["CadImporter (XCAF + Shared-TShape Dedup + TNPBIN02 Cache)"]
        CLS["BodyClassifier & ContactDetector (Board / Tube / Shaft / Other)"]
        DEDUP["PartDeduplicator & BoardSimilarity (X<N>, Mirror Sync)"]
        OPT["Solvers (Mesh2D, FeaSolver, Truss, Isogrid, Auto-SIMP)"]
        EXP["CadExporter (Orchestrator, report.html, Conflict Checks)"]
        WR["Writers (DxfWriter, StlWriter, TubePdfWriter)"]
    end

    UI --> Core
    CLI --> Core
    IMP --> SW
    IMP --> CLS
    EXP --> SW
    EXP --> WR
    EXP --> DEDUP
    WS3 --> OPT
```

---

## Core Capabilities

| Pillar | What MechKit Does |
| --- | --- |
| **Import CAD** | Multi-file additive import for `.SLDPRT`, `.SLDASM`, and `.STEP` / `.STP`; duplicate-file overwrite prompt; per-file card list with live 3D thumbnails; fast `TNPBIN02` binary cache (`~0.14 s` cached reload on a 261-body assembly). |
| **CJK / UTF-8 Safety** | Decodes STEP `\X2\...\X0\` UTF-16 names to UTF-8; merges Windows CJK fonts (`msyh.ttc`, `msjh.ttc`, `YuGothM.ttc`) and loaded session glyphs directly into the ImGui atlas. |
| **Parts & Classification** | Auto-classifies `Board`, `Tube`, `Shaft`, and `Other` bodies, detects contacts and coaxial bolt holes, supports body hide/isolate (`H` / `Tab`), category override, and `Space+Tab` visual part switching. |
| **Board TopOpt** | **Mode 1 (`2D` Through-Cut)** and **Mode 2 (`2.5D` Pocketing)** with **Hole-to-Hole Truss**, **60° Isogrid**, and **1-Click Auto-SIMP FEA**, CNC endmill/rib rule checks, symmetry sync (`=` identical / `M` mirror), pocket toggle/combine, undo (`Ctrl+Z`), and per-parameter `⋮` user defaults. |
| **Auto-Fabricate** | Automatically sorts bodies into `2D` (`STEP + DXF`), `2.5D` / `3D` (`STEP + STL`), `Tube` (`A4 PDF`), or `Skip`; 3D B-Rep deduplication (`X<N>_<name>`); quick single-tube PDF export; configurable Binary/ASCII STL resolution and units. |
| **SolidWorks Export** | Out-of-process COM writeback of optimized `.SLDPRT` (including `.SLDASM` conversion and previous-version save options on SW 2024+) plus `report.html`. |

---

## Unified Export Layout

All generated outputs sit next to the source CAD file(s) without overwriting sibling parts:

```text
<source_dir>/
└── MechKit_Export/
    └── <PartName>/
        ├── <PartName>_optimized.SLDPRT   # Optimized SolidWorks part (if run)
        ├── report.html                   # Mass & optimization summary
        ├── 2D/                           # 1:1 mm AC1015 .DXF + .STEP
        ├── 2.5D/                         # .STEP + configurable .STL
        ├── 3D/                           # .STEP + configurable .STL
        └── Tube/                         # A4 4-view HLR .PDF (X<qty>_<part_name> box)
```

> Local preferences (`ui_prefs.json`, `user_opt_defaults.json`) are stored in `%LOCALAPPDATA%\MechKit\` (with automatic fallback read from `%LOCALAPPDATA%\Tunpo\` on upgrade).

---

## Quick Install (Windows x64)

Download `MechKit-<version>-win64-setup.exe` (or `MechKit-<version>-win64-portable.zip`) from **[Releases](https://github.com/CUHK-Robocon/make-mechan-greater-again/releases)** and run the installer.  
SolidWorks is optional: `.STEP` import, 2D/2.5D optimization, `.DXF`, `.STEP`, `.STL`, A4 Tube `.PDF`, and HTML reports work standalone; SolidWorks COM enables direct `.SLDPRT`/`.SLDASM` import and native cut-feature writeback.

---

## Building from Source (Windows MSYS2 UCRT64)

### Prerequisites
Install [MSYS2](https://www.msys2.org/) with UCRT64 packages:
- `mingw-w64-ucrt-x86_64-toolchain`
- `mingw-w64-ucrt-x86_64-cmake` / `mingw-w64-ucrt-x86_64-ninja`
- `mingw-w64-ucrt-x86_64-opencascade`
- `mingw-w64-ucrt-x86_64-glfw` / `mingw-w64-ucrt-x86_64-glew` / `mingw-w64-ucrt-x86_64-glm`
- `mingw-w64-ucrt-x86_64-eigen3`
- `mingw-w64-ucrt-x86_64-nlohmann-json`
- `mingw-w64-ucrt-x86_64-nsis` *(for building the setup executable)*

### Build, Run & Package

```bat
:: Launch compiled GUI
run_gui.bat

:: Build executables only (Ninja + MSYS2 UCRT64)
cmake --build build --target MechKit mechkit_cli

:: Build standalone Windows installer + portable ZIP + dist\latest.json
build_installer.bat

:: Bump semantic version in VERSION, rebuild, test, and package
update_version.bat
```

### Headless CLI (`mechkit_cli.exe`)

```bat
mechkit_cli.exe --self-test            :: Synthetic import, classification & contacts
mechkit_cli.exe --test-opt             :: 2D/2.5D SIMP, Truss & Isogrid benchmarks
mechkit_cli.exe --test-export          :: DXF, STEP, Boolean & HTML report checks
mechkit_cli.exe --test-tube-pdf        :: Multi-view A4 Tube PDF generation test
mechkit_cli.exe --test-import-merge    :: Additive multi-file merge test
mechkit_cli.exe <file.SLDPRT|.SLDASM|.STEP>
```

---

## Module Map

| Module | Key Files |
| --- | --- |
| **Core & I18n** | `src/core/Types.hpp`, `SessionManager.*`, `BoardSimilarity.*`, `I18n.*`, `Utf8.hpp` |
| **SolidWorks COM** | `src/sw_bridge/ComDispatch.*`, `SolidWorksBridge.*` |
| **Import & Analysis** | `src/cad/CadImporter.*`, `BodyClassifier.*`, `ContactDetector.*`, `PartDeduplicator.*` |
| **Export & Writers** | `src/cad/CadExporter.*`, `DxfWriter.cpp`, `StlWriter.cpp`, `TubePdfWriter.*` |
| **Optimization Solvers** | `src/solver/Mesh2D.*`, `FeaSolver.*`, `ContourExtractor.*`, `SimpOptimizer.*`, `TrussOptimizer.*` |
| **Desktop UI** | `src/ui/AppWindow.*`, `Viewport3D.*`, `ViewportPanel.cpp`, `PartsWorkspacePanel.cpp`, `BoardOptView.*`, `FabricateWorkspacePanel.cpp`, `ExportModals.cpp`, `PlatformDialogs.*`, `UiIcons.*` |
| **CLI & Packaging** | `src/cli_main.cpp`, `build_installer.bat`, `packaging/build_installer.ps1`, `packaging/mechkit.nsi` |

---

## License

Released under the [MIT License](LICENSE).
