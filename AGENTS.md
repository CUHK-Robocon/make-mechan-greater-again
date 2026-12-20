# MechKit — Multi-Agent Development Guide

MechKit is a C++20 **CAD Automation & Fabrication Suite** built with OpenCASCADE (OCCT), SolidWorks COM dispatch, ImGui/GLFW/GLEW, GLM, nlohmann_json, and Eigen3.

## 1. Module & File Ownership Map

| Module | Files | Responsibility |
| --- | --- | --- |
| **Core Contracts** | `src/core/Types.hpp`, `src/core/SessionManager.hpp/.cpp`, `src/core/BoardSimilarity.hpp/.cpp` | Shared data structures (`SessionManifest`, `BodyRecord`, `BoardGeometryInfo`, `TopOptResult`, `StlExportOptions`), session persistence, symmetry/similarity grouping. |
| **SolidWorks COM** | `src/sw_bridge/ComDispatch.hpp/.cpp`, `src/sw_bridge/SolidWorksBridge.hpp/.cpp` | Out-of-process SolidWorks COM automation (import/export `.SLDPRT` / `.STEP` / `.x_t`, versioned save). |
| **CAD Import & Classification** | `src/cad/CadImporter.hpp/.cpp`, `src/cad/BodyClassifier.hpp/.cpp`, `src/cad/ContactDetector.hpp/.cpp` | Multi-file CAD loading, OBB/feature body classification (`Board`, `Tube`, `Shaft`, `Other`), 2D/2.5D/3D fabrication kind detection, body-to-body contact & fastener hole mapping. |
| **CAD Export Pipeline** | `src/cad/CadExporter.hpp/.cpp` | `.SLDPRT` cut-extrusion builder & `MechKit_Export/` orchestrator, `report.html` generation, conflict checks. |
| **DXF / STL / PDF / Dedup** | `src/cad/DxfWriter.cpp`, `src/cad/StlWriter.cpp`, `src/cad/TubePdfWriter.hpp/.cpp`, `src/cad/PartDeduplicator.hpp/.cpp` | 1:1 mm `AC1015` DXF writer (`writeBoardDxf`, `writeRawBoardDxf`), Binary/ASCII STL writer (`writeShapeStl`), A4 Tube engineering drawing PDF writer (`writeTubePdf`), 3D B-Rep shape deduplication (`X<N>_<name>`). |
| **Optimization Solvers** | `src/solver/Mesh2D.*`, `FeaSolver.*`, `ContourExtractor.*`, `SimpOptimizer.*`, `TrussOptimizer.*` | Auto-SIMP FEA, 2D cutout / 2.5D pocketing, hole-to-hole truss, spline/fillet smoothing, CNC min-radius & strut-width constraints. |
| **UI Core & Shell** | `src/ui/AppWindow.hpp/.cpp`, `src/ui/PlatformDialogs.hpp/.cpp`, `src/ui/UiIcons.hpp/.cpp` | Window lifecycle, font/UI-scale prefs, async I/O worker, top bar & function ribbon, Win32 file/folder dialogs, custom icons & tooltips. |
| **UI Viewport** | `src/ui/Viewport3D.hpp/.cpp`, `src/ui/ViewportPanel.cpp` | OpenGL 3D scene & offscreen part thumbnails, camera fit/orbit/pick, part tabs, `Space+Tab` visual switcher grid. |
| **UI Workspaces** | `src/ui/PartsWorkspacePanel.cpp`, `src/ui/BoardOptView.hpp/.cpp`, `src/ui/FabricateWorkspacePanel.cpp` | Parts inspection/hide/category table, Board TopOpt editor & pocket selector, Auto-Fabricate table & export triggers. |
| **UI Modals** | `src/ui/ExportModals.cpp` | Export modal, overwrite confirmation modals, STL export settings modal, UI scale popup, About/Update popup. |
| **CLI & Packaging** | `src/cli_main.cpp`, `build_installer.bat`, `packaging/build_installer.ps1`, `packaging/mechkit.nsi` | Headless CLI (`mechkit_cli.exe`) and Windows installer packaging. |

## 2. Multi-Agent Coordination Rules

1. **Contract-first changes**: Any struct or signature change in `src/core/Types.hpp`, `src/ui/AppWindow.hpp`, `src/cad/CadExporter.hpp`, or `CMakeLists.txt` must be agreed/merged by the coordinator before parallel agents implement against it.
2. **Single owner per `.cpp` file**: When running `/teamwork` or parallel subagents, never assign two agents to edit the same `.cpp` file simultaneously. Split tasks along the module map above (e.g., Agent A on `DxfWriter.cpp`, Agent B on `StlWriter.cpp`, Agent C on `SimpOptimizer.cpp`, Agent D on `FabricateWorkspacePanel.cpp`).
3. **Unified Export Folder (`MechKit_Export/`)**: All outputs write to `<source_dir>/MechKit_Export/<PartName>/` (`<PartName>_optimized.SLDPRT`, `report.html`, `2D/`, `2.5D/`, `3D/`, `Tube/`). Clean/update only the exported files belonging to the current part; never delete sibling part directories or unrelated files inside `MechKit_Export/`.
4. **UI Conventions**:
   - Scale custom widths/heights/paddings by `uiScale_` or `fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f)`.
   - Attach `ui::showRichTooltip(...)` to toolbar/icon controls rather than adding long inline text.

## 3. Build & Verification

Run from the repository root (`C:\Users\robocon2026-0\Desktop\boardparts_topology_optimization`):

```bat
build_installer.bat
```

Or build only via CMake (Ninja + vcpkg toolchain under `build/`):

```bat
cmake --build build --target MechKit mechkit_cli
```
