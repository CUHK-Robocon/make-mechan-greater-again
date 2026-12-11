# Tunpo Changelog

All release versions are driven from the single `VERSION` file at the repository root.
Use `update_version.bat` (or `packaging\build_installer.ps1 -Bump patch`) to bump versions, run all standalone verification tests, and generate the NSIS setup executable, portable ZIP, and `dist\latest.json` update manifest.

## v0.0.3
- **Faster Open & Export (Async + Parallel)**:
  - Non-blocking background worker threads for Step 1 Import, Temp Session Load, and Step 4 Export with live progress bars.
  - Persistent background SolidWorks COM session reused between Open and Export (avoids launching SW twice).
  - Pure-C++ cached `ModelToSketchTransform` + closed-loop simplification (`~10-20x` faster SolidWorks sketching).
  - Parallel CPU classification & OpenCASCADE tessellation, parallel `BRepAlgoAPI_Cut`, and optional skipping of full assembly STEP for rapid iteration.
- **SolidWorks Multi-Version & Export File Version Compatibility**:
  - Auto-discovers installed/running SolidWorks `2018-2027` (`SldWorks.Application.26..35` + unversioned ProgID) and shows version in the top bar.
  - Step 4 Export option to save native `.SLDPRT` as **1 Year Older** or **2 Years Older** (`IAdvancedSaveAsOptions::SaveAsPreviousVersion` on SW 2024+).
  - Step 4 Export option to generate a **Universal Parasolid (`.x_t`)** file alongside `.SLDPRT` so any older SolidWorks (`2012-2026+`) opens the optimized 3D solid cleanly.
- **UI Clarity & Quick Demo**:
  - Adjustable font family, font size (`12-28 px`), and relative UI scale (`75%-200%`) saved persistently across upgrades.
  - **Auto-SIMP (1-Click FEA)** with auto-detected anchors/loads, scenario presets, and `C1 = C2` contour symmetry.
  - **Simple vs. Advanced Settings** toggle in Step 3 (`Simple` by default) + built-in **`? Quick Demo`** 4-chapter vector animation walkthrough.
- **Unified Upgrade & Version Pipeline**:
  - Single-source `VERSION` file + CMake-configured `tunpo.rc`.
  - Upgrade-aware NSIS installer detects existing installs, checks for running `Tunpo.exe`, cleans stale DLLs, and preserves `%LOCALAPPDATA%\Tunpo\ui_prefs.json`.
  - In-app `v0.0.3` / `About & Check Update` popup reading `dist\latest.json`.

## v0.0.2
- Mode 1 (`2D In-Plane Through-Cut`) & Mode 2 (`2.5D Pocketing & Ribs`: Double-Sided & Single-Sided blind pockets).
- Hole-to-Hole Truss (Delaunay + custom hole links + symmetry + pocket combining), Uniform 60-deg Isogrid Lattice, and 2D/Plate-Bending SIMP FEA.
- Non-destructive Step 4 output subfolders (`dxf/`, `step/`, `sldprt/`, `report.html`) and initial NSIS Windows x64 installer.
