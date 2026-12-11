#pragma once

#include "cad/CadImporter.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"
#include <filesystem>
#include <string>
#include <vector>

namespace bto {

struct ExportOptions {
    bool exportSldprtViaCom = true;
    bool exportAssemblyStep = true;
    SwExportOptions swOpts{};
};

struct ExportSummary {
    std::filesystem::path outputRootDir;
    std::filesystem::path dxfDir;
    std::filesystem::path stepDir;
    std::filesystem::path sldprtDir;
    std::filesystem::path reportHtmlPath;

    std::vector<std::filesystem::path> exportedDxfs;
    std::vector<std::filesystem::path> exportedBoardSteps;
    std::filesystem::path exportedAssemblyStep;
    std::filesystem::path exportedSldprt;
    std::filesystem::path exportedPrevVersionSldprt;
    std::filesystem::path exportedParasolidXt;

    int optimizedBoardCount = 0;
    double totalOriginalMassGrams = 0.0;
    double totalOptimizedMassGrams = 0.0;
    bool sldprtExported = false;
    std::string sldprtNote;
};

class CadExporter {
public:
    // Exports all optimized boards into separate subfolders under:
    //   <original_source_dir>/<part_name>_optimized/
    //     ├── dxf/     (individual 2D CAM .dxf per optimized board)
    //     ├── step/    (individual 3D cut .step per board + full updated assembly .step)
    //     ├── sldprt/  (copied .SLDPRT + optional previous-version & universal .x_t)
    //     └── report.html
    static bool exportAll(const LoadedSession& session,
                          const ExportOptions& opts,
                          ExportSummary& summaryOut,
                          std::string& errorOut,
                          const ProgressCallback& progress = nullptr);

    static bool exportAll(const LoadedSession& session,
                          bool exportSldprtViaCom,
                          ExportSummary& summaryOut,
                          std::string& errorOut,
                          const ProgressCallback& progress = nullptr);

    // Writes a clean 2D millimeter DXF (OUTER_CONTOUR, ORIGINAL_HOLES, OPTIMIZED_CUTOUTS)
    static bool writeBoardDxf(const BoardGeometryInfo& board,
                              const TopOptResult& result,
                              const std::filesystem::path& outDxfPath,
                              std::string& errorOut);

    // Cuts all active 2D pockets through the original 3D board TopoDS_Shape via OpenCASCADE Boolean Cut
    static bool buildCutBoardShape(const TopoDS_Shape& originalBoard,
                                   const BoardGeometryInfo& board,
                                   const TopOptResult& result,
                                   TopoDS_Shape& cutShapeOut,
                                   std::string& errorOut);
};

} // namespace bto
