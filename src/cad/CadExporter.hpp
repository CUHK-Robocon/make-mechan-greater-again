#pragma once

#include "cad/CadImporter.hpp"
#include "cad/TubePdfWriter.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace bto {

enum class StlResolutionPreset {
    Coarse = 0, // Deviation ~0.15 mm, Angle 30 deg
    Fine   = 1, // Deviation ~0.025 mm, Angle 10 deg
    Custom = 2  // User-defined deviation & angle tolerances
};

enum class StlUnit {
    Millimeters = 0,
    Centimeters = 1,
    Meters      = 2,
    Inches      = 3
};

struct StlExportOptions {
    bool binaryFormat = true;                             // true = Binary STL, false = ASCII STL
    StlUnit unit = StlUnit::Millimeters;                  // output coordinate unit
    StlResolutionPreset preset = StlResolutionPreset::Fine;
    double deviationMm = 0.025;                           // linear chord deviation tolerance (mm)
    double angleDeg = 10.0;                               // angular deflection tolerance (deg)
    bool keepOriginalCoordinates = true;                  // keep original origin instead of shifting to positive octant
    bool exportAssemblyStl = false;                       // optionally export full updated assembly as one STL
};

struct ExportOptions {
    bool exportSldprtOnly = true; // BoardTopOpt module exports .SLDPRT only (use Auto-Fabricate for STEP/DXF/STL)
    bool exportSldprtViaCom = true;
    bool exportAssemblyStep = true;
    bool exportStl = true;
    StlExportOptions stlOpts{};
    std::filesystem::path customOutputDir;
    bool cleanExistingOutputs = true;
    bool skipExistingParts = false;
    SwExportOptions swOpts{};
};

struct FabricationExportOptions {
    std::filesystem::path customOutputDir; // default: <source_dir>/MechKit_Export
    bool cleanExistingOutputs = true;
    bool skipExistingParts = false;
    StlExportOptions stlOpts{};
};

struct ExportGroupInfo {
    std::string baseName;
    int quantity = 1;
    std::vector<int> bodyIds;
    std::string primaryBodyName;
    bool includesMirrors = false;
};

struct FabricationExportSummary {
    std::filesystem::path outputRootDir;
    std::filesystem::path dir2D;
    std::filesystem::path dir25D;
    std::filesystem::path dir3D;
    std::filesystem::path dirTube;

    int count2D = 0;
    int count25D = 0;
    int count3D = 0;
    int countTube = 0;
    int skippedTubes = 0;
    uint64_t totalStlTriangles = 0;
    int sourceFileCount = 1;
    int skippedExistingParts = 0;
    std::vector<std::filesystem::path> sourceSubDirs;

    std::vector<ExportGroupInfo> groups2D;
    std::vector<ExportGroupInfo> groups25D;
    std::vector<ExportGroupInfo> groups3D;
    std::vector<ExportGroupInfo> groupsTube;
    std::vector<std::filesystem::path> exportedFiles;
};

struct ExportSummary {
    std::filesystem::path outputRootDir;
    std::filesystem::path dxfDir;
    std::filesystem::path stepDir;
    std::filesystem::path stlDir;
    std::filesystem::path sldprtDir;
    std::filesystem::path reportHtmlPath;

    std::vector<std::filesystem::path> exportedDxfs;
    std::vector<std::filesystem::path> exportedBoardSteps;
    std::vector<std::filesystem::path> exportedStls;
    std::vector<ExportGroupInfo> exportGroups;
    std::filesystem::path exportedAssemblyStep;
    std::filesystem::path exportedAssemblyStl;
    std::filesystem::path exportedSldprt;
    std::filesystem::path exportedPrevVersionSldprt;
    std::filesystem::path exportedParasolidXt;

    int optimizedBoardCount = 0;
    int skippedExistingParts = 0;
    uint64_t totalStlTriangles = 0;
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
    //     ├── stl/     (3D triangle mesh .stl per unique part + optional assembly .stl)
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

    // Writes a clean 2D millimeter DXF of an unmodified 2D board (OUTER_CONTOUR + ORIGINAL_HOLES)
    static bool writeRawBoardDxf(const BoardGeometryInfo& board,
                                 const std::filesystem::path& outDxfPath,
                                 std::string& errorOut);

    // Converts session parts/bodies directly into MechKit_Export/<part>/{2D,2.5D,3D,Tube} in STEP/DXF/STL/PDF formats
    static bool exportFabrication(const LoadedSession& session,
                                  const FabricationExportOptions& opts,
                                  FabricationExportSummary& summaryOut,
                                  std::string& errorOut,
                                  const ProgressCallback& progress = nullptr);

    // Returns part names whose optimized .SLDPRT already exists under exportRoot/<PartName>/
    static std::vector<std::string> findExistingSldprtExports(const LoadedSession& session,
                                                              const std::filesystem::path& exportRoot = {});

    // Returns part names whose 2D/2.5D/3D fabrication folders already contain files under exportRoot/<PartName>/
    static std::vector<std::string> findExistingFabricationExports(const LoadedSession& session,
                                                                   const std::filesystem::path& exportRoot = {});

    // Check whether an output directory already contains exported files
    static bool hasExistingExportFiles(const std::filesystem::path& outputDir);

    // Find the next unused versioned directory (<base>_2, <base>_3, ...)
    static std::filesystem::path nextAvailableOutputDir(const std::filesystem::path& baseOutputDir);

    // Tessellates any B-Rep shape cleanly with configurable Deviation/Angle tolerances and writes Binary or ASCII STL
    static bool writeShapeStl(const TopoDS_Shape& shape,
                              const std::filesystem::path& outPath,
                              const StlExportOptions& stlOpts,
                              uint64_t* triangleCountOut = nullptr,
                              std::string* errorOut = nullptr);

    // Exports an A4 portrait engineering drawing PDF for a Tube solid body
    static bool writeTubePdf(const TopoDS_Shape& shape,
                             const BodyRecord& record,
                             const std::filesystem::path& outPdfPath,
                             const TubePdfOptions& opts,
                             std::string& errorOut);

    // Cuts all active 2D pockets through the original 3D board TopoDS_Shape via OpenCASCADE Boolean Cut
    static bool buildCutBoardShape(const TopoDS_Shape& originalBoard,
                                   const BoardGeometryInfo& board,
                                   const TopOptResult& result,
                                   TopoDS_Shape& cutShapeOut,
                                   std::string& errorOut);
};

} // namespace bto
