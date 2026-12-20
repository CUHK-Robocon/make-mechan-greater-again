#pragma once

#include "core/Types.hpp"
#include <filesystem>
#include <string>
#include <vector>

namespace bto {

struct SwBodyMeta {
    std::string name;
    std::string material;
    Vec3 bboxMinMm{};
    Vec3 bboxMaxMm{};
    Vec3 centroidMm{};
    double volumeMm3 = 0.0;
};

struct SwExportResult {
    std::filesystem::path exportedStepPath;
    std::string partDefaultMaterial;
    std::vector<SwBodyMeta> bodies;
};

struct SwBoardCutSpec {
    std::string bodyName;
    Vec3 centroidMm{};
    double thicknessMm = 3.0;
    Vec3 planeOriginMm{};
    Vec3 planeNormal{0.0, 0.0, 1.0};
    bool is25DPocket = false;
    bool doubleSided = true;
    double pocketDepthMm = 0.0;
    // Closed cutout loops in world 3D coordinates (mm) on the board plane
    std::vector<std::vector<Vec3>> cutoutLoops3dMm;
};

enum class SwExportVersionMode {
    CurrentVersion = 0, // Save in currently installed SolidWorks version
    Previous1Year = 1,  // Save 1 release older (requires SW 2024+, e.g. 2026 -> 2025)
    Previous2Years = 2  // Save 2 releases older (requires SW 2024+, e.g. 2026 -> 2024)
};

struct SwExportOptions {
    SwExportVersionMode versionMode = SwExportVersionMode::CurrentVersion;
    bool alsoExportParasolidXt = true; // Universal .x_t opens in ALL SolidWorks 2012-2026+
};

class SolidWorksBridge {
public:
    // Checks if any SolidWorks COM ProgID (2018..2027+) is registered on this Windows PC
    static bool isSolidWorksAvailable();

    // Returns installed/running SolidWorks major year (e.g. 2026), 1 if unversioned generic ProgID, or 0 if unavailable
    static int detectInstalledSolidWorksYear();

    // Closes any hidden background SolidWorks instance that MechKit launched (never closes user-opened sessions)
    static void shutdownBackgroundInstance();

    // Connects to running SolidWorks (or launches headless/background instance),
    // opens the .SLDPRT or .SLDASM read-only, collects body/component names, materials, and bounding boxes,
    // and exports a STEP AP214 copy into outputStepPath without modifying the original file.
    static bool exportPartToStep(const std::filesystem::path& sldprtPath,
                                 const std::filesystem::path& outputStepPath,
                                 SwExportResult& resultOut,
                                 std::string& errorOut);

    // Step 4: Copies originalSldprtPath -> outputSldprtPath (or converts .SLDASM -> multi-body .SLDPRT
    // via SolidWorks SaveAs3 without modifying the original), opens the copy in SolidWorks via COM,
    // sketches every active cutout loop onto each optimized board's planar face, applies a body-scoped
    // Through-All / Blind Cut-Extrude, and saves.
    // Optionally exports a previous-version .SLDPRT copy and universal Parasolid (.x_t).
    static bool exportOptimizedSldprt(const std::filesystem::path& originalSldprtPath,
                                      const std::filesystem::path& outputSldprtPath,
                                      const std::vector<SwBoardCutSpec>& boardCuts,
                                      std::string& errorOut,
                                      const SwExportOptions& opts = {},
                                      std::filesystem::path* outPrevVersionPath = nullptr,
                                      std::filesystem::path* outParasolidPath = nullptr);
};

} // namespace bto
