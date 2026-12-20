#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace bto {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

enum class BodyCategory {
    Board = 0,
    Tube = 1,
    Shaft = 2,
    Other = 3
};

enum class FabricationKind {
    Board2D  = 0, // Pure 2D flat profile -> STEP + DXF
    Board25D = 1, // 2.5D pocketed/stepped/chamfered board -> STEP + STL
    Part3D   = 2, // 3D solid part (Shaft / Other) -> STEP + STL
    TubePdf  = 3, // Tube -> A4 engineering drawing PDF
    TubeSkip = 4  // Excluded from fabrication export
};

inline const char* categoryToString(BodyCategory c) {
    switch (c) {
        case BodyCategory::Board: return "board";
        case BodyCategory::Tube:  return "tube";
        case BodyCategory::Shaft: return "shaft";
        case BodyCategory::Other: return "other";
    }
    return "other";
}

inline const char* categoryDisplayName(BodyCategory c) {
    switch (c) {
        case BodyCategory::Board: return "Board";
        case BodyCategory::Tube:  return "Tube";
        case BodyCategory::Shaft: return "Shaft";
        case BodyCategory::Other: return "Other";
    }
    return "Other";
}

inline BodyCategory categoryFromString(const std::string& s) {
    if (s == "board" || s == "Board") return BodyCategory::Board;
    if (s == "tube"  || s == "Tube")  return BodyCategory::Tube;
    if (s == "shaft" || s == "Shaft") return BodyCategory::Shaft;
    return BodyCategory::Other;
}

// RGBA color for 3D viewport rendering
inline std::array<float, 4> categoryColor(BodyCategory c) {
    switch (c) {
        case BodyCategory::Board: return {0.18f, 0.52f, 0.92f, 1.0f}; // Blue
        case BodyCategory::Tube:  return {0.58f, 0.62f, 0.67f, 1.0f}; // Steel Gray
        case BodyCategory::Shaft: return {0.95f, 0.58f, 0.16f, 1.0f}; // Orange
        case BodyCategory::Other: return {0.62f, 0.42f, 0.78f, 1.0f}; // Purple
    }
    return {0.6f, 0.6f, 0.6f, 1.0f};
}

struct HoleFeature {
    int id = 0;
    Vec3 center3d{};
    Vec3 axis3d{};
    Vec2 center2d{};
    double radiusMm = 0.0;
    bool isThrough = true;
    int touchingBodyId = -1;
    std::string touchingBodyName;
    bool keepIn = true;
    double keepInWallMm = 3.0;
};

struct ContactInterface {
    int otherBodyId = -1;
    std::string otherBodyName;
    BodyCategory otherCategory = BodyCategory::Other;
    std::string contactType; // "planar_face", "coaxial_hole", "shaft_bore", "proximity"
    double minDistanceMm = 0.0;
    std::vector<int> alignedHoleIds;
};

struct BoardGeometryInfo {
    double thicknessMm = 0.0;
    Vec3 planeOrigin{};
    Vec3 planeNormal{0.0, 0.0, 1.0};
    Vec3 axisU{1.0, 0.0, 0.0};
    Vec3 axisV{0.0, 1.0, 0.0};
    double widthMm = 0.0;
    double heightMm = 0.0;
    double planarAreaMm2 = 0.0;
    std::vector<Vec2> outerContour2d;
    std::vector<std::vector<Vec2>> innerLoops2d;
    std::vector<HoleFeature> holes;
    std::vector<ContactInterface> contacts;
};

struct TubeGeometryInfo {
    Vec3 axisDir{0.0, 0.0, 1.0};
    Vec3 center{};
    double lengthMm = 0.0;
    double widthMm = 0.0;
    double heightMm = 0.0;
    double wallThicknessMm = 0.0;
    bool isRound = false;
};

struct ShaftGeometryInfo {
    Vec3 axisDir{0.0, 0.0, 1.0};
    Vec3 center{};
    double lengthMm = 0.0;
    double outerDiameterMm = 0.0;
    double innerDiameterMm = 0.0;
};

// --- Step 3: Per-Board Topology Optimization Types ---

struct MaterialPreset {
    std::string name = "Al 6061-T6";
    double youngsModulusMPa = 68900.0;
    double poissonRatio = 0.33;
    double densityKgM3 = 2700.0;
    double yieldStressMPa = 276.0;
    // Recommended CNC manufacturing defaults per material
    double recMinFloorMm = 1.5;
    double recHoleMult = 1.75;
    double recMinRibMm = 4.0;
    bool allow25DPocketing = true;
};

inline std::vector<MaterialPreset> defaultMaterialPresets() {
    return {
        {"Al 6061-T6",              68900.0,  0.33, 2700.0, 276.0, 1.5, 1.75, 4.0, true},
        {"Al 7075-T6",              71700.0,  0.33, 2810.0, 503.0, 1.5, 1.75, 3.5, true},
        {"Carbon Fiber (Quasi-Iso)",55000.0,  0.30, 1550.0, 450.0, 2.0, 2.00, 4.5, false},
        {"AISI 304 Stainless",      193000.0, 0.29, 8000.0, 215.0, 1.5, 1.65, 3.5, true},
        {"POM / Delrin",            3100.0,   0.35, 1410.0, 65.0,  2.0, 1.85, 5.0, true},
        {"FR4 / G10 Fiberglass",    22000.0,  0.18, 1850.0, 260.0, 2.0, 2.00, 4.5, false}
    };
}

struct BoardSupport {
    int id = 1;
    int holeId = -1; // >= 0 if attached to a detected HoleFeature
    Vec2 center2d{};
    double radiusMm = 4.0;
    bool fixUx = true;
    bool fixUy = true;
    bool fixUz = true; // also clamps bending rotation if out-of-plane loads exist
    std::string label = "Fixed Support";
};

struct BoardLoad {
    int id = 1;
    int loadCaseIndex = 0;
    int holeId = -1;
    Vec2 center2d{};
    double radiusMm = 4.0;
    double fxN = 0.0;
    double fyN = -100.0;
    double fzN = 0.0; // non-zero activates Mindlin plate bending + membrane shell FEA
    std::string label = "Load";
};

struct BoardCustomRegion {
    int id = 1;
    bool isVoid = false; // false = Keep-In solid, true = Keep-Out void
    Vec2 center2d{};
    double radiusMm = 6.0;
    std::string label = "Keep-In Pad";
};

// Top-level manufacturing process mode
enum class ManufacturingMode {
    Cutout2D = 0,  // Mode 1: 2D In-Plane Through-Cut (Laser, Waterjet, 2-Axis CNC)
    Pocket25D = 1  // Mode 2: 2.5D Pocketing & Rib Layout (Thick CNC Plates & Molded Panels)
};

// Draw direction for Mode 2 (2.5D Pocketing)
enum class PocketSideMode {
    DoubleSided = 0, // Symmetric pockets on both faces around centered web (prevents warp!)
    SingleSided = 1  // Single-setup blind pockets from top face leaving continuous flat back skin
};

// Cutout / Rib layout algorithm inside either Mode 1 or Mode 2
enum class OptMethod {
    HoleTruss = 0, // Hole-to-Hole Delaunay truss + custom hole connections + symmetry
    Isogrid = 1,   // Uniform 60-degree equilateral triangular isogrid lattice
    Simp = 2       // Physics-driven SIMP FEA topology optimization
};

enum class AutoSimpScenario {
    Omnidirectional = 0, // Balanced 4-direction in-plane (0/45/90/135 deg) + Z bending in 2.5D
    AxialPull = 1,       // Tension/compression along Anchor -> Load axis (+ 15% stabilizer)
    TransverseShear = 2, // Shear/bending perpendicular to Anchor -> Load axis (+ 15% stabilizer)
    Torque = 3,          // Tangential torsion couple around loaded bores / hole groups
    OutOfPlaneBend = 4   // Pure Z out-of-plane plate bending (ideal for Mode 2: 2.5D)
};

enum class AutoSimpWeightGoal {
    HeavyDuty = 0,       // ~60% solid (conservative / high stiffness)
    Balanced = 1,        // ~45% solid (default)
    UltraLight = 2       // ~30% solid (aggressive lightweighting)
};

struct CustomRibEdge {
    int holeIdA = -1; // >=0 if snapped to a hole, -1 if free 2D point
    int holeIdB = -1;
    Vec2 ptA{};
    Vec2 ptB{};
};

struct SymmetryAxis2D {
    bool valid = false;
    Vec2 origin{};
    Vec2 dir{0.0, 1.0}; // unit direction along symmetry line
    double errorMm = 0.0;
    bool isCircular = false; // true when outer contour has circular/infinite symmetry
    int detectedRotOrder = 1; // 1 = reflection only, >=2 = discrete N-fold rotational order, 0 = circular (infinite)
};

struct TopOptConfig {
    ManufacturingMode mfgMode = ManufacturingMode::Cutout2D;
    PocketSideMode pocketSides = PocketSideMode::DoubleSided;
    OptMethod method = OptMethod::HoleTruss;
    MaterialPreset material;

    // 2.5D Pocketing parameters (Mode 2)
    double pocketFloorMm = 1.5;        // min remaining floor/web thickness (CNC Al >= 1.5 mm)

    // CNC Design Rules & Clearances
    bool useHoleDiameterMult = true;   // freeze 1.5x-2.0x hole diameter around bolt/bearing holes
    double holeDiameterMult = 1.75;    // outer keep-in diameter = holeDiameterMult * D_hole
    double holeMarginMm = 3.0;         // fixed margin (also floor minimum for tiny holes)
    double edgeKeepInMm = 3.5;         // continuous outer skin / rim width
    double minRibWidthMm = 4.5;        // rib / strut width (recommended >= 2x tool diameter)
    double cncToolRadiusMm = 2.0;      // endmill radius R_min (tool diameter = 2 * R_min)

    // Hole-to-Hole Truss & Isogrid parameters
    double trussBoundaryStepMm = 45.0; // max spacing for outer-edge truss nodes
    double isogridPitchMm = 26.0;      // equilateral triangle side pitch for Isogrid layout
    double isogridAngleDeg = 0.0;      // lattice rotation angle in degrees
    bool trussMergeLowStress = false;
    bool trussUniformSliverMerge = true;
    bool enforceSymmetry = true;
    bool useRotationalSymmetry = false;
    int rotationalSymmetryLines = 6; // N-fold radial symmetry lines (2..12) when rotational symmetry is active
    double rotationalAngleDeg = 0.0;
    bool useCustomSymmetry = false;
    SymmetryAxis2D customSymmetryAxis;
    bool mirrorPocketEdits = true;
    bool useOnlySelectedHoles = false;

    // SIMP FEA parameters (used when method == OptMethod::Simp)
    bool autoSimpEnabled = true;
    AutoSimpScenario autoSimpScenario = AutoSimpScenario::Omnidirectional;
    AutoSimpWeightGoal autoSimpGoal = AutoSimpWeightGoal::Balanced;
    double autoSimpLoadMagN = 200.0;
    double volumeFraction = 0.45;
    double elementSizeMm = 1.5;
    double penalization = 3.0;
    int maxIterations = 70;
    bool useHeavisideProjection = true;
};

// Helper: effective radial keep-in wall radius around a given hole
inline double effectiveHoleKeepInRadius(const HoleFeature& h, const TopOptConfig& cfg) {
    if (cfg.useHoleDiameterMult && h.radiusMm <= 12.0) {
        double multR = h.radiusMm * std::max(1.2, cfg.holeDiameterMult);
        return std::max(multR, h.radiusMm + 1.5);
    }
    return h.radiusMm + std::max(0.5, cfg.holeMarginMm);
}

struct BoardOptSetup {
    TopOptConfig config;
    std::vector<BoardSupport> supports;
    std::vector<BoardLoad> loads;
    std::vector<BoardCustomRegion> customRegions;
    std::vector<int> selectedTrussHoleIds;      // user-selected hole IDs for truss nodes
    std::vector<CustomRibEdge> customRibs;      // user-drawn hole-to-hole connection lines
    bool autoRolesInitialized = false;
    std::vector<int> autoFixedHoleIds;
    std::vector<int> autoLoadedHoleIds;
};

// Cell state in the 2D rasterized board grid
enum CellState : uint8_t {
    CellOutside = 0, // outside board polygon or inside existing hole / void
    CellDesign  = 1, // optimizable material (rho in [rho_min, 1])
    CellKeepIn  = 2  // non-design solid (bolt ring, support/load pad, rim; rho = 1)
};

// Raw truss pocket cell retained so adjacent contours can be interactively combined
struct TrussPocketCell {
    std::vector<Vec2> rawPoly; // un-filleted cell boundary (in board UV mm, CCW)
    int mirrorTwinIdx = -1;    // index of symmetric twin pocket if symmetry is active
    int symGroupId = -1;       // shared group ID across all rotational/mirror twins
    bool enabled = true;
};

struct TopOptResult {
    bool valid = false;
    int nx = 0;
    int ny = 0;
    double originU = 0.0;
    double originV = 0.0;
    double cellSizeMm = 1.0;

    std::vector<uint8_t> cellState;   // size nx * ny
    std::vector<float> density;       // size nx * ny (physical projected density 0..1)
    std::vector<float> vonMisesMPa;   // size nx * ny (from final verification FEA)
    std::vector<float> dispMagMm;     // size nx * ny (element average displacement magnitude)

    // Smooth closed pocket/cutout contours (in board local 2D UV mm) to cut out of the original board
    std::vector<std::vector<Vec2>> smoothedCutouts2d;
    // Per-pocket enable flag (1 = cut out, 0 = canceled by user / kept solid)
    std::vector<uint8_t> cutoutEnabled;
    // Underlying raw cells parallel to smoothedCutouts2d (enables interactive Combine Pockets!)
    std::vector<TrussPocketCell> pocketCells;
    // Symmetry axis detected/used for this board (drawn as red centerline in UI)
    SymmetryAxis2D detectedSymmetry;
    // Hole-to-hole truss skeleton lines (populated in HoleTruss mode for visual inspection)
    std::vector<std::pair<Vec2, Vec2>> trussLines2d;
    std::vector<double> complianceHistory;

    double originalMassGrams = 0.0;
    double optimizedMassGrams = 0.0;
    double massReductionPct = 0.0;
    double originalMaxDispMm = 0.0;
    double optimizedMaxDispMm = 0.0;
    double originalMaxStressMPa = 0.0;
    double optimizedMaxStressMPa = 0.0;
    double safetyFactor = 0.0;

    bool usedBendingMode = false;
    bool hasFeaVerification = false;
    ManufacturingMode mfgModeUsed = ManufacturingMode::Cutout2D;
    PocketSideMode pocketSidesUsed = PocketSideMode::DoubleSided;
    double pocketFloorMmUsed = 0.0;
    double pocketDepthPerSideMm = 0.0;
    OptMethod methodUsed = OptMethod::HoleTruss;
    int iterationsRun = 0;
    bool converged = false;
    double solveSeconds = 0.0;
};

struct BodyRecord {
    int id = 0;
    std::string name;
    std::string material;
    std::string stepFile; // relative path inside sessionDir (e.g. "bodies/body_001.step")
    std::string sourceFilePath; // full path of the CAD file this body came from
    std::string sourcePartName; // stem / part name of the source CAD file

    BodyCategory predictedCategory = BodyCategory::Other;
    double confidence = 0.0;
    std::string classificationReason;

    BodyCategory verifiedCategory = BodyCategory::Other;
    bool userVerified = false;
    bool optimizeTarget = false;
    bool visible = true;

    FabricationKind fabKind = FabricationKind::Part3D;
    bool fabInclude = true;
    std::string fabReason;

    double volumeMm3 = 0.0;
    double surfaceAreaMm2 = 0.0;
    Vec3 bboxMin{};
    Vec3 bboxMax{};
    Vec3 centroid{};
    std::array<double, 3> obbExtents{0.0, 0.0, 0.0}; // sorted descending L1 >= L2 >= L3

    std::optional<BoardGeometryInfo> boardInfo;
    std::optional<TubeGeometryInfo> tubeInfo;
    std::optional<ShaftGeometryInfo> shaftInfo;

    // Step 3 per-board optimization setup & latest result (in-memory + setup persisted)
    std::optional<BoardOptSetup> optSetup;
    std::optional<TopOptResult> optResult;
};

struct SessionManifest {
    int schemaVersion = 1;
    std::string sessionId;
    std::string sourceFilePath;
    std::vector<std::string> sourceFilePaths; // all imported source CAD files (size >= 1)
    std::string sourcePartName;
    std::string sessionDir;
    std::string createdAt;
    bool allVerified = false;
    std::vector<BodyRecord> bodies;
};

// Lightweight tessellated triangle mesh for OpenGL rendering and ray picking
struct BodyMesh {
    int bodyId = 0;
    std::vector<float> vertices; // interleaved: px, py, pz, nx, ny, nz (6 floats per vertex)
    std::vector<uint32_t> indices;
    std::vector<float> edgeLines; // pairs of xyz points for crisp CAD edge wireframe
};

} // namespace bto
