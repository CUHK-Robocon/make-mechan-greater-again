#include "cad/CadExporter.hpp"
#include "cad/CadImporter.hpp"
#include "core/SessionManager.hpp"
#include "solver/SimpOptimizer.hpp"
#include "solver/TrussOptimizer.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <GProp_GProps.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <TopoDS_Compound.hxx>
#include <BRep_Builder.hxx>
#include <gp_Ax2.hxx>

#include <filesystem>
#include <iomanip>
#include <iostream>

namespace {

// Generates a realistic mini robot frame STEP file containing:
// 1) A 3mm-thick gusset board with mounting holes & a large motor clearance hole
// 2) A 12x12x200mm hollow square tube bolted along the board's bottom edge
// 3) A 12x12x180mm hollow square tube touching the board's side
// 4) A cylindrical standoff shaft passing through one of the board's holes
// 5) A solid machined connector block
bool generateSyntheticFrameStep(const std::filesystem::path& outStepPath) {
    // 1. Gusset Board: 120 x 100 x 3 mm (Z in [0, 3])
    TopoDS_Shape board = BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 120.0, 100.0, 3.0).Shape();
    // Large motor hole R=18mm at (60, 50)
    TopoDS_Shape bigHole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(60, 50, -1), gp_Dir(0, 0, 1)), 18.0, 5.0).Shape();
    board = BRepAlgoAPI_Cut(board, bigHole).Shape();
    // 2 bottom mounting bolt holes R=2mm at (20, 6) and (100, 6)
    for (double x : {20.0, 100.0}) {
        TopoDS_Shape bh = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, 6, -1), gp_Dir(0, 0, 1)), 2.0, 5.0).Shape();
        board = BRepAlgoAPI_Cut(board, bh).Shape();
    }
    // Standoff hole R=4mm at (30, 70)
    TopoDS_Shape shHole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 70, -1), gp_Dir(0, 0, 1)), 4.0, 5.0).Shape();
    board = BRepAlgoAPI_Cut(board, shHole).Shape();

    // 2. Bottom Hollow Square Tube: 200 x 12 x 12 mm (wall 1.5 mm) flush against board Z=3..15
    TopoDS_Shape tubeOuter = BRepPrimAPI_MakeBox(gp_Pnt(-40, 0, 3.0), 200.0, 12.0, 12.0).Shape();
    TopoDS_Shape tubeInner = BRepPrimAPI_MakeBox(gp_Pnt(-42, 1.5, 4.5), 204.0, 9.0, 9.0).Shape();
    TopoDS_Shape tube1 = BRepAlgoAPI_Cut(tubeOuter, tubeInner).Shape();
    // Aligned bolt holes through bottom tube at x=20 and x=100
    for (double x : {20.0, 100.0}) {
        TopoDS_Shape th = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, 6, 2.0), gp_Dir(0, 0, 1)), 2.0, 14.0).Shape();
        tube1 = BRepAlgoAPI_Cut(tube1, th).Shape();
    }

    // 3. Vertical Hollow Square Tube: 12 x 180 x 12 mm flush against board Z=3..15
    TopoDS_Shape vOuter = BRepPrimAPI_MakeBox(gp_Pnt(0, 12.0, 3.0), 12.0, 180.0, 12.0).Shape();
    TopoDS_Shape vInner = BRepPrimAPI_MakeBox(gp_Pnt(1.5, 10.0, 4.5), 9.0, 184.0, 9.0).Shape();
    TopoDS_Shape tube2 = BRepAlgoAPI_Cut(vOuter, vInner).Shape();

    // 4. Cylindrical Shaft / Standoff: OD=8mm (R=4mm), L=45mm coaxial with board hole (30, 70)
    TopoDS_Shape shaft = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 70, 0.0), gp_Dir(0, 0, 1)), 3.98, 45.0).Shape();

    // 5. Machined Connector Block: 25 x 22 x 20 mm sitting at (85, 70, 3)
    TopoDS_Shape block = BRepPrimAPI_MakeBox(gp_Pnt(85, 70, 3.0), 25.0, 22.0, 20.0).Shape();

    TopoDS_Compound comp;
    BRep_Builder builder;
    builder.MakeCompound(comp);
    builder.Add(comp, board);
    builder.Add(comp, tube1);
    builder.Add(comp, tube2);
    builder.Add(comp, shaft);
    builder.Add(comp, block);

    std::filesystem::create_directories(outStepPath.parent_path());
    STEPControl_Writer writer;
    if (writer.Transfer(comp, STEPControl_AsIs) != IFSelect_RetDone) return false;
    return writer.Write(outStepPath.string().c_str()) == IFSelect_RetDone;
}

void printSessionSummary(const bto::SessionManifest& m) {
    std::cout << "\n=== Session Summary ===\n";
    std::cout << "Source   : " << m.sourceFilePath << "\n";
    std::cout << "Temp Dir : " << m.sessionDir << "\n";
    std::cout << "Bodies   : " << m.bodies.size() << "\n\n";

    for (const auto& b : m.bodies) {
        std::cout << "  [" << std::setw(2) << b.id << "] "
                  << std::left << std::setw(24) << b.name
                  << " | " << std::setw(6) << bto::categoryDisplayName(b.verifiedCategory)
                  << " (" << std::fixed << std::setprecision(0) << (b.confidence * 100.0) << "%)"
                  << " | Opt=" << (b.optimizeTarget ? "YES" : "no ")
                  << " | " << b.classificationReason << "\n";
        if (b.boardInfo) {
            std::cout << "       -> Board: t=" << std::setprecision(2) << b.boardInfo->thicknessMm
                      << "mm, holes=" << b.boardInfo->holes.size()
                      << ", contacts=" << b.boardInfo->contacts.size() << "\n";
            for (const auto& c : b.boardInfo->contacts) {
                std::cout << "          * touches '" << c.otherBodyName << "' ["
                          << bto::categoryDisplayName(c.otherCategory) << "] ("
                          << c.contactType << ", d=" << c.minDistanceMm << "mm, alignedHoles="
                          << c.alignedHoleIds.size() << ")\n";
            }
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    std::cout << "Tunpo CLI v" TUNPO_VERSION_STR " (SolidWorks COM available: "
              << (bto::SolidWorksBridge::isSolidWorksAvailable() ? "YES" : "NO") << ")\n";

    if (argc < 2) {
        std::cout << "Usage:\n"
                  << "  tunpo_cli --self-test\n"
                  << "  tunpo_cli --test-opt\n"
                  << "  tunpo_cli --test-export\n"
                  << "  tunpo_cli <path/to/file.SLDPRT or .STEP>\n";
        return 0;
    }

    std::string arg = argv[1];
    if (arg == "--test-export") {
        auto testStep = std::filesystem::temp_directory_path() / "BoardTopOpt_SelfTest" / "synthetic_frame.step";
        if (!generateSyntheticFrameStep(testStep)) {
            std::cerr << "Failed to generate synthetic STEP!\n";
            return 1;
        }

        bto::LoadedSession session;
        std::string err;
        if (!bto::CadImporter::importSourceFile(testStep, session, err)) {
            std::cerr << "Import failed: " << err << "\n";
            return 1;
        }

        // Optimize the extracted board via Hole-to-Hole Truss & cancel pocket #1
        double origVolMm3 = 0.0;
        for (auto& b : session.manifest.bodies) {
            if (b.verifiedCategory == bto::BodyCategory::Board && b.boardInfo.has_value()) {
                origVolMm3 = b.volumeMm3;
                bto::BoardOptSetup setup;
                setup.config.method = bto::OptMethod::HoleTruss;
                setup.config.edgeKeepInMm = 3.0;
                setup.config.holeMarginMm = 3.5;
                setup.config.minRibWidthMm = 5.0;
                setup.config.cncToolRadiusMm = 2.0;
                bto::TopOptResult res;
                if (!bto::TrussOptimizer::optimizeBoard(*b.boardInfo, setup, res, err)) {
                    std::cerr << "Truss optimization failed: " << err << "\n";
                    return 1;
                }
                // Cancel pocket 0 to test user cancellation carries into Step 4 export
                if (!res.cutoutEnabled.empty()) {
                    res.cutoutEnabled[0] = 0;
                    bto::TrussOptimizer::reverifyActiveCutouts(*b.boardInfo, setup, res);
                }
                b.optSetup = std::move(setup);
                b.optResult = std::move(res);
                break;
            }
        }

        bto::ExportSummary sum;
        if (!bto::CadExporter::exportAll(session, false, sum, err,
                                         [](const std::string& msg, float p) {
                                             std::cout << "  [" << static_cast<int>(p * 100) << "%] " << msg << "\n";
                                         })) {
            std::cerr << "Export failed: " << err << "\n";
            return 1;
        }

        std::cout << "\n=== Step 4 Export Verification ===\n";
        std::cout << "  Root Dir : " << sum.outputRootDir.string() << "\n";
        std::cout << "  dxf/     : " << sum.exportedDxfs.size() << " file(s)\n";
        std::cout << "  step/    : " << sum.exportedBoardSteps.size() << " board(s) + assembly="
                  << (!sum.exportedAssemblyStep.empty() ? "YES" : "NO") << "\n";
        std::cout << "  sldprt/  : dir exists=" << (std::filesystem::exists(sum.sldprtDir) ? "YES" : "NO")
                  << " (" << sum.sldprtNote << ")\n";
        std::cout << "  report   : " << sum.reportHtmlPath.string() << "\n";

        // Re-read the exported 3D cut board STEP and verify actual 3D B-Rep volume reduction!
        double cutVolMm3 = 0.0;
        if (!sum.exportedBoardSteps.empty()) {
            STEPControl_Reader reader;
            if (reader.ReadFile(sum.exportedBoardSteps.front().string().c_str()) == IFSelect_RetDone) {
                reader.TransferRoots();
                GProp_GProps props;
                BRepGProp::VolumeProperties(reader.OneShape(), props);
                cutVolMm3 = std::abs(props.Mass());
            }
        }
        double volSavedPct = (origVolMm3 > 1e-6) ? (100.0 * (origVolMm3 - cutVolMm3) / origVolMm3) : 0.0;
        std::cout << std::fixed << std::setprecision(2)
                  << "  3D STEP B-Rep Volume: " << origVolMm3 << " mm^3 -> " << cutVolMm3
                  << " mm^3 (-" << volSavedPct << "%)\n";

        // Also verify Mode 2 (2.5D Double-Sided Pocketing) 3D STEP blind-pocket volume reduction!
        bool export25DOk = false;
        for (auto& b : session.manifest.bodies) {
            if (b.verifiedCategory == bto::BodyCategory::Board && b.boardInfo.has_value()) {
                b.optSetup->config.mfgMode = bto::ManufacturingMode::Pocket25D;
                b.optSetup->config.pocketSides = bto::PocketSideMode::DoubleSided;
                b.optSetup->config.pocketFloorMm = 1.5; // 3.0mm plate with 1.5mm floor => 0.75mm per side
                bto::TrussOptimizer::reverifyActiveCutouts(*b.boardInfo, b.optSetup.value(), *b.optResult);
                TopoDS_Shape cut25D;
                std::string cErr;
                if (bto::CadExporter::buildCutBoardShape(session.shapes[0], *b.boardInfo, *b.optResult, cut25D, cErr)) {
                    GProp_GProps p25;
                    BRepGProp::VolumeProperties(cut25D, p25);
                    double vol25 = std::abs(p25.Mass());
                    double saved25 = (origVolMm3 > 1e-6) ? (100.0 * (origVolMm3 - vol25) / origVolMm3) : 0.0;
                    std::cout << "  2.5D Double-Sided STEP Vol: " << origVolMm3 << " -> " << vol25
                              << " mm^3 (-" << saved25 << "%)\n";
                    // 2.5D with 1.5mm floor removes ~half the volume of 2D through-cut!
                    export25DOk = (vol25 > cutVolMm3 + 500.0 && vol25 < origVolMm3 - 500.0);
                }
                break;
            }
        }

        if (!sum.exportedDxfs.empty() && std::filesystem::exists(sum.exportedDxfs.front()) &&
            !sum.exportedBoardSteps.empty() && !sum.exportedAssemblyStep.empty() &&
            std::filesystem::exists(sum.reportHtmlPath) &&
            volSavedPct > 15.0 && volSavedPct < 80.0 && export25DOk) {
            std::cout << "STEP 4 EXPORT TEST PASSED!\n";
            return 0;
        }
        std::cerr << "STEP 4 EXPORT TEST FAILED!\n";
        return 2;
    }
    if (arg == "--test-opt") {
        auto testStep = std::filesystem::temp_directory_path() / "BoardTopOpt_SelfTest" / "synthetic_frame.step";
        if (!std::filesystem::exists(testStep)) {
            if (!generateSyntheticFrameStep(testStep)) {
                std::cerr << "Failed to generate synthetic STEP!\n";
                return 1;
            }
        }
        bto::LoadedSession session;
        std::string err;
        if (!bto::CadImporter::importSourceFile(testStep, session, err)) {
            std::cerr << "Import failed: " << err << "\n";
            return 1;
        }
        // Find the extracted gusset board
        const bto::BodyRecord* boardRec = nullptr;
        for (const auto& b : session.manifest.bodies) {
            if (b.verifiedCategory == bto::BodyCategory::Board && b.boardInfo.has_value()) {
                boardRec = &b;
                break;
            }
        }
        if (!boardRec) {
            std::cerr << "No board found in synthetic frame.\n";
            return 1;
        }
        const auto& board = *boardRec->boardInfo;

        // Test 1: In-plane 2D Plane Stress optimization on the 120x100x3mm gusset board
        bto::BoardOptSetup setup;
        setup.config.material = bto::defaultMaterialPresets()[0]; // Al 6061-T6
        setup.config.volumeFraction = 0.45;
        setup.config.elementSizeMm = 1.5;
        setup.config.minRibWidthMm = 4.5;
        setup.config.cncToolRadiusMm = 2.0;
        setup.config.edgeKeepInMm = 2.5;
        setup.config.maxIterations = 65;

        // Fix the 2 bottom mounting bolt holes (detected at y ~ 6)
        // Load the top standoff hole (detected at y ~ 70) with Fx=300N, Fy=-400N
        int supId = 1;
        for (const auto& h : board.holes) {
            if (h.radiusMm < 3.0) {
                bto::BoardSupport s;
                s.id = supId++;
                s.holeId = h.id;
                s.center2d = h.center2d;
                s.radiusMm = h.radiusMm + 1.5;
                setup.supports.push_back(s);
            } else if (h.radiusMm >= 3.0 && h.radiusMm <= 6.0) {
                bto::BoardLoad ld;
                ld.id = 1;
                ld.holeId = h.id;
                ld.center2d = h.center2d;
                ld.radiusMm = h.radiusMm + 1.5;
                ld.fxN = 300.0;
                ld.fyN = -400.0;
                ld.fzN = 0.0;
                setup.loads.push_back(ld);
            }
        }

        std::cout << "\n--- Running Test 1: 2D Plane Stress Board SIMP Optimization ---\n";
        bto::TopOptResult res1;
        if (!bto::SimpOptimizer::optimizeBoard(board, setup, res1, err)) {
            std::cerr << "Test 1 FAILED: " << err << "\n";
            return 1;
        }
        std::cout << std::fixed << std::setprecision(2)
                  << "  Grid       : " << res1.nx << " x " << res1.ny << " (h=" << res1.cellSizeMm << "mm)\n"
                  << "  Solve time : " << res1.solveSeconds << " s (" << res1.iterationsRun << " iters)\n"
                  << "  Mass       : " << res1.originalMassGrams << "g -> " << res1.optimizedMassGrams
                  << "g (-" << res1.massReductionPct << "%)\n"
                  << "  Max Disp   : " << std::setprecision(4) << res1.originalMaxDispMm
                  << "mm -> " << res1.optimizedMaxDispMm << "mm\n"
                  << "  Max Stress : " << std::setprecision(2) << res1.originalMaxStressMPa
                  << "MPa -> " << res1.optimizedMaxStressMPa << "MPa (SF=" << res1.safetyFactor << ")\n"
                  << "  CNC Cutouts: " << res1.smoothedCutouts2d.size() << " smooth closed pocket(s)\n";

        // Test 2: Combined Membrane + Out-of-Plane Mindlin Plate Bending (add Fz = -80 N)
        std::cout << "\n--- Running Test 2: Combined Membrane + Out-of-Plane Plate Bending ---\n";
        setup.loads[0].fzN = -80.0;
        setup.config.maxIterations = 50;
        bto::TopOptResult res2;
        if (!bto::SimpOptimizer::optimizeBoard(board, setup, res2, err)) {
            std::cerr << "Test 2 FAILED: " << err << "\n";
            return 1;
        }
        std::cout << std::fixed << std::setprecision(2)
                  << "  BendingMode: " << (res2.usedBendingMode ? "YES" : "NO") << "\n"
                  << "  Solve time : " << res2.solveSeconds << " s (" << res2.iterationsRun << " iters)\n"
                  << "  Mass       : " << res2.originalMassGrams << "g -> " << res2.optimizedMassGrams
                  << "g (-" << res2.massReductionPct << "%)\n"
                  << "  Max Disp   : " << std::setprecision(4) << res2.originalMaxDispMm
                  << "mm -> " << res2.optimizedMaxDispMm << "mm\n"
                  << "  Max Stress : " << std::setprecision(2) << res2.originalMaxStressMPa
                  << "MPa -> " << res2.optimizedMaxStressMPa << "MPa (SF=" << res2.safetyFactor << ")\n"
                  << "  CNC Cutouts: " << res2.smoothedCutouts2d.size() << " smooth closed pocket(s)\n";

        // Test 3: Hole-to-Hole Truss Pocketing (Symmetry + Uniform + Combine Adjacent!)
        std::cout << "\n--- Running Test 3: Symmetric Uniform Hole-to-Hole Truss & Combine Pockets ---\n";
        setup.loads[0].fzN = 0.0;
        setup.config.method = bto::OptMethod::HoleTruss;
        setup.config.minRibWidthMm = 5.0;
        setup.config.edgeKeepInMm = 3.0;
        setup.config.holeMarginMm = 3.5;
        setup.config.cncToolRadiusMm = 2.0;
        setup.config.enforceSymmetry = true;
        setup.config.trussUniformSliverMerge = true;
        bto::TopOptResult res3;
        if (!bto::TrussOptimizer::optimizeBoard(board, setup, res3, err)) {
            std::cerr << "Test 3 FAILED: " << err << "\n";
            return 1;
        }
        int twinPairs = 0;
        for (const auto& c : res3.pocketCells) {
            if (c.mirrorTwinIdx >= 0) twinPairs++;
        }
        std::cout << std::fixed << std::setprecision(2)
                  << "  Solve time : " << res3.solveSeconds << " s\n"
                  << "  Symmetry   : " << (res3.detectedSymmetry.valid ? "AUTO-DETECTED" : "none")
                  << " (err=" << res3.detectedSymmetry.errorMm << "mm, mirrored pockets=" << twinPairs << ")\n"
                  << "  Truss Lines: " << res3.trussLines2d.size() << " hole/corner ribs\n"
                  << "  CNC Pockets: " << res3.smoothedCutouts2d.size() << " filleted closed pocket(s)\n"
                  << "  Mass       : " << res3.originalMassGrams << "g -> " << res3.optimizedMassGrams
                  << "g (-" << res3.massReductionPct << "%)\n";

        // Test combining two adjacent pockets! Mass MUST strictly decrease (rib removed, both pockets merged!)
        size_t beforeCombine = res3.smoothedCutouts2d.size();
        double massBeforeCombine = res3.optimizedMassGrams;
        bool combinedOk = false;
        for (int a = 0; a < static_cast<int>(res3.pocketCells.size()) && !combinedOk; ++a) {
            for (int b = a + 1; b < static_cast<int>(res3.pocketCells.size()) && !combinedOk; ++b) {
                if (bto::TrussOptimizer::arePocketsAdjacent(res3, a, b, 3.5)) {
                    std::string cErr;
                    if (bto::TrussOptimizer::combinePockets(board, setup, res3, a, b, cErr)) {
                        std::cout << "  Combine Test: Merged pockets #" << (a + 1) << " + #" << (b + 1)
                                  << " -> " << beforeCombine << " => " << res3.smoothedCutouts2d.size()
                                  << " pocket(s), mass " << massBeforeCombine << "g -> "
                                  << res3.optimizedMassGrams << "g\n";
                        combinedOk = (res3.optimizedMassGrams < massBeforeCombine);
                    }
                }
            }
        }

        // Test 4: Uniform 60-degree Isogrid Lattice (Mode 1)
        std::cout << "\n--- Running Test 4: Uniform Isogrid Lattice (Mode 1) ---\n";
        setup.config.method = bto::OptMethod::Isogrid;
        setup.config.isogridPitchMm = 26.0;
        setup.config.mfgMode = bto::ManufacturingMode::Cutout2D;
        bto::TopOptResult res4;
        if (!bto::TrussOptimizer::optimizeBoard(board, setup, res4, err)) {
            std::cerr << "Test 4 FAILED: " << err << "\n";
            return 1;
        }
        std::cout << std::fixed << std::setprecision(2)
                  << "  Solve time : " << res4.solveSeconds << " s\n"
                  << "  Isogrid    : " << res4.smoothedCutouts2d.size() << " filleted triangular pocket(s)\n"
                  << "  Mass       : " << res4.originalMassGrams << "g -> " << res4.optimizedMassGrams
                  << "g (-" << res4.massReductionPct << "%)\n";

        // Test 5: Mode 2 - 2.5D Double-Sided Pocketing & Bending Floor Physics
        std::cout << "\n--- Running Test 5: Mode 2 (2.5D Double-Sided Pocketing) ---\n";
        setup.config.mfgMode = bto::ManufacturingMode::Pocket25D;
        setup.config.pocketSides = bto::PocketSideMode::DoubleSided;
        setup.config.pocketFloorMm = 1.5;
        setup.config.method = bto::OptMethod::HoleTruss;
        bto::TopOptResult res5;
        if (!bto::TrussOptimizer::optimizeBoard(board, setup, res5, err)) {
            std::cerr << "Test 5 FAILED: " << err << "\n";
            return 1;
        }
        std::cout << std::fixed << std::setprecision(2)
                  << "  Floor/Depth: " << res5.pocketFloorMmUsed << "mm floor | "
                  << res5.pocketDepthPerSideMm << "mm per side\n"
                  << "  Mass       : " << res5.originalMassGrams << "g -> " << res5.optimizedMassGrams
                  << "g (-" << res5.massReductionPct << "%)\n"
                  << "  Max Disp   : " << std::setprecision(4) << res5.optimizedMaxDispMm
                  << "mm | Max Stress: " << std::setprecision(2) << res5.optimizedMaxStressMPa << "MPa\n";

        // Test 6: 1-Click Auto-SIMP (Zero Manual BCs + Auto Symmetry)
        std::cout << "\n--- Running Test 6: 1-Click Auto-SIMP (Zero Manual BCs + Symmetry) ---\n";
        bto::BoardOptSetup autoSetup;
        autoSetup.config.method = bto::OptMethod::Simp;
        autoSetup.config.autoSimpEnabled = true;
        autoSetup.config.autoSimpScenario = bto::AutoSimpScenario::Omnidirectional;
        autoSetup.config.autoSimpGoal = bto::AutoSimpWeightGoal::Balanced;
        autoSetup.config.enforceSymmetry = true;
        bto::TopOptResult res6;
        if (!bto::SimpOptimizer::optimizeBoard(board, autoSetup, res6, err)) {
            std::cerr << "Test 6 FAILED: " << err << "\n";
            return 1;
        }
        std::cout << std::fixed << std::setprecision(2)
                  << "  Solve time : " << res6.solveSeconds << " s (" << res6.iterationsRun << " iters)\n"
                  << "  Symmetry   : " << (res6.detectedSymmetry.valid ? "AUTO-ENFORCED" : "none")
                  << " (err=" << res6.detectedSymmetry.errorMm << "mm)\n"
                  << "  Mass       : " << res6.originalMassGrams << "g -> " << res6.optimizedMassGrams
                  << "g (-" << res6.massReductionPct << "%)\n"
                  << "  CNC Cutouts: " << res6.smoothedCutouts2d.size() << " smooth closed pocket(s)\n";

        if (res1.valid && res1.massReductionPct > 20.0 && res1.smoothedCutouts2d.size() >= 1 &&
            res2.valid && res2.usedBendingMode && res2.optimizedMaxDispMm > res1.optimizedMaxDispMm &&
            res3.valid && res3.massReductionPct > 15.0 && res3.smoothedCutouts2d.size() >= 3 && combinedOk &&
            res4.valid && res4.smoothedCutouts2d.size() >= 4 && res4.massReductionPct > 10.0 &&
            res5.valid && res5.mfgModeUsed == bto::ManufacturingMode::Pocket25D &&
            res5.optimizedMassGrams > res3.optimizedMassGrams && res5.optimizedMaxDispMm < res3.optimizedMaxDispMm &&
            res6.valid && res6.massReductionPct > 20.0 && res6.smoothedCutouts2d.size() >= 1 &&
            res6.detectedSymmetry.valid) {
            std::cout << "\nOPTIMIZATION BENCHMARK PASSED!\n";
            return 0;
        }
        std::cerr << "\nOPTIMIZATION BENCHMARK FAILED ASSERTIONS.\n";
        return 2;
    }
    if (arg == "--self-test") {
        auto testStep = std::filesystem::temp_directory_path() / "BoardTopOpt_SelfTest" / "synthetic_frame.step";
        std::cout << "Generating synthetic multi-body frame STEP: " << testStep.string() << "\n";
        if (!generateSyntheticFrameStep(testStep)) {
            std::cerr << "Failed to generate synthetic STEP!\n";
            return 1;
        }

        bto::LoadedSession session;
        std::string err;
        bool ok = bto::CadImporter::importSourceFile(
            testStep, session, err,
            [](const std::string& msg, float p) {
                std::cout << "  [" << static_cast<int>(p * 100) << "%] " << msg << "\n";
            });
        if (!ok) {
            std::cerr << "Import failed: " << err << "\n";
            return 1;
        }
        printSessionSummary(session.manifest);

        // Verify expected classifications: 1 Board, 2 Tubes, 1 Shaft, 1 Other
        int nBoard = 0, nTube = 0, nShaft = 0, nOther = 0;
        int boardContacts = 0;
        for (const auto& b : session.manifest.bodies) {
            switch (b.predictedCategory) {
                case bto::BodyCategory::Board:
                    nBoard++;
                    if (b.boardInfo) boardContacts = static_cast<int>(b.boardInfo->contacts.size());
                    break;
                case bto::BodyCategory::Tube:  nTube++;  break;
                case bto::BodyCategory::Shaft: nShaft++; break;
                case bto::BodyCategory::Other: nOther++; break;
            }
        }
        std::cout << "\nSelf-test counts: Board=" << nBoard << " Tube=" << nTube
                  << " Shaft=" << nShaft << " Other=" << nOther
                  << " | BoardContacts=" << boardContacts << "\n";

        if (nBoard == 1 && nTube == 2 && nShaft == 1 && nOther == 1 && boardContacts >= 3) {
            std::cout << "SELF-TEST PASSED!\n";
            return 0;
        }
        std::cerr << "SELF-TEST FAILED: Unexpected classification counts.\n";
        return 2;
    }

    bto::LoadedSession session;
    std::string err;
    bool ok = bto::CadImporter::importSourceFile(
        arg, session, err,
        [](const std::string& msg, float p) {
            std::cout << "  [" << static_cast<int>(p * 100) << "%] " << msg << "\n";
        });
    if (!ok) {
        std::cerr << "Error: " << err << "\n";
        return 1;
    }
    printSessionSummary(session.manifest);
    return 0;
}
