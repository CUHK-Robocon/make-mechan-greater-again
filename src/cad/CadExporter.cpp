#include "cad/CadExporter.hpp"

#include "core/SessionManager.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeFix_Shape.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <thread>

namespace bto {

namespace {

std::string toLowerStr(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

void writeDxfPolyline(std::ostream& os,
                      const std::string& layer,
                      int colorIndex,
                      const std::vector<Vec2>& pts,
                      double shiftX,
                      double shiftY) {
    if (pts.size() < 2) return;
    os << "0\nLWPOLYLINE\n"
       << "8\n" << layer << "\n"
       << "62\n" << colorIndex << "\n"
       << "90\n" << pts.size() << "\n"
       << "70\n1\n"; // closed polyline
    for (const auto& p : pts) {
        os << "10\n" << (p.x - shiftX) << "\n"
           << "20\n" << (p.y - shiftY) << "\n";
    }
}

void writeDxfCircle(std::ostream& os,
                    const std::string& layer,
                    int colorIndex,
                    const Vec2& center,
                    double radius,
                    double shiftX,
                    double shiftY) {
    os << "0\nCIRCLE\n"
       << "8\n" << layer << "\n"
       << "62\n" << colorIndex << "\n"
       << "10\n" << (center.x - shiftX) << "\n"
       << "20\n" << (center.y - shiftY) << "\n"
       << "30\n0.0\n"
       << "40\n" << radius << "\n";
}

bool writeShapeStep(const TopoDS_Shape& shape, const std::filesystem::path& outPath) {
    STEPControl_Writer writer;
    if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone) return false;
    return writer.Write(outPath.string().c_str()) == IFSelect_RetDone;
}

gp_Pnt uvToWorld3D(const BoardGeometryInfo& b, double u, double v, double alongNormal) {
    return gp_Pnt(
        b.planeOrigin.x + u * b.axisU.x + v * b.axisV.x + alongNormal * b.planeNormal.x,
        b.planeOrigin.y + u * b.axisU.y + v * b.axisV.y + alongNormal * b.planeNormal.y,
        b.planeOrigin.z + u * b.axisU.z + v * b.axisV.z + alongNormal * b.planeNormal.z
    );
}

bool writeHtmlReport(const LoadedSession& session,
                     const ExportSummary& summary,
                     const std::filesystem::path& outHtml) {
    std::ofstream ofs(outHtml, std::ios::binary | std::ios::trunc);
    if (!ofs) return false;

    double totalSaved = summary.totalOriginalMassGrams - summary.totalOptimizedMassGrams;
    double totalPct = (summary.totalOriginalMassGrams > 1e-6)
                          ? (100.0 * totalSaved / summary.totalOriginalMassGrams)
                          : 0.0;

    ofs << std::fixed << std::setprecision(2);
    ofs << "<!DOCTYPE html><html><head><meta charset='utf-8'>"
        << "<title>Tunpo v" TUNPO_VERSION_STR " Report - " << session.manifest.sourcePartName << "</title>"
        << "<style>"
        << "body{font-family:Segoe UI,Arial,sans-serif;background:#13171d;color:#e6edf3;margin:32px;}"
        << "h1,h2{color:#58a6ff;} .card{background:#1c222b;border:1px solid #30363d;border-radius:8px;padding:16px;margin-bottom:20px;}"
        << "table{width:100%;border-collapse:collapse;margin-top:10px;}"
        << "th,td{border:1px solid #30363d;padding:8px 12px;text-align:left;}"
        << "th{background:#212832;color:#79c0ff;} .ok{color:#3fb950;font-weight:bold;}"
        << "code{background:#262d38;padding:2px 6px;border-radius:4px;}"
        << "</style></head><body>";

    ofs << "<h1>Tunpo v" TUNPO_VERSION_STR " — Board Optimization Report</h1>";
    ofs << "<div class='card'>"
        << "<p><b>Source Part:</b> <code>" << session.manifest.sourceFilePath << "</code></p>"
        << "<p><b>Generated:</b> " << SessionManager::currentIsoTimestamp() << "</p>"
        << "<p><b>Optimized Boards:</b> " << summary.optimizedBoardCount
        << " &nbsp;|&nbsp; <b>Total Board Mass:</b> " << summary.totalOriginalMassGrams << " g &rarr; "
        << summary.totalOptimizedMassGrams << " g (<span class='ok'>-" << totalPct << "% / -"
        << totalSaved << " g saved</span>)</p>"
        << "</div>";

    ofs << "<div class='card'><h2>Output Subfolders</h2><ul>"
        << "<li><b>DXF (2D CNC / Laser / Waterjet):</b> <code>" << summary.dxfDir.string() << "</code> ("
        << summary.exportedDxfs.size() << " file(s))</li>"
        << "<li><b>STEP (3D Individual Boards + Assembly):</b> <code>" << summary.stepDir.string() << "</code> ("
        << summary.exportedBoardSteps.size() << " board(s) + "
        << (summary.exportedAssemblyStep.empty() ? "no assembly" : "full assembly") << ")</li>"
        << "<li><b>SLDPRT (Native SolidWorks Copy):</b> <code>" << summary.sldprtDir.string() << "</code> — "
        << (summary.sldprtExported ? "<span class='ok'>Exported</span> " + summary.sldprtNote : summary.sldprtNote) << "</li>";
    if (!summary.exportedParasolidXt.empty()) {
        ofs << "<li><b>Universal Parasolid (.x_t for all older SolidWorks):</b> <code>"
            << summary.exportedParasolidXt.filename().string() << "</code></li>";
    }
    if (!summary.exportedPrevVersionSldprt.empty()) {
        ofs << "<li><b>Previous-Version .SLDPRT:</b> <code>"
            << summary.exportedPrevVersionSldprt.filename().string() << "</code></li>";
    }
    ofs << "</ul></div>";

    ofs << "<div class='card'><h2>Per-Board Summary</h2><table>"
        << "<tr><th>ID</th><th>Board Name</th><th>Mode</th><th>Thickness / Floor</th><th>Material</th>"
        << "<th>Original Mass (g)</th><th>Optimized Mass (g)</th><th>Saved (%)</th>"
        << "<th>Active Pockets</th><th>Min Radius (mm)</th></tr>";

    for (const auto& b : session.manifest.bodies) {
        if (b.verifiedCategory != BodyCategory::Board || !b.boardInfo || !b.optResult || !b.optResult->valid) {
            continue;
        }
        const auto& r = *b.optResult;
        int activeCuts = 0;
        for (size_t k = 0; k < r.smoothedCutouts2d.size(); ++k) {
            if (k >= r.cutoutEnabled.size() || r.cutoutEnabled[k] != 0) activeCuts++;
        }
        std::string matName = b.optSetup ? b.optSetup->config.material.name : b.material;
        double minR = b.optSetup ? b.optSetup->config.cncToolRadiusMm : 2.0;

        std::string modeLabel = (r.mfgModeUsed == ManufacturingMode::Pocket25D)
                                    ? ((r.pocketSidesUsed == PocketSideMode::DoubleSided) ? "2.5D Double-Sided" : "2.5D Single-Sided")
                                    : "2D Through-Cut";
        std::ostringstream thkStr;
        thkStr << std::fixed << std::setprecision(2) << b.boardInfo->thicknessMm << " mm";
        if (r.mfgModeUsed == ManufacturingMode::Pocket25D) {
            thkStr << " (Floor " << r.pocketFloorMmUsed << " / Cut " << r.pocketDepthPerSideMm << ")";
        }

        ofs << "<tr><td>" << b.id << "</td><td>" << b.name << "</td><td>" << modeLabel << "</td><td>" << thkStr.str()
            << "</td><td>" << matName << "</td><td>" << r.originalMassGrams
            << "</td><td>" << r.optimizedMassGrams << "</td><td class='ok'>-" << r.massReductionPct
            << "%</td><td>" << activeCuts << "</td><td>" << minR << "</td></tr>";
    }

    ofs << "</table></div></body></html>";
    return true;
}

} // namespace

bool CadExporter::writeBoardDxf(const BoardGeometryInfo& board,
                                const TopOptResult& result,
                                const std::filesystem::path& outDxfPath,
                                std::string& errorOut) {
    if (board.outerContour2d.size() < 3) {
        errorOut = "Board has no valid outer contour for DXF export.";
        return false;
    }

    // Shift bottom-left corner of outer contour to (0, 0) for clean CAM placement
    double minU = std::numeric_limits<double>::max();
    double minV = std::numeric_limits<double>::max();
    for (const auto& p : board.outerContour2d) {
        minU = std::min(minU, p.x);
        minV = std::min(minV, p.y);
    }

    std::filesystem::create_directories(outDxfPath.parent_path());
    std::ofstream ofs(outDxfPath, std::ios::binary | std::ios::trunc);
    if (!ofs) {
        errorOut = "Failed to open DXF file for writing: " + outDxfPath.string();
        return false;
    }

    ofs << std::fixed << std::setprecision(4);

    // Minimal clean AutoCAD R2000 (AC1015) DXF with millimeter units
    ofs << "0\nSECTION\n2\nHEADER\n"
        << "9\n$ACADVER\n1\nAC1015\n"
        << "9\n$INSUNITS\n70\n4\n"   // 4 = Millimeters
        << "9\n$MEASUREMENT\n70\n1\n" // 1 = Metric
        << "0\nENDSEC\n";

    bool is25D = (result.mfgModeUsed == ManufacturingMode::Pocket25D &&
                  result.pocketDepthPerSideMm > 0.05 &&
                  result.pocketDepthPerSideMm < board.thicknessMm - 0.1);
    std::string cutLayer = "OPTIMIZED_CUTOUTS";
    int cutColor = 6;
    if (is25D) {
        std::ostringstream ls;
        ls << std::fixed << std::setprecision(2)
           << ((result.pocketSidesUsed == PocketSideMode::DoubleSided) ? "POCKET_DOUBLE_" : "POCKET_SINGLE_")
           << result.pocketDepthPerSideMm << "MM";
        cutLayer = ls.str();
        cutColor = 30; // Orange for 2.5D depth-controlled pockets
    }

    ofs << "0\nSECTION\n2\nTABLES\n"
        << "0\nTABLE\n2\nLAYER\n70\n3\n"
        << "0\nLAYER\n2\nOUTER_CONTOUR\n70\n0\n62\n7\n6\nCONTINUOUS\n"
        << "0\nLAYER\n2\nORIGINAL_HOLES\n70\n0\n62\n3\n6\nCONTINUOUS\n"
        << "0\nLAYER\n2\n" << cutLayer << "\n70\n0\n62\n" << cutColor << "\n6\nCONTINUOUS\n"
        << "0\nENDTAB\n0\nENDSEC\n";

    ofs << "0\nSECTION\n2\nENTITIES\n";

    // 1. Outer board contour
    writeDxfPolyline(ofs, "OUTER_CONTOUR", 7, board.outerContour2d, minU, minV);

    // 2. Original circular holes (exact CIRCLE entities)
    for (const auto& h : board.holes) {
        writeDxfCircle(ofs, "ORIGINAL_HOLES", 3, h.center2d, h.radiusMm, minU, minV);
    }
    // Also export any non-circular original inner loops (slots, etc.) not matching a circular hole
    for (const auto& loop : board.innerLoops2d) {
        if (loop.size() < 3) continue;
        Vec2 cen{0.0, 0.0};
        for (const auto& p : loop) { cen.x += p.x; cen.y += p.y; }
        cen.x /= static_cast<double>(loop.size());
        cen.y /= static_cast<double>(loop.size());
        bool matchesCircle = false;
        for (const auto& h : board.holes) {
            if (std::hypot(cen.x - h.center2d.x, cen.y - h.center2d.y) < 0.8) {
                matchesCircle = true;
                break;
            }
        }
        if (!matchesCircle) {
            writeDxfPolyline(ofs, "ORIGINAL_HOLES", 3, loop, minU, minV);
        }
    }

    // 3. Active optimized cutout pockets
    for (size_t k = 0; k < result.smoothedCutouts2d.size(); ++k) {
        if (k < result.cutoutEnabled.size() && result.cutoutEnabled[k] == 0) continue;
        writeDxfPolyline(ofs, cutLayer, cutColor, result.smoothedCutouts2d[k], minU, minV);
    }

    ofs << "0\nENDSEC\n0\nEOF\n";
    return true;
}

bool CadExporter::buildCutBoardShape(const TopoDS_Shape& originalBoard,
                                     const BoardGeometryInfo& board,
                                     const TopOptResult& result,
                                     TopoDS_Shape& cutShapeOut,
                                     std::string& errorOut) {
    if (originalBoard.IsNull()) {
        errorOut = "Original 3D board shape is null.";
        return false;
    }

    // Build cutting prisms for all active pockets (Through-Cut vs 2.5D Single/Double-Sided Blind Pockets)
    const bool is25D = (result.mfgModeUsed == ManufacturingMode::Pocket25D &&
                        result.pocketDepthPerSideMm > 0.05 &&
                        result.pocketDepthPerSideMm < board.thicknessMm - 0.1);
    const double halfT = 0.5 * board.thicknessMm;
    const double pad = 2.5;

    auto addPrism = [&](const std::vector<Vec2>& loop, double startAlongN, double vecLenAlongN,
                        TopoDS_Compound& comp, BRep_Builder& bld) -> bool {
        BRepBuilderAPI_MakePolygon polyMaker;
        gp_Pnt prevPt;
        bool hasPrev = false;
        int added = 0;
        for (const auto& p : loop) {
            gp_Pnt p3 = uvToWorld3D(board, p.x, p.y, startAlongN);
            if (!hasPrev || prevPt.Distance(p3) > 1e-3) {
                polyMaker.Add(p3);
                prevPt = p3;
                hasPrev = true;
                added++;
            }
        }
        if (added < 3) return false;
        polyMaker.Close();
        if (!polyMaker.IsDone()) return false;

        TopoDS_Wire wire = polyMaker.Wire();
        BRepBuilderAPI_MakeFace faceMaker(wire, Standard_True);
        if (!faceMaker.IsDone()) return false;

        gp_Vec extVec(
            board.planeNormal.x * vecLenAlongN,
            board.planeNormal.y * vecLenAlongN,
            board.planeNormal.z * vecLenAlongN
        );
        BRepPrimAPI_MakePrism prismMaker(faceMaker.Face(), extVec, Standard_True);
        if (!prismMaker.IsDone()) return false;
        bld.Add(comp, prismMaker.Shape());
        return true;
    };

    TopoDS_Compound cutters;
    BRep_Builder builder;
    builder.MakeCompound(cutters);
    int cutterCount = 0;

    for (size_t k = 0; k < result.smoothedCutouts2d.size(); ++k) {
        if (k < result.cutoutEnabled.size() && result.cutoutEnabled[k] == 0) continue;
        const auto& loop = result.smoothedCutouts2d[k];
        if (loop.size() < 3) continue;

        if (!is25D) {
            // Mode 1: Full through-thickness cutout
            if (addPrism(loop, -(halfT + pad), 2.0 * (halfT + pad), cutters, builder)) {
                cutterCount++;
            }
        } else if (result.pocketSidesUsed == PocketSideMode::SingleSided) {
            // Mode 2 Single-Sided: mill down from top face (+halfT) by depth, leaving bottom floor intact
            double depth = result.pocketDepthPerSideMm;
            if (addPrism(loop, halfT + pad, -(depth + pad), cutters, builder)) {
                cutterCount++;
            }
        } else {
            // Mode 2 Double-Sided: symmetric blind pockets on both faces around centered web
            double depth = result.pocketDepthPerSideMm;
            bool okTop = addPrism(loop,  (halfT + pad), -(depth + pad), cutters, builder);
            bool okBot = addPrism(loop, -(halfT + pad),  (depth + pad), cutters, builder);
            if (okTop || okBot) cutterCount++;
        }
    }

    if (cutterCount == 0) {
        cutShapeOut = originalBoard;
        return true;
    }

    try {
        BRepAlgoAPI_Cut cutOp(originalBoard, cutters);
        cutOp.SetRunParallel(Standard_True);
        cutOp.SetFuzzyValue(1e-3);
        cutOp.Build();
        if (!cutOp.IsDone() || cutOp.Shape().IsNull()) {
            errorOut = "OpenCASCADE Boolean Cut failed on board.";
            return false;
        }
        ShapeFix_Shape fixer(cutOp.Shape());
        fixer.Perform();
        cutShapeOut = fixer.Shape();
        return true;
    } catch (const std::exception& e) {
        errorOut = std::string("Exception during 3D Boolean Cut: ") + e.what();
        return false;
    } catch (...) {
        errorOut = "Unknown OpenCASCADE exception during 3D Boolean Cut.";
        return false;
    }
}

bool CadExporter::exportAll(const LoadedSession& session,
                            bool exportSldprtViaCom,
                            ExportSummary& summaryOut,
                            std::string& errorOut,
                            const ProgressCallback& progress) {
    ExportOptions opts;
    opts.exportSldprtViaCom = exportSldprtViaCom;
    opts.exportAssemblyStep = true;
    return exportAll(session, opts, summaryOut, errorOut, progress);
}

bool CadExporter::exportAll(const LoadedSession& session,
                            const ExportOptions& opts,
                            ExportSummary& summaryOut,
                            std::string& errorOut,
                            const ProgressCallback& progress) {
    namespace fs = std::filesystem;
    auto report = [&](const std::string& msg, float p) {
        if (progress) progress(msg, p);
    };

    // Count optimized boards
    std::vector<size_t> optIndices;
    for (size_t i = 0; i < session.manifest.bodies.size(); ++i) {
        const auto& b = session.manifest.bodies[i];
        if (b.verifiedCategory == BodyCategory::Board &&
            b.boardInfo.has_value() &&
            b.optResult.has_value() &&
            b.optResult->valid) {
            optIndices.push_back(i);
        }
    }

    if (optIndices.empty()) {
        errorOut = "No optimized boards to export. Run Step 3 optimization on at least one board first.";
        return false;
    }

    fs::path sourcePath(session.manifest.sourceFilePath);
    fs::path outRoot = SessionManager::getOutputDirForSource(sourcePath);

    ExportSummary sum;
    sum.outputRootDir = outRoot;
    sum.dxfDir = outRoot / "dxf";
    sum.stepDir = outRoot / "step";
    sum.sldprtDir = outRoot / "sldprt";
    sum.reportHtmlPath = outRoot / "report.html";
    sum.optimizedBoardCount = static_cast<int>(optIndices.size());

    fs::create_directories(sum.dxfDir);
    fs::create_directories(sum.stepDir);
    fs::create_directories(sum.sldprtDir);

    std::vector<TopoDS_Shape> finalShapes = session.shapes;
    const size_t nOpt = optIndices.size();
    std::vector<std::string> prefixes(nOpt);
    std::vector<fs::path> dxfPaths(nOpt);
    std::vector<TopoDS_Shape> cutBoardShapes(nOpt);
    std::vector<uint8_t> cutBoardReady(nOpt, 0);
    std::vector<SwBoardCutSpec> swCutSpecs(nOpt);
    std::string dxfFailErr;
    std::mutex errMtx;

    for (size_t idxPos = 0; idxPos < nOpt; ++idxPos) {
        size_t i = optIndices[idxPos];
        const auto& rec = session.manifest.bodies[i];
        const auto& res = *rec.optResult;
        sum.totalOriginalMassGrams += res.originalMassGrams;
        sum.totalOptimizedMassGrams += res.optimizedMassGrams;
        std::string safeBoard = SessionManager::makeSafeFilename(rec.name);
        prefixes[idxPos] = "body_" + std::to_string(rec.id) + "_" + safeBoard + "_optimized";
        dxfPaths[idxPos] = sum.dxfDir / (prefixes[idxPos] + ".dxf");
    }

    report("Building DXF & 3D Boolean cuts for " + std::to_string(nOpt) + " board(s)...", 0.10f);
    {
        unsigned int hw = std::thread::hardware_concurrency();
        size_t numThreads = std::clamp<size_t>(hw > 0 ? hw : 2, 1, std::min<size_t>(8, nOpt));
        std::atomic<size_t> nextIdx{0};

        auto workerFn = [&]() {
            while (true) {
                size_t idxPos = nextIdx.fetch_add(1);
                if (idxPos >= nOpt) break;
                size_t i = optIndices[idxPos];
                const auto& rec = session.manifest.bodies[i];
                const auto& board = *rec.boardInfo;
                const auto& res = *rec.optResult;

                std::string dxfErr;
                if (!writeBoardDxf(board, res, dxfPaths[idxPos], dxfErr)) {
                    std::lock_guard<std::mutex> lk(errMtx);
                    if (dxfFailErr.empty()) dxfFailErr = "DXF export failed for '" + rec.name + "': " + dxfErr;
                }

                if (i < session.shapes.size() && !session.shapes[i].IsNull()) {
                    TopoDS_Shape cutShape;
                    std::string cutErr;
                    if (buildCutBoardShape(session.shapes[i], board, res, cutShape, cutErr)) {
                        cutBoardShapes[idxPos] = cutShape;
                        cutBoardReady[idxPos] = 1;
                    }
                }

                SwBoardCutSpec spec;
                spec.bodyName = rec.name;
                spec.centroidMm = rec.centroid;
                spec.thicknessMm = board.thicknessMm;
                spec.planeOriginMm = board.planeOrigin;
                spec.planeNormal = board.planeNormal;
                spec.is25DPocket = (res.mfgModeUsed == ManufacturingMode::Pocket25D &&
                                    res.pocketDepthPerSideMm > 0.05 &&
                                    res.pocketDepthPerSideMm < board.thicknessMm - 0.1);
                spec.doubleSided = (res.pocketSidesUsed == PocketSideMode::DoubleSided);
                spec.pocketDepthMm = res.pocketDepthPerSideMm;
                for (size_t k = 0; k < res.smoothedCutouts2d.size(); ++k) {
                    if (k < res.cutoutEnabled.size() && res.cutoutEnabled[k] == 0) continue;
                    const auto& loop2d = res.smoothedCutouts2d[k];
                    if (loop2d.size() < 3) continue;
                    std::vector<Vec3> loop3d;
                    loop3d.reserve(loop2d.size());
                    for (const auto& uv : loop2d) {
                        gp_Pnt w = uvToWorld3D(board, uv.x, uv.y, 0.0);
                        loop3d.push_back({w.X(), w.Y(), w.Z()});
                    }
                    spec.cutoutLoops3dMm.push_back(std::move(loop3d));
                }
                swCutSpecs[idxPos] = std::move(spec);
            }
        };

        if (numThreads <= 1) {
            workerFn();
        } else {
            std::vector<std::thread> pool;
            pool.reserve(numThreads);
            for (size_t t = 0; t < numThreads; ++t) pool.emplace_back(workerFn);
            for (auto& th : pool) th.join();
        }
    }

    if (!dxfFailErr.empty()) {
        errorOut = dxfFailErr;
        return false;
    }
    sum.exportedDxfs = dxfPaths;

    std::vector<SwBoardCutSpec> activeSwSpecs;
    for (size_t idxPos = 0; idxPos < nOpt; ++idxPos) {
        size_t i = optIndices[idxPos];
        float p = 0.35f + 0.25f * (static_cast<float>(idxPos) / static_cast<float>(nOpt));
        report("Writing 3D STEP for '" + session.manifest.bodies[i].name + "'...", p);
        if (cutBoardReady[idxPos]) {
            finalShapes[i] = cutBoardShapes[idxPos];
            fs::path boardStep = sum.stepDir / (prefixes[idxPos] + ".step");
            if (writeShapeStep(cutBoardShapes[idxPos], boardStep)) {
                sum.exportedBoardSteps.push_back(boardStep);
            }
        }
        if (!swCutSpecs[idxPos].cutoutLoops3dMm.empty()) {
            activeSwSpecs.push_back(std::move(swCutSpecs[idxPos]));
        }
    }

    // 3. Export full updated multi-body assembly STEP into step/ subfolder (optional for faster export)
    if (opts.exportAssemblyStep) {
        report("Exporting full updated assembly STEP...", 0.65f);
        TopoDS_Compound asmComp;
        BRep_Builder builder;
        builder.MakeCompound(asmComp);
        int added = 0;
        for (const auto& s : finalShapes) {
            if (!s.IsNull()) {
                builder.Add(asmComp, s);
                added++;
            }
        }
        if (added > 0) {
            fs::path asmStep = sum.stepDir / (SessionManager::makeSafeFilename(session.manifest.sourcePartName) + "_optimized_assembly.step");
            if (writeShapeStep(asmComp, asmStep)) {
                sum.exportedAssemblyStep = asmStep;
            }
        }
    }

    // 4. Export native SolidWorks .SLDPRT copy + optional previous-version & Parasolid .x_t
    std::string srcExt = toLowerStr(sourcePath.extension().string());
    if (opts.exportSldprtViaCom && srcExt == ".sldprt" && fs::exists(sourcePath) && !activeSwSpecs.empty()) {
        report("Applying Sketch + Cut-Extrude in SolidWorks (.SLDPRT)...", 0.78f);
        fs::path outSldprt = sum.sldprtDir / (sourcePath.stem().string() + "_optimized.SLDPRT");
        std::string swErr;
        fs::path prevPath, xtPath;
        if (SolidWorksBridge::exportOptimizedSldprt(sourcePath, outSldprt, activeSwSpecs, swErr,
                                                   opts.swOpts, &prevPath, &xtPath)) {
            sum.sldprtExported = true;
            sum.exportedSldprt = outSldprt;
            sum.exportedPrevVersionSldprt = prevPath;
            sum.exportedParasolidXt = xtPath;
            sum.sldprtNote = "Native SolidWorks Cut-Extrude features created.";
            if (!prevPath.empty()) {
                sum.sldprtNote += " Previous-version copy: " + prevPath.filename().string() + ".";
            }
            if (!xtPath.empty()) {
                sum.sldprtNote += " Universal Parasolid: " + xtPath.filename().string() + ".";
            }
            if (!swErr.empty()) {
                sum.sldprtNote += " (" + swErr + ")";
            }
        } else {
            sum.sldprtExported = false;
            sum.sldprtNote = "SolidWorks COM note: " + swErr + " (Use STEP/DXF exports)";
        }
    } else if (srcExt != ".sldprt") {
        sum.sldprtNote = "Skipped (source file was not .SLDPRT; DXF and STEP exported).";
    } else if (!opts.exportSldprtViaCom) {
        sum.sldprtNote = "Skipped by option.";
    } else {
        sum.sldprtNote = "No active cutout loops to cut in SolidWorks.";
    }

    // 5. Write HTML Engineering Summary Report
    report("Writing HTML optimization report...", 0.94f);
    writeHtmlReport(session, sum, sum.reportHtmlPath);

    report("Step 4 Export Complete!", 1.0f);
    summaryOut = std::move(sum);
    return true;
}

} // namespace bto
