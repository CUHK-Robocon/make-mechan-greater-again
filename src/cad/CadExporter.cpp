#include "cad/CadExporter.hpp"

#include "cad/PartDeduplicator.hpp"
#include "cad/TubePdfWriter.hpp"
#include "core/BoardSimilarity.hpp"
#include "core/SessionManager.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeFix_Shape.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace bto {

namespace {

std::string toLowerStr(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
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
        << "<title>MechKit v" MECHKIT_VERSION_STR " Report - " << session.manifest.sourcePartName << "</title>"
        << "<style>"
        << "body{font-family:Segoe UI,Arial,sans-serif;background:#13171d;color:#e6edf3;margin:32px;}"
        << "h1,h2{color:#58a6ff;} .card{background:#1c222b;border:1px solid #30363d;border-radius:8px;padding:16px;margin-bottom:20px;}"
        << "table{width:100%;border-collapse:collapse;margin-top:10px;}"
        << "th,td{border:1px solid #30363d;padding:8px 12px;text-align:left;}"
        << "th{background:#212832;color:#79c0ff;} .ok{color:#3fb950;font-weight:bold;}"
        << "code{background:#262d38;padding:2px 6px;border-radius:4px;}"
        << "</style></head><body>";

    ofs << "<h1>MechKit v" MECHKIT_VERSION_STR " — Board Optimization Report</h1>";
    ofs << "<div class='card'>"
        << "<p><b>Source Part:</b> <code>" << session.manifest.sourceFilePath << "</code></p>"
        << "<p><b>Generated:</b> " << SessionManager::currentIsoTimestamp() << "</p>"
        << "<p><b>Optimized Boards:</b> " << summary.optimizedBoardCount
        << " &nbsp;|&nbsp; <b>Total Board Mass:</b> " << summary.totalOriginalMassGrams << " g &rarr; "
        << summary.totalOptimizedMassGrams << " g (<span class='ok'>-" << totalPct << "% / -"
        << totalSaved << " g saved</span>)</p>"
        << "</div>";

    ofs << "<div class='card'><h2>Output Files</h2><ul>";
    if (!summary.exportedDxfs.empty()) {
        ofs << "<li><b>DXF (2D CNC / Laser / Waterjet):</b> <code>" << summary.dxfDir.string() << "</code> ("
            << summary.exportedDxfs.size() << " unique part file(s))</li>";
    }
    if (!summary.exportedBoardSteps.empty() || !summary.exportedAssemblyStep.empty()) {
        ofs << "<li><b>STEP (3D Unique Parts + Assembly):</b> <code>" << summary.stepDir.string() << "</code> ("
            << summary.exportedBoardSteps.size() << " unique part(s) + "
            << (summary.exportedAssemblyStep.empty() ? "no assembly" : "full assembly") << ")</li>";
    }
    if (!summary.exportedStls.empty() || !summary.exportedAssemblyStl.empty()) {
        ofs << "<li><b>STL (3D Mesh):</b> <code>" << summary.stlDir.string() << "</code> ("
            << summary.exportedStls.size() << " part(s), " << summary.totalStlTriangles << " triangles"
            << (summary.exportedAssemblyStl.empty() ? "" : " + full assembly STL") << ")</li>";
    }
    ofs << "<li><b>SLDPRT (Native SolidWorks Copy):</b> <code>" << summary.sldprtDir.string() << "</code> — "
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

    if (!summary.exportGroups.empty()) {
        ofs << "<div class='card'><h2>Manufacturing File Groups (Identical Parts Deduplicated)</h2><table>"
            << "<tr><th>Output Base Name (.dxf / .step)</th><th>Quantity</th><th>Included Body IDs</th><th>Note</th></tr>";
        for (const auto& grp : summary.exportGroups) {
            std::ostringstream idsStr;
            for (size_t k = 0; k < grp.bodyIds.size(); ++k) {
                if (k > 0) idsStr << ", ";
                idsStr << "#" << grp.bodyIds[k];
            }
            ofs << "<tr><td><code>" << grp.baseName << "</code></td><td><b>X" << grp.quantity
                << "</b></td><td>" << idsStr.str() << "</td><td>"
                << (grp.includesMirrors ? "Flippable identical/mirror plate" : (grp.quantity > 1 ? "Identical bodies" : "Unique body"))
                << "</td></tr>";
        }
        ofs << "</table></div>";
    }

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

bool hasExistingFabFilesInPart(const std::filesystem::path& partRoot) {
    namespace fs = std::filesystem;
    std::error_code ec;
    for (const char* sub : {"2D", "2.5D", "3D", "Tube"}) {
        fs::path d = partRoot / sub;
        if (!fs::exists(d, ec) || !fs::is_directory(d, ec)) continue;
        for (auto it = fs::recursive_directory_iterator(d, ec);
             it != fs::recursive_directory_iterator() && !ec; it.increment(ec)) {
            if (it->is_regular_file(ec)) {
                std::string ext = toLowerStr(it->path().extension().string());
                if (ext == ".step" || ext == ".dxf" || ext == ".stl" || ext == ".pdf") {
                    return true;
                }
            }
        }
    }
    return false;
}

bool cleanScopedFabFolder(const std::filesystem::path& partRoot, std::string& lockedFileOut) {
    namespace fs = std::filesystem;
    std::error_code ec;
    std::vector<fs::path> toDelete;
    for (const char* sub : {"2D", "2.5D", "3D", "Tube"}) {
        fs::path d = partRoot / sub;
        if (!fs::exists(d, ec) || !fs::is_directory(d, ec)) continue;
        for (auto it = fs::recursive_directory_iterator(d, ec);
             it != fs::recursive_directory_iterator() && !ec; it.increment(ec)) {
            if (it->is_regular_file(ec)) {
                std::string ext = toLowerStr(it->path().extension().string());
                if (ext == ".step" || ext == ".dxf" || ext == ".stl" || ext == ".pdf") {
                    toDelete.push_back(it->path());
                }
            }
        }
    }
    for (const auto& fp : toDelete) {
        fs::remove(fp, ec);
        if (ec) {
            lockedFileOut = fp.string();
            return false;
        }
    }
    for (const char* sub : {"2D", "2.5D", "3D", "Tube"}) {
        fs::path d = partRoot / sub;
        if (!fs::exists(d, ec)) continue;
        for (const char* child : {"step", "dxf", "stl"}) {
            fs::path cd = d / child;
            if (fs::exists(cd, ec) && fs::is_empty(cd, ec)) fs::remove(cd, ec);
        }
        if (fs::exists(d, ec) && fs::is_empty(d, ec)) fs::remove(d, ec);
    }
    return true;
}

struct SldprtExportEntry {
    std::filesystem::path srcFile;
    std::string stem;
    std::vector<SwBoardCutSpec> specs;
};

struct SourceFabBucket {
    std::string sourceKey;
    std::string folderName;
    std::vector<size_t> idx2D;
    std::vector<size_t> idx25D;
    std::vector<size_t> idx3D;
    std::vector<size_t> idxTube;
};

std::vector<SourceFabBucket> collectSourceFabBuckets(const LoadedSession& session,
                                                     int& skippedTubesOut,
                                                     int& totalSelectedOut) {
    namespace fs = std::filesystem;
    std::vector<SourceFabBucket> buckets;
    std::unordered_map<std::string, size_t> sourceKeyToBucket;
    skippedTubesOut = 0;
    totalSelectedOut = 0;

    for (size_t i = 0; i < session.manifest.bodies.size(); ++i) {
        const auto& b = session.manifest.bodies[i];
        if (!b.fabInclude || b.fabKind == FabricationKind::TubeSkip) {
            if (b.fabKind == FabricationKind::TubeSkip || b.verifiedCategory == BodyCategory::Tube) {
                skippedTubesOut++;
            }
            continue;
        }
        std::string srcKey = b.sourceFilePath.empty() ? session.manifest.sourceFilePath : b.sourceFilePath;
        auto it = sourceKeyToBucket.find(srcKey);
        size_t bIdx = 0;
        if (it == sourceKeyToBucket.end()) {
            bIdx = buckets.size();
            sourceKeyToBucket[srcKey] = bIdx;
            SourceFabBucket sb;
            sb.sourceKey = srcKey;
            std::string rawStem = !b.sourcePartName.empty()
                                      ? b.sourcePartName
                                      : fs::path(srcKey).stem().string();
            sb.folderName = SessionManager::makeSafeFilename(rawStem);
            if (sb.folderName.empty()) sb.folderName = "file_" + std::to_string(bIdx + 1);
            buckets.push_back(std::move(sb));
        } else {
            bIdx = it->second;
        }

        if (b.fabKind == FabricationKind::Board2D && b.boardInfo.has_value()) {
            buckets[bIdx].idx2D.push_back(i);
        } else if (b.fabKind == FabricationKind::Board25D) {
            buckets[bIdx].idx25D.push_back(i);
        } else if (b.fabKind == FabricationKind::TubePdf) {
            buckets[bIdx].idxTube.push_back(i);
        } else {
            buckets[bIdx].idx3D.push_back(i);
        }
        totalSelectedOut++;
    }

    std::unordered_set<std::string> usedFolderNames;
    for (size_t sIdx = 0; sIdx < buckets.size(); ++sIdx) {
        std::string cand = buckets[sIdx].folderName;
        if (!usedFolderNames.insert(cand).second) {
            int suffix = 2;
            while (!usedFolderNames.insert(cand + "_" + std::to_string(suffix)).second) {
                suffix++;
            }
            buckets[sIdx].folderName = cand + "_" + std::to_string(suffix);
        }
    }
    return buckets;
}

} // namespace

bool CadExporter::hasExistingExportFiles(const std::filesystem::path& outputDir) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (outputDir.empty() || !fs::exists(outputDir, ec) || !fs::is_directory(outputDir, ec)) {
        return false;
    }
    for (auto it = fs::recursive_directory_iterator(outputDir, ec);
         it != fs::recursive_directory_iterator() && !ec; it.increment(ec)) {
        if (it->is_regular_file(ec)) {
            return true;
        }
    }
    return false;
}

std::filesystem::path CadExporter::nextAvailableOutputDir(const std::filesystem::path& baseOutputDir) {
    namespace fs = std::filesystem;
    std::filesystem::path parent = baseOutputDir.parent_path();
    std::string baseName = baseOutputDir.filename().string();
    for (int idx = 2; idx < 1000; ++idx) {
        fs::path cand = parent / (baseName + "_" + std::to_string(idx));
        std::error_code ec;
        if (!fs::exists(cand, ec) || !hasExistingExportFiles(cand)) {
            return cand;
        }
    }
    return parent / (baseName + "_new");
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
        TopoDS_Face cutFace;

        // For organic SIMP cutouts, fit a smooth periodic C2 NURBS B-spline wire first;
        // if fitting fails or produces an invalid face, fall back cleanly to dense polygon wire.
        if (result.methodUsed == OptMethod::Simp) {
            try {
                std::vector<gp_Pnt> filtered;
                filtered.reserve(loop.size());
                for (const auto& p : loop) {
                    gp_Pnt p3 = uvToWorld3D(board, p.x, p.y, startAlongN);
                    if (filtered.empty() || filtered.back().Distance(p3) > 0.08) {
                        filtered.push_back(p3);
                    }
                }
                if (filtered.size() >= 2 && filtered.front().Distance(filtered.back()) <= 0.08) {
                    filtered.pop_back();
                }
                if (filtered.size() > 220) {
                    std::vector<gp_Pnt> down;
                    down.reserve(220);
                    double step = static_cast<double>(filtered.size()) / 220.0;
                    for (int idx = 0; idx < 220; ++idx) {
                        down.push_back(filtered[static_cast<size_t>(idx * step)]);
                    }
                    filtered = std::move(down);
                }
                if (filtered.size() >= 6) {
                    Handle(TColgp_HArray1OfPnt) arr =
                        new TColgp_HArray1OfPnt(1, static_cast<Standard_Integer>(filtered.size()));
                    for (size_t idx = 0; idx < filtered.size(); ++idx) {
                        arr->SetValue(static_cast<Standard_Integer>(idx + 1), filtered[idx]);
                    }
                    GeomAPI_Interpolate interp(arr, Standard_True, 1e-4);
                    interp.Perform();
                    if (interp.IsDone()) {
                        Handle(Geom_BSplineCurve) bsp = interp.Curve();
                        TopoDS_Edge spEdge = BRepBuilderAPI_MakeEdge(bsp).Edge();
                        TopoDS_Wire spWire = BRepBuilderAPI_MakeWire(spEdge).Wire();
                        BRepBuilderAPI_MakeFace spFace(spWire, Standard_True);
                        if (spFace.IsDone()) {
                            BRepCheck_Analyzer chk(spFace.Face());
                            if (chk.IsValid()) {
                                cutFace = spFace.Face();
                            }
                        }
                    }
                }
            } catch (...) {
                cutFace.Nullify();
            }
        }

        if (cutFace.IsNull()) {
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
            cutFace = faceMaker.Face();
        }

        gp_Vec extVec(
            board.planeNormal.x * vecLenAlongN,
            board.planeNormal.y * vecLenAlongN,
            board.planeNormal.z * vecLenAlongN
        );
        BRepPrimAPI_MakePrism prismMaker(cutFace, extVec, Standard_True);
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
    opts.exportSldprtOnly = false;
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
    fs::path defaultOutRoot = SessionManager::getExportRootForSource(sourcePath);
    fs::path outRoot = opts.customOutputDir.empty() ? defaultOutRoot : opts.customOutputDir;

    ExportSummary sum;
    sum.outputRootDir = outRoot;
    sum.dxfDir = outRoot / "dxf";
    sum.stepDir = outRoot / "step";
    sum.stlDir = outRoot / "stl";
    sum.sldprtDir = outRoot;
    sum.reportHtmlPath = outRoot / "report.html";
    sum.optimizedBoardCount = static_cast<int>(optIndices.size());

    if (opts.exportSldprtOnly) {
        std::error_code dirEc;
        fs::create_directories(outRoot, dirEc);
        for (size_t idxPos = 0; idxPos < optIndices.size(); ++idxPos) {
            const auto& res = *session.manifest.bodies[optIndices[idxPos]].optResult;
            sum.totalOriginalMassGrams += res.originalMassGrams;
            sum.totalOptimizedMassGrams += res.optimizedMassGrams;
        }

        // Group specs per source CAD file so each part exports cleanly into MechKit_Export/<PartName>/
        std::unordered_map<std::string, std::vector<SwBoardCutSpec>> specsByFile;
        std::vector<std::string> fileOrder;
        for (size_t i : optIndices) {
            const auto& rec = session.manifest.bodies[i];
            const auto& board = *rec.boardInfo;
            const auto& res = *rec.optResult;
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
            if (!spec.cutoutLoops3dMm.empty()) {
                std::string key = rec.sourceFilePath.empty() ? session.manifest.sourceFilePath : rec.sourceFilePath;
                if (specsByFile.find(key) == specsByFile.end()) fileOrder.push_back(key);
                specsByFile[key].push_back(std::move(spec));
            }
        }

        int exportedSldprtCount = 0;
        int skippedNonSldprtCount = 0;
        std::unordered_set<std::string> usedSldprtStems;
        std::vector<fs::path> exportedPartRoots;
        SwExportOptions sldOpts = opts.swOpts;
        sldOpts.alsoExportParasolidXt = false;

        for (size_t fIdx = 0; fIdx < fileOrder.size(); ++fIdx) {
            fs::path srcFile(fileOrder[fIdx]);
            const auto& specsForFile = specsByFile[fileOrder[fIdx]];
            if (specsForFile.empty()) continue;

            std::string srcExt = toLowerStr(srcFile.extension().string());
            if ((srcExt != ".sldprt" && srcExt != ".sldasm") || !fs::exists(srcFile)) {
                skippedNonSldprtCount++;
                continue;
            }

            std::string stem = SessionManager::makeSafeFilename(srcFile.stem().string());
            if (stem.empty()) stem = "part_" + std::to_string(fIdx + 1);
            if (!usedSldprtStems.insert(stem).second) {
                int suffix = 2;
                while (!usedSldprtStems.insert(stem + "_" + std::to_string(suffix)).second) suffix++;
                stem += "_" + std::to_string(suffix);
            }

            fs::path partRoot = outRoot / stem;
            fs::path outSldprt = partRoot / (stem + "_optimized.SLDPRT");

            std::error_code existEc;
            if (fs::exists(outSldprt, existEc)) {
                if (opts.skipExistingParts) {
                    sum.skippedExistingParts++;
                    continue;
                }
                // Check write lock before SolidWorks COM export
                {
                    std::ofstream lockTest(outSldprt, std::ios::binary | std::ios::in | std::ios::out);
                    if (!lockTest.is_open()) {
                        errorOut = "Cannot overwrite locked file (close it in SolidWorks first): " + outSldprt.string();
                        return false;
                    }
                }
            }
            fs::create_directories(partRoot, dirEc);

            float p = 0.25f + 0.60f * (static_cast<float>(fIdx) / static_cast<float>(std::max<size_t>(1, fileOrder.size())));
            report("Applying Sketch + Cut-Extrude in SolidWorks (" + srcFile.filename().string() + ")...", p);
            std::string swErr;
            fs::path prevPath;
            if (SolidWorksBridge::exportOptimizedSldprt(srcFile, outSldprt, specsForFile, swErr,
                                                       sldOpts, &prevPath, nullptr)) {
                if (exportedSldprtCount == 0) {
                    sum.exportedSldprt = outSldprt;
                    sum.exportedPrevVersionSldprt = prevPath;
                }
                exportedPartRoots.push_back(partRoot);
                exportedSldprtCount++;
                if (!swErr.empty()) {
                    sum.sldprtNote += (sum.sldprtNote.empty() ? "" : " | ") + srcFile.filename().string() + ": " + swErr;
                }
            } else {
                sum.sldprtExported = false;
                sum.sldprtNote = "SolidWorks COM error (" + srcFile.filename().string() + "): " + swErr;
                errorOut = sum.sldprtNote;
                return false;
            }
        }

        if (exportedSldprtCount > 0) {
            sum.sldprtExported = true;
            std::string prefix = "Exported " + std::to_string(exportedSldprtCount) +
                                 " native SolidWorks .SLDPRT file(s).";
            if (sum.skippedExistingParts > 0) {
                prefix += " Skipped " + std::to_string(sum.skippedExistingParts) + " existing part(s).";
            }
            if (skippedNonSldprtCount > 0) {
                prefix += " (" + std::to_string(skippedNonSldprtCount) + " STEP source(s) skipped.)";
            }
            if (!sum.sldprtNote.empty()) {
                sum.sldprtNote = prefix + " (" + sum.sldprtNote + ")";
            } else {
                sum.sldprtNote = prefix;
            }
        } else if (sum.skippedExistingParts > 0) {
            sum.sldprtExported = false;
            sum.sldprtNote = "Skipped " + std::to_string(sum.skippedExistingParts) + " existing .SLDPRT part(s).";
        } else if (skippedNonSldprtCount > 0) {
            sum.sldprtExported = false;
            sum.sldprtNote = "Skipped (source was not .SLDPRT / .SLDASM; Board TopOpt exports .SLDPRT only. Use Auto-Fabricate for STEP/DXF/STL).";
        } else {
            sum.sldprtExported = false;
            sum.sldprtNote = "No active cutout loops to write to .SLDPRT.";
        }

        report("Writing HTML optimization report...", 0.90f);
        if (!exportedPartRoots.empty()) {
            for (const auto& pr : exportedPartRoots) {
                writeHtmlReport(session, sum, pr / "report.html");
            }
            sum.reportHtmlPath = exportedPartRoots.front() / "report.html";
        } else if (sum.skippedExistingParts == 0) {
            writeHtmlReport(session, sum, sum.reportHtmlPath);
        }
        report("Step 4 Export Complete!", 1.0f);
        summaryOut = std::move(sum);
        return true;
    }

    fs::create_directories(sum.dxfDir);
    fs::create_directories(sum.stepDir);
    if (opts.exportStl) {
        fs::create_directories(sum.stlDir);
    }
    fs::create_directories(sum.sldprtDir);

    if (opts.cleanExistingOutputs) {
        auto cleanExt = [](const fs::path& dir, const std::string& ext) {
            std::error_code ec;
            for (const auto& entry : fs::directory_iterator(dir, ec)) {
                if (entry.is_regular_file(ec) && toLowerStr(entry.path().extension().string()) == ext) {
                    fs::remove(entry.path(), ec);
                }
            }
        };
        cleanExt(sum.dxfDir, ".dxf");
        cleanExt(sum.stepDir, ".step");
        if (opts.exportStl) {
            cleanExt(sum.stlDir, ".stl");
        }
    }

    // Group geometrically & cutout-identical bodies so manufacturing DXF/STEP outputs are deduplicated (e.g. X5_<name>_opt)
    const size_t nOpt = optIndices.size();
    struct TempGroup {
        size_t repPos = 0;
        std::vector<size_t> memberPos;
        bool includesMirrors = false;
    };
    std::vector<TempGroup> groups;
    std::vector<uint8_t> isGroupRep(nOpt, 0);

    for (size_t idxPos = 0; idxPos < nOpt; ++idxPos) {
        size_t i = optIndices[idxPos];
        const auto& rec = session.manifest.bodies[i];
        const auto& board = *rec.boardInfo;
        const auto& res = *rec.optResult;

        int matchedGrp = -1;
        bool matchedViaMirror = false;
        for (size_t g = 0; g < groups.size(); ++g) {
            const auto& repRec = session.manifest.bodies[optIndices[groups[g].repPos]];
            const auto& repBoard = *repRec.boardInfo;
            const auto& repRes = *repRec.optResult;

            BoardTransform2D xf = BoardSimilarity::matchBoards(repBoard, board);
            if (!xf.valid()) continue;

            bool allowMirrorGroup = (repRes.mfgModeUsed == ManufacturingMode::Cutout2D ||
                                     (repRes.mfgModeUsed == ManufacturingMode::Pocket25D &&
                                      repRes.pocketSidesUsed == PocketSideMode::DoubleSided));
            if (xf.relation == BoardRelation::MirrorSymmetric && !allowMirrorGroup) {
                continue;
            }
            if (!cad_detail::areOptResultsEquivalent(repBoard, repRes, res, xf)) {
                continue;
            }
            matchedGrp = static_cast<int>(g);
            matchedViaMirror = (xf.relation == BoardRelation::MirrorSymmetric);
            break;
        }

        if (matchedGrp >= 0) {
            groups[static_cast<size_t>(matchedGrp)].memberPos.push_back(idxPos);
            if (matchedViaMirror) {
                groups[static_cast<size_t>(matchedGrp)].includesMirrors = true;
            }
        } else {
            TempGroup tg;
            tg.repPos = idxPos;
            tg.memberPos.push_back(idxPos);
            groups.push_back(std::move(tg));
            isGroupRep[idxPos] = 1;
        }
    }

    std::vector<TopoDS_Shape> finalShapes = session.shapes;
    std::vector<std::string> groupPrefixes(groups.size());
    std::vector<fs::path> groupDxfPaths(groups.size());
    std::vector<int> posToGroupIdx(nOpt, -1);
    std::unordered_set<std::string> usedBaseNames;

    for (size_t g = 0; g < groups.size(); ++g) {
        size_t repPos = groups[g].repPos;
        const auto& repRec = session.manifest.bodies[optIndices[repPos]];
        int qty = static_cast<int>(groups[g].memberPos.size());
        std::vector<size_t> memberBodyIdx;
        memberBodyIdx.reserve(groups[g].memberPos.size());
        for (size_t mp : groups[g].memberPos) {
            memberBodyIdx.push_back(optIndices[mp]);
        }
        std::string rawClean = cad_detail::deriveGroupRawName(memberBodyIdx, session.manifest.bodies);
        std::string safeBoard = SessionManager::makeSafeFilename(rawClean);
        if (safeBoard.empty()) safeBoard = "body_" + std::to_string(repRec.id);

        std::string baseName = (qty > 1)
                                   ? ("X" + std::to_string(qty) + "_" + safeBoard + "_opt")
                                   : (safeBoard + "_opt");
        if (!usedBaseNames.insert(baseName).second) {
            baseName += "_id" + std::to_string(repRec.id);
            usedBaseNames.insert(baseName);
        }

        groupPrefixes[g] = baseName;
        groupDxfPaths[g] = sum.dxfDir / (baseName + ".dxf");

        ExportGroupInfo info;
        info.baseName = baseName;
        info.quantity = qty;
        info.primaryBodyName = repRec.name;
        info.includesMirrors = groups[g].includesMirrors;
        for (size_t mp : groups[g].memberPos) {
            posToGroupIdx[mp] = static_cast<int>(g);
            info.bodyIds.push_back(session.manifest.bodies[optIndices[mp]].id);
        }
        sum.exportGroups.push_back(std::move(info));
    }

    std::vector<TopoDS_Shape> cutBoardShapes(nOpt);
    std::vector<uint8_t> cutBoardReady(nOpt, 0);
    std::vector<SwBoardCutSpec> swCutSpecs(nOpt);
    std::string dxfFailErr;
    std::mutex errMtx;

    for (size_t idxPos = 0; idxPos < nOpt; ++idxPos) {
        size_t i = optIndices[idxPos];
        const auto& res = *session.manifest.bodies[i].optResult;
        sum.totalOriginalMassGrams += res.originalMassGrams;
        sum.totalOptimizedMassGrams += res.optimizedMassGrams;
    }

    report("Building DXF & 3D Boolean cuts (" + std::to_string(groups.size()) + " unique part(s) across " +
               std::to_string(nOpt) + " board(s))...",
           0.10f);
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

                if (isGroupRep[idxPos]) {
                    int gIdx = posToGroupIdx[idxPos];
                    std::string dxfErr;
                    if (!writeBoardDxf(board, res, groupDxfPaths[static_cast<size_t>(gIdx)], dxfErr)) {
                        std::lock_guard<std::mutex> lk(errMtx);
                        if (dxfFailErr.empty()) dxfFailErr = "DXF export failed for '" + rec.name + "': " + dxfErr;
                    }
                }

                if ((isGroupRep[idxPos] || opts.exportAssemblyStep ||
                     (opts.exportStl && opts.stlOpts.exportAssemblyStl)) &&
                    i < session.shapes.size() && !session.shapes[i].IsNull()) {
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
    sum.exportedDxfs = groupDxfPaths;

    std::vector<SwBoardCutSpec> activeSwSpecs;
    for (size_t idxPos = 0; idxPos < nOpt; ++idxPos) {
        size_t i = optIndices[idxPos];
        if (cutBoardReady[idxPos]) {
            finalShapes[i] = cutBoardShapes[idxPos];
            if (isGroupRep[idxPos]) {
                int gIdx = posToGroupIdx[idxPos];
                const std::string& base = groupPrefixes[static_cast<size_t>(gIdx)];
                float p = 0.35f + 0.20f * (static_cast<float>(gIdx + 1) / static_cast<float>(std::max<size_t>(1, groups.size())));
                report("Writing 3D STEP" + std::string(opts.exportStl ? " & STL" : "") + " for '" + base + "'...", p);
                fs::path boardStep = sum.stepDir / (base + ".step");
                if (writeShapeStep(cutBoardShapes[idxPos], boardStep)) {
                    sum.exportedBoardSteps.push_back(boardStep);
                }
                if (opts.exportStl) {
                    fs::path boardStl = sum.stlDir / (base + ".stl");
                    uint64_t triCnt = 0;
                    if (writeShapeStl(cutBoardShapes[idxPos], boardStl, opts.stlOpts, &triCnt, nullptr)) {
                        sum.exportedStls.push_back(boardStl);
                        sum.totalStlTriangles += triCnt;
                    }
                }
            }
        }
        if (!swCutSpecs[idxPos].cutoutLoops3dMm.empty()) {
            activeSwSpecs.push_back(std::move(swCutSpecs[idxPos]));
        }
    }

    // 3. Export full updated multi-body assembly STEP & optional full assembly STL
    if (opts.exportAssemblyStep || (opts.exportStl && opts.stlOpts.exportAssemblyStl)) {
        report("Exporting full updated assembly 3D file(s)...", 0.65f);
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
            std::string safePart = SessionManager::makeSafeFilename(session.manifest.sourcePartName);
            if (opts.exportAssemblyStep) {
                fs::path asmStep = sum.stepDir / (safePart + "_optimized_assembly.step");
                if (writeShapeStep(asmComp, asmStep)) {
                    sum.exportedAssemblyStep = asmStep;
                }
            }
            if (opts.exportStl && opts.stlOpts.exportAssemblyStl) {
                fs::path asmStl = sum.stlDir / (safePart + "_optimized_assembly.stl");
                uint64_t asmTris = 0;
                if (writeShapeStl(asmComp, asmStl, opts.stlOpts, &asmTris, nullptr)) {
                    sum.exportedAssemblyStl = asmStl;
                    sum.totalStlTriangles += asmTris;
                }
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

std::vector<std::string> CadExporter::findExistingSldprtExports(const LoadedSession& session,
                                                                 const std::filesystem::path& exportRoot) {
    namespace fs = std::filesystem;
    std::vector<std::string> conflicts;
    fs::path outRoot = exportRoot.empty()
                           ? SessionManager::getExportRootForSource(session.manifest.sourceFilePath)
                           : exportRoot;
    std::vector<std::string> fileOrder;
    std::unordered_set<std::string> seenFiles;
    for (const auto& rec : session.manifest.bodies) {
        if (rec.verifiedCategory != BodyCategory::Board ||
            !rec.boardInfo.has_value() ||
            !rec.optResult.has_value() ||
            !rec.optResult->valid) {
            continue;
        }
        bool hasActiveCut = false;
        const auto& res = *rec.optResult;
        for (size_t k = 0; k < res.smoothedCutouts2d.size(); ++k) {
            if (k < res.cutoutEnabled.size() && res.cutoutEnabled[k] == 0) continue;
            if (res.smoothedCutouts2d[k].size() >= 3) {
                hasActiveCut = true;
                break;
            }
        }
        if (!hasActiveCut) continue;
        std::string key = rec.sourceFilePath.empty() ? session.manifest.sourceFilePath : rec.sourceFilePath;
        if (seenFiles.insert(key).second) fileOrder.push_back(key);
    }

    std::unordered_set<std::string> usedStems;
    std::error_code ec;
    for (size_t fIdx = 0; fIdx < fileOrder.size(); ++fIdx) {
        fs::path srcFile(fileOrder[fIdx]);
        std::string srcExt = toLowerStr(srcFile.extension().string());
        if ((srcExt != ".sldprt" && srcExt != ".sldasm") || !fs::exists(srcFile, ec)) continue;
        std::string stem = SessionManager::makeSafeFilename(srcFile.stem().string());
        if (stem.empty()) stem = "part_" + std::to_string(fIdx + 1);
        if (!usedStems.insert(stem).second) {
            int suffix = 2;
            while (!usedStems.insert(stem + "_" + std::to_string(suffix)).second) suffix++;
            stem += "_" + std::to_string(suffix);
        }
        fs::path target = outRoot / stem / (stem + "_optimized.SLDPRT");
        if (fs::exists(target, ec)) {
            conflicts.push_back(stem);
        }
    }
    return conflicts;
}

std::vector<std::string> CadExporter::findExistingFabricationExports(const LoadedSession& session,
                                                                      const std::filesystem::path& exportRoot) {
    namespace fs = std::filesystem;
    std::vector<std::string> conflicts;
    int skippedTubes = 0;
    int totalSelected = 0;
    auto buckets = collectSourceFabBuckets(session, skippedTubes, totalSelected);
    if (buckets.empty()) return conflicts;

    fs::path outRoot = exportRoot.empty()
                           ? SessionManager::getExportRootForSource(session.manifest.sourceFilePath)
                           : exportRoot;
    for (const auto& sb : buckets) {
        if (sb.idx2D.empty() && sb.idx25D.empty() && sb.idx3D.empty() && sb.idxTube.empty()) continue;
        if (hasExistingFabFilesInPart(outRoot / sb.folderName)) {
            conflicts.push_back(sb.folderName);
        }
    }
    return conflicts;
}

bool CadExporter::writeTubePdf(const TopoDS_Shape& shape,
                                 const BodyRecord& record,
                                 const std::filesystem::path& outPdfPath,
                                 const TubePdfOptions& opts,
                                 std::string& errorOut) {
    return TubePdfWriter::writeTubePdf(shape, record, outPdfPath, opts, errorOut);
}

bool CadExporter::exportFabrication(const LoadedSession& session,
                                    const FabricationExportOptions& opts,
                                    FabricationExportSummary& summaryOut,
                                    std::string& errorOut,
                                    const ProgressCallback& progress) {
    namespace fs = std::filesystem;
    auto report = [&](const std::string& msg, float p) {
        if (progress) progress(msg, p);
    };

    int skippedTubes = 0;
    int totalSelected = 0;
    std::vector<SourceFabBucket> sourceBuckets = collectSourceFabBuckets(session, skippedTubes, totalSelected);

    if (totalSelected == 0) {
        errorOut = "No bodies selected for fabrication export.";
        return false;
    }

    fs::path sourcePath(session.manifest.sourceFilePath);
    fs::path outRoot = opts.customOutputDir.empty()
                           ? SessionManager::getExportRootForSource(sourcePath)
                           : opts.customOutputDir;

    FabricationExportSummary sum;
    sum.outputRootDir = outRoot;
    sum.skippedTubes = skippedTubes;

    report("Grouping identical parts...", 0.08f);

    auto sameBoardForFab = [&](size_t idxA, size_t idxB, bool allowMirror, bool& viaMirrorOut) -> bool {
        viaMirrorOut = false;
        const auto& a = session.manifest.bodies[idxA];
        const auto& b = session.manifest.bodies[idxB];
        if (!a.boardInfo.has_value() || !b.boardInfo.has_value()) return false;
        BoardTransform2D xf = BoardSimilarity::matchBoards(*a.boardInfo, *b.boardInfo);
        if (!xf.valid()) return false;
        if (xf.relation == BoardRelation::MirrorSymmetric && !allowMirror) return false;
        bool hasOptA = (a.optResult.has_value() && a.optResult->valid);
        bool hasOptB = (b.optResult.has_value() && b.optResult->valid);
        if (hasOptA != hasOptB) return false;
        if (hasOptA && !cad_detail::areOptResultsEquivalent(*a.boardInfo, *a.optResult, *b.optResult, xf)) return false;
        viaMirrorOut = (xf.relation == BoardRelation::MirrorSymmetric);
        return true;
    };

    std::unordered_map<size_t, cad_detail::Shape3DSignature> sigCache;
    auto getShapeSig = [&](size_t idx) -> const cad_detail::Shape3DSignature& {
        auto it = sigCache.find(idx);
        if (it != sigCache.end()) return it->second;
        cad_detail::Shape3DSignature sig;
        if (idx < session.shapes.size() && !session.shapes[idx].IsNull()) {
            sig = cad_detail::computeShape3DSignature(session.shapes[idx]);
        }
        return sigCache.emplace(idx, std::move(sig)).first->second;
    };

    auto samePart3DForFab = [&](size_t idxA, size_t idxB) -> bool {
        const auto& a = session.manifest.bodies[idxA];
        const auto& b = session.manifest.bodies[idxB];
        return cad_detail::areShapes3DGeometricallySame(a, getShapeSig(idxA), b, getShapeSig(idxB));
    };

    struct FabGroup {
        size_t repBodyIdx = 0;
        std::vector<size_t> memberBodyIdx;
        std::string baseName;
        bool includesMirrors = false;
    };

    auto buildGroupsForBucket = [&](const std::vector<size_t>& bucket, bool isBoardBucket, bool is2D) {
        std::vector<FabGroup> out;
        std::unordered_set<std::string> usedNames;
        for (size_t bIdx : bucket) {
            int matchG = -1;
            bool matchMirror = false;
            for (size_t g = 0; g < out.size(); ++g) {
                size_t rep = out[g].repBodyIdx;
                if (isBoardBucket &&
                    session.manifest.bodies[rep].boardInfo.has_value() &&
                    session.manifest.bodies[bIdx].boardInfo.has_value()) {
                    bool allowMir = is2D;
                    if (!is2D) {
                        const auto& rr = session.manifest.bodies[rep];
                        if (rr.optResult.has_value() && rr.optResult->valid &&
                            rr.optResult->mfgModeUsed == ManufacturingMode::Pocket25D &&
                            rr.optResult->pocketSidesUsed == PocketSideMode::DoubleSided) {
                            allowMir = true;
                        }
                    }
                    bool viaMir = false;
                    if (sameBoardForFab(rep, bIdx, allowMir, viaMir)) {
                        matchG = static_cast<int>(g);
                        matchMirror = viaMir;
                        break;
                    }
                } else {
                    if (samePart3DForFab(rep, bIdx)) {
                        matchG = static_cast<int>(g);
                        break;
                    }
                }
            }
            if (matchG >= 0) {
                out[static_cast<size_t>(matchG)].memberBodyIdx.push_back(bIdx);
                if (matchMirror) out[static_cast<size_t>(matchG)].includesMirrors = true;
            } else {
                FabGroup fg;
                fg.repBodyIdx = bIdx;
                fg.memberBodyIdx.push_back(bIdx);
                out.push_back(std::move(fg));
            }
        }
        for (auto& g : out) {
            const auto& rep = session.manifest.bodies[g.repBodyIdx];
            int qty = static_cast<int>(g.memberBodyIdx.size());
            std::string raw = cad_detail::deriveGroupRawName(g.memberBodyIdx, session.manifest.bodies);
            std::string safe = SessionManager::makeSafeFilename(raw);
            if (safe.empty()) safe = "body_" + std::to_string(rep.id);
            std::string base = (qty > 1) ? ("X" + std::to_string(qty) + "_" + safe) : safe;
            if (!usedNames.insert(base).second) {
                base += "_id" + std::to_string(rep.id);
                usedNames.insert(base);
            }
            g.baseName = base;
        }
        return out;
    };

    enum class BucketKind { B2D, B25D, B3D, BTube };
    struct FabJob {
        BucketKind kind;
        FabGroup grp;
        fs::path bucketRoot;
        std::vector<fs::path> producedFiles;
        uint64_t stlTris = 0;
    };

    std::vector<FabJob> jobs;
    std::error_code dirEc;
    for (const auto& sb : sourceBuckets) {
        fs::path partRoot = outRoot / sb.folderName;
        if (opts.skipExistingParts && hasExistingFabFilesInPart(partRoot)) {
            sum.skippedExistingParts++;
            continue;
        }

        auto g2D = buildGroupsForBucket(sb.idx2D, true, true);
        auto g25D = buildGroupsForBucket(sb.idx25D, true, false);
        auto g3D = buildGroupsForBucket(sb.idx3D, false, false);
        auto gTube = buildGroupsForBucket(sb.idxTube, false, false);
        if (g2D.empty() && g25D.empty() && g3D.empty() && gTube.empty()) continue;

        if (opts.cleanExistingOutputs) {
            std::string lockedFile;
            if (!cleanScopedFabFolder(partRoot, lockedFile)) {
                errorOut = "Cannot update locked file (close it in eDrawings / CAD / slicer / PDF viewer first): " + lockedFile;
                return false;
            }
        }

        sum.count2D += static_cast<int>(sb.idx2D.size());
        sum.count25D += static_cast<int>(sb.idx25D.size());
        sum.count3D += static_cast<int>(sb.idx3D.size());
        sum.countTube += static_cast<int>(sb.idxTube.size());

        fs::path d2D = partRoot / "2D";
        fs::path d25D = partRoot / "2.5D";
        fs::path d3D = partRoot / "3D";
        fs::path dTube = partRoot / "Tube";

        if (!g2D.empty()) {
            fs::create_directories(d2D / "step", dirEc);
            fs::create_directories(d2D / "dxf", dirEc);
        }
        if (!g25D.empty()) {
            fs::create_directories(d25D / "step", dirEc);
            fs::create_directories(d25D / "stl", dirEc);
        }
        if (!g3D.empty()) {
            fs::create_directories(d3D / "step", dirEc);
            fs::create_directories(d3D / "stl", dirEc);
        }
        if (!gTube.empty()) {
            fs::create_directories(dTube, dirEc);
        }
        sum.sourceSubDirs.push_back(partRoot);

        for (auto& g : g2D)   jobs.push_back({BucketKind::B2D,   std::move(g), d2D,   {}, 0});
        for (auto& g : g25D)  jobs.push_back({BucketKind::B25D,  std::move(g), d25D,  {}, 0});
        for (auto& g : g3D)   jobs.push_back({BucketKind::B3D,   std::move(g), d3D,   {}, 0});
        for (auto& g : gTube) jobs.push_back({BucketKind::BTube, std::move(g), dTube, {}, 0});
    }

    sum.sourceFileCount = static_cast<int>(sum.sourceSubDirs.size());
    if (!sum.sourceSubDirs.empty()) {
        sum.dir2D = sum.sourceSubDirs.front() / "2D";
        sum.dir25D = sum.sourceSubDirs.front() / "2.5D";
        sum.dir3D = sum.sourceSubDirs.front() / "3D";
        sum.dirTube = sum.sourceSubDirs.front() / "Tube";
    } else {
        sum.dir2D = outRoot / "2D";
        sum.dir25D = outRoot / "2.5D";
        sum.dir3D = outRoot / "3D";
        sum.dirTube = outRoot / "Tube";
    }

    const size_t totalJobs = jobs.size();
    if (totalJobs == 0) {
        report("No new files to write.", 1.0f);
        summaryOut = std::move(sum);
        return true;
    }
    report("Converting " + std::to_string(totalJobs) + " unique part group(s) in parallel...", 0.15f);

    std::string writeFailErr;
    {
        unsigned int hw = std::thread::hardware_concurrency();
        size_t numThreads = std::clamp<size_t>(hw > 0 ? hw : 4, 1, std::min<size_t>(16, std::max<size_t>(1, totalJobs)));
        std::atomic<size_t> nextJob{0};
        std::atomic<size_t> doneJobs{0};
        std::mutex stepMtx;
        std::mutex pdfMtx;
        std::mutex progMtx;
        std::mutex writeErrMtx;

        auto workerFn = [&]() {
            while (true) {
                size_t jIdx = nextJob.fetch_add(1);
                if (jIdx >= totalJobs) break;
                auto& job = jobs[jIdx];
                const size_t repIdx = job.grp.repBodyIdx;
                const auto& rec = session.manifest.bodies[repIdx];

                TopoDS_Shape expShape;
                if (repIdx < session.shapes.size() && !session.shapes[repIdx].IsNull()) {
                    // Deep copy B-Rep per unique representative so parallel meshing & booleans are isolated
                    BRepBuilderAPI_Copy copier(session.shapes[repIdx], Standard_True);
                    expShape = copier.IsDone() ? copier.Shape() : session.shapes[repIdx];

                    if (rec.verifiedCategory == BodyCategory::Board &&
                        rec.boardInfo.has_value() &&
                        rec.optResult.has_value() &&
                        rec.optResult->valid) {
                        TopoDS_Shape cutShape;
                        std::string cutErr;
                        if (buildCutBoardShape(expShape, *rec.boardInfo, *rec.optResult, cutShape, cutErr)) {
                            expShape = cutShape;
                        }
                    }
                }

                if (job.kind == BucketKind::BTube) {
                    if (!expShape.IsNull()) {
                        fs::path pdfp = job.bucketRoot / (job.grp.baseName + ".pdf");
                        int qty = static_cast<int>(job.grp.memberBodyIdx.size());
                        std::string rawName = cad_detail::deriveGroupRawName(job.grp.memberBodyIdx, session.manifest.bodies);
                        TubePdfOptions tOpts;
                        tOpts.quantity = qty;
                        tOpts.partTitle = "X" + std::to_string(qty) + "_" + rawName;
                        std::string pdfErr;
                        bool okPdf = false;
                        {
                            std::lock_guard<std::mutex> lk(pdfMtx);
                            okPdf = writeTubePdf(expShape, rec, pdfp, tOpts, pdfErr);
                        }
                        if (okPdf) {
                            job.producedFiles.push_back(pdfp);
                        } else {
                            std::lock_guard<std::mutex> lk(writeErrMtx);
                            if (writeFailErr.empty()) {
                                writeFailErr = pdfErr.empty()
                                                   ? ("Failed writing Tube PDF: " + pdfp.string())
                                                   : pdfErr;
                            }
                        }
                    }
                } else if (job.kind == BucketKind::B2D) {
                    if (rec.boardInfo.has_value()) {
                        fs::path dp = job.bucketRoot / "dxf" / (job.grp.baseName + ".dxf");
                        std::string dxfErr;
                        bool okDxf = (rec.optResult.has_value() && rec.optResult->valid)
                                         ? writeBoardDxf(*rec.boardInfo, *rec.optResult, dp, dxfErr)
                                         : writeRawBoardDxf(*rec.boardInfo, dp, dxfErr);
                        if (okDxf) {
                            job.producedFiles.push_back(dp);
                        } else {
                            std::lock_guard<std::mutex> lk(writeErrMtx);
                            if (writeFailErr.empty()) {
                                writeFailErr = dxfErr.empty()
                                                   ? ("Failed writing locked/unwritable DXF: " + dp.string())
                                                   : dxfErr;
                            }
                        }
                    }
                } else if (!expShape.IsNull()) {
                    fs::path stlp = job.bucketRoot / "stl" / (job.grp.baseName + ".stl");
                    uint64_t triCnt = 0;
                    std::string stlErr;
                    if (writeShapeStl(expShape, stlp, opts.stlOpts, &triCnt, &stlErr)) {
                        job.producedFiles.push_back(stlp);
                        job.stlTris += triCnt;
                    } else {
                        std::lock_guard<std::mutex> lk(writeErrMtx);
                        if (writeFailErr.empty()) {
                            writeFailErr = "Failed writing STL '" + stlp.filename().string() + "': " +
                                           (stlErr.empty() ? "file may be open in another program" : stlErr) +
                                           " (" + stlp.string() + ")";
                        }
                    }
                }

                if (job.kind != BucketKind::BTube && !expShape.IsNull()) {
                    fs::path sp = job.bucketRoot / "step" / (job.grp.baseName + ".step");
                    bool okStep = false;
                    {
                        std::lock_guard<std::mutex> lk(stepMtx);
                        okStep = writeShapeStep(expShape, sp);
                    }
                    if (okStep) {
                        job.producedFiles.push_back(sp);
                    } else {
                        std::lock_guard<std::mutex> lk(writeErrMtx);
                        if (writeFailErr.empty()) {
                            writeFailErr = "Failed writing locked/unwritable STEP: " + sp.string();
                        }
                    }
                }

                size_t done = doneJobs.fetch_add(1) + 1;
                if (progress) {
                    std::lock_guard<std::mutex> lk(progMtx);
                    float p = 0.15f + 0.80f * (static_cast<float>(done) / static_cast<float>(std::max<size_t>(1, totalJobs)));
                    report("Exported " + std::to_string(done) + " / " + std::to_string(totalJobs) +
                               ": " + job.grp.baseName,
                           p);
                }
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

    if (!writeFailErr.empty()) {
        errorOut = writeFailErr;
        return false;
    }

    auto toSummaryInfo = [&](const FabGroup& g) {
        ExportGroupInfo info;
        info.baseName = g.baseName;
        info.quantity = static_cast<int>(g.memberBodyIdx.size());
        info.primaryBodyName = session.manifest.bodies[g.repBodyIdx].name;
        info.includesMirrors = g.includesMirrors;
        for (size_t idx : g.memberBodyIdx) {
            info.bodyIds.push_back(session.manifest.bodies[idx].id);
        }
        return info;
    };

    for (const auto& job : jobs) {
        for (const auto& fp : job.producedFiles) {
            sum.exportedFiles.push_back(fp);
        }
        sum.totalStlTriangles += job.stlTris;
        if (job.kind == BucketKind::B2D) sum.groups2D.push_back(toSummaryInfo(job.grp));
        else if (job.kind == BucketKind::B25D) sum.groups25D.push_back(toSummaryInfo(job.grp));
        else if (job.kind == BucketKind::BTube) sum.groupsTube.push_back(toSummaryInfo(job.grp));
        else sum.groups3D.push_back(toSummaryInfo(job.grp));
    }

    report("Fabrication Export Complete!", 1.0f);
    summaryOut = std::move(sum);
    return true;
}

} // namespace bto
