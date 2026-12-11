#include "cad/CadImporter.hpp"

#include "cad/BodyClassifier.hpp"
#include "cad/ContactDetector.hpp"
#include "core/SessionManager.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"

#include <BRepBuilderAPI_Transform.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDF_Label.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Application.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <thread>

namespace bto {

namespace {

struct NamedSolid {
    std::string name;
    TopoDS_Shape solid;
};

std::string toLowerStr(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string getLabelName(const TDF_Label& lbl) {
    Handle(TDataStd_Name) nameAttr;
    if (lbl.FindAttribute(TDataStd_Name::GetID(), nameAttr)) {
        TCollection_ExtendedString ext = nameAttr->Get();
        std::string out;
        out.reserve(static_cast<size_t>(ext.Length()));
        for (int i = 1; i <= ext.Length(); ++i) {
            Standard_ExtCharacter ch = ext.Value(i);
            if (ch < 128) out.push_back(static_cast<char>(ch));
            else out.push_back('_');
        }
        return out;
    }
    return {};
}

void collectXcafSolids(const Handle(XCAFDoc_ShapeTool)& shapeTool,
                       const TDF_Label& label,
                       const TopLoc_Location& parentLoc,
                       const std::string& inheritedName,
                       std::vector<NamedSolid>& out) {
    TopLoc_Location localLoc = shapeTool->GetLocation(label);
    TopLoc_Location worldLoc = parentLoc * localLoc;

    std::string myName = getLabelName(label);
    if (myName.empty()) myName = inheritedName;

    if (shapeTool->IsReference(label)) {
        TDF_Label refLabel;
        if (shapeTool->GetReferredShape(label, refLabel)) {
            collectXcafSolids(shapeTool, refLabel, worldLoc, myName, out);
        }
        return;
    }

    if (shapeTool->IsAssembly(label)) {
        TDF_LabelSequence comps;
        shapeTool->GetComponents(label, comps);
        for (int i = 1; i <= comps.Length(); ++i) {
            collectXcafSolids(shapeTool, comps.Value(i), worldLoc, myName, out);
        }
        return;
    }

    TopoDS_Shape rawShape = shapeTool->GetShape(label);
    if (rawShape.IsNull()) return;

    // Apply accumulated assembly transform so every solid stays in exact global 3D coordinates
    TopoDS_Shape placed = rawShape.Moved(worldLoc);

    // If this label is a compound containing multiple solids, check sub-labels first
    TDF_LabelSequence subShapes;
    shapeTool->GetSubShapes(label, subShapes);

    int solidIdx = 0;
    for (TopExp_Explorer exp(placed, TopAbs_SOLID); exp.More(); exp.Next()) {
        TopoDS_Shape s = exp.Current();
        // Bake any TopLoc_Location directly into B-Rep geometry so exported STEP has exact coordinates
        if (!s.Location().IsIdentity()) {
            BRepBuilderAPI_Transform xf(s, s.Location().Transformation(), Standard_True);
            if (xf.IsDone()) s = xf.Shape();
        }
        std::string sName = myName;
        if (solidIdx > 0 && !sName.empty()) {
            sName += "_" + std::to_string(solidIdx + 1);
        }
        out.push_back({sName, s});
        solidIdx++;
    }
}

bool readStepSolids(const std::filesystem::path& stepPath,
                    std::vector<NamedSolid>& solidsOut,
                    std::string& errorOut) {
    solidsOut.clear();

    // Try XCAF reader first to preserve SolidWorks body names
    try {
        Handle(TDocStd_Application) app = new TDocStd_Application();
        Handle(TDocStd_Document) doc;
        app->NewDocument("MDTV-XCAF", doc);

        STEPCAFControl_Reader cafReader;
        cafReader.SetNameMode(Standard_True);
        cafReader.SetColorMode(Standard_False);
        cafReader.SetLayerMode(Standard_False);

        IFSelect_ReturnStatus status = cafReader.ReadFile(stepPath.string().c_str());
        if (status == IFSelect_RetDone && cafReader.Transfer(doc)) {
            Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
            TDF_LabelSequence freeShapes;
            shapeTool->GetFreeShapes(freeShapes);
            for (int i = 1; i <= freeShapes.Length(); ++i) {
                collectXcafSolids(shapeTool, freeShapes.Value(i), TopLoc_Location(), "", solidsOut);
            }
        }
    } catch (...) {
        solidsOut.clear();
    }

    // Fallback to plain STEPControl_Reader if XCAF returned nothing
    if (solidsOut.empty()) {
        STEPControl_Reader reader;
        IFSelect_ReturnStatus status = reader.ReadFile(stepPath.string().c_str());
        if (status != IFSelect_RetDone) {
            errorOut = "OpenCASCADE failed to read STEP file: " + stepPath.string();
            return false;
        }
        reader.TransferRoots();
        TopoDS_Shape all = reader.OneShape();
        int idx = 1;
        for (TopExp_Explorer exp(all, TopAbs_SOLID); exp.More(); exp.Next()) {
            TopoDS_Shape s = exp.Current();
            if (!s.Location().IsIdentity()) {
                BRepBuilderAPI_Transform xf(s, s.Location().Transformation(), Standard_True);
                if (xf.IsDone()) s = xf.Shape();
            }
            solidsOut.push_back({"Body_" + std::to_string(idx++), s});
        }
    }

    if (solidsOut.empty()) {
        errorOut = "No solid bodies found in STEP file: " + stepPath.string();
        return false;
    }
    return true;
}

bool writeSingleBodyStep(const TopoDS_Shape& shape, const std::filesystem::path& outPath) {
    STEPControl_Writer writer;
    IFSelect_ReturnStatus st = writer.Transfer(shape, STEPControl_AsIs);
    if (st != IFSelect_RetDone) return false;
    return writer.Write(outPath.string().c_str()) == IFSelect_RetDone;
}

// Matches each OCCT body against SolidWorks COM metadata using centroid + volume proximity
void mergeSolidWorksMetadata(const SwExportResult& swRes, std::vector<BodyRecord>& bodies) {
    if (swRes.bodies.empty()) return;
    std::vector<bool> used(swRes.bodies.size(), false);

    for (auto& rec : bodies) {
        int bestIdx = -1;
        double bestScore = 1e18;
        for (size_t j = 0; j < swRes.bodies.size(); ++j) {
            if (used[j]) continue;
            const auto& sw = swRes.bodies[j];
            double dx = rec.centroid.x - sw.centroidMm.x;
            double dy = rec.centroid.y - sw.centroidMm.y;
            double dz = rec.centroid.z - sw.centroidMm.z;
            double cDist = std::sqrt(dx * dx + dy * dy + dz * dz);

            double volDiff = 0.0;
            if (sw.volumeMm3 > 1e-3 && rec.volumeMm3 > 1e-3) {
                volDiff = std::abs(rec.volumeMm3 - sw.volumeMm3) / std::max(rec.volumeMm3, sw.volumeMm3);
            }
            double score = cDist + volDiff * 50.0;
            if (score < bestScore && cDist < 5.0 && volDiff < 0.15) {
                bestScore = score;
                bestIdx = static_cast<int>(j);
            }
        }
        if (bestIdx >= 0) {
            used[static_cast<size_t>(bestIdx)] = true;
            const auto& sw = swRes.bodies[static_cast<size_t>(bestIdx)];
            if (!sw.name.empty()) rec.name = sw.name;
            if (!sw.material.empty()) rec.material = sw.material;
        } else if (rec.material.empty()) {
            rec.material = swRes.partDefaultMaterial;
        }
    }
}

} // namespace

bool CadImporter::importSourceFile(const std::filesystem::path& sourceFile,
                                   LoadedSession& outSession,
                                   std::string& errorOut,
                                   const ProgressCallback& progress) {
    namespace fs = std::filesystem;
    if (!fs::exists(sourceFile)) {
        errorOut = "Source file not found: " + sourceFile.string();
        return false;
    }

    auto report = [&](const std::string& msg, float p) {
        if (progress) progress(msg, p);
    };

    report("Creating temporary staging session...", 0.05f);
    fs::path sessionDir = SessionManager::createTempSessionDir(sourceFile);
    fs::path stepToRead;
    SwExportResult swMeta;

    std::string ext = toLowerStr(sourceFile.extension().string());
    if (ext == ".sldprt") {
        report("Calling SolidWorks COM to read bodies & export STEP...", 0.12f);
        fs::path swStep = sessionDir / "source_export.step";
        if (!SolidWorksBridge::exportPartToStep(sourceFile, swStep, swMeta, errorOut)) {
            return false;
        }
        stepToRead = swStep;
    } else if (ext == ".step" || ext == ".stp") {
        stepToRead = sourceFile;
    } else {
        errorOut = "Unsupported file format '" + ext + "'. Supported: .SLDPRT, .STEP, .STP";
        return false;
    }

    report("Reading B-Rep solid bodies via OpenCASCADE...", 0.30f);
    std::vector<NamedSolid> namedSolids;
    if (!readStepSolids(stepToRead, namedSolids, errorOut)) {
        return false;
    }

    LoadedSession session;
    session.manifest.sourceFilePath = fs::absolute(sourceFile).string();
    session.manifest.sourcePartName = sourceFile.stem().string();
    session.manifest.sessionDir = sessionDir.string();
    session.manifest.sessionId = sessionDir.filename().string();
    session.manifest.createdAt = SessionManager::currentIsoTimestamp();
    session.manifest.allVerified = false;

    const size_t total = namedSolids.size();
    session.manifest.bodies.resize(total);
    session.shapes.resize(total);
    session.meshes.resize(total);

    report("Classifying & tessellating " + std::to_string(total) + " bodies in parallel...", 0.38f);
    {
        unsigned int hw = std::thread::hardware_concurrency();
        size_t numThreads = std::clamp<size_t>(hw > 0 ? hw : 2, 1, std::min<size_t>(8, std::max<size_t>(1, total)));
        std::atomic<size_t> nextIdx{0};
        std::atomic<size_t> doneCount{0};
        std::mutex progMtx;

        auto workerFn = [&]() {
            while (true) {
                size_t i = nextIdx.fetch_add(1);
                if (i >= total) break;

                BodyRecord rec;
                rec.id = static_cast<int>(i + 1);
                rec.name = namedSolids[i].name.empty()
                               ? ("Body_" + std::to_string(rec.id))
                               : namedSolids[i].name;

                BodyClassifier::classifyBody(namedSolids[i].solid, rec);

                std::ostringstream fname;
                fname << "body_" << std::setw(3) << std::setfill('0') << rec.id
                      << "_" << SessionManager::makeSafeFilename(rec.name) << ".step";
                rec.stepFile = (fs::path("bodies") / fname.str()).generic_string();

                BodyMesh mesh = BodyClassifier::tessellateShape(namedSolids[i].solid, rec.id);

                session.manifest.bodies[i] = std::move(rec);
                session.shapes[i] = namedSolids[i].solid;
                session.meshes[i] = std::move(mesh);

                size_t done = doneCount.fetch_add(1) + 1;
                if (progress && ((done % 2 == 0) || done == total)) {
                    std::lock_guard<std::mutex> lk(progMtx);
                    float p = 0.35f + 0.35f * (static_cast<float>(done) / static_cast<float>(std::max<size_t>(1, total)));
                    report("Classified " + std::to_string(done) + " / " + std::to_string(total) + " bodies...", p);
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

    // Write staged per-body STEP files sequentially (OCCT STEP writer shares global static state)
    for (size_t i = 0; i < total; ++i) {
        float p = 0.70f + 0.14f * (static_cast<float>(i) / static_cast<float>(std::max<size_t>(1, total)));
        report("Staging temp STEP " + std::to_string(i + 1) + " / " + std::to_string(total) + "...", p);
        writeSingleBodyStep(session.shapes[i], sessionDir / session.manifest.bodies[i].stepFile);
    }

    // Merge SolidWorks names & materials if came from .SLDPRT
    mergeSolidWorksMetadata(swMeta, session.manifest.bodies);

    report("Detecting board contacts & coaxial bolt holes...", 0.85f);
    ContactDetector::detectBoardContacts(session.shapes, session.manifest.bodies);

    report("Saving Step 2 temporary manifest & category folders...", 0.94f);
    if (!SessionManager::saveManifest(session.manifest, errorOut)) {
        return false;
    }
    std::string syncErr;
    SessionManager::syncCategoryFolders(session.manifest, syncErr);

    report("Ready for Step 2 verification.", 1.0f);
    outSession = std::move(session);
    return true;
}

bool CadImporter::loadExistingSession(const std::filesystem::path& sessionOrManifestPath,
                                      LoadedSession& outSession,
                                      std::string& errorOut,
                                      const ProgressCallback& progress) {
    namespace fs = std::filesystem;
    auto report = [&](const std::string& msg, float p) {
        if (progress) progress(msg, p);
    };

    SessionManifest manifest;
    report("Loading manifest.json...", 0.10f);
    if (!SessionManager::loadManifest(sessionOrManifestPath, manifest, errorOut)) {
        return false;
    }

    LoadedSession session;
    session.manifest = std::move(manifest);
    const size_t total = session.manifest.bodies.size();
    session.shapes.resize(total);
    session.meshes.resize(total);

    fs::path base(session.manifest.sessionDir);
    for (size_t i = 0; i < total; ++i) {
        float p = 0.15f + 0.45f * (static_cast<float>(i) / static_cast<float>(std::max<size_t>(1, total)));
        report("Reading body STEP " + std::to_string(i + 1) + " / " + std::to_string(total) + "...", p);

        fs::path stepPath = base / session.manifest.bodies[i].stepFile;
        if (!fs::exists(stepPath)) continue;

        STEPControl_Reader reader;
        if (reader.ReadFile(stepPath.string().c_str()) == IFSelect_RetDone) {
            reader.TransferRoots();
            session.shapes[i] = reader.OneShape();
        }
    }

    report("Tessellating body meshes in parallel...", 0.65f);
    {
        unsigned int hw = std::thread::hardware_concurrency();
        size_t numThreads = std::clamp<size_t>(hw > 0 ? hw : 2, 1, std::min<size_t>(8, std::max<size_t>(1, total)));
        std::atomic<size_t> nextIdx{0};
        auto workerFn = [&]() {
            while (true) {
                size_t i = nextIdx.fetch_add(1);
                if (i >= total) break;
                if (!session.shapes[i].IsNull()) {
                    session.meshes[i] = BodyClassifier::tessellateShape(session.shapes[i], session.manifest.bodies[i].id);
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

    report("Session loaded.", 1.0f);
    outSession = std::move(session);
    return true;
}

void CadImporter::refreshAfterCategoryEdit(LoadedSession& session) {
    for (size_t i = 0; i < session.manifest.bodies.size() && i < session.shapes.size(); ++i) {
        auto& rec = session.manifest.bodies[i];
        if (rec.verifiedCategory == BodyCategory::Board && !rec.boardInfo.has_value() && !session.shapes[i].IsNull()) {
            BoardGeometryInfo binfo;
            if (BodyClassifier::extractBoardGeometry(session.shapes[i], binfo)) {
                rec.boardInfo = std::move(binfo);
            }
        }
        if (rec.verifiedCategory != BodyCategory::Board) {
            rec.optimizeTarget = false;
        }
    }
    ContactDetector::detectBoardContacts(session.shapes, session.manifest.bodies);
}

} // namespace bto
