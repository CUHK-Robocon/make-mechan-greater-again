#include "cad/CadImporter.hpp"

#include "cad/BodyClassifier.hpp"
#include "cad/ContactDetector.hpp"
#include "core/SessionManager.hpp"
#include "core/Utf8.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"

#include <BRepBuilderAPI_Transform.hxx>
#include <BRep_Builder.hxx>
#include <BinTools.hxx>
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
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <nlohmann/json.hpp>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <unordered_set>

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

std::string normalizePathKey(const std::filesystem::path& p) {
    std::error_code ec;
    std::filesystem::path absP = std::filesystem::absolute(p, ec);
    if (ec) absP = p;
    return toLowerStr(pathToUtf8(absP.lexically_normal()));
}

std::string getLabelName(const TDF_Label& lbl) {
    Handle(TDataStd_Name) nameAttr;
    if (lbl.FindAttribute(TDataStd_Name::GetID(), nameAttr)) {
        TCollection_ExtendedString ext = nameAttr->Get();
        std::vector<uint16_t> u16;
        u16.reserve(static_cast<size_t>(ext.Length()));
        for (int i = 1; i <= ext.Length(); ++i) {
            u16.push_back(static_cast<uint16_t>(ext.Value(i)));
        }
        return utf16ToUtf8(u16.data(), u16.size());
    }
    return {};
}

void collectXcafSolids(const Handle(XCAFDoc_ShapeTool)& shapeTool,
                       const TDF_Label& label,
                       const TopLoc_Location& parentLoc,
                       const std::string& inheritedName,
                       std::vector<NamedSolid>& out) {
    std::string myName = getLabelName(label);
    if (myName.empty() || myName.rfind("NAUO", 0) == 0) {
        myName = inheritedName;
    }

    if (shapeTool->IsReference(label)) {
        TopLoc_Location worldLoc = parentLoc * shapeTool->GetLocation(label);
        TDF_Label refLabel;
        if (shapeTool->GetReferredShape(label, refLabel)) {
            collectXcafSolids(shapeTool, refLabel, worldLoc, myName, out);
        }
        return;
    }

    if (shapeTool->IsAssembly(label)) {
        TopLoc_Location worldLoc = parentLoc * shapeTool->GetLocation(label);
        TDF_LabelSequence comps;
        shapeTool->GetComponents(label, comps);
        for (int i = 1; i <= comps.Length(); ++i) {
            collectXcafSolids(shapeTool, comps.Value(i), worldLoc, myName, out);
        }
        return;
    }

    TopoDS_Shape rawShape = shapeTool->GetShape(label);
    if (rawShape.IsNull()) return;

    // XCAF leaf labels already include any label-local location on rawShape;
    // pre-multiply only ancestor worldLoc and preserve TopLoc_Location (never double-bake!).
    TopoDS_Shape placed = parentLoc.IsIdentity() ? rawShape : rawShape.Moved(parentLoc);

    int solidIdx = 0;
    for (TopExp_Explorer exp(placed, TopAbs_SOLID); exp.More(); exp.Next()) {
        TopoDS_Shape s = exp.Current();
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
        cafReader.SetPropsMode(Standard_False);
        cafReader.SetGDTMode(Standard_False);
        cafReader.SetMatMode(Standard_False);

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
            solidsOut.push_back({"Body_" + std::to_string(idx++), exp.Current()});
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

uint64_t fnv1aHash64(const std::string& s) {
    uint64_t h = 14695981039346656037ULL;
    for (unsigned char c : s) {
        h ^= c;
        h *= 1099511628211ULL;
    }
    return h;
}

Vec3 xformPoint(const gp_Trsf& t, const Vec3& p) {
    double x = p.x, y = p.y, z = p.z;
    t.Transforms(x, y, z);
    return {x, y, z};
}

Vec3 xformDir(const gp_Trsf& t, const Vec3& d) {
    double x = t.Value(1, 1) * d.x + t.Value(1, 2) * d.y + t.Value(1, 3) * d.z;
    double y = t.Value(2, 1) * d.x + t.Value(2, 2) * d.y + t.Value(2, 3) * d.z;
    double z = t.Value(3, 1) * d.x + t.Value(3, 2) * d.y + t.Value(3, 3) * d.z;
    double m = std::sqrt(x * x + y * y + z * z);
    if (m > 1e-12) { x /= m; y /= m; z /= m; }
    return {x, y, z};
}

void cloneMeshWithTransform(const BodyMesh& proto,
                            int newBodyId,
                            const gp_Trsf& t,
                            BodyMesh& outMesh,
                            Vec3& bboxMinOut,
                            Vec3& bboxMaxOut) {
    outMesh.bodyId = newBodyId;
    outMesh.indices = proto.indices;
    if (t.IsNegative()) {
        for (size_t k = 0; k + 2 < outMesh.indices.size(); k += 3) {
            std::swap(outMesh.indices[k + 1], outMesh.indices[k + 2]);
        }
    }

    const double m00 = t.Value(1, 1), m01 = t.Value(1, 2), m02 = t.Value(1, 3), m03 = t.Value(1, 4);
    const double m10 = t.Value(2, 1), m11 = t.Value(2, 2), m12 = t.Value(2, 3), m13 = t.Value(2, 4);
    const double m20 = t.Value(3, 1), m21 = t.Value(3, 2), m22 = t.Value(3, 3), m23 = t.Value(3, 4);
    const double nSign = t.IsNegative() ? -1.0 : 1.0;

    outMesh.vertices.resize(proto.vertices.size());
    double minX = std::numeric_limits<double>::max(), minY = minX, minZ = minX;
    double maxX = std::numeric_limits<double>::lowest(), maxY = maxX, maxZ = maxX;
    const size_t vCount = proto.vertices.size() / 6;
    for (size_t v = 0; v < vCount; ++v) {
        const size_t b = v * 6;
        const double px = proto.vertices[b + 0];
        const double py = proto.vertices[b + 1];
        const double pz = proto.vertices[b + 2];
        const double tx = m00 * px + m01 * py + m02 * pz + m03;
        const double ty = m10 * px + m11 * py + m12 * pz + m13;
        const double tz = m20 * px + m21 * py + m22 * pz + m23;
        outMesh.vertices[b + 0] = static_cast<float>(tx);
        outMesh.vertices[b + 1] = static_cast<float>(ty);
        outMesh.vertices[b + 2] = static_cast<float>(tz);
        if (tx < minX) minX = tx; if (tx > maxX) maxX = tx;
        if (ty < minY) minY = ty; if (ty > maxY) maxY = ty;
        if (tz < minZ) minZ = tz; if (tz > maxZ) maxZ = tz;

        const double nx = proto.vertices[b + 3];
        const double ny = proto.vertices[b + 4];
        const double nz = proto.vertices[b + 5];
        double tnx = nSign * (m00 * nx + m01 * ny + m02 * nz);
        double tny = nSign * (m10 * nx + m11 * ny + m12 * nz);
        double tnz = nSign * (m20 * nx + m21 * ny + m22 * nz);
        double nm = std::sqrt(tnx * tnx + tny * tny + tnz * tnz);
        if (nm > 1e-12) { tnx /= nm; tny /= nm; tnz /= nm; }
        outMesh.vertices[b + 3] = static_cast<float>(tnx);
        outMesh.vertices[b + 4] = static_cast<float>(tny);
        outMesh.vertices[b + 5] = static_cast<float>(tnz);
    }

    if (vCount > 0) {
        bboxMinOut = {minX, minY, minZ};
        bboxMaxOut = {maxX, maxY, maxZ};
    }

    outMesh.edgeLines.resize(proto.edgeLines.size());
    const size_t eCount = proto.edgeLines.size() / 3;
    for (size_t e = 0; e < eCount; ++e) {
        const size_t b = e * 3;
        const double px = proto.edgeLines[b + 0];
        const double py = proto.edgeLines[b + 1];
        const double pz = proto.edgeLines[b + 2];
        outMesh.edgeLines[b + 0] = static_cast<float>(m00 * px + m01 * py + m02 * pz + m03);
        outMesh.edgeLines[b + 1] = static_cast<float>(m10 * px + m11 * py + m12 * pz + m13);
        outMesh.edgeLines[b + 2] = static_cast<float>(m20 * px + m21 * py + m22 * pz + m23);
    }
}

void cloneBodyRecordWithTransform(const BodyRecord& proto,
                                  const gp_Trsf& t,
                                  BodyRecord& dst) {
    dst.predictedCategory = proto.predictedCategory;
    dst.confidence = proto.confidence;
    dst.classificationReason = proto.classificationReason;
    dst.verifiedCategory = proto.verifiedCategory;
    dst.userVerified = false;
    dst.optimizeTarget = proto.optimizeTarget;
    dst.visible = true;
    dst.fabKind = proto.fabKind;
    dst.fabInclude = proto.fabInclude;
    dst.fabReason = proto.fabReason;
    dst.volumeMm3 = proto.volumeMm3;
    dst.surfaceAreaMm2 = proto.surfaceAreaMm2;
    dst.obbExtents = proto.obbExtents;
    dst.centroid = xformPoint(t, proto.centroid);

    // Tight transformed AABB fallback if mesh has no vertices
    double minX = std::numeric_limits<double>::max(), minY = minX, minZ = minX;
    double maxX = std::numeric_limits<double>::lowest(), maxY = maxX, maxZ = maxX;
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                Vec3 c = xformPoint(t, {ix ? proto.bboxMax.x : proto.bboxMin.x,
                                        iy ? proto.bboxMax.y : proto.bboxMin.y,
                                        iz ? proto.bboxMax.z : proto.bboxMin.z});
                minX = std::min(minX, c.x); maxX = std::max(maxX, c.x);
                minY = std::min(minY, c.y); maxY = std::max(maxY, c.y);
                minZ = std::min(minZ, c.z); maxZ = std::max(maxZ, c.z);
            }
        }
    }
    dst.bboxMin = {minX, minY, minZ};
    dst.bboxMax = {maxX, maxY, maxZ};

    if (proto.boardInfo.has_value()) {
        BoardGeometryInfo bi = *proto.boardInfo;
        bi.planeOrigin = xformPoint(t, bi.planeOrigin);
        bi.planeNormal = xformDir(t, bi.planeNormal);
        bi.axisU = xformDir(t, bi.axisU);
        bi.axisV = xformDir(t, bi.axisV);
        for (auto& h : bi.holes) {
            h.center3d = xformPoint(t, h.center3d);
            h.axis3d = xformDir(t, h.axis3d);
        }
        bi.contacts.clear();
        dst.boardInfo = std::move(bi);
    }
    if (proto.tubeInfo.has_value()) {
        TubeGeometryInfo ti = *proto.tubeInfo;
        ti.center = xformPoint(t, ti.center);
        ti.axisDir = xformDir(t, ti.axisDir);
        dst.tubeInfo = ti;
    }
    if (proto.shaftInfo.has_value()) {
        ShaftGeometryInfo si = *proto.shaftInfo;
        si.center = xformPoint(t, si.center);
        si.axisDir = xformDir(t, si.axisDir);
        dst.shaftInfo = si;
    }
}

std::filesystem::path computeSwCacheDir(const std::filesystem::path& sourceFile) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path absSrc = fs::absolute(sourceFile, ec);
    uint64_t sz = fs::file_size(absSrc, ec);
    auto wt = fs::last_write_time(absSrc, ec);
    auto ticks = static_cast<long long>(wt.time_since_epoch().count());
    std::string key = pathToUtf8(absSrc) + "|" + std::to_string(sz) + "|" + std::to_string(ticks);

    // For .SLDASM, fold child .SLDPRT/.SLDASM timestamps in the assembly directory so
    // editing any sub-part automatically invalidates the cached STEP while unchanged loads stay instant.
    if (toLowerStr(pathToUtf8(absSrc.extension())) == ".sldasm" && absSrc.has_parent_path()) {
        std::vector<std::string> deps;
        const fs::path rootDir = absSrc.parent_path();
        fs::recursive_directory_iterator it(rootDir, fs::directory_options::skip_permission_denied, ec);
        fs::recursive_directory_iterator end;
        int scanned = 0;
        while (!ec && it != end && scanned < 600) {
            if (it.depth() > 3) {
                it.disable_recursion_pending();
            } else if (it->is_regular_file(ec)) {
                std::string dext = toLowerStr(pathToUtf8(it->path().extension()));
                if (dext == ".sldprt" || dext == ".sldasm") {
                    std::error_code fec;
                    uint64_t dsz = fs::file_size(it->path(), fec);
                    auto dwt = fs::last_write_time(it->path(), fec);
                    auto dt = static_cast<long long>(dwt.time_since_epoch().count());
                    deps.push_back(toLowerStr(pathToUtf8(it->path().filename())) + ":" +
                                   std::to_string(dsz) + ":" + std::to_string(dt));
                    scanned++;
                }
            }
            it.increment(ec);
        }
        std::sort(deps.begin(), deps.end());
        for (const auto& d : deps) {
            key.push_back('|');
            key += d;
        }
    }

    uint64_t h = fnv1aHash64(key);
    std::ostringstream hexId;
    hexId << SessionManager::makeSafeFilename(sourceFile.stem().string())
          << "_" << std::hex << std::setw(16) << std::setfill('0') << h;
    return fs::temp_directory_path(ec) / "MechKit_Sessions" / "_sw_cache" / hexId.str();
}

// Fast per-file binary cache: stores unlocated BinTools prototypes (with triangulation),
// manifest.json (with contacts & classification), and raw binary BodyMesh + instance transforms.
// Cuts repeat loads of large .STEP / .SLDPRT / .SLDASM files from 10-30s down to < 0.3s!
bool saveFastFileCache(const std::filesystem::path& cacheDir,
                       const std::filesystem::path& srcFile,
                       const std::vector<TopoDS_Shape>& unlocatedProtos,
                       const std::vector<size_t>& protoIdxPerBody,
                       const std::vector<BodyRecord>& bodies,
                       const std::vector<TopoDS_Shape>& shapes,
                       const std::vector<BodyMesh>& meshes) {
    namespace fs = std::filesystem;
    if (bodies.empty() || unlocatedProtos.empty() ||
        bodies.size() != protoIdxPerBody.size() ||
        bodies.size() != shapes.size() ||
        bodies.size() != meshes.size()) {
        return false;
    }
    try {
        std::error_code ec;
        fs::create_directories(cacheDir, ec);

        // 1. Write prototypes compound with embedded triangulations
        TopoDS_Compound comp;
        BRep_Builder bld;
        bld.MakeCompound(comp);
        for (const auto& p : unlocatedProtos) {
            bld.Add(comp, p);
        }
        fs::path brepPath = cacheDir / "protos.binbrep";
        if (!BinTools::Write(comp, brepPath.string().c_str(), Standard_True, Standard_False,
                             BinTools_FormatVersion_CURRENT)) {
            return false;
        }

        // 2. Write per-file manifest.json (reuse SessionManager schema directly)
        SessionManifest subMan;
        subMan.sessionDir = pathToUtf8(cacheDir);
        subMan.sourceFilePath = pathToUtf8(srcFile);
        subMan.sourceFilePaths = {pathToUtf8(srcFile)};
        subMan.sourcePartName = pathToUtf8(srcFile.stem());
        subMan.bodies = bodies;
        std::string err;
        if (!SessionManager::saveManifest(subMan, err)) {
            return false;
        }

        // 3. Write compact binary instance table + meshes + fab metadata
        fs::path instPath = cacheDir / "instances.bin";
        std::ofstream ofs(instPath, std::ios::binary | std::ios::trunc);
        if (!ofs) return false;

        const char magic[8] = {'T', 'N', 'P', 'B', 'I', 'N', '0', '2'};
        ofs.write(magic, 8);
        uint32_t protoCnt = static_cast<uint32_t>(unlocatedProtos.size());
        uint32_t bodyCnt = static_cast<uint32_t>(bodies.size());
        ofs.write(reinterpret_cast<const char*>(&protoCnt), sizeof(protoCnt));
        ofs.write(reinterpret_cast<const char*>(&bodyCnt), sizeof(bodyCnt));

        for (size_t i = 0; i < bodies.size(); ++i) {
            uint32_t pIdx = static_cast<uint32_t>(protoIdxPerBody[i]);
            uint8_t orient = (shapes[i].Orientation() == TopAbs_REVERSED) ? 1 : 0;
            uint8_t fKind = static_cast<uint8_t>(bodies[i].fabKind);
            uint8_t fInc = bodies[i].fabInclude ? 1 : 0;
            ofs.write(reinterpret_cast<const char*>(&pIdx), sizeof(pIdx));
            ofs.write(reinterpret_cast<const char*>(&orient), sizeof(orient));
            ofs.write(reinterpret_cast<const char*>(&fKind), sizeof(fKind));
            ofs.write(reinterpret_cast<const char*>(&fInc), sizeof(fInc));

            uint32_t rLen = static_cast<uint32_t>(bodies[i].fabReason.size());
            ofs.write(reinterpret_cast<const char*>(&rLen), sizeof(rLen));
            if (rLen > 0) ofs.write(bodies[i].fabReason.data(), rLen);

            const gp_Trsf t = shapes[i].Location().Transformation();
            double m[12] = {
                t.Value(1, 1), t.Value(1, 2), t.Value(1, 3), t.Value(1, 4),
                t.Value(2, 1), t.Value(2, 2), t.Value(2, 3), t.Value(2, 4),
                t.Value(3, 1), t.Value(3, 2), t.Value(3, 3), t.Value(3, 4)
            };
            ofs.write(reinterpret_cast<const char*>(m), sizeof(m));

            const auto& bm = meshes[i];
            uint32_t vCnt = static_cast<uint32_t>(bm.vertices.size());
            uint32_t iCnt = static_cast<uint32_t>(bm.indices.size());
            uint32_t eCnt = static_cast<uint32_t>(bm.edgeLines.size());
            ofs.write(reinterpret_cast<const char*>(&vCnt), sizeof(vCnt));
            ofs.write(reinterpret_cast<const char*>(&iCnt), sizeof(iCnt));
            ofs.write(reinterpret_cast<const char*>(&eCnt), sizeof(eCnt));
            if (vCnt > 0) ofs.write(reinterpret_cast<const char*>(bm.vertices.data()), vCnt * sizeof(float));
            if (iCnt > 0) ofs.write(reinterpret_cast<const char*>(bm.indices.data()), iCnt * sizeof(uint32_t));
            if (eCnt > 0) ofs.write(reinterpret_cast<const char*>(bm.edgeLines.data()), eCnt * sizeof(float));
        }
        return ofs.good();
    } catch (...) {
        return false;
    }
}

bool loadFastFileCache(const std::filesystem::path& cacheDir,
                       const std::filesystem::path& srcFile,
                       std::vector<BodyRecord>& outBodies,
                       std::vector<TopoDS_Shape>& outShapes,
                       std::vector<BodyMesh>& outMeshes) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path brepPath = cacheDir / "protos.binbrep";
    fs::path manPath = cacheDir / "manifest.json";
    fs::path instPath = cacheDir / "instances.bin";
    if (!fs::exists(brepPath, ec) || !fs::exists(manPath, ec) || !fs::exists(instPath, ec)) {
        return false;
    }

    try {
        SessionManifest subMan;
        std::string err;
        if (!SessionManager::loadManifest(manPath, subMan, err) || subMan.bodies.empty()) {
            return false;
        }

        TopoDS_Shape comp;
        if (!BinTools::Read(comp, brepPath.string().c_str()) || comp.IsNull()) {
            return false;
        }
        std::vector<TopoDS_Shape> protos;
        for (TopoDS_Iterator it(comp); it.More(); it.Next()) {
            protos.push_back(it.Value());
        }

        std::ifstream ifs(instPath, std::ios::binary);
        if (!ifs) return false;
        char magic[8] = {};
        ifs.read(magic, 8);
        if (std::string(magic, 8) != "TNPBIN02") return false;

        uint32_t protoCnt = 0, bodyCnt = 0;
        ifs.read(reinterpret_cast<char*>(&protoCnt), sizeof(protoCnt));
        ifs.read(reinterpret_cast<char*>(&bodyCnt), sizeof(bodyCnt));
        if (protoCnt != protos.size() || bodyCnt != subMan.bodies.size()) return false;

        std::vector<TopoDS_Shape> shapes(bodyCnt);
        std::vector<BodyMesh> meshes(bodyCnt);
        std::string absStr = pathToUtf8(srcFile);
        std::string stemStr = pathToUtf8(srcFile.stem());

        for (uint32_t i = 0; i < bodyCnt; ++i) {
            uint32_t pIdx = 0;
            uint8_t orient = 0, fKind = 0, fInc = 1;
            ifs.read(reinterpret_cast<char*>(&pIdx), sizeof(pIdx));
            ifs.read(reinterpret_cast<char*>(&orient), sizeof(orient));
            ifs.read(reinterpret_cast<char*>(&fKind), sizeof(fKind));
            ifs.read(reinterpret_cast<char*>(&fInc), sizeof(fInc));
            if (pIdx >= protoCnt) return false;

            uint32_t rLen = 0;
            ifs.read(reinterpret_cast<char*>(&rLen), sizeof(rLen));
            if (rLen > 4096) return false;
            std::string reason(rLen, '\0');
            if (rLen > 0) ifs.read(reason.data(), rLen);

            double m[12] = {};
            ifs.read(reinterpret_cast<char*>(m), sizeof(m));
            gp_Trsf t;
            t.SetValues(m[0], m[1], m[2], m[3],
                        m[4], m[5], m[6], m[7],
                        m[8], m[9], m[10], m[11]);

            shapes[i] = protos[pIdx].Located(TopLoc_Location(t))
                            .Oriented(orient ? TopAbs_REVERSED : TopAbs_FORWARD);

            subMan.bodies[i].fabKind = static_cast<FabricationKind>(std::min<uint8_t>(fKind, 4));
            subMan.bodies[i].fabInclude = (fInc != 0);
            subMan.bodies[i].fabReason = std::move(reason);
            subMan.bodies[i].sourceFilePath = absStr;
            subMan.bodies[i].sourcePartName = stemStr;

            uint32_t vCnt = 0, iCnt = 0, eCnt = 0;
            ifs.read(reinterpret_cast<char*>(&vCnt), sizeof(vCnt));
            ifs.read(reinterpret_cast<char*>(&iCnt), sizeof(iCnt));
            ifs.read(reinterpret_cast<char*>(&eCnt), sizeof(eCnt));
            BodyMesh bm;
            bm.bodyId = subMan.bodies[i].id;
            bm.vertices.resize(vCnt);
            bm.indices.resize(iCnt);
            bm.edgeLines.resize(eCnt);
            if (vCnt > 0) ifs.read(reinterpret_cast<char*>(bm.vertices.data()), vCnt * sizeof(float));
            if (iCnt > 0) ifs.read(reinterpret_cast<char*>(bm.indices.data()), iCnt * sizeof(uint32_t));
            if (eCnt > 0) ifs.read(reinterpret_cast<char*>(bm.edgeLines.data()), eCnt * sizeof(float));
            if (!ifs.good()) return false;
            meshes[i] = std::move(bm);
        }

        outBodies = std::move(subMan.bodies);
        outShapes = std::move(shapes);
        outMeshes = std::move(meshes);
        return true;
    } catch (...) {
        return false;
    }
}

bool loadSwMetaCache(const std::filesystem::path& metaJsonPath, SwExportResult& outMeta) {
    try {
        std::ifstream ifs(metaJsonPath, std::ios::binary);
        if (!ifs) return false;
        nlohmann::json j;
        ifs >> j;
        outMeta = SwExportResult{};
        outMeta.partDefaultMaterial = j.value("partDefaultMaterial", std::string{});
        if (j.contains("bodies") && j["bodies"].is_array()) {
            for (const auto& jb : j["bodies"]) {
                SwBodyMeta m;
                m.name = jb.value("name", std::string{});
                m.material = jb.value("material", std::string{});
                m.volumeMm3 = jb.value("volumeMm3", 0.0);
                if (jb.contains("c") && jb["c"].is_array() && jb["c"].size() >= 3) {
                    m.centroidMm = {jb["c"][0].get<double>(), jb["c"][1].get<double>(), jb["c"][2].get<double>()};
                }
                if (jb.contains("bmin") && jb["bmin"].is_array() && jb["bmin"].size() >= 3) {
                    m.bboxMinMm = {jb["bmin"][0].get<double>(), jb["bmin"][1].get<double>(), jb["bmin"][2].get<double>()};
                }
                if (jb.contains("bmax") && jb["bmax"].is_array() && jb["bmax"].size() >= 3) {
                    m.bboxMaxMm = {jb["bmax"][0].get<double>(), jb["bmax"][1].get<double>(), jb["bmax"][2].get<double>()};
                }
                outMeta.bodies.push_back(std::move(m));
            }
        }
        return true;
    } catch (...) {
        return false;
    }
}

void saveSwMetaCache(const std::filesystem::path& metaJsonPath, const SwExportResult& meta) {
    try {
        std::error_code ec;
        std::filesystem::create_directories(metaJsonPath.parent_path(), ec);
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& m : meta.bodies) {
            arr.push_back({
                {"name", m.name},
                {"material", m.material},
                {"volumeMm3", m.volumeMm3},
                {"c", {m.centroidMm.x, m.centroidMm.y, m.centroidMm.z}},
                {"bmin", {m.bboxMinMm.x, m.bboxMinMm.y, m.bboxMinMm.z}},
                {"bmax", {m.bboxMaxMm.x, m.bboxMaxMm.y, m.bboxMaxMm.z}}
            });
        }
        nlohmann::json j = {
            {"partDefaultMaterial", meta.partDefaultMaterial},
            {"bodies", std::move(arr)}
        };
        std::ofstream ofs(metaJsonPath, std::ios::binary | std::ios::trunc);
        if (ofs) ofs << j.dump();
    } catch (...) {
        // Non-fatal if cache write fails
    }
}

// Matches each OCCT body against SolidWorks COM metadata by name + bounding box proximity
void mergeSolidWorksMetadata(const SwExportResult& swRes, std::vector<BodyRecord>& bodies) {
    if (swRes.bodies.empty()) return;
    std::vector<bool> used(swRes.bodies.size(), false);
    std::vector<bool> matched(bodies.size(), false);

    auto boxCenterOf = [](const BodyRecord& r) -> Vec3 {
        return {
            0.5 * (r.bboxMin.x + r.bboxMax.x),
            0.5 * (r.bboxMin.y + r.bboxMax.y),
            0.5 * (r.bboxMin.z + r.bboxMax.z)
        };
    };
    auto diagOf = [](const Vec3& bmin, const Vec3& bmax) -> double {
        double dx = bmax.x - bmin.x, dy = bmax.y - bmin.y, dz = bmax.z - bmin.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    };

    // Pass 1: exact body name match verified by bounding box center proximity (or unique name)
    for (size_t i = 0; i < bodies.size(); ++i) {
        auto& rec = bodies[i];
        if (rec.name.empty()) continue;
        Vec3 bc = boxCenterOf(rec);
        int bestIdx = -1;
        double bestDist = 1e18;
        int nameCount = 0;
        for (size_t j = 0; j < swRes.bodies.size(); ++j) {
            if (!used[j] && swRes.bodies[j].name == rec.name) nameCount++;
        }
        for (size_t j = 0; j < swRes.bodies.size(); ++j) {
            if (used[j] || swRes.bodies[j].name != rec.name) continue;
            const auto& sw = swRes.bodies[j];
            double d = std::sqrt((bc.x - sw.centroidMm.x) * (bc.x - sw.centroidMm.x) +
                                 (bc.y - sw.centroidMm.y) * (bc.y - sw.centroidMm.y) +
                                 (bc.z - sw.centroidMm.z) * (bc.z - sw.centroidMm.z));
            if (d < bestDist && (d < 25.0 || nameCount == 1)) {
                bestDist = d;
                bestIdx = static_cast<int>(j);
            }
        }
        if (bestIdx >= 0) {
            used[static_cast<size_t>(bestIdx)] = true;
            matched[i] = true;
            const auto& sw = swRes.bodies[static_cast<size_t>(bestIdx)];
            if (!sw.name.empty()) rec.name = sw.name;
            if (!sw.material.empty()) rec.material = sw.material;
            else if (rec.material.empty()) rec.material = swRes.partDefaultMaterial;
        }
    }

    // Pass 2: fallback spatial + bounding-box-diagonal matching for unnamed/renamed STEP bodies
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (matched[i]) continue;
        auto& rec = bodies[i];
        Vec3 bc = boxCenterOf(rec);
        double recDiag = diagOf(rec.bboxMin, rec.bboxMax);
        int bestIdx = -1;
        double bestScore = 1e18;
        for (size_t j = 0; j < swRes.bodies.size(); ++j) {
            if (used[j]) continue;
            const auto& sw = swRes.bodies[j];
            double d = std::sqrt((bc.x - sw.centroidMm.x) * (bc.x - sw.centroidMm.x) +
                                 (bc.y - sw.centroidMm.y) * (bc.y - sw.centroidMm.y) +
                                 (bc.z - sw.centroidMm.z) * (bc.z - sw.centroidMm.z));
            double swDiag = diagOf(sw.bboxMinMm, sw.bboxMaxMm);
            double diagDiff = 0.0;
            if (swDiag > 1e-3 && recDiag > 1e-3) {
                diagDiff = std::abs(recDiag - swDiag) / std::max(recDiag, swDiag);
            }
            double score = d + diagDiff * 40.0;
            if (score < bestScore && d < 8.0 && diagDiff < 0.25) {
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
    return importSourceFiles({sourceFile}, outSession, errorOut, progress);
}

bool CadImporter::importSourceFiles(const std::vector<std::filesystem::path>& sourceFiles,
                                    LoadedSession& outSession,
                                    std::string& errorOut,
                                    const ProgressCallback& progress,
                                    bool bypassSwCache) {
    namespace fs = std::filesystem;
    if (sourceFiles.empty()) {
        errorOut = "No source files selected.";
        return false;
    }

    auto report = [&](const std::string& msg, float p) {
        if (progress) progress(msg, p);
    };

    // Deduplicate identical absolute paths while preserving selection order, and validate all inputs up front
    std::vector<fs::path> uniqueFiles;
    std::unordered_set<std::string> seenAbs;
    for (const auto& rawPath : sourceFiles) {
        if (rawPath.empty()) continue;
        std::error_code ec;
        fs::path absP = fs::absolute(rawPath, ec);
        if (ec) absP = rawPath;
        if (!fs::exists(absP, ec)) {
            errorOut = "Source file not found: " + rawPath.string();
            return false;
        }
        std::string ext = toLowerStr(absP.extension().string());
        if (ext != ".sldprt" && ext != ".sldasm" && ext != ".step" && ext != ".stp") {
            errorOut = "Unsupported file format '" + ext + "' for '" + absP.filename().string() +
                       "'. Supported: .SLDPRT, .SLDASM, .STEP, .STP";
            return false;
        }
        std::string key = normalizePathKey(absP);
        if (seenAbs.insert(key).second) {
            uniqueFiles.push_back(absP);
        }
    }

    if (uniqueFiles.empty()) {
        errorOut = "No valid CAD files to import.";
        return false;
    }

    report("Creating temporary staging session...", 0.04f);
    fs::path sessionDir = SessionManager::createTempSessionDir(uniqueFiles.front());

    struct SourcedSolid {
        std::string name;
        TopoDS_Shape solid;
        size_t fileIdx = 0;
        std::string sourceFilePath;
        std::string sourcePartName;
    };

    const size_t numFiles = uniqueFiles.size();
    std::vector<SwExportResult> perFileSwMeta(numFiles);
    std::vector<SourcedSolid> allSolids;
    std::vector<std::string> absSourceStrings;
    absSourceStrings.reserve(numFiles);

    // Fast path: for a single unchanged file (.STEP/.SLDPRT/.SLDASM), restore binary prototypes + meshes directly!
    if (numFiles == 1 && !bypassSwCache) {
        fs::path cacheDir = computeSwCacheDir(uniqueFiles.front());
        std::vector<BodyRecord> cBodies;
        std::vector<TopoDS_Shape> cShapes;
        std::vector<BodyMesh> cMeshes;
        if (loadFastFileCache(cacheDir, uniqueFiles.front(), cBodies, cShapes, cMeshes)) {
            LoadedSession cached;
            cached.manifest.sourceFilePaths = {pathToUtf8(uniqueFiles.front())};
            cached.manifest.sourceFilePath = pathToUtf8(uniqueFiles.front());
            cached.manifest.sourcePartName = pathToUtf8(uniqueFiles.front().stem());
            cached.manifest.sessionDir = pathToUtf8(sessionDir);
            cached.manifest.sessionId = pathToUtf8(sessionDir.filename());
            cached.manifest.createdAt = SessionManager::currentIsoTimestamp();
            cached.manifest.allVerified = false;
            cached.manifest.bodies = std::move(cBodies);
            cached.shapes = std::move(cShapes);
            cached.meshes = std::move(cMeshes);
            SessionManager::saveManifest(cached.manifest, errorOut);
            report("Loaded from fast cache!", 1.0f);
            outSession = std::move(cached);
            return true;
        }
    }

    for (size_t fIdx = 0; fIdx < numFiles; ++fIdx) {
        const fs::path& srcFile = uniqueFiles[fIdx];
        const std::string srcAbsStr = pathToUtf8(srcFile);
        const std::string srcPartName = pathToUtf8(srcFile.stem());
        const std::string srcFileNameUtf8 = pathToUtf8(srcFile.filename());
        absSourceStrings.push_back(srcAbsStr);

        const float pStart = 0.06f + 0.34f * (static_cast<float>(fIdx) / static_cast<float>(numFiles));
        const float pMid   = 0.06f + 0.34f * ((static_cast<float>(fIdx) + 0.65f) / static_cast<float>(numFiles));
        const std::string stepFilename = (numFiles == 1)
                                             ? "source_export.step"
                                             : ("source_export_" + std::to_string(fIdx) + ".step");
        fs::path stagedStep = sessionDir / stepFilename;
        fs::path stepToRead;
        std::string ext = toLowerStr(pathToUtf8(srcFile.extension()));

        if (ext == ".sldprt" || ext == ".sldasm") {
            const bool allowCache = !bypassSwCache;
            fs::path cacheDir = computeSwCacheDir(srcFile);
            fs::path cachedStep = cacheDir / "source.step";
            fs::path cachedMeta = cacheDir / "sw_meta.json";
            std::error_code ec;
            if (allowCache && fs::exists(cachedStep, ec) && fs::exists(cachedMeta, ec) &&
                loadSwMetaCache(cachedMeta, perFileSwMeta[fIdx]) &&
                fs::copy_file(cachedStep, stagedStep, fs::copy_options::overwrite_existing, ec)) {
                report("Using cached SolidWorks STEP (" + srcFileNameUtf8 + ")...", pStart);
                stepToRead = stagedStep;
            } else {
                report("Reading SolidWorks COM (" + srcFileNameUtf8 + ")...", pStart);
                std::string swErr;
                if (!SolidWorksBridge::exportPartToStep(srcFile, stagedStep, perFileSwMeta[fIdx], swErr)) {
                    errorOut = "Failed importing '" + srcFileNameUtf8 + "': " + swErr;
                    return false;
                }
                saveSwMetaCache(cachedMeta, perFileSwMeta[fIdx]);
                fs::create_directories(cacheDir, ec);
                fs::copy_file(stagedStep, cachedStep, fs::copy_options::overwrite_existing, ec);
                stepToRead = stagedStep;
            }
        } else {
            std::error_code ec;
            // Always read from ASCII-safe stagedStep so CJK STEP paths work cleanly in OCCT on Windows
            fs::copy_file(srcFile, stagedStep, fs::copy_options::overwrite_existing, ec);
            stepToRead = stagedStep;
        }

        report("Reading B-Rep solids (" + srcFileNameUtf8 + ")...", pMid);
        std::vector<NamedSolid> fileSolids;
        std::string stepErr;
        if (!readStepSolids(stepToRead, fileSolids, stepErr)) {
            errorOut = "Failed reading '" + srcFileNameUtf8 + "': " + stepErr;
            return false;
        }
        for (auto& ns : fileSolids) {
            allSolids.push_back({std::move(ns.name), std::move(ns.solid), fIdx, srcAbsStr, srcPartName});
        }
    }

    if (allSolids.empty()) {
        errorOut = "No solid bodies found in selected file(s).";
        return false;
    }

    LoadedSession session;
    session.manifest.sourceFilePaths = absSourceStrings;
    session.manifest.sourceFilePath = absSourceStrings.front();
    session.manifest.sourcePartName = (numFiles == 1)
                                          ? uniqueFiles.front().stem().string()
                                          : (std::to_string(numFiles) + " files");
    session.manifest.sessionDir = sessionDir.string();
    session.manifest.sessionId = sessionDir.filename().string();
    session.manifest.createdAt = SessionManager::currentIsoTimestamp();
    session.manifest.allVerified = false;

    const size_t total = allSolids.size();
    session.manifest.bodies.resize(total);
    session.shapes.resize(total);
    session.meshes.resize(total);

    // Group solids sharing the same underlying TopoDS_TShape prototype so assemblies
    // classify & tessellate each unique geometry ONCE instead of N duplicated instances!
    struct ProtoEntry {
        TopoDS_Shape unlocatedShape;
        BodyRecord protoRec;
        BodyMesh protoMesh;
    };
    std::unordered_map<const void*, size_t> tshapeToProto;
    std::vector<size_t> solidProtoIdx(total, 0);
    std::vector<ProtoEntry> protos;
    protos.reserve(std::min<size_t>(total, 64));
    for (size_t i = 0; i < total; ++i) {
        const void* key = allSolids[i].solid.TShape().get();
        auto it = tshapeToProto.find(key);
        if (it == tshapeToProto.end()) {
            size_t pidx = protos.size();
            tshapeToProto[key] = pidx;
            ProtoEntry pe;
            pe.unlocatedShape = allSolids[i].solid.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD);
            protos.push_back(std::move(pe));
            solidProtoIdx[i] = pidx;
        } else {
            solidProtoIdx[i] = it->second;
        }
    }

    const size_t numProtos = protos.size();
    report("Classifying & meshing " + std::to_string(numProtos) + " unique shape(s) (" +
               std::to_string(total) + " bodies)...", 0.42f);
    {
        unsigned int hw = std::thread::hardware_concurrency();
        size_t numThreads = std::clamp<size_t>(hw > 0 ? hw : 4, 1, std::min<size_t>(16, std::max<size_t>(1, numProtos)));
        std::atomic<size_t> nextProto{0};
        std::atomic<size_t> doneProto{0};
        std::mutex progMtx;

        auto protoWorker = [&]() {
            while (true) {
                size_t p = nextProto.fetch_add(1);
                if (p >= numProtos) break;
                // Tessellate FIRST so classifyBody reuses triangulation for fast OBB!
                protos[p].protoMesh = BodyClassifier::tessellateShape(protos[p].unlocatedShape, 0);
                BodyClassifier::classifyBody(protos[p].unlocatedShape, protos[p].protoRec);

                size_t done = doneProto.fetch_add(1) + 1;
                if (progress && ((done % 2 == 0) || done == numProtos)) {
                    std::lock_guard<std::mutex> lk(progMtx);
                    float pr = 0.42f + 0.28f * (static_cast<float>(done) / static_cast<float>(std::max<size_t>(1, numProtos)));
                    report("Processed " + std::to_string(done) + " / " + std::to_string(numProtos) + " unique shapes...", pr);
                }
            }
        };

        if (numThreads <= 1) {
            protoWorker();
        } else {
            std::vector<std::thread> pool;
            pool.reserve(numThreads);
            for (size_t t = 0; t < numThreads; ++t) pool.emplace_back(protoWorker);
            for (auto& th : pool) th.join();
        }
    }

    report("Placing " + std::to_string(total) + " bodies in assembly coordinates...", 0.71f);
    {
        unsigned int hw = std::thread::hardware_concurrency();
        size_t numThreads = std::clamp<size_t>(hw > 0 ? hw : 4, 1, std::min<size_t>(16, std::max<size_t>(1, total)));
        std::atomic<size_t> nextIdx{0};

        auto instWorker = [&]() {
            while (true) {
                size_t i = nextIdx.fetch_add(1);
                if (i >= total) break;

                const auto& proto = protos[solidProtoIdx[i]];
                const TopoDS_Shape& instShape = allSolids[i].solid;
                const gp_Trsf trsf = instShape.Location().Transformation();

                BodyRecord rec;
                rec.id = static_cast<int>(i + 1);
                rec.name = allSolids[i].name.empty()
                               ? ("Body_" + std::to_string(rec.id))
                               : allSolids[i].name;
                rec.sourceFilePath = allSolids[i].sourceFilePath;
                rec.sourcePartName = allSolids[i].sourcePartName;

                BodyMesh mesh;
                Vec3 tightMin{}, tightMax{};
                cloneMeshWithTransform(proto.protoMesh, rec.id, trsf, mesh, tightMin, tightMax);

                if (trsf.IsNegative() && proto.protoRec.verifiedCategory == BodyCategory::Board) {
                    BodyClassifier::classifyBody(instShape, rec);
                } else {
                    cloneBodyRecordWithTransform(proto.protoRec, trsf, rec);
                    if (!mesh.vertices.empty()) {
                        rec.bboxMin = tightMin;
                        rec.bboxMax = tightMax;
                    }
                }

                std::ostringstream fname;
                fname << "body_" << std::setw(3) << std::setfill('0') << rec.id
                      << "_" << SessionManager::makeSafeFilename(rec.name) << ".step";
                rec.stepFile = (fs::path("bodies") / fname.str()).generic_string();

                session.manifest.bodies[i] = std::move(rec);
                session.shapes[i] = instShape;
                session.meshes[i] = std::move(mesh);
            }
        };

        if (numThreads <= 1 || total < 8) {
            instWorker();
        } else {
            std::vector<std::thread> pool;
            pool.reserve(numThreads);
            for (size_t t = 0; t < numThreads; ++t) pool.emplace_back(instWorker);
            for (auto& th : pool) th.join();
        }
    }

    // Group body indices by source file so SW metadata merge and contact detection stay isolated per file
    std::vector<std::vector<size_t>> fileBodyIndices(numFiles);
    for (size_t i = 0; i < total; ++i) {
        fileBodyIndices[allSolids[i].fileIdx].push_back(i);
    }

    for (size_t fIdx = 0; fIdx < numFiles; ++fIdx) {
        if (perFileSwMeta[fIdx].bodies.empty() || fileBodyIndices[fIdx].empty()) continue;
        std::vector<BodyRecord> subBodies;
        subBodies.reserve(fileBodyIndices[fIdx].size());
        for (size_t idx : fileBodyIndices[fIdx]) {
            subBodies.push_back(session.manifest.bodies[idx]);
        }
        mergeSolidWorksMetadata(perFileSwMeta[fIdx], subBodies);
        for (size_t k = 0; k < fileBodyIndices[fIdx].size(); ++k) {
            size_t idx = fileBodyIndices[fIdx][k];
            session.manifest.bodies[idx].name = std::move(subBodies[k].name);
            session.manifest.bodies[idx].material = std::move(subBodies[k].material);
        }
    }

    report("Detecting board contacts & coaxial bolt holes...", 0.80f);
    if (numFiles == 1) {
        ContactDetector::detectBoardContacts(session.shapes, session.manifest.bodies);
    } else {
        for (size_t fIdx = 0; fIdx < numFiles; ++fIdx) {
            const auto& idxs = fileBodyIndices[fIdx];
            if (idxs.empty()) continue;
            std::vector<TopoDS_Shape> subShapes;
            std::vector<BodyRecord> subBodies;
            subShapes.reserve(idxs.size());
            subBodies.reserve(idxs.size());
            for (size_t idx : idxs) {
                subShapes.push_back(session.shapes[idx]);
                subBodies.push_back(session.manifest.bodies[idx]);
            }
            ContactDetector::detectBoardContacts(subShapes, subBodies);
            for (size_t k = 0; k < idxs.size(); ++k) {
                session.manifest.bodies[idxs[k]].boardInfo = std::move(subBodies[k].boardInfo);
            }
        }
    }

    report("Saving temporary session manifest...", 0.94f);
    if (!SessionManager::saveManifest(session.manifest, errorOut)) {
        return false;
    }

    // Save fast binary cache for single-file imports so subsequent loads finish in < 0.3s
    if (numFiles == 1 && !protos.empty()) {
        std::vector<TopoDS_Shape> unlocProtos;
        unlocProtos.reserve(protos.size());
        for (const auto& pe : protos) unlocProtos.push_back(pe.unlocatedShape);
        fs::path cacheDir = computeSwCacheDir(uniqueFiles.front());
        saveFastFileCache(cacheDir, uniqueFiles.front(), unlocProtos, solidProtoIdx,
                          session.manifest.bodies, session.shapes, session.meshes);
    }

    report("Import complete!", 1.0f);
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
    bool allPerBodyExist = (total > 0);
    std::error_code ec;
    for (size_t i = 0; i < total; ++i) {
        if (!fs::exists(base / session.manifest.bodies[i].stepFile, ec)) {
            allPerBodyExist = false;
            break;
        }
    }

    fs::path masterStep = base / "source_export.step";
    if (!allPerBodyExist && fs::exists(masterStep, ec)) {
        report("Reading cached assembly STEP...", 0.30f);
        std::vector<NamedSolid> namedSolids;
        std::string stepErr;
        if (readStepSolids(masterStep, namedSolids, stepErr)) {
            size_t cnt = std::min(total, namedSolids.size());
            for (size_t i = 0; i < cnt; ++i) {
                session.shapes[i] = namedSolids[i].solid;
                BodyClassifier::classifyFabricationKind(session.shapes[i], session.manifest.bodies[i]);
            }
        }
    } else if (!allPerBodyExist && fs::exists(base / "source_export_0.step", ec)) {
        report("Reading multi-file cached STEPs...", 0.30f);
        std::vector<NamedSolid> namedSolids;
        for (size_t fIdx = 0; ; ++fIdx) {
            fs::path partStep = base / ("source_export_" + std::to_string(fIdx) + ".step");
            if (!fs::exists(partStep, ec)) break;
            std::vector<NamedSolid> fileSolids;
            std::string stepErr;
            if (readStepSolids(partStep, fileSolids, stepErr)) {
                for (auto& ns : fileSolids) {
                    namedSolids.push_back(std::move(ns));
                }
            }
        }
        size_t cnt = std::min(total, namedSolids.size());
        for (size_t i = 0; i < cnt; ++i) {
            session.shapes[i] = namedSolids[i].solid;
            BodyClassifier::classifyFabricationKind(session.shapes[i], session.manifest.bodies[i]);
        }
    } else {
        for (size_t i = 0; i < total; ++i) {
            float p = 0.15f + 0.45f * (static_cast<float>(i) / static_cast<float>(std::max<size_t>(1, total)));
            report("Reading body STEP " + std::to_string(i + 1) + " / " + std::to_string(total) + "...", p);

            fs::path stepPath = base / session.manifest.bodies[i].stepFile;
            if (!fs::exists(stepPath, ec)) continue;

            STEPControl_Reader reader;
            if (reader.ReadFile(stepPath.string().c_str()) == IFSelect_RetDone) {
                reader.TransferRoots();
                session.shapes[i] = reader.OneShape();
                BodyClassifier::classifyFabricationKind(session.shapes[i], session.manifest.bodies[i]);
            }
        }
    }

    report("Tessellating body meshes in parallel...", 0.65f);
    {
        unsigned int hw = std::thread::hardware_concurrency();
        size_t numThreads = std::clamp<size_t>(hw > 0 ? hw : 4, 1, std::min<size_t>(16, std::max<size_t>(1, total)));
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

void CadImporter::mergeImportedSession(LoadedSession& base,
                                         LoadedSession&& incoming,
                                         const std::vector<std::string>& replaceSourcePaths) {
    namespace fs = std::filesystem;

    std::unordered_set<std::string> replaceKeys;
    for (const auto& rp : replaceSourcePaths) {
        if (!rp.empty()) replaceKeys.insert(normalizePathKey(rp));
    }

    if (!replaceKeys.empty()) {
        std::vector<std::string> keptFiles;
        keptFiles.reserve(base.manifest.sourceFilePaths.size());
        for (const auto& sp : base.manifest.sourceFilePaths) {
            if (replaceKeys.find(normalizePathKey(sp)) == replaceKeys.end()) {
                keptFiles.push_back(sp);
            }
        }
        base.manifest.sourceFilePaths = std::move(keptFiles);

        std::vector<BodyRecord> keptBodies;
        std::vector<TopoDS_Shape> keptShapes;
        std::vector<BodyMesh> keptMeshes;
        const size_t n = base.manifest.bodies.size();
        keptBodies.reserve(n);
        keptShapes.reserve(n);
        keptMeshes.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            std::string bSrc = base.manifest.bodies[i].sourceFilePath.empty()
                                   ? base.manifest.sourceFilePath
                                   : base.manifest.bodies[i].sourceFilePath;
            if (replaceKeys.find(normalizePathKey(bSrc)) != replaceKeys.end()) {
                continue;
            }
            keptBodies.push_back(std::move(base.manifest.bodies[i]));
            if (i < base.shapes.size()) keptShapes.push_back(std::move(base.shapes[i]));
            if (i < base.meshes.size()) keptMeshes.push_back(std::move(base.meshes[i]));
        }
        base.manifest.bodies = std::move(keptBodies);
        base.shapes = std::move(keptShapes);
        base.meshes = std::move(keptMeshes);
    }

    int nextId = 1;
    for (const auto& b : base.manifest.bodies) {
        if (b.id >= nextId) nextId = b.id + 1;
    }

    std::unordered_map<int, int> oldToNewId;
    oldToNewId.reserve(incoming.manifest.bodies.size());
    for (auto& rec : incoming.manifest.bodies) {
        int newId = nextId++;
        oldToNewId[rec.id] = newId;
        rec.id = newId;
    }

    for (size_t i = 0; i < incoming.manifest.bodies.size(); ++i) {
        auto& rec = incoming.manifest.bodies[i];
        if (i < incoming.meshes.size()) {
            incoming.meshes[i].bodyId = rec.id;
        }
        if (rec.boardInfo.has_value()) {
            for (auto& c : rec.boardInfo->contacts) {
                auto it = oldToNewId.find(c.otherBodyId);
                if (it != oldToNewId.end()) {
                    c.otherBodyId = it->second;
                }
            }
        }
        std::ostringstream fname;
        fname << "body_" << std::setw(3) << std::setfill('0') << rec.id
              << "_" << SessionManager::makeSafeFilename(rec.name) << ".step";
        rec.stepFile = (fs::path("bodies") / fname.str()).generic_string();
    }

    for (size_t i = 0; i < incoming.manifest.bodies.size(); ++i) {
        base.manifest.bodies.push_back(std::move(incoming.manifest.bodies[i]));
        if (i < incoming.shapes.size()) base.shapes.push_back(std::move(incoming.shapes[i]));
        if (i < incoming.meshes.size()) base.meshes.push_back(std::move(incoming.meshes[i]));
    }

    std::unordered_set<std::string> existingFileKeys;
    for (const auto& sp : base.manifest.sourceFilePaths) {
        existingFileKeys.insert(normalizePathKey(sp));
    }
    for (const auto& sp : incoming.manifest.sourceFilePaths) {
        if (existingFileKeys.insert(normalizePathKey(sp)).second) {
            base.manifest.sourceFilePaths.push_back(sp);
        }
    }

    if (base.manifest.sessionDir.empty()) {
        base.manifest.sessionDir = incoming.manifest.sessionDir;
        base.manifest.sessionId = incoming.manifest.sessionId;
        base.manifest.createdAt = incoming.manifest.createdAt;
    }

    if (!base.manifest.sourceFilePaths.empty()) {
        base.manifest.sourceFilePath = base.manifest.sourceFilePaths.front();
        base.manifest.sourcePartName = (base.manifest.sourceFilePaths.size() == 1)
                                           ? fs::path(base.manifest.sourceFilePaths.front()).stem().string()
                                           : (std::to_string(base.manifest.sourceFilePaths.size()) + " files");
    } else {
        base.manifest.sourceFilePath.clear();
        base.manifest.sourcePartName.clear();
    }
    base.manifest.allVerified = false;

    if (!base.manifest.sessionDir.empty() && !base.manifest.sourceFilePaths.empty()) {
        std::string ignoreErr;
        SessionManager::saveManifest(base.manifest, ignoreErr);
    }
}

void CadImporter::removeSourceFileFromSession(LoadedSession& session,
                                              const std::string& sourceFilePath) {
    namespace fs = std::filesystem;
    const std::string targetKey = normalizePathKey(sourceFilePath);

    std::vector<std::string> keptFiles;
    keptFiles.reserve(session.manifest.sourceFilePaths.size());
    for (const auto& sp : session.manifest.sourceFilePaths) {
        if (normalizePathKey(sp) != targetKey) {
            keptFiles.push_back(sp);
        }
    }
    session.manifest.sourceFilePaths = std::move(keptFiles);

    std::vector<BodyRecord> keptBodies;
    std::vector<TopoDS_Shape> keptShapes;
    std::vector<BodyMesh> keptMeshes;
    const size_t n = session.manifest.bodies.size();
    keptBodies.reserve(n);
    keptShapes.reserve(n);
    keptMeshes.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        std::string bSrc = session.manifest.bodies[i].sourceFilePath.empty()
                               ? session.manifest.sourceFilePath
                               : session.manifest.bodies[i].sourceFilePath;
        if (normalizePathKey(bSrc) == targetKey) continue;
        keptBodies.push_back(std::move(session.manifest.bodies[i]));
        if (i < session.shapes.size()) keptShapes.push_back(std::move(session.shapes[i]));
        if (i < session.meshes.size()) keptMeshes.push_back(std::move(session.meshes[i]));
    }
    session.manifest.bodies = std::move(keptBodies);
    session.shapes = std::move(keptShapes);
    session.meshes = std::move(keptMeshes);

    if (!session.manifest.sourceFilePaths.empty()) {
        session.manifest.sourceFilePath = session.manifest.sourceFilePaths.front();
        session.manifest.sourcePartName = (session.manifest.sourceFilePaths.size() == 1)
                                              ? fs::path(session.manifest.sourceFilePaths.front()).stem().string()
                                              : (std::to_string(session.manifest.sourceFilePaths.size()) + " files");
        if (!session.manifest.sessionDir.empty()) {
            std::string ignoreErr;
            SessionManager::saveManifest(session.manifest, ignoreErr);
        }
    } else {
        session.manifest.sourceFilePath.clear();
        session.manifest.sourcePartName.clear();
    }
}

void CadImporter::ensurePerBodyStepsStaged(const LoadedSession& session) {
    namespace fs = std::filesystem;
    fs::path base(session.manifest.sessionDir);
    if (base.empty()) return;
    std::error_code ec;
    fs::create_directories(base / "bodies", ec);
    const size_t n = std::min(session.manifest.bodies.size(), session.shapes.size());
    for (size_t i = 0; i < n; ++i) {
        if (session.shapes[i].IsNull() || session.manifest.bodies[i].stepFile.empty()) continue;
        fs::path outPath = base / session.manifest.bodies[i].stepFile;
        if (!fs::exists(outPath, ec)) {
            writeSingleBodyStep(session.shapes[i], outPath);
        }
    }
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
        if (!session.shapes[i].IsNull()) {
            BodyClassifier::classifyFabricationKind(session.shapes[i], rec);
        }
    }
    if (session.manifest.sourceFilePaths.size() <= 1) {
        ContactDetector::detectBoardContacts(session.shapes, session.manifest.bodies);
    } else {
        std::unordered_map<std::string, std::vector<size_t>> byFile;
        std::vector<std::string> fileOrder;
        const size_t n = std::min(session.manifest.bodies.size(), session.shapes.size());
        for (size_t i = 0; i < n; ++i) {
            std::string key = session.manifest.bodies[i].sourceFilePath.empty()
                                  ? session.manifest.sourceFilePath
                                  : session.manifest.bodies[i].sourceFilePath;
            if (byFile.find(key) == byFile.end()) fileOrder.push_back(key);
            byFile[key].push_back(i);
        }
        for (const auto& key : fileOrder) {
            const auto& idxs = byFile[key];
            std::vector<TopoDS_Shape> subShapes;
            std::vector<BodyRecord> subBodies;
            subShapes.reserve(idxs.size());
            subBodies.reserve(idxs.size());
            for (size_t idx : idxs) {
                subShapes.push_back(session.shapes[idx]);
                subBodies.push_back(session.manifest.bodies[idx]);
            }
            ContactDetector::detectBoardContacts(subShapes, subBodies);
            for (size_t k = 0; k < idxs.size(); ++k) {
                session.manifest.bodies[idxs[k]].boardInfo = std::move(subBodies[k].boardInfo);
            }
        }
    }
}

} // namespace bto
