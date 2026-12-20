#include "core/SessionManager.hpp"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <sstream>

namespace bto {

using json = nlohmann::json;

namespace {

json toJson(const Vec2& v) { return json::array({v.x, v.y}); }
json toJson(const Vec3& v) { return json::array({v.x, v.y, v.z}); }

Vec2 vec2FromJson(const json& j) {
    if (!j.is_array() || j.size() < 2) return {};
    return {j[0].get<double>(), j[1].get<double>()};
}

Vec3 vec3FromJson(const json& j) {
    if (!j.is_array() || j.size() < 3) return {};
    return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

json holeToJson(const HoleFeature& h) {
    return {
        {"id", h.id},
        {"center3d", toJson(h.center3d)},
        {"axis3d", toJson(h.axis3d)},
        {"center2d", toJson(h.center2d)},
        {"radiusMm", h.radiusMm},
        {"isThrough", h.isThrough},
        {"touchingBodyId", h.touchingBodyId},
        {"touchingBodyName", h.touchingBodyName},
        {"keepIn", h.keepIn},
        {"keepInWallMm", h.keepInWallMm}
    };
}

HoleFeature holeFromJson(const json& j) {
    HoleFeature h;
    h.id = j.value("id", 0);
    if (j.contains("center3d")) h.center3d = vec3FromJson(j["center3d"]);
    if (j.contains("axis3d"))   h.axis3d   = vec3FromJson(j["axis3d"]);
    if (j.contains("center2d")) h.center2d = vec2FromJson(j["center2d"]);
    h.radiusMm = j.value("radiusMm", 0.0);
    h.isThrough = j.value("isThrough", true);
    h.touchingBodyId = j.value("touchingBodyId", -1);
    h.touchingBodyName = j.value("touchingBodyName", std::string{});
    h.keepIn = j.value("keepIn", true);
    h.keepInWallMm = j.value("keepInWallMm", 3.0);
    return h;
}

json contactToJson(const ContactInterface& c) {
    return {
        {"otherBodyId", c.otherBodyId},
        {"otherBodyName", c.otherBodyName},
        {"otherCategory", categoryToString(c.otherCategory)},
        {"contactType", c.contactType},
        {"minDistanceMm", c.minDistanceMm},
        {"alignedHoleIds", c.alignedHoleIds}
    };
}

ContactInterface contactFromJson(const json& j) {
    ContactInterface c;
    c.otherBodyId = j.value("otherBodyId", -1);
    c.otherBodyName = j.value("otherBodyName", std::string{});
    c.otherCategory = categoryFromString(j.value("otherCategory", std::string{"other"}));
    c.contactType = j.value("contactType", std::string{});
    c.minDistanceMm = j.value("minDistanceMm", 0.0);
    if (j.contains("alignedHoleIds") && j["alignedHoleIds"].is_array()) {
        c.alignedHoleIds = j["alignedHoleIds"].get<std::vector<int>>();
    }
    return c;
}

json boardInfoToJson(const BoardGeometryInfo& b) {
    json outer = json::array();
    for (const auto& p : b.outerContour2d) outer.push_back(toJson(p));
    json inners = json::array();
    for (const auto& loop : b.innerLoops2d) {
        json arr = json::array();
        for (const auto& p : loop) arr.push_back(toJson(p));
        inners.push_back(std::move(arr));
    }
    json holes = json::array();
    for (const auto& h : b.holes) holes.push_back(holeToJson(h));
    json contacts = json::array();
    for (const auto& c : b.contacts) contacts.push_back(contactToJson(c));

    return {
        {"thicknessMm", b.thicknessMm},
        {"planeOrigin", toJson(b.planeOrigin)},
        {"planeNormal", toJson(b.planeNormal)},
        {"axisU", toJson(b.axisU)},
        {"axisV", toJson(b.axisV)},
        {"widthMm", b.widthMm},
        {"heightMm", b.heightMm},
        {"planarAreaMm2", b.planarAreaMm2},
        {"outerContour2d", outer},
        {"innerLoops2d", inners},
        {"holes", holes},
        {"contacts", contacts}
    };
}

BoardGeometryInfo boardInfoFromJson(const json& j) {
    BoardGeometryInfo b;
    b.thicknessMm = j.value("thicknessMm", 0.0);
    if (j.contains("planeOrigin")) b.planeOrigin = vec3FromJson(j["planeOrigin"]);
    if (j.contains("planeNormal")) b.planeNormal = vec3FromJson(j["planeNormal"]);
    if (j.contains("axisU"))       b.axisU       = vec3FromJson(j["axisU"]);
    if (j.contains("axisV"))       b.axisV       = vec3FromJson(j["axisV"]);
    b.widthMm = j.value("widthMm", 0.0);
    b.heightMm = j.value("heightMm", 0.0);
    b.planarAreaMm2 = j.value("planarAreaMm2", 0.0);
    if (j.contains("outerContour2d") && j["outerContour2d"].is_array()) {
        for (const auto& p : j["outerContour2d"]) b.outerContour2d.push_back(vec2FromJson(p));
    }
    if (j.contains("innerLoops2d") && j["innerLoops2d"].is_array()) {
        for (const auto& loop : j["innerLoops2d"]) {
            std::vector<Vec2> pts;
            for (const auto& p : loop) pts.push_back(vec2FromJson(p));
            b.innerLoops2d.push_back(std::move(pts));
        }
    }
    if (j.contains("holes") && j["holes"].is_array()) {
        for (const auto& h : j["holes"]) b.holes.push_back(holeFromJson(h));
    }
    if (j.contains("contacts") && j["contacts"].is_array()) {
        for (const auto& c : j["contacts"]) b.contacts.push_back(contactFromJson(c));
    }
    return b;
}

json tubeInfoToJson(const TubeGeometryInfo& t) {
    return {
        {"axisDir", toJson(t.axisDir)},
        {"center", toJson(t.center)},
        {"lengthMm", t.lengthMm},
        {"widthMm", t.widthMm},
        {"heightMm", t.heightMm},
        {"wallThicknessMm", t.wallThicknessMm},
        {"isRound", t.isRound}
    };
}

TubeGeometryInfo tubeInfoFromJson(const json& j) {
    TubeGeometryInfo t;
    if (j.contains("axisDir")) t.axisDir = vec3FromJson(j["axisDir"]);
    if (j.contains("center"))  t.center  = vec3FromJson(j["center"]);
    t.lengthMm = j.value("lengthMm", 0.0);
    t.widthMm = j.value("widthMm", 0.0);
    t.heightMm = j.value("heightMm", 0.0);
    t.wallThicknessMm = j.value("wallThicknessMm", 0.0);
    t.isRound = j.value("isRound", false);
    return t;
}

json shaftInfoToJson(const ShaftGeometryInfo& s) {
    return {
        {"axisDir", toJson(s.axisDir)},
        {"center", toJson(s.center)},
        {"lengthMm", s.lengthMm},
        {"outerDiameterMm", s.outerDiameterMm},
        {"innerDiameterMm", s.innerDiameterMm}
    };
}

ShaftGeometryInfo shaftInfoFromJson(const json& j) {
    ShaftGeometryInfo s;
    if (j.contains("axisDir")) s.axisDir = vec3FromJson(j["axisDir"]);
    if (j.contains("center"))  s.center  = vec3FromJson(j["center"]);
    s.lengthMm = j.value("lengthMm", 0.0);
    s.outerDiameterMm = j.value("outerDiameterMm", 0.0);
    s.innerDiameterMm = j.value("innerDiameterMm", 0.0);
    return s;
}

} // namespace

std::string SessionManager::makeSafeFilename(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (unsigned char c : raw) {
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
            (c >= '0' && c <= '9') || c == '-' || c == '_') {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('_');
        }
    }
    if (out.empty()) out = "body";
    return out;
}

std::string SessionManager::currentIsoTimestamp() {
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tmBuf{};
#ifdef _WIN32
    localtime_s(&tmBuf, &tt);
#else
    localtime_r(&tt, &tmBuf);
#endif
    std::ostringstream oss;
    oss << std::put_time(&tmBuf, "%Y-%m-%dT%H:%M:%S");
    return oss.str();
}

std::filesystem::path SessionManager::createTempSessionDir(const std::filesystem::path& sourceFile) {
    namespace fs = std::filesystem;
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tmBuf{};
#ifdef _WIN32
    localtime_s(&tmBuf, &tt);
#else
    localtime_r(&tt, &tmBuf);
#endif
    std::ostringstream stamp;
    stamp << std::put_time(&tmBuf, "%Y%m%d_%H%M%S");

    std::string partStem = makeSafeFilename(sourceFile.stem().string());
    fs::path root = fs::temp_directory_path() / "MechKit_Sessions" / (partStem + "_" + stamp.str());
    fs::create_directories(root / "bodies");
    return root;
}

bool SessionManager::saveManifest(const SessionManifest& manifest, std::string& errorOut) {
    namespace fs = std::filesystem;
    try {
        fs::path dir(manifest.sessionDir);
        fs::create_directories(dir);

        json j;
        j["schemaVersion"] = manifest.schemaVersion;
        j["sessionId"] = manifest.sessionId;
        j["sourceFilePath"] = manifest.sourceFilePath;
        j["sourceFilePaths"] = manifest.sourceFilePaths;
        j["sourcePartName"] = manifest.sourcePartName;
        j["sessionDir"] = manifest.sessionDir;
        j["createdAt"] = manifest.createdAt;
        j["allVerified"] = manifest.allVerified;

        json bodiesArr = json::array();
        for (const auto& b : manifest.bodies) {
            json jb;
            jb["id"] = b.id;
            jb["name"] = b.name;
            jb["material"] = b.material;
            jb["stepFile"] = b.stepFile;
            jb["sourceFilePath"] = b.sourceFilePath;
            jb["sourcePartName"] = b.sourcePartName;
            jb["predictedCategory"] = categoryToString(b.predictedCategory);
            jb["confidence"] = b.confidence;
            jb["classificationReason"] = b.classificationReason;
            jb["verifiedCategory"] = categoryToString(b.verifiedCategory);
            jb["userVerified"] = b.userVerified;
            jb["optimizeTarget"] = b.optimizeTarget;
            jb["volumeMm3"] = b.volumeMm3;
            jb["surfaceAreaMm2"] = b.surfaceAreaMm2;
            jb["bboxMin"] = toJson(b.bboxMin);
            jb["bboxMax"] = toJson(b.bboxMax);
            jb["centroid"] = toJson(b.centroid);
            jb["obbExtents"] = b.obbExtents;

            if (b.boardInfo) jb["boardInfo"] = boardInfoToJson(*b.boardInfo);
            if (b.tubeInfo)  jb["tubeInfo"]  = tubeInfoToJson(*b.tubeInfo);
            if (b.shaftInfo) jb["shaftInfo"] = shaftInfoToJson(*b.shaftInfo);

            bodiesArr.push_back(std::move(jb));
        }
        j["bodies"] = std::move(bodiesArr);

        fs::path outPath = dir / "manifest.json";
        std::ofstream ofs(outPath, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            errorOut = "Failed to open manifest for writing: " + outPath.string();
            return false;
        }
        ofs << j.dump(2);
        return true;
    } catch (const std::exception& e) {
        errorOut = std::string("Exception saving manifest: ") + e.what();
        return false;
    }
}

bool SessionManager::loadManifest(const std::filesystem::path& path,
                                  SessionManifest& manifestOut,
                                  std::string& errorOut) {
    namespace fs = std::filesystem;
    try {
        fs::path manifestPath = fs::is_directory(path) ? (path / "manifest.json") : path;
        std::ifstream ifs(manifestPath, std::ios::binary);
        if (!ifs) {
            errorOut = "Could not open manifest file: " + manifestPath.string();
            return false;
        }
        json j;
        ifs >> j;

        SessionManifest m;
        m.schemaVersion = j.value("schemaVersion", 1);
        m.sessionId = j.value("sessionId", std::string{});
        m.sourceFilePath = j.value("sourceFilePath", std::string{});
        if (j.contains("sourceFilePaths") && j["sourceFilePaths"].is_array()) {
            for (const auto& sp : j["sourceFilePaths"]) {
                if (sp.is_string()) m.sourceFilePaths.push_back(sp.get<std::string>());
            }
        }
        if (m.sourceFilePaths.empty() && !m.sourceFilePath.empty()) {
            m.sourceFilePaths.push_back(m.sourceFilePath);
        }
        m.sourcePartName = j.value("sourcePartName", std::string{});
        m.sessionDir = manifestPath.parent_path().string();
        m.createdAt = j.value("createdAt", std::string{});
        m.allVerified = j.value("allVerified", false);

        if (j.contains("bodies") && j["bodies"].is_array()) {
            for (const auto& jb : j["bodies"]) {
                BodyRecord b;
                b.id = jb.value("id", 0);
                b.name = jb.value("name", std::string{});
                b.material = jb.value("material", std::string{});
                b.stepFile = jb.value("stepFile", std::string{});
                b.sourceFilePath = jb.value("sourceFilePath", m.sourceFilePath);
                b.sourcePartName = jb.value("sourcePartName", m.sourcePartName);
                b.predictedCategory = categoryFromString(jb.value("predictedCategory", std::string{"other"}));
                b.confidence = jb.value("confidence", 0.0);
                b.classificationReason = jb.value("classificationReason", std::string{});
                b.verifiedCategory = categoryFromString(jb.value("verifiedCategory", categoryToString(b.predictedCategory)));
                b.userVerified = jb.value("userVerified", false);
                b.optimizeTarget = jb.value("optimizeTarget", false);
                b.volumeMm3 = jb.value("volumeMm3", 0.0);
                b.surfaceAreaMm2 = jb.value("surfaceAreaMm2", 0.0);
                if (jb.contains("bboxMin"))  b.bboxMin  = vec3FromJson(jb["bboxMin"]);
                if (jb.contains("bboxMax"))  b.bboxMax  = vec3FromJson(jb["bboxMax"]);
                if (jb.contains("centroid")) b.centroid = vec3FromJson(jb["centroid"]);
                if (jb.contains("obbExtents") && jb["obbExtents"].is_array() && jb["obbExtents"].size() == 3) {
                    b.obbExtents = {jb["obbExtents"][0].get<double>(),
                                    jb["obbExtents"][1].get<double>(),
                                    jb["obbExtents"][2].get<double>()};
                }
                if (jb.contains("boardInfo") && jb["boardInfo"].is_object()) {
                    b.boardInfo = boardInfoFromJson(jb["boardInfo"]);
                }
                if (jb.contains("tubeInfo") && jb["tubeInfo"].is_object()) {
                    b.tubeInfo = tubeInfoFromJson(jb["tubeInfo"]);
                }
                if (jb.contains("shaftInfo") && jb["shaftInfo"].is_object()) {
                    b.shaftInfo = shaftInfoFromJson(jb["shaftInfo"]);
                }
                m.bodies.push_back(std::move(b));
            }
        }

        manifestOut = std::move(m);
        return true;
    } catch (const std::exception& e) {
        errorOut = std::string("Exception loading manifest: ") + e.what();
        return false;
    }
}

bool SessionManager::syncCategoryFolders(const SessionManifest& manifest, std::string& errorOut) {
    namespace fs = std::filesystem;
    try {
        fs::path base(manifest.sessionDir);
        fs::path catRoot = base / "by_category";
        if (fs::exists(catRoot)) {
            fs::remove_all(catRoot);
        }
        for (auto cat : {BodyCategory::Board, BodyCategory::Tube, BodyCategory::Shaft, BodyCategory::Other}) {
            fs::create_directories(catRoot / categoryToString(cat));
        }
        for (const auto& b : manifest.bodies) {
            fs::path src = base / b.stepFile;
            if (!fs::exists(src)) continue;
            fs::path dst = catRoot / categoryToString(b.verifiedCategory) / src.filename();
            fs::copy_file(src, dst, fs::copy_options::overwrite_existing);
        }
        return true;
    } catch (const std::exception& e) {
        errorOut = std::string("Failed syncing category folders: ") + e.what();
        return false;
    }
}

std::filesystem::path SessionManager::getExportRootForSource(const std::filesystem::path& sourceFile) {
    return sourceFile.parent_path() / "MechKit_Export";
}

std::filesystem::path SessionManager::getOutputDirForSource(const std::filesystem::path& sourceFile) {
    std::string stem = makeSafeFilename(sourceFile.stem().string());
    if (stem.empty()) stem = "part";
    return getExportRootForSource(sourceFile) / stem;
}

} // namespace bto
