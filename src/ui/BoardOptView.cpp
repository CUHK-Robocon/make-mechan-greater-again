#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "ui/BoardOptView.hpp"
#include "ui/UiIcons.hpp"

#include "core/I18n.hpp"
#include "solver/Mesh2D.hpp"
#include "solver/TrussOptimizer.hpp"

#include <GL/glew.h>
#include <imgui.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>

namespace bto {

namespace {

void heatmapColor(float t, uint8_t& r, uint8_t& g, uint8_t& b) {
    t = std::clamp(t, 0.0f, 1.0f);
    float rf = std::clamp(1.5f - std::abs(4.0f * t - 3.0f), 0.0f, 1.0f);
    float gf = std::clamp(1.5f - std::abs(4.0f * t - 2.0f), 0.0f, 1.0f);
    float bf = std::clamp(1.5f - std::abs(4.0f * t - 1.0f), 0.0f, 1.0f);
    r = static_cast<uint8_t>(rf * 255.0f);
    g = static_cast<uint8_t>(gf * 255.0f);
    b = static_cast<uint8_t>(bf * 255.0f);
}

MaterialPreset resolveLockedMaterialPreset(const std::string& name) {
    auto presets = defaultMaterialPresets();
    for (const auto& p : presets) {
        if (p.name == name) return p;
    }
    return presets.front();
}

std::filesystem::path userOptDefaultsPath() {
#ifdef _WIN32
    wchar_t buf[MAX_PATH] = {};
    DWORD len = GetEnvironmentVariableW(L"LOCALAPPDATA", buf, MAX_PATH);
    if (len > 0 && len < MAX_PATH) {
        return std::filesystem::path(buf) / "MechKit" / "user_opt_defaults.json";
    }
#endif
    std::error_code ec;
    auto tmp = std::filesystem::temp_directory_path(ec);
    if (!ec && !tmp.empty()) {
        return tmp / "MechKit_user_opt_defaults.json";
    }
    return {};
}

std::filesystem::path legacyUserOptDefaultsPath() {
#ifdef _WIN32
    wchar_t buf[MAX_PATH] = {};
    DWORD len = GetEnvironmentVariableW(L"LOCALAPPDATA", buf, MAX_PATH);
    if (len > 0 && len < MAX_PATH) {
        return std::filesystem::path(buf) / "Tunpo" / "user_opt_defaults.json";
    }
#endif
    std::error_code ec;
    auto tmp = std::filesystem::temp_directory_path(ec);
    if (!ec && !tmp.empty()) {
        return tmp / "Tunpo_user_opt_defaults.json";
    }
    return {};
}

MaterialPreset matchMaterialFromSolidWorks(const std::string& swMat) {
    auto presets = defaultMaterialPresets();
    std::string lower = swMat;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
    if (lower.find("7075") != std::string::npos) return presets[1];
    if (lower.find("carbon") != std::string::npos || lower.find("cfrp") != std::string::npos) return presets[2];
    if (lower.find("304") != std::string::npos || lower.find("steel") != std::string::npos) return presets[3];
    if (lower.find("pom") != std::string::npos || lower.find("acetal") != std::string::npos ||
        lower.find("delrin") != std::string::npos) return presets[4];
    if (lower.find("fr4") != std::string::npos || lower.find("g10") != std::string::npos) return presets[5];
    return presets[0];
}

void drawDashedLine(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 col, float thick, float dashLen = 10.0f, float gapLen = 6.0f) {
    float dx = b.x - a.x;
    float dy = b.y - a.y;
    float len = std::hypot(dx, dy);
    if (len < 1e-3f) return;
    float ux = dx / len, uy = dy / len;
    float d = 0.0f;
    while (d < len) {
        float e = std::min(len, d + dashLen);
        dl->AddLine(ImVec2(a.x + ux * d, a.y + uy * d),
                    ImVec2(a.x + ux * e, a.y + uy * e), col, thick);
        d += dashLen + gapLen;
    }
}

double distPointToSegment(const Vec2& p, const Vec2& a, const Vec2& b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;
    double l2 = dx * dx + dy * dy;
    if (l2 < 1e-12) return std::hypot(p.x - a.x, p.y - a.y);
    double t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.0, 1.0);
    double px = a.x + t * dx;
    double py = a.y + t * dy;
    return std::hypot(p.x - px, p.y - py);
}

} // namespace

BoardOptView::~BoardOptView() {
    shutdown();
}

void BoardOptView::shutdown() {
    cancelOptimization();
    if (worker_.joinable()) worker_.join();
    if (fieldTex_) {
        glDeleteTextures(1, &fieldTex_);
        fieldTex_ = 0;
    }
}

void BoardOptView::loadUserDefaults() {
    if (userDefaultsLoaded_) return;
    userDefaultsLoaded_ = true;
    userNumDefaults_.clear();
    userStrDefaults_.clear();

    auto path = userOptDefaultsPath();
    std::error_code ec;
    if (path.empty() || !std::filesystem::exists(path, ec)) {
        auto legacy = legacyUserOptDefaultsPath();
        if (legacy.empty() || !std::filesystem::exists(legacy, ec)) return;
        path = legacy;
    }

    std::ifstream ifs(path);
    if (!ifs.is_open()) return;
    try {
        nlohmann::json j = nlohmann::json::parse(ifs);
        if (j.value("version", 1) >= 2) {
            if (j.contains("numParams") && j["numParams"].is_object()) {
                for (auto& [k, v] : j["numParams"].items()) {
                    if (v.is_boolean()) userNumDefaults_[k] = v.get<bool>() ? 1.0 : 0.0;
                    else if (v.is_number()) userNumDefaults_[k] = v.get<double>();
                }
            }
            if (j.contains("strParams") && j["strParams"].is_object()) {
                for (auto& [k, v] : j["strParams"].items()) {
                    if (v.is_string()) userStrDefaults_[k] = v.get<std::string>();
                }
            }
        } else {
            // Migrate legacy v1 flat JSON into per-parameter defaults
            const char* numKeys[] = {
                "mfgMode", "pocketSides", "method", "pocketFloorMm", "useHoleDiameterMult",
                "holeDiameterMult", "holeMarginMm", "edgeKeepInMm", "minRibWidthMm",
                "cncToolRadiusMm", "trussBoundaryStepMm", "isogridPitchMm", "isogridAngleDeg",
                "trussMergeLowStress", "trussUniformSliverMerge", "enforceSymmetry",
                "mirrorPocketEdits", "useOnlySelectedHoles", "autoSimpEnabled",
                "autoSimpScenario", "autoSimpGoal", "autoSimpLoadMagN",
                "volumeFraction", "elementSizeMm", "maxIterations",
                "useHeavisideProjection", "autoApplyToSimilarBoards"
            };
            for (const char* k : numKeys) {
                if (j.contains(k)) {
                    if (j[k].is_boolean()) userNumDefaults_[k] = j[k].get<bool>() ? 1.0 : 0.0;
                    else if (j[k].is_number()) userNumDefaults_[k] = j[k].get<double>();
                }
            }
            if (j.contains("materialName") && j["materialName"].is_string()) {
                userStrDefaults_["materialName"] = j["materialName"].get<std::string>();
            }
        }

        auto itSync = userNumDefaults_.find("autoApplyToSimilarBoards");
        if (itSync != userNumDefaults_.end()) {
            autoApplyToSimilarBoards_ = (itSync->second != 0.0);
        }
    } catch (...) {
        userNumDefaults_.clear();
        userStrDefaults_.clear();
    }
}

void BoardOptView::persistUserDefaults() const {
    auto path = userOptDefaultsPath();
    if (path.empty()) return;
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);

    nlohmann::json numObj = nlohmann::json::object();
    for (const auto& [k, v] : userNumDefaults_) {
        numObj[k] = v;
    }
    nlohmann::json strObj = nlohmann::json::object();
    for (const auto& [k, v] : userStrDefaults_) {
        strObj[k] = v;
    }
    nlohmann::json j = {
        {"version", 2},
        {"numParams", numObj},
        {"strParams", strObj}
    };
    std::ofstream ofs(path, std::ios::trunc);
    if (ofs.is_open()) {
        ofs << j.dump(2);
    }
}

void BoardOptView::saveAllAsUserDefaults(const TopOptConfig& cfg) {
    TopOptConfig clean = cfg;
    clean.material = resolveLockedMaterialPreset(cfg.material.name);

    userDefaultsLoaded_ = true;
    userStrDefaults_["materialName"] = clean.material.name;
    userNumDefaults_["mfgMode"] = static_cast<double>(clean.mfgMode);
    userNumDefaults_["pocketSides"] = static_cast<double>(clean.pocketSides);
    userNumDefaults_["method"] = static_cast<double>(clean.method);
    userNumDefaults_["pocketFloorMm"] = clean.pocketFloorMm;
    userNumDefaults_["useHoleDiameterMult"] = clean.useHoleDiameterMult ? 1.0 : 0.0;
    userNumDefaults_["holeDiameterMult"] = clean.holeDiameterMult;
    userNumDefaults_["holeMarginMm"] = clean.holeMarginMm;
    userNumDefaults_["edgeKeepInMm"] = clean.edgeKeepInMm;
    userNumDefaults_["minRibWidthMm"] = clean.minRibWidthMm;
    userNumDefaults_["cncToolRadiusMm"] = clean.cncToolRadiusMm;
    userNumDefaults_["trussBoundaryStepMm"] = clean.trussBoundaryStepMm;
    userNumDefaults_["isogridPitchMm"] = clean.isogridPitchMm;
    userNumDefaults_["isogridAngleDeg"] = clean.isogridAngleDeg;
    userNumDefaults_["trussMergeLowStress"] = clean.trussMergeLowStress ? 1.0 : 0.0;
    userNumDefaults_["trussUniformSliverMerge"] = clean.trussUniformSliverMerge ? 1.0 : 0.0;
    userNumDefaults_["enforceSymmetry"] = clean.enforceSymmetry ? 1.0 : 0.0;
    userNumDefaults_["useRotationalSymmetry"] = clean.useRotationalSymmetry ? 1.0 : 0.0;
    userNumDefaults_["rotationalSymmetryLines"] = static_cast<double>(clean.rotationalSymmetryLines);
    userNumDefaults_["rotationalAngleDeg"] = clean.rotationalAngleDeg;
    userNumDefaults_["mirrorPocketEdits"] = clean.mirrorPocketEdits ? 1.0 : 0.0;
    userNumDefaults_["useOnlySelectedHoles"] = clean.useOnlySelectedHoles ? 1.0 : 0.0;
    userNumDefaults_["autoSimpEnabled"] = clean.autoSimpEnabled ? 1.0 : 0.0;
    userNumDefaults_["autoSimpScenario"] = static_cast<double>(clean.autoSimpScenario);
    userNumDefaults_["autoSimpGoal"] = static_cast<double>(clean.autoSimpGoal);
    userNumDefaults_["autoSimpLoadMagN"] = clean.autoSimpLoadMagN;
    userNumDefaults_["volumeFraction"] = clean.volumeFraction;
    userNumDefaults_["elementSizeMm"] = clean.elementSizeMm;
    userNumDefaults_["maxIterations"] = static_cast<double>(clean.maxIterations);
    userNumDefaults_["useHeavisideProjection"] = clean.useHeavisideProjection ? 1.0 : 0.0;
    userNumDefaults_["autoApplyToSimilarBoards"] = autoApplyToSimilarBoards_ ? 1.0 : 0.0;

    persistUserDefaults();
}

void BoardOptView::clearUserDefaults() {
    userDefaultsLoaded_ = true;
    userNumDefaults_.clear();
    userStrDefaults_.clear();
    auto path = userOptDefaultsPath();
    std::error_code ec;
    if (!path.empty()) std::filesystem::remove(path, ec);
}

TopOptConfig BoardOptView::makeSystemDefaultConfig(const BodyRecord& rec) const {
    TopOptConfig cfg;
    cfg.mfgMode = ManufacturingMode::Cutout2D;
    cfg.pocketSides = PocketSideMode::DoubleSided;
    cfg.method = OptMethod::HoleTruss;
    cfg.material = matchMaterialFromSolidWorks(rec.material);
    cfg.pocketFloorMm = cfg.material.recMinFloorMm;
    cfg.holeDiameterMult = cfg.material.recHoleMult;
    cfg.minRibWidthMm = std::max(cfg.material.recMinRibMm, 2.0 * cfg.cncToolRadiusMm);
    if (rec.boardInfo.has_value()) {
        double area = rec.boardInfo->planarAreaMm2;
        if (area > 50.0) {
            cfg.elementSizeMm = std::round(std::clamp(std::sqrt(area / 6500.0), 0.8, 2.5) * 10.0) / 10.0;
        }
        if (rec.boardInfo->thicknessMm >= 5.0 && cfg.material.allow25DPocketing) {
            cfg.mfgMode = ManufacturingMode::Pocket25D;
        }
    }
    return cfg;
}

void BoardOptView::applyUserDefaultsToConfig(TopOptConfig& cfg, const BoardGeometryInfo* board) const {
    auto getNum = [&](const char* k, double& dst) -> bool {
        auto it = userNumDefaults_.find(k);
        if (it == userNumDefaults_.end()) return false;
        dst = it->second;
        return true;
    };
    auto getBool = [&](const char* k, bool& dst) -> bool {
        auto it = userNumDefaults_.find(k);
        if (it == userNumDefaults_.end()) return false;
        dst = (it->second != 0.0);
        return true;
    };

    auto itMat = userStrDefaults_.find("materialName");
    if (itMat != userStrDefaults_.end()) {
        cfg.material = resolveLockedMaterialPreset(itMat->second);
    } else {
        cfg.material = resolveLockedMaterialPreset(cfg.material.name);
    }

    double tmp = 0.0;
    if (getNum("mfgMode", tmp)) {
        int m = std::clamp(static_cast<int>(std::lround(tmp)), 0, 1);
        cfg.mfgMode = static_cast<ManufacturingMode>(m);
    }
    if (getNum("pocketSides", tmp)) {
        int ps = std::clamp(static_cast<int>(std::lround(tmp)), 0, 1);
        cfg.pocketSides = static_cast<PocketSideMode>(ps);
    }
    if (getNum("method", tmp)) {
        int mt = std::clamp(static_cast<int>(std::lround(tmp)), 0, 2);
        cfg.method = static_cast<OptMethod>(mt);
    }
    if (getNum("pocketFloorMm", tmp)) cfg.pocketFloorMm = tmp;
    getBool("useHoleDiameterMult", cfg.useHoleDiameterMult);
    if (getNum("holeDiameterMult", tmp)) cfg.holeDiameterMult = std::clamp(tmp, 1.4, 2.2);
    if (getNum("holeMarginMm", tmp)) cfg.holeMarginMm = std::clamp(tmp, 0.5, 25.0);
    if (getNum("edgeKeepInMm", tmp)) cfg.edgeKeepInMm = std::clamp(tmp, 0.0, 30.0);
    if (getNum("minRibWidthMm", tmp)) cfg.minRibWidthMm = std::clamp(tmp, 1.5, 30.0);
    if (getNum("cncToolRadiusMm", tmp)) cfg.cncToolRadiusMm = std::clamp(tmp, 0.2, 15.0);
    if (getNum("trussBoundaryStepMm", tmp)) cfg.trussBoundaryStepMm = std::clamp(tmp, 20.0, 100.0);
    if (getNum("isogridPitchMm", tmp)) cfg.isogridPitchMm = std::clamp(tmp, 12.0, 70.0);
    if (getNum("isogridAngleDeg", tmp)) cfg.isogridAngleDeg = std::clamp(tmp, -60.0, 60.0);
    getBool("trussMergeLowStress", cfg.trussMergeLowStress);
    getBool("trussUniformSliverMerge", cfg.trussUniformSliverMerge);
    getBool("enforceSymmetry", cfg.enforceSymmetry);
    getBool("useRotationalSymmetry", cfg.useRotationalSymmetry);
    if (getNum("rotationalSymmetryLines", tmp)) {
        cfg.rotationalSymmetryLines = std::clamp(static_cast<int>(std::lround(tmp)), 2, 12);
    }
    if (getNum("rotationalAngleDeg", tmp)) {
        cfg.rotationalAngleDeg = std::clamp(tmp, 0.0, 180.0);
    }
    getBool("mirrorPocketEdits", cfg.mirrorPocketEdits);
    getBool("useOnlySelectedHoles", cfg.useOnlySelectedHoles);
    getBool("autoSimpEnabled", cfg.autoSimpEnabled);
    if (getNum("autoSimpScenario", tmp)) {
        cfg.autoSimpScenario = static_cast<AutoSimpScenario>(std::clamp(static_cast<int>(std::lround(tmp)), 0, 4));
    }
    if (getNum("autoSimpGoal", tmp)) {
        cfg.autoSimpGoal = static_cast<AutoSimpWeightGoal>(std::clamp(static_cast<int>(std::lround(tmp)), 0, 2));
    }
    if (getNum("autoSimpLoadMagN", tmp)) cfg.autoSimpLoadMagN = std::clamp(tmp, 10.0, 50000.0);
    if (getNum("volumeFraction", tmp)) cfg.volumeFraction = std::clamp(tmp, 0.15, 0.85);
    if (getNum("elementSizeMm", tmp)) cfg.elementSizeMm = std::clamp(tmp, 0.6, 4.0);
    if (getNum("maxIterations", tmp)) cfg.maxIterations = std::clamp(static_cast<int>(std::lround(tmp)), 20, 140);
    getBool("useHeavisideProjection", cfg.useHeavisideProjection);

    if (board && board->thicknessMm > 0.6 && cfg.pocketFloorMm >= board->thicknessMm - 0.4) {
        cfg.pocketFloorMm = std::clamp(cfg.pocketFloorMm, 0.5, std::max(0.5, board->thicknessMm - 0.5));
    }
}

void BoardOptView::refreshSimilarityCache(const LoadedSession& session) {
    std::string key = session.manifest.sessionId + "|";
    for (const auto& b : session.manifest.bodies) {
        if (b.verifiedCategory == BodyCategory::Board && b.boardInfo.has_value()) {
            key += std::to_string(b.id) + ":" + b.name + ";";
        }
    }
    if (key == cachedSimKey_) return;
    auto barOld = cachedSimKey_.find('|');
    std::string oldSid = (barOld != std::string::npos) ? cachedSimKey_.substr(0, barOld) : std::string();
    if (!oldSid.empty() && oldSid != session.manifest.sessionId) {
        undoHistory_.clear();
    }
    cachedSimKey_ = key;
    similarityMap_.clear();
    syncedFromNote_.clear();

    for (const auto& b : session.manifest.bodies) {
        if (b.verifiedCategory == BodyCategory::Board && b.boardInfo.has_value()) {
            auto matches = BoardSimilarity::findMatchingSiblings(b, session.manifest.bodies);
            if (!matches.empty()) {
                similarityMap_[b.id] = std::move(matches);
            }
        }
    }
}

int BoardOptView::syncToSimilarBoards(LoadedSession& session,
                                      const BodyRecord& srcRec,
                                      std::vector<int>& syncedIdsOut) {
    syncedIdsOut.clear();
    if (!srcRec.optSetup.has_value() || !srcRec.optResult.has_value() || !srcRec.optResult->valid) {
        return 0;
    }
    auto it = similarityMap_.find(srcRec.id);
    if (it == similarityMap_.end() || it->second.empty()) {
        return 0;
    }

    std::string summary;
    for (const auto& match : it->second) {
        BodyRecord* dst = nullptr;
        for (auto& b : session.manifest.bodies) {
            if (b.id == match.targetBodyId) {
                dst = &b;
                break;
            }
        }
        if (!dst || dst->verifiedCategory != BodyCategory::Board || !dst->boardInfo.has_value()) continue;
        if (running_.load() && dst->id == runningBoardId_) continue;

        dst->optSetup = BoardSimilarity::mapSetup(*srcRec.optSetup, match.transform, *dst->boardInfo);
        dst->optSetup->config.material = resolveLockedMaterialPreset(dst->optSetup->config.material.name);
        dst->optResult = BoardSimilarity::mapResult(*srcRec.optResult, match.transform, *dst->boardInfo, *dst->optSetup);
        if (srcRec.optimizeTarget) dst->optimizeTarget = true;

        const char* relStr = match.transform.isMirror() ? "Mirror" : "Same";
        syncedFromNote_[dst->id] = "Auto-synced from #" + std::to_string(srcRec.id) + " (" + relStr + ")";
        syncedIdsOut.push_back(dst->id);
        if (!summary.empty()) summary += ", ";
        summary += "#" + std::to_string(dst->id) + " (" + relStr + ")";
    }

    if (!summary.empty()) {
        syncedFromNote_[srcRec.id] = "Synced to: " + summary;
    }
    return static_cast<int>(syncedIdsOut.size());
}

void BoardOptView::ensureBoardSetup(BodyRecord& rec) {
    loadUserDefaults();
    if (rec.optSetup.has_value()) {
        rec.optSetup->config.material = resolveLockedMaterialPreset(rec.optSetup->config.material.name);
        return;
    }

    BoardOptSetup setup;
    setup.config = makeSystemDefaultConfig(rec);
    applyUserDefaultsToConfig(setup.config, rec.boardInfo.has_value() ? &(*rec.boardInfo) : nullptr);

    if (rec.boardInfo.has_value()) {
        for (const auto& h : rec.boardInfo->holes) {
            if (h.radiusMm <= 12.0) {
                setup.selectedTrussHoleIds.push_back(h.id);
            }
        }
        setup.config.customSymmetryAxis = TrussOptimizer::detectSymmetryAxis(*rec.boardInfo);
        setup.config.useCustomSymmetry = false;
        if (setup.config.customSymmetryAxis.isCircular || setup.config.customSymmetryAxis.detectedRotOrder >= 2) {
            if (userNumDefaults_.find("useRotationalSymmetry") == userNumDefaults_.end()) {
                setup.config.useRotationalSymmetry = true;
            }
            if (userNumDefaults_.find("rotationalSymmetryLines") == userNumDefaults_.end()) {
                int ord = setup.config.customSymmetryAxis.detectedRotOrder;
                setup.config.rotationalSymmetryLines = (ord >= 2 && ord <= 12) ? ord : 6;
            }
        }
    }
    rec.optSetup = std::move(setup);
}

void BoardOptView::pushUndoSnapshot(const BodyRecord& rec) {
    if (!rec.optSetup.has_value()) return;
    auto& stack = undoHistory_[rec.id];
    BoardEditSnapshot snap;
    snap.setup = *rec.optSetup;
    if (rec.optResult.has_value() && rec.optResult->valid) {
        snap.hasResult = true;
        snap.result = *rec.optResult;
    }
    stack.push_back(std::move(snap));
    constexpr size_t kMaxUndo = 25;
    if (stack.size() > kMaxUndo) {
        stack.erase(stack.begin(), stack.begin() + static_cast<ptrdiff_t>(stack.size() - kMaxUndo));
    }
}

bool BoardOptView::undoLastEdit(LoadedSession& session,
                                BodyRecord& rec,
                                std::string& statusOut,
                                bool& statusIsErrorOut) {
    if (hasPendingSymStart_ || pendingCombineIdx_ >= 0) {
        hasPendingSymStart_ = false;
        pendingCombineIdx_ = -1;
        statusOut = "Canceled pending action.";
        statusIsErrorOut = false;
        return true;
    }
    auto it = undoHistory_.find(rec.id);
    if (it == undoHistory_.end() || it->second.empty()) {
        return false;
    }
    BoardEditSnapshot snap = std::move(it->second.back());
    it->second.pop_back();

    rec.optSetup = std::move(snap.setup);
    if (snap.hasResult) {
        rec.optResult = std::move(snap.result);
    }
    lastUploadedBoardId_ = -1;
    if (autoApplyToSimilarBoards_ && rec.optResult.has_value() && rec.optResult->valid) {
        std::vector<int> syncedIds;
        syncToSimilarBoards(session, rec, syncedIds);
    }
    statusOut = "Undid last edit (" + std::to_string(it->second.size()) + " left in undo stack).";
    statusIsErrorOut = false;
    return true;
}

void BoardOptView::selectBoard(int bodyId, LoadedSession& session) {
    if (activeBoardId_ != bodyId) {
        activeBoardId_ = bodyId;
        needsFit_ = true;
        texValid_ = false;
        lastUploadedBoardId_ = -1;
        pendingCombineIdx_ = -1;
        hasPendingSymStart_ = false;
    }
    for (auto& b : session.manifest.bodies) {
        if (b.id == bodyId && b.verifiedCategory == BodyCategory::Board) {
            ensureBoardSetup(b);
            break;
        }
    }
}

void BoardOptView::fitCanvasToBoard(const BoardGeometryInfo& board) {
    if (board.outerContour2d.empty()) return;
    double uMin = 1e18, uMax = -1e18, vMin = 1e18, vMax = -1e18;
    for (const auto& p : board.outerContour2d) {
        uMin = std::min(uMin, p.x);
        uMax = std::max(uMax, p.x);
        vMin = std::min(vMin, p.y);
        vMax = std::max(vMax, p.y);
    }
    panU_ = static_cast<float>(0.5 * (uMin + uMax));
    panV_ = static_cast<float>(0.5 * (vMin + vMax));
    float span = static_cast<float>(std::max(uMax - uMin, vMax - vMin));
    pixelsPerMm_ = (span > 1.0f) ? std::clamp(520.0f / span, 0.5f, 25.0f) : 4.0f;
    needsFit_ = false;
}

void BoardOptView::uploadFieldTexture(int nx,
                                      int ny,
                                      const std::vector<uint8_t>& cellState,
                                      const std::vector<float>& values,
                                      OverlayMode mode,
                                      ManufacturingMode mfgMode,
                                      float maxVal) {
    if (nx <= 0 || ny <= 0 || values.size() < static_cast<size_t>(nx * ny)) return;

    std::vector<uint8_t> rgba(static_cast<size_t>(nx * ny * 4), 0);
    float invMax = (maxVal > 1e-6f) ? (1.0f / maxVal) : 1.0f;

    for (int i = 0; i < nx * ny; ++i) {
        uint8_t st = cellState[static_cast<size_t>(i)];
        if (st == CellOutside) continue;
        float v = values[static_cast<size_t>(i)];
        uint8_t r = 0, g = 0, b = 0, a = 235;

        if (mode == OverlayMode::Density) {
            if (st == CellKeepIn) {
                r = 60; g = 175; b = 125; a = 235;
            } else if (mfgMode == ManufacturingMode::Pocket25D && v < 0.92f) {
                // Warm recessed bronze/amber floor for 2.5D milled pocket areas
                r = 95; g = 78; b = 52; a = 175;
            } else {
                float d = std::clamp(v, 0.0f, 1.0f);
                r = static_cast<uint8_t>(35.0f + d * 145.0f);
                g = static_cast<uint8_t>(45.0f + d * 160.0f);
                b = static_cast<uint8_t>(60.0f + d * 175.0f);
                a = static_cast<uint8_t>(18.0f + d * 225.0f);
            }
        } else {
            heatmapColor(v * invMax, r, g, b);
            a = (v > 1e-7f) ? 235 : 35;
        }

        rgba[static_cast<size_t>(i * 4 + 0)] = r;
        rgba[static_cast<size_t>(i * 4 + 1)] = g;
        rgba[static_cast<size_t>(i * 4 + 2)] = b;
        rgba[static_cast<size_t>(i * 4 + 3)] = a;
    }

    if (!fieldTex_) glGenTextures(1, &fieldTex_);
    glBindTexture(GL_TEXTURE_2D, fieldTex_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, nx, ny, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    glBindTexture(GL_TEXTURE_2D, 0);

    texW_ = nx;
    texH_ = ny;
    texValid_ = true;
}

void BoardOptView::startOptimization(BodyRecord& rec) {
    if (running_.load() || !rec.boardInfo.has_value() || !rec.optSetup.has_value()) return;
    if (worker_.joinable()) worker_.join();

    pendingCombineIdx_ = -1;
    BoardGeometryInfo boardCopy = *rec.boardInfo;
    BoardOptSetup setupCopy = *rec.optSetup;

    running_.store(true);
    cancelFlag_.store(false);
    runningBoardId_ = rec.id;
    {
        std::lock_guard<std::mutex> lk(mutex_);
        hasNewSnapshot_ = false;
        workerFinished_ = false;
        workerSuccess_ = false;
        workerError_.clear();
        liveCompliancePlot_.clear();
    }

    worker_ = std::thread([this, boardCopy, setupCopy]() {
        TopOptResult res;
        std::string err;
        bool ok = false;
        if (setupCopy.config.method == OptMethod::Simp) {
            ok = SimpOptimizer::optimizeBoard(
                boardCopy, setupCopy, res, err,
                [this](const OptIterationSnapshot& snap) {
                    std::lock_guard<std::mutex> lk(mutex_);
                    latestSnap_ = snap;
                    hasNewSnapshot_ = true;
                    liveCompliancePlot_.push_back(static_cast<float>(snap.compliance));
                },
                &cancelFlag_);
        } else {
            ok = TrussOptimizer::optimizeBoard(boardCopy, setupCopy, res, err);
        }

        std::lock_guard<std::mutex> lk(mutex_);
        workerFinished_ = true;
        workerSuccess_ = ok;
        workerError_ = err;
        if (ok) finishedResult_ = std::move(res);
        running_.store(false);
    });
}

void BoardOptView::cancelOptimization() {
    if (running_.load()) cancelFlag_.store(true);
}

void BoardOptView::pollWorkerAndUpdateTexture(LoadedSession& session,
                                              BodyRecord* activeRec,
                                              std::string& statusOut,
                                              bool& statusIsErrorOut) {
    OptIterationSnapshot snapCopy;
    bool gotSnap = false;
    bool finished = false;
    bool ok = false;
    std::string err;
    TopOptResult resCopy;
    int finBoardId = -1;

    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (hasNewSnapshot_) {
            snapCopy = latestSnap_;
            hasNewSnapshot_ = false;
            gotSnap = true;
        }
        if (workerFinished_) {
            finished = true;
            ok = workerSuccess_;
            err = workerError_;
            if (ok) resCopy = std::move(finishedResult_);
            finBoardId = runningBoardId_;
            workerFinished_ = false;
        }
    }

    if (gotSnap && activeRec && activeRec->id == runningBoardId_) {
        texOriginU_ = snapCopy.originU;
        texOriginV_ = snapCopy.originV;
        texCellSize_ = snapCopy.cellSizeMm;
        uploadFieldTexture(snapCopy.nx, snapCopy.ny, snapCopy.cellState, snapCopy.density,
                           OverlayMode::Density, activeRec->optSetup->config.mfgMode, 1.0f);
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "SIMP FEA %s: Iter %d/%d | Compliance=%.2f | Vol=%.1f%% | Beta=%.0f",
                      activeRec->name.c_str(), snapCopy.iteration, snapCopy.maxIterations,
                      snapCopy.compliance, snapCopy.volumeFraction * 100.0, snapCopy.beta);
        statusOut = buf;
        statusIsErrorOut = false;
    }

    if (finished) {
        if (worker_.joinable()) worker_.join();
        BodyRecord* finRec = nullptr;
        for (auto& b : session.manifest.bodies) {
            if (b.id == finBoardId) {
                finRec = &b;
                break;
            }
        }
        if (ok && finRec) {
            finRec->optResult = std::move(resCopy);
            if (activeRec && activeRec->id == finRec->id) {
                lastUploadedBoardId_ = -1;
            }
            syncedFromNote_.erase(finRec->id);

            std::vector<int> syncedIds;
            if (autoApplyToSimilarBoards_) {
                syncToSimilarBoards(session, *finRec, syncedIds);
            }

            const auto& r = *finRec->optResult;
            char buf[300];
            if (r.mfgModeUsed == ManufacturingMode::Pocket25D) {
                std::snprintf(buf, sizeof(buf),
                              "[DONE] #%d %s (2.5D) in %.2fs! Mass: %.1fg -> %.1fg (-%.1f%%) | Floor=%.2fmm | Pockets=%zu",
                              finRec->id, finRec->name.c_str(), r.solveSeconds,
                              r.originalMassGrams, r.optimizedMassGrams, r.massReductionPct,
                              r.pocketFloorMmUsed, r.smoothedCutouts2d.size());
            } else {
                std::snprintf(buf, sizeof(buf),
                              "[DONE] #%d %s (2D) in %.2fs! Mass: %.1fg -> %.1fg (-%.1f%%) | Cutouts=%zu",
                              finRec->id, finRec->name.c_str(), r.solveSeconds,
                              r.originalMassGrams, r.optimizedMassGrams, r.massReductionPct,
                              r.smoothedCutouts2d.size());
            }
            statusOut = buf;
            if (!syncedIds.empty()) {
                statusOut += " | Auto-applied to ";
                for (size_t i = 0; i < syncedIds.size(); ++i) {
                    if (i > 0) statusOut += ", ";
                    statusOut += "#" + std::to_string(syncedIds[i]);
                }
            }
            statusIsErrorOut = false;
        } else if (!ok) {
            statusOut = "Optimization failed: " + err;
            statusIsErrorOut = true;
        }
    }

    if (!running_.load() && activeRec && activeRec->optResult.has_value() && activeRec->optResult->valid) {
        if (!texValid_ || lastUploadedBoardId_ != activeRec->id || lastUploadedMode_ != overlayMode_) {
            const auto& r = *activeRec->optResult;
            texOriginU_ = r.originU;
            texOriginV_ = r.originV;
            texCellSize_ = r.cellSizeMm;
            if (overlayMode_ == OverlayMode::Density || !r.hasFeaVerification) {
                uploadFieldTexture(r.nx, r.ny, r.cellState, r.density,
                                   OverlayMode::Density, r.mfgModeUsed, 1.0f);
            } else if (overlayMode_ == OverlayMode::Stress) {
                uploadFieldTexture(r.nx, r.ny, r.cellState, r.vonMisesMPa,
                                   OverlayMode::Stress, r.mfgModeUsed,
                                   static_cast<float>(std::max(1.0, r.optimizedMaxStressMPa)));
            } else {
                uploadFieldTexture(r.nx, r.ny, r.cellState, r.dispMagMm,
                                   OverlayMode::Displacement, r.mfgModeUsed,
                                   static_cast<float>(std::max(1e-5, r.optimizedMaxDispMm)));
            }
            lastUploadedBoardId_ = activeRec->id;
            lastUploadedMode_ = overlayMode_;
        }
    }
}

void BoardOptView::render(LoadedSession& session, std::string& statusOut, bool& statusIsErrorOut, float uiScale) {
    uiScale_ = std::clamp(uiScale, 0.75f, 2.00f);
    const ImGuiStyle& style = ImGui::GetStyle();
    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);

    std::vector<BodyRecord*> boards;
    BodyRecord* activeRec = nullptr;
    for (auto& b : session.manifest.bodies) {
        if (b.verifiedCategory == BodyCategory::Board && b.boardInfo.has_value()) {
            boards.push_back(&b);
            if (b.id == activeBoardId_) activeRec = &b;
        }
    }

    if (boards.empty()) {
        ImGui::TextWrapped("No bodies are currently classified as 'Board'.\nSwitch to Step 1 & 2 to load a part or classify at least one body as Board.");
        return;
    }

    refreshSimilarityCache(session);

    if (!activeRec) {
        activeRec = boards.front();
        for (auto* b : boards) {
            if (b->optimizeTarget) { activeRec = b; break; }
        }
        selectBoard(activeRec->id, session);
    }
    ensureBoardSetup(*activeRec);
    if (activeRec->optSetup->config.method == OptMethod::Simp &&
        activeRec->optSetup->config.autoSimpEnabled &&
        !activeRec->optSetup->autoRolesInitialized &&
        activeRec->boardInfo.has_value()) {
        SimpOptimizer::initializeAutoSetup(*activeRec->boardInfo, *activeRec->optSetup);
    }
    pollWorkerAndUpdateTexture(session, activeRec, statusOut, statusIsErrorOut);

    bool busy = running_.load();
    const float limitX = ImGui::GetWindowContentRegionMax().x;
    const float rowStartX = ImGui::GetCursorPosX();
    float curRightX = rowStartX;
    auto placeWrap = [&](float nextW, float customGap = -1.0f) {
        float gap = (customGap >= 0.0f) ? customGap : style.ItemSpacing.x;
        if (curRightX + gap + nextW <= limitX) {
            ImGui::SameLine(0.0f, gap);
            curRightX += gap + nextW;
        } else {
            curRightX = rowStartX + nextW;
        }
    };
    auto btnWidth = [&](const char* lbl) -> float {
        return ImGui::CalcTextSize(lbl, nullptr, true).x + style.FramePadding.x * 2.0f;
    };

    auto formatBoardLabel = [&](const BodyRecord* b) -> std::string {
        std::string lbl;
        if (b->optResult.has_value() && b->optResult->valid) {
            char pct[24];
            std::snprintf(pct, sizeof(pct), " (-%.0f%%)", b->optResult->massReductionPct);
            lbl = "[DONE] #" + std::to_string(b->id) + " " + b->name + pct;
        } else if (b->optimizeTarget) {
            lbl = "[Pending] #" + std::to_string(b->id) + " " + b->name;
        } else {
            lbl = "[Skip] #" + std::to_string(b->id) + " " + b->name;
        }
        auto mit = similarityMap_.find(b->id);
        if (mit != similarityMap_.end() && !mit->second.empty()) {
            const auto& m0 = mit->second.front();
            lbl += m0.transform.isMirror() ? " [Mirror #" : " [Same #";
            lbl += std::to_string(m0.targetBodyId) + "]";
        }
        return lbl;
    };

    // --- Row 1: Compact Board Selector + Dimensions + Mode (2D/2.5D) + Layout (Truss/Isogrid/SIMP) + Demo ---
    const float hdrBtnH = ImGui::GetFrameHeight();
    const float kebabSpanW = std::max(16.0f, hdrBtnH * 0.72f) + 4.0f;
    const float comboW = 195.0f * fs;

    ImGui::SetNextItemWidth(comboW);
    std::string preview = "#" + std::to_string(activeRec->id) + " " + activeRec->name;
    if (ImGui::BeginCombo("##BoardSelect", preview.c_str())) {
        for (auto* b : boards) {
            std::string item = formatBoardLabel(b);
            bool sel = (b->id == activeRec->id);
            if (ImGui::Selectable(item.c_str(), sel) && !busy) {
                selectBoard(b->id, session);
                activeRec = b;
                ensureBoardSetup(*activeRec);
            }
        }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) {
        std::string fullLbl = formatBoardLabel(activeRec);
        ui::showRichTooltip("Active Board", nullptr, fullLbl.c_str());
    }
    auto& setup = *activeRec->optSetup;
    curRightX = rowStartX + comboW;

    char dimTxt[48];
    std::snprintf(dimTxt, sizeof(dimTxt), "%.1ft %.0fx%.0f",
                  activeRec->boardInfo->thicknessMm,
                  activeRec->boardInfo->widthMm,
                  activeRec->boardInfo->heightMm);
    placeWrap(ImGui::CalcTextSize(dimTxt).x);
    ImGui::TextDisabled("%s", dimTxt);
    if (ImGui::IsItemHovered()) {
        char dimTip[160];
        std::snprintf(dimTip, sizeof(dimTip),
                      "Thickness: %.2f mm\nBounding Box: %.1f x %.1f mm\nPlanar Area: %.0f mm^2",
                      activeRec->boardInfo->thicknessMm,
                      activeRec->boardInfo->widthMm,
                      activeRec->boardInfo->heightMm,
                      activeRec->boardInfo->planarAreaMm2);
        ui::showRichTooltip("Board Geometry", nullptr, dimTip);
    }

    auto labeledIconBtnWidth = [&](const char* lbl) -> float {
        float iconSz = ImGui::GetTextLineHeight() * 1.10f;
        return iconSz + style.ItemInnerSpacing.x + ImGui::CalcTextSize(lbl, nullptr, true).x + style.FramePadding.x * 2.0f;
    };
    auto labeledIconButton = [&](ui::IconId icon, const char* id, const char* lbl,
                                 bool active, ImVec4 activeCol,
                                 const char* tipTitle, const char* tipShortcut, const char* tipDetails) -> bool {
        float iconSz = ImGui::GetTextLineHeight() * 1.10f;
        float textW = ImGui::CalcTextSize(lbl, nullptr, true).x;
        float btnW = iconSz + style.ItemInnerSpacing.x + textW + style.FramePadding.x * 2.0f;
        float btnH = ImGui::GetFrameHeight();
        ImGui::PushID(id);
        if (active) {
            ImGui::PushStyleColor(ImGuiCol_Button, activeCol);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                                  ImVec4(std::min(1.0f, activeCol.x + 0.08f),
                                         std::min(1.0f, activeCol.y + 0.08f),
                                         std::min(1.0f, activeCol.z + 0.08f), 1.0f));
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.19f, 0.25f, 0.90f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.24f, 0.30f, 0.40f, 0.96f));
        }
        bool clicked = ImGui::Button("##lblIconBtn", ImVec2(btnW, btnH));
        ImGui::PopStyleColor(2);
        const ImVec2 pMin = ImGui::GetItemRectMin();
        const ImVec2 pMax = ImGui::GetItemRectMax();
        const bool hovered = ImGui::IsItemHovered();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 ic(pMin.x + style.FramePadding.x + iconSz * 0.5f, (pMin.y + pMax.y) * 0.5f);
        ui::drawVectorIcon(dl, icon, ic, iconSz, false);
        dl->AddText(ImVec2(pMin.x + style.FramePadding.x + iconSz + style.ItemInnerSpacing.x,
                           pMin.y + style.FramePadding.y),
                    active ? IM_COL32(255, 255, 255, 255) : IM_COL32(228, 234, 244, 255),
                    lbl);
        if (hovered) {
            ui::showRichTooltip(tipTitle, tipShortcut, tipDetails);
        }
        ImGui::PopID();
        return clicked;
    };

    placeWrap(7.0f, 6.0f * uiScale_);
    ui::ribbonSeparator(hdrBtnH);

    const char* mode1Lbl = "2D";
    const char* mode2Lbl = "2.5D";
    const TopOptConfig headerSysCfg = makeSystemDefaultConfig(*activeRec);

    placeWrap(labeledIconBtnWidth(mode1Lbl), 6.0f * uiScale_);
    ImGui::BeginDisabled(busy);
    bool is2D  = (setup.config.mfgMode == ManufacturingMode::Cutout2D);
    bool is25D = (setup.config.mfgMode == ManufacturingMode::Pocket25D);
    if (labeledIconButton(ui::IconId::Mode2D, "##mode_2d", mode1Lbl,
                          is2D, ImVec4(0.16f, 0.50f, 0.86f, 1.0f),
                          tr("Mode 1: 2D In-Plane Cutout"), nullptr,
                          tr("Laser, Waterjet & 2-Axis CNC:\nRemoves full-depth through-cut profiles on flat sheet stock subjected to in-plane tension, compression, and shear."))) {
        setup.config.mfgMode = ManufacturingMode::Cutout2D;
        if (setup.config.method == OptMethod::Simp && setup.config.autoSimpEnabled) {
            SimpOptimizer::rebuildAutoBoundaryConditions(*activeRec->boardInfo, setup);
        }
    }

    placeWrap(labeledIconBtnWidth(mode2Lbl) + kebabSpanW);
    if (labeledIconButton(ui::IconId::Mode25D, "##mode_25d", mode2Lbl,
                          is25D, ImVec4(0.74f, 0.46f, 0.14f, 1.0f),
                          tr("Mode 2: 2.5D Pocketing & Ribs"), nullptr,
                          tr("Thick CNC Plates & Molded Panels:\nKeeps a continuous outer skin and >= 1.5mm pocket floor to preserve out-of-plane bending & torsion stiffness (I ~ h^3)."))) {
        setup.config.mfgMode = ManufacturingMode::Pocket25D;
        if (setup.config.method == OptMethod::Simp && setup.config.autoSimpEnabled) {
            SimpOptimizer::rebuildAutoBoundaryConditions(*activeRec->boardInfo, setup);
        }
    }
    {
        auto mfgName = [](int v) -> const char* { return (v == 1) ? tr("Mode 2: 2.5D") : tr("Mode 1: 2D"); };
        auto it = userNumDefaults_.find("mfgMode");
        bool hasU = (it != userNumDefaults_.end());
        const char* uTxt = hasU ? mfgName(static_cast<int>(std::lround(it->second))) : nullptr;
        const char* sTxt = mfgName(static_cast<int>(headerSysCfg.mfgMode));
        auto act = ui::paramDefaultMenu("mfgMode", tr("Manufacturing Mode"), hasU, uTxt, sTxt, false);
        if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
            userNumDefaults_["mfgMode"] = static_cast<double>(setup.config.mfgMode);
            persistUserDefaults();
            defaultsFeedbackMsg_ = "Saved Mode as User Default.";
            statusOut = defaultsFeedbackMsg_;
            statusIsErrorOut = false;
        } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
            setup.config.mfgMode = static_cast<ManufacturingMode>(std::clamp(static_cast<int>(std::lround(it->second)), 0, 1));
            if (setup.config.method == OptMethod::Simp && setup.config.autoSimpEnabled) {
                SimpOptimizer::rebuildAutoBoundaryConditions(*activeRec->boardInfo, setup);
            }
        } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
            setup.config.mfgMode = headerSysCfg.mfgMode;
            if (setup.config.method == OptMethod::Simp && setup.config.autoSimpEnabled) {
                SimpOptimizer::rebuildAutoBoundaryConditions(*activeRec->boardInfo, setup);
            }
        }
    }

    placeWrap(7.0f, 6.0f * uiScale_);
    ui::ribbonSeparator(hdrBtnH);

    // Compact icon + short name Layout buttons
    const char* layoutShort[] = {tr("Truss"), tr("Isogrid"), tr("SIMP")};
    const char* layoutFull[]  = {tr("Hole-to-Hole Truss"), tr("Isogrid Lattice (60 deg)"), tr("SIMP FEA (Auto / Load-Driven)")};
    const ui::IconId layoutIcons[] = {ui::IconId::LayoutTruss, ui::IconId::LayoutIsogrid, ui::IconId::LayoutSimp};
    const char* layoutTips[] = {
        tr("Generates clean triangulated trusses directly between detected mounting holes, preserving edge rims and endmill fillet radii."),
        tr("Generates a uniform 60-degree aerospace isogrid pocket pattern clipped cleanly inside the board and hole keep-in zones."),
        tr("Finite-element compliance minimization. Supports 1-Click Auto-SIMP role detection plus full custom support/load control.")
    };
    for (int i = 0; i < 3; ++i) {
        float w = labeledIconBtnWidth(layoutShort[i]) + ((i == 2) ? kebabSpanW : 0.0f);
        placeWrap(w, (i == 0) ? 6.0f * uiScale_ : -1.0f);
        bool active = (static_cast<int>(setup.config.method) == i);
        char bid[24];
        std::snprintf(bid, sizeof(bid), "##lay_%d", i);
        if (labeledIconButton(layoutIcons[i], bid, layoutShort[i],
                              active, ImVec4(0.22f, 0.56f, 0.40f, 1.0f),
                              layoutFull[i], nullptr, layoutTips[i])) {
            setup.config.method = static_cast<OptMethod>(i);
            if (setup.config.method != OptMethod::Simp) {
                overlayMode_ = OverlayMode::Density;
                if (tool_ == CanvasTool::AddSupport || tool_ == CanvasTool::AddLoad || tool_ == CanvasTool::TagHoleRole) {
                    tool_ = CanvasTool::Inspect;
                }
            } else {
                if (setup.config.autoSimpEnabled && !setup.autoRolesInitialized) {
                    SimpOptimizer::initializeAutoSetup(*activeRec->boardInfo, setup);
                } else if (setup.config.autoSimpEnabled && (setup.supports.empty() || setup.loads.empty())) {
                    SimpOptimizer::rebuildAutoBoundaryConditions(*activeRec->boardInfo, setup);
                }
                if (tool_ == CanvasTool::CombinePockets) {
                    tool_ = CanvasTool::Inspect;
                }
            }
            pendingCombineIdx_ = -1;
            hasPendingSymStart_ = false;
        }
    }
    {
        auto methName = [](int v) -> const char* {
            return (v == 1) ? tr("Isogrid") : (v == 2) ? tr("SIMP") : tr("Truss");
        };
        auto it = userNumDefaults_.find("method");
        bool hasU = (it != userNumDefaults_.end());
        const char* uTxt = hasU ? methName(static_cast<int>(std::lround(it->second))) : nullptr;
        const char* sTxt = methName(static_cast<int>(headerSysCfg.method));
        auto act = ui::paramDefaultMenu("method", tr("Layout Algorithm"), hasU, uTxt, sTxt, false);
        auto applyMeth = [&](OptMethod m) {
            setup.config.method = m;
            if (m == OptMethod::Simp) {
                if (setup.config.autoSimpEnabled && !setup.autoRolesInitialized) {
                    SimpOptimizer::initializeAutoSetup(*activeRec->boardInfo, setup);
                } else if (setup.config.autoSimpEnabled && (setup.supports.empty() || setup.loads.empty())) {
                    SimpOptimizer::rebuildAutoBoundaryConditions(*activeRec->boardInfo, setup);
                }
            } else {
                overlayMode_ = OverlayMode::Density;
            }
        };
        if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
            userNumDefaults_["method"] = static_cast<double>(setup.config.method);
            persistUserDefaults();
            defaultsFeedbackMsg_ = "Saved Layout as User Default.";
            statusOut = defaultsFeedbackMsg_;
            statusIsErrorOut = false;
        } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
            applyMeth(static_cast<OptMethod>(std::clamp(static_cast<int>(std::lround(it->second)), 0, 2)));
        } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
            applyMeth(headerSysCfg.method);
        }
    }
    ImGui::EndDisabled();

    placeWrap(7.0f, 6.0f * uiScale_);
    ui::ribbonSeparator(hdrBtnH);

    placeWrap(hdrBtnH, 6.0f * uiScale_);
    if (ui::iconButton(ui::IconId::DemoPlay, "##quick_demo", hdrBtnH,
                       tr("Interactive Quick Demo"), nullptr,
                       tr("Play a built-in animated 4-chapter walkthrough showing Mode 1/2, Auto-SIMP/Truss, pocket editing, and export."),
                       false)) {
        openDemoModal_ = true;
        demoClock_ = 0.0f;
        demoPlaying_ = true;
    }

    // --- Row 2: Compact Board Progress Pills + Auto-Sync Icons ---
    int targetCount = 0;
    int doneTargets = 0;
    int totalDoneAny = 0;
    BodyRecord* firstPending = nullptr;
    for (auto* b : boards) {
        bool isDone = (b->optResult.has_value() && b->optResult->valid);
        if (isDone) totalDoneAny++;
        if (b->optimizeTarget) {
            targetCount++;
            if (isDone) doneTargets++;
            else if (!firstPending && b->id != activeRec->id) firstPending = b;
        }
    }
    if (!firstPending) {
        for (auto* b : boards) {
            if (b->optimizeTarget && !(b->optResult.has_value() && b->optResult->valid) && b->id != activeRec->id) {
                firstPending = b;
                break;
            }
        }
    }

    char progTxt[32];
    if (targetCount > 0) {
        std::snprintf(progTxt, sizeof(progTxt), "%d/%d", doneTargets, targetCount);
    } else {
        std::snprintf(progTxt, sizeof(progTxt), "%d/%zu", totalDoneAny, boards.size());
    }
    const bool allTargetsDone = (targetCount > 0 && doneTargets == targetCount);
    ImGui::AlignTextToFramePadding();
    if (allTargetsDone) {
        ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f), "%s", progTxt);
    } else {
        ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f), "%s", progTxt);
    }
    if (ImGui::IsItemHovered()) {
        char pTip[256];
        if (allTargetsDone) {
            std::snprintf(pTip, sizeof(pTip), tr("All %d / %d target boards are DONE and ready for Step 4 Export."), doneTargets, targetCount);
        } else {
            std::snprintf(pTip, sizeof(pTip), tr("%d of %d target boards optimized."), doneTargets, targetCount);
        }
        ui::showRichTooltip(tr("Optimization Progress"), nullptr, pTip);
    }
    curRightX = rowStartX + ImGui::CalcTextSize(progTxt).x;

    for (auto* b : boards) {
        bool isDone = (b->optResult.has_value() && b->optResult->valid);
        bool isAct = (b->id == activeRec->id);
        char pill[24];
        std::snprintf(pill, sizeof(pill), "#%d##bp%d", b->id, b->id);
        char pillVis[16];
        std::snprintf(pillVis, sizeof(pillVis), "#%d", b->id);
        placeWrap(btnWidth(pillVis), 4.0f * uiScale_);
        ImVec4 pCol = isDone ? (isAct ? ImVec4(0.20f, 0.72f, 0.38f, 1.0f) : ImVec4(0.14f, 0.46f, 0.25f, 1.0f))
                             : (isAct ? ImVec4(0.22f, 0.50f, 0.86f, 1.0f) : ImVec4(0.20f, 0.23f, 0.29f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Button, pCol);
        if (ImGui::SmallButton(pill) && !busy) {
            selectBoard(b->id, session);
            activeRec = b;
            ensureBoardSetup(*activeRec);
        }
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered()) {
            std::string pTip = isDone
                ? ("DONE (-" + std::to_string(static_cast<int>(std::lround(b->optResult->massReductionPct))) + "% mass)")
                : (b->optimizeTarget ? std::string("Pending optimization") : std::string("Skipped (not marked Opt)"));
            auto bMit = similarityMap_.find(b->id);
            if (bMit != similarityMap_.end() && !bMit->second.empty()) {
                pTip += "\nMatches: ";
                for (size_t mi = 0; mi < bMit->second.size(); ++mi) {
                    if (mi > 0) pTip += ", ";
                    pTip += "#" + std::to_string(bMit->second[mi].targetBodyId) +
                            (bMit->second[mi].transform.isMirror() ? " (Mirror)" : " (Same)");
                }
            }
            ui::showRichTooltip(b->name.c_str(), nullptr, pTip.c_str());
        }
    }

    if (firstPending && !busy) {
        const std::string nextLbl = std::string(tr("Next ->")) + "##btoNext";
        placeWrap(btnWidth(tr("Next ->")), 6.0f * uiScale_);
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.52f, 0.30f, 1.0f));
        if (ImGui::SmallButton(nextLbl.c_str())) {
            selectBoard(firstPending->id, session);
            activeRec = firstPending;
            ensureBoardSetup(*activeRec);
        }
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered()) {
            char nTip[96];
            std::snprintf(nTip, sizeof(nTip), "Jump to next pending target: #%d %s",
                          firstPending->id, firstPending->name.c_str());
            ui::showRichTooltip(tr("Next Pending Board"), nullptr, nTip);
        }
    }

    placeWrap(7.0f, 6.0f * uiScale_);
    ui::ribbonSeparator(hdrBtnH);

    // Compact Auto-Sync icon toggle + ⋮ menu + short match tag + Sync icon button
    placeWrap(hdrBtnH + kebabSpanW, 6.0f * uiScale_);
    if (ui::iconButton(ui::IconId::AutoSync, "##auto_sync_btn", hdrBtnH,
                       autoApplyToSimilarBoards_ ? tr("Auto-Apply Same/Mirror: ON") : tr("Auto-Apply Same/Mirror: OFF"),
                       nullptr,
                       tr("Automatically map and apply cutout layouts & edits onto identical or mirror-symmetric boards."),
                       autoApplyToSimilarBoards_, ImVec4(0.16f, 0.50f, 0.86f, 1.0f))) {
        autoApplyToSimilarBoards_ = !autoApplyToSimilarBoards_;
    }
    {
        auto it = userNumDefaults_.find("autoApplyToSimilarBoards");
        bool hasU = (it != userNumDefaults_.end());
        const char* uTxt = hasU ? ((it->second != 0.0) ? tr("ON") : tr("OFF")) : nullptr;
        auto act = ui::paramDefaultMenu("autoApplyToSimilarBoards", tr("Auto-apply Same/Symmetric Boards"), hasU, uTxt, tr("ON"), false);
        if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
            userNumDefaults_["autoApplyToSimilarBoards"] = autoApplyToSimilarBoards_ ? 1.0 : 0.0;
            persistUserDefaults();
            defaultsFeedbackMsg_ = "Saved Auto-Sync as User Default.";
            statusOut = defaultsFeedbackMsg_;
            statusIsErrorOut = false;
        } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
            autoApplyToSimilarBoards_ = (it->second != 0.0);
        } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
            autoApplyToSimilarBoards_ = true;
        }
    }

    auto matchIt = similarityMap_.find(activeRec->id);
    if (matchIt != similarityMap_.end() && !matchIt->second.empty()) {
        std::string shortTag;
        std::string fullTip = "Matching sibling boards:\n";
        for (size_t i = 0; i < matchIt->second.size(); ++i) {
            if (i > 0) { shortTag += ","; fullTip += "\n"; }
            bool isMir = matchIt->second[i].transform.isMirror();
            shortTag += (isMir ? "M:#" : "=#") + std::to_string(matchIt->second[i].targetBodyId);
            fullTip += "  #" + std::to_string(matchIt->second[i].targetBodyId) +
                       (isMir ? " (Mirror Symmetric)" : " (Identical)");
        }
        placeWrap(ImGui::CalcTextSize(shortTag.c_str()).x + 4.0f, 6.0f * uiScale_);
        ImGui::AlignTextToFramePadding();
        ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "%s", shortTag.c_str());
        if (ImGui::IsItemHovered()) {
            ui::showRichTooltip(tr("Detected Identical / Mirror Siblings"), nullptr, fullTip.c_str());
        }
        if (activeRec->optResult.has_value() && activeRec->optResult->valid && !busy) {
            placeWrap(hdrBtnH, 4.0f * uiScale_);
            if (ui::iconButton(ui::IconId::SyncNow, "##sync_now_btn", hdrBtnH,
                               tr("Sync Now"), nullptr,
                               tr("Immediately copy and map this board's cutout layout to all matching siblings."),
                               false)) {
                std::vector<int> syncedIds;
                syncToSimilarBoards(session, *activeRec, syncedIds);
                if (!syncedIds.empty()) {
                    statusOut = "Synced #" + std::to_string(activeRec->id) + " to " +
                                std::to_string(syncedIds.size()) + " matching board(s).";
                    statusIsErrorOut = false;
                }
            }
        }
    }

    ImGui::Separator();

    // Split into Left 2D Canvas and Right Setup/Results Panel
    ImVec2 avail = ImGui::GetContentRegionAvail();
    float rLo = std::min(360.0f * fs, avail.x * 0.50f);
    float rHi = std::max(rLo, std::min(680.0f * fs, avail.x * 0.55f));
    float rightW = std::clamp(std::max(avail.x * 0.37f, 410.0f * fs), rLo, rHi);
    float leftW = std::max(220.0f, avail.x - rightW - style.ItemSpacing.x);

    ImGui::BeginChild("BoardCanvasPane", ImVec2(leftW, avail.y), true, ImGuiWindowFlags_NoScrollbar);
    renderLeftCanvas(session, *activeRec, statusOut, statusIsErrorOut);
    ImGui::EndChild();

    ImGui::SameLine();

    ImGui::BeginChild("BoardControlsPane", ImVec2(rightW, avail.y), true);
    renderRightControls(session, *activeRec, statusOut, statusIsErrorOut);
    ImGui::EndChild();

    renderDemoModal();
}

void BoardOptView::renderLeftCanvas(LoadedSession& session, BodyRecord& rec, std::string& statusOut, bool& statusIsErrorOut) {
    auto& board = *rec.boardInfo;
    auto& setup = *rec.optSetup;
    if (needsFit_) fitCanvasToBoard(board);

    const bool isSimp    = (setup.config.method == OptMethod::Simp);
    const bool isTruss   = (setup.config.method == OptMethod::HoleTruss);
    const bool isIsogrid = (setup.config.method == OptMethod::Isogrid);

    const ImGuiStyle& style = ImGui::GetStyle();
    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    const float limitX = ImGui::GetWindowContentRegionMax().x;
    const float rowStartX = ImGui::GetCursorPosX();
    float curRightX = rowStartX;
    bool firstBarItem = true;

    auto placeToolWrap = [&](float nextW, float customGap = -1.0f) {
        float gap = (customGap >= 0.0f) ? customGap : style.ItemSpacing.x;
        if (firstBarItem) {
            firstBarItem = false;
            curRightX = rowStartX + nextW;
            return;
        }
        if (curRightX + gap + nextW <= limitX) {
            ImGui::SameLine(0.0f, gap);
            curRightX += gap + nextW;
        } else {
            curRightX = rowStartX + nextW;
        }
    };
    auto placeWrap = [&](float nextW) {
        float prevRight = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x;
        if (prevRight + style.ItemSpacing.x + nextW <= limitX) {
            ImGui::SameLine();
        }
    };
    auto smallBtnW = [&](const char* lbl) -> float {
        return ImGui::CalcTextSize(lbl, nullptr, true).x + style.FramePadding.x * 2.0f;
    };
    auto checkW = [&](const char* lbl) -> float {
        return ImGui::GetFrameHeight() + style.ItemInnerSpacing.x + ImGui::CalcTextSize(lbl, nullptr, true).x;
    };

    const float tBtnPx = std::max(24.0f, 27.0f * uiScale_);

    // Context-aware SolidWorks-style Icon Tool Bar with rich hover descriptions
    auto toolButton = [&](ui::IconId icon, const char* id, CanvasTool t, ImVec4 activeCol,
                          const char* title, const char* details) {
        placeToolWrap(tBtnPx);
        bool active = (tool_ == t);
        if (ui::iconButton(icon, id, tBtnPx, title, nullptr, details, active, activeCol)) {
            tool_ = t;
            pendingCombineIdx_ = -1;
            hasPendingSymStart_ = false;
        }
    };

    toolButton(ui::IconId::ToolInspect, "##tl_inspect", CanvasTool::Inspect,
               ImVec4(0.18f, 0.50f, 0.85f, 1.0f),
               tr("Inspect Tool"),
               tr("Hover over holes, pockets, or symmetry edges to view dimensions and boundary conditions."));
    if (isTruss || isIsogrid) {
        toolButton(ui::IconId::ToolCombinePockets, "##tl_combine", CanvasTool::CombinePockets,
                   ImVec4(0.16f, 0.65f, 0.36f, 1.0f),
                   tr("Combine Adjacent Pockets"),
                   tr("Click Pocket A, then click an adjacent green-highlighted Pocket B to merge them into a larger cutout."));
    }
    toolButton(ui::IconId::ToolSymmetry, "##tl_sym", CanvasTool::DrawSymmetry,
               ImVec4(0.82f, 0.22f, 0.24f, 1.0f),
               tr("Set Symmetry Axis"),
               tr("Click two points or holes on the canvas to define a custom mirror symmetry axis for pockets & FEA."));
    if (isSimp) {
        if (setup.config.autoSimpEnabled) {
            toolButton(ui::IconId::ToolTagRole, "##tl_tagrole", CanvasTool::TagHoleRole,
                       ImVec4(0.22f, 0.68f, 0.45f, 1.0f),
                       tr("Tag Hole Role (Auto-SIMP)"),
                       tr("Click a hole or hole group to cycle its mechanical role: Fixed Support -> Applied Load -> Free."));
        }
        if (!setup.config.autoSimpEnabled || showAdvancedSimp_) {
            toolButton(ui::IconId::ToolSupport, "##tl_sup", CanvasTool::AddSupport,
                       ImVec4(0.18f, 0.66f, 0.34f, 1.0f),
                       tr("Add Fixed Support"),
                       tr("Click a mounting hole to restrain displacement (zero DOF) at that boundary for SIMP FEA."));
            toolButton(ui::IconId::ToolLoad, "##tl_load", CanvasTool::AddLoad,
                       ImVec4(0.82f, 0.24f, 0.24f, 1.0f),
                       tr("Add Applied Force Load"),
                       tr("Click a hole or board point to apply the active (Fx, Fy, Fz) force vector for SIMP FEA."));
        }
    }
    toolButton(ui::IconId::ToolToggleCutout, "##tl_toggle", CanvasTool::ToggleCutout,
               ImVec4(0.82f, 0.48f, 0.14f, 1.0f),
               tr("Cancel / Restore Cutout Pocket"),
               tr("Click any generated pocket to keep that region solid (cancel removal) or restore it as a cutout."));
    toolButton(ui::IconId::ToolKeepIn, "##tl_keepin", CanvasTool::AddKeepIn,
               ImVec4(0.18f, 0.50f, 0.85f, 1.0f),
               tr("Add Keep-In Zone"),
               tr("Click a canvas location to lock a solid circular keep-in boss that optimization cannot cut away."));
    toolButton(ui::IconId::ToolVoid, "##tl_void", CanvasTool::AddVoid,
               ImVec4(0.75f, 0.22f, 0.26f, 1.0f),
               tr("Add Void Zone"),
               tr("Click a canvas location to force a circular empty cutout zone inside the optimized board."));
    toolButton(ui::IconId::ToolEraser, "##tl_eraser", CanvasTool::Erase,
               ImVec4(0.84f, 0.28f, 0.34f, 1.0f),
               tr("Eraser (Click Item to Delete)"),
               tr("Click any green Keep-In pad, red Void circle, manual support/load, or custom symmetry line on the canvas to remove it."));

    placeToolWrap(7.0f, 4.0f * uiScale_);
    ui::ribbonSeparator(tBtnPx);

    const bool busy = running_.load();
    auto undoIt = undoHistory_.find(rec.id);
    const bool hasUndo = (undoIt != undoHistory_.end() && !undoIt->second.empty()) ||
                         hasPendingSymStart_ || pendingCombineIdx_ >= 0;

    if (!ImGui::GetIO().WantTextInput && !busy &&
        ImGui::GetIO().KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Z, false)) {
        undoLastEdit(session, rec, statusOut, statusIsErrorOut);
    }

    placeToolWrap(tBtnPx, 4.0f * uiScale_);
    ImGui::BeginDisabled(busy || !hasUndo);
    if (ui::iconButton(ui::IconId::Undo, "##tl_undo", tBtnPx,
                       tr("Undo Last Edit"), "Ctrl+Z",
                       tr("Step back the previous canvas or pocket edit on this board."))) {
        undoLastEdit(session, rec, statusOut, statusIsErrorOut);
    }
    ImGui::EndDisabled();

    const bool hasManualBcs = (!setup.config.autoSimpEnabled && (!setup.supports.empty() || !setup.loads.empty()));
    const bool hasAnyEdits = !setup.customRegions.empty() || setup.config.useCustomSymmetry || hasManualBcs;
    placeToolWrap(tBtnPx, 4.0f * uiScale_);
    ImGui::BeginDisabled(busy || !hasAnyEdits);
    if (ui::iconButton(ui::IconId::ClearEdits, "##tl_clearedits", tBtnPx,
                       tr("Clear Canvas Edits"), nullptr,
                       tr("Remove void/keep-in circles or custom symmetry line on this board."))) {
        ImGui::OpenPopup("##ClearEditsPopup");
    }
    if (ImGui::BeginPopup("##ClearEditsPopup")) {
        if (ImGui::MenuItem((std::string(tr("Clear All Canvas Edits")) + "###clrAllCvs").c_str())) {
            pushUndoSnapshot(rec);
            setup.customRibs.clear();
            setup.customRegions.clear();
            if (setup.config.useCustomSymmetry) {
                setup.config.customSymmetryAxis = TrussOptimizer::detectSymmetryAxis(board);
                setup.config.useCustomSymmetry = false;
            }
            if (!setup.config.autoSimpEnabled) {
                setup.supports.clear();
                setup.loads.clear();
            }
            hasPendingSymStart_ = false;
            statusOut = "Cleared all canvas edits. Click 'Re-Run Optimization' to rebuild.";
            statusIsErrorOut = false;
        }
        ImGui::Separator();
        char padLbl[128];
        std::snprintf(padLbl, sizeof(padLbl), tr("Clear Keep-In / Void Circles (%zu)"), setup.customRegions.size());
        if (ImGui::MenuItem((std::string(padLbl) + "###clrPads").c_str(), nullptr, false, !setup.customRegions.empty())) {
            pushUndoSnapshot(rec);
            setup.customRegions.clear();
            statusOut = "Cleared Keep-In / Void circles.";
            statusIsErrorOut = false;
        }
        if (ImGui::MenuItem((std::string(tr("Reset Custom Symmetry Line")) + "###clrSym").c_str(), nullptr, false, setup.config.useCustomSymmetry)) {
            pushUndoSnapshot(rec);
            setup.config.customSymmetryAxis = TrussOptimizer::detectSymmetryAxis(board);
            setup.config.useCustomSymmetry = false;
            hasPendingSymStart_ = false;
            statusOut = "Reset to auto-detected symmetry axis.";
            statusIsErrorOut = false;
        }
        if (!setup.config.autoSimpEnabled && (!setup.supports.empty() || !setup.loads.empty())) {
            if (ImGui::MenuItem((std::string(tr("Clear Manual Supports & Loads")) + "###clrBc").c_str())) {
                pushUndoSnapshot(rec);
                setup.supports.clear();
                setup.loads.clear();
                statusOut = "Cleared manual supports and loads.";
                statusIsErrorOut = false;
            }
        }
        ImGui::EndPopup();
    }
    ImGui::EndDisabled();

    placeToolWrap(tBtnPx, 4.0f * uiScale_);
    if (ui::iconButton(ui::IconId::FitView, "##tl_fit", tBtnPx,
                       tr("Fit Board to Canvas"), nullptr,
                       tr("Reset pan and zoom so the entire 2D board profile fits comfortably in the canvas."))) {
        fitCanvasToBoard(board);
    }

    const char* activeToolLabel = tr("Tool: Inspect");
    switch (tool_) {
        case CanvasTool::Inspect:        activeToolLabel = tr("Tool: Inspect"); break;
        case CanvasTool::AddSupport:     activeToolLabel = tr("Tool: Add Support"); break;
        case CanvasTool::AddLoad:        activeToolLabel = tr("Tool: Add Load"); break;
        case CanvasTool::AddKeepIn:      activeToolLabel = tr("Tool: Keep-In"); break;
        case CanvasTool::AddVoid:        activeToolLabel = tr("Tool: Void"); break;
        case CanvasTool::ToggleCutout:   activeToolLabel = tr("Tool: Toggle Cutout"); break;
        case CanvasTool::CombinePockets: activeToolLabel = tr("Tool: Combine Pockets"); break;
        case CanvasTool::DrawSymmetry:   activeToolLabel = tr("Tool: Symmetry Line"); break;
        case CanvasTool::TagHoleRole:    activeToolLabel = tr("Tool: Tag Hole Role"); break;
        case CanvasTool::Erase:          activeToolLabel = tr("Tool: Eraser"); break;
    }
    placeToolWrap(ImGui::CalcTextSize(activeToolLabel).x + 6.0f, 8.0f * uiScale_);
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(ImVec4(0.62f, 0.84f, 1.00f, 1.0f), "%s", activeToolLabel);

    // Display toggles row
    bool firstToggle = true;
    if (isSimp) {
        const char* modeNames[] = {tr("Density"), tr("Stress (MPa)"), tr("Disp (mm)")};
        ImGui::SetNextItemWidth(120.0f * fs);
        int mIdx = static_cast<int>(overlayMode_);
        if (ImGui::Combo("##ovMode", &mIdx, modeNames, 3)) {
            overlayMode_ = static_cast<OverlayMode>(mIdx);
        }
        firstToggle = false;
    }
    const std::string lblCutouts  = std::string(tr("Cutouts")) + "###ovCutouts";
    const std::string lblSkeleton = std::string(tr("Skeleton")) + "###ovSkeleton";
    const std::string lblSymmetry = std::string(tr("Symmetry")) + "###ovSymmetry";
    const std::string lblKeepIn   = std::string(tr("Keep-In")) + "###ovKeepIn";
    const std::string lblLabels   = std::string(tr("Labels")) + "###ovLabels";
    if (!firstToggle) placeWrap(checkW(lblCutouts.c_str()));
    ImGui::Checkbox(lblCutouts.c_str(), &showCutouts_);
    if (!isSimp) {
        placeWrap(checkW(lblSkeleton.c_str()));
        ImGui::Checkbox(lblSkeleton.c_str(), &showTrussLines_);
    }
    placeWrap(checkW(lblSymmetry.c_str()));
    ImGui::Checkbox(lblSymmetry.c_str(), &showSymmetryLine_);
    placeWrap(checkW(lblKeepIn.c_str()));
    ImGui::Checkbox(lblKeepIn.c_str(), &showKeepInRings_);
    placeWrap(checkW(lblLabels.c_str()));
    ImGui::Checkbox(lblLabels.c_str(), &showHoleLabels_);

    // Canvas Area
    ImVec2 cPos = ImGui::GetCursorScreenPos();
    ImVec2 cSize = ImGui::GetContentRegionAvail();
    cSize.x = std::max(50.0f, cSize.x);
    cSize.y = std::max(50.0f, cSize.y);

    ImGui::InvisibleButton("##Board2DCanvas", cSize,
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight |
                               ImGuiButtonFlags_MouseButtonMiddle);
    bool hovered = ImGui::IsItemHovered();

    ImVec2 centerScreen(cPos.x + cSize.x * 0.5f, cPos.y + cSize.y * 0.5f);
    auto worldToScreen = [&](double u, double v) -> ImVec2 {
        return ImVec2(centerScreen.x + (static_cast<float>(u) - panU_) * pixelsPerMm_,
                      centerScreen.y - (static_cast<float>(v) - panV_) * pixelsPerMm_);
    };
    auto screenToWorld = [&](ImVec2 sp) -> Vec2 {
        return {static_cast<double>(panU_ + (sp.x - centerScreen.x) / pixelsPerMm_),
                static_cast<double>(panV_ - (sp.y - centerScreen.y) / pixelsPerMm_)};
    };

    auto findSnappedHole = [&](const Vec2& pt, bool allowLargeCenter) -> const HoleFeature* {
        const HoleFeature* best = nullptr;
        double bestScore = 1e9;
        for (const auto& h : board.holes) {
            double d = std::hypot(pt.x - h.center2d.x, pt.y - h.center2d.y);
            if (h.radiusMm <= 12.0) {
                if (d <= h.radiusMm + 4.0 && d < bestScore) { bestScore = d; best = &h; }
            } else if (allowLargeCenter) {
                double maxR = (tool_ == CanvasTool::TagHoleRole) ? (h.radiusMm + 4.0) : 8.0;
                double sc = d + ((d > 8.0) ? 5.0 : 0.0);
                if (d <= maxR && sc < bestScore) { bestScore = sc; best = &h; }
            } else {
                double rimDist = std::abs(d - h.radiusMm);
                if (rimDist <= 3.0 && (rimDist + 5.0) < bestScore) { bestScore = rimDist + 5.0; best = &h; }
            }
        }
        return best;
    };

    if (rec.optResult.has_value() && rec.optResult->valid &&
        rec.optResult->cutoutEnabled.size() != rec.optResult->smoothedCutouts2d.size()) {
        rec.optResult->cutoutEnabled.assign(rec.optResult->smoothedCutouts2d.size(), 1);
    }

    const HoleFeature* hoveredHole = nullptr;
    int hoveredCutoutIdx = -1;
    int hoveredEraseRegionIdx = -1;
    int hoveredEraseSupIdx = -1;
    int hoveredEraseLoadIdx = -1;
    bool hoveredEraseSym = false;
    Vec2 hoverWorld{};
    bool hasHoverWorld = false;

    if (hovered) {
        ImGuiIO& io = ImGui::GetIO();
        if (io.MouseWheel != 0.0f) {
            pixelsPerMm_ = std::clamp(pixelsPerMm_ * std::pow(1.14f, io.MouseWheel), 0.3f, 50.0f);
        }
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Right) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle)) {
            panU_ -= io.MouseDelta.x / pixelsPerMm_;
            panV_ += io.MouseDelta.y / pixelsPerMm_;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) {
            pendingCombineIdx_ = -1;
            hasPendingSymStart_ = false;
        }

        hoverWorld = screenToWorld(io.MousePos);
        hasHoverWorld = true;

        if (tool_ == CanvasTool::Erase) {
            const double hitTolMm = std::max(3.5, 10.0 / std::max(0.3f, pixelsPerMm_));
            double bestDist = 1e9;
            enum class EraseKind { None, Region, Support, Load, SymLine };
            EraseKind bestKind = EraseKind::None;
            int bestIdx = -1;

            for (size_t i = 0; i < setup.customRegions.size(); ++i) {
                const auto& r = setup.customRegions[i];
                double dCenter = std::hypot(hoverWorld.x - r.center2d.x, hoverWorld.y - r.center2d.y);
                double dEdge = std::abs(dCenter - r.radiusMm);
                if (dCenter <= r.radiusMm + hitTolMm) {
                    double score = (dEdge <= hitTolMm) ? dEdge : (0.5 * dCenter);
                    if (score < bestDist) {
                        bestDist = score;
                        bestKind = EraseKind::Region;
                        bestIdx = static_cast<int>(i);
                    }
                }
            }
            if (isSimp && !setup.config.autoSimpEnabled) {
                for (size_t i = 0; i < setup.supports.size(); ++i) {
                    double d = std::hypot(hoverWorld.x - setup.supports[i].center2d.x,
                                          hoverWorld.y - setup.supports[i].center2d.y);
                    if (d <= setup.supports[i].radiusMm + hitTolMm && d < bestDist) {
                        bestDist = d;
                        bestKind = EraseKind::Support;
                        bestIdx = static_cast<int>(i);
                    }
                }
                for (size_t i = 0; i < setup.loads.size(); ++i) {
                    double d = std::hypot(hoverWorld.x - setup.loads[i].center2d.x,
                                          hoverWorld.y - setup.loads[i].center2d.y);
                    if (d <= setup.loads[i].radiusMm + hitTolMm && d < bestDist) {
                        bestDist = d;
                        bestKind = EraseKind::Load;
                        bestIdx = static_cast<int>(i);
                    }
                }
            }
            if (showSymmetryLine_ && setup.config.useCustomSymmetry && setup.config.customSymmetryAxis.valid) {
                const auto& ax = setup.config.customSymmetryAxis;
                double span = std::max(board.widthMm, board.heightMm) * 0.85 + 20.0;
                double d = distPointToSegment(hoverWorld,
                                              {ax.origin.x - span * ax.dir.x, ax.origin.y - span * ax.dir.y},
                                              {ax.origin.x + span * ax.dir.x, ax.origin.y + span * ax.dir.y});
                if (d <= hitTolMm && d < bestDist) {
                    bestDist = d;
                    bestKind = EraseKind::SymLine;
                }
            }

            if (bestKind == EraseKind::Region) {
                hoveredEraseRegionIdx = bestIdx;
                const auto& r = setup.customRegions[static_cast<size_t>(bestIdx)];
                ImGui::BeginTooltip();
                ImGui::TextColored(ImVec4(1.0f, 0.88f, 0.30f, 1.0f),
                                   "Click to ERASE %s (R=%.1f mm)", r.label.c_str(), r.radiusMm);
                ImGui::EndTooltip();
            } else if (bestKind == EraseKind::Support) {
                hoveredEraseSupIdx = bestIdx;
                ImGui::BeginTooltip();
                ImGui::TextColored(ImVec4(1.0f, 0.88f, 0.30f, 1.0f),
                                   "Click to ERASE %s", setup.supports[static_cast<size_t>(bestIdx)].label.c_str());
                ImGui::EndTooltip();
            } else if (bestKind == EraseKind::Load) {
                hoveredEraseLoadIdx = bestIdx;
                ImGui::BeginTooltip();
                ImGui::TextColored(ImVec4(1.0f, 0.88f, 0.30f, 1.0f),
                                   "Click to ERASE %s", setup.loads[static_cast<size_t>(bestIdx)].label.c_str());
                ImGui::EndTooltip();
            } else if (bestKind == EraseKind::SymLine) {
                hoveredEraseSym = true;
                ImGui::BeginTooltip();
                ImGui::TextColored(ImVec4(1.0f, 0.88f, 0.30f, 1.0f), "Click to RESET Custom Symmetry Line");
                ImGui::EndTooltip();
            }
        } else if ((tool_ == CanvasTool::ToggleCutout || tool_ == CanvasTool::CombinePockets) &&
            rec.optResult.has_value() && rec.optResult->valid) {
            const auto& loops = rec.optResult->smoothedCutouts2d;
            for (size_t k = 0; k < loops.size(); ++k) {
                if (Mesh2D::pointInPolygon(hoverWorld, loops[k])) {
                    hoveredCutoutIdx = static_cast<int>(k);
                    break;
                }
            }
            if (hoveredCutoutIdx >= 0) {
                ImGui::BeginTooltip();
                if (tool_ == CanvasTool::ToggleCutout) {
                    bool en = (rec.optResult->cutoutEnabled[static_cast<size_t>(hoveredCutoutIdx)] != 0);
                    ImGui::Text("Pocket #%d", hoveredCutoutIdx + 1);
                    if (en) ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.25f, 1.0f), "Click to CANCEL (keep full thickness)");
                    else    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "Canceled — Click to RESTORE");
                } else {
                    if (pendingCombineIdx_ < 0) {
                        ImGui::Text("Pocket #%d — Click to select FIRST pocket", hoveredCutoutIdx + 1);
                    } else if (pendingCombineIdx_ == hoveredCutoutIdx) {
                        ImGui::Text("Pocket #%d selected — Click an adjacent GREEN pocket", hoveredCutoutIdx + 1);
                    } else if (TrussOptimizer::arePocketsAdjacent(*rec.optResult, pendingCombineIdx_, hoveredCutoutIdx, 3.5)) {
                        ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.45f, 1.0f),
                                           "Click to COMBINE Pocket #%d + Pocket #%d!", pendingCombineIdx_ + 1, hoveredCutoutIdx + 1);
                    } else {
                        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.40f, 1.0f),
                                           "Not adjacent to Pocket #%d (must share a dividing rib)", pendingCombineIdx_ + 1);
                    }
                }
                ImGui::EndTooltip();
            }
        } else {
            hoveredHole = findSnappedHole(hoverWorld, tool_ == CanvasTool::DrawSymmetry || tool_ == CanvasTool::TagHoleRole);
            if (hoveredHole) {
                ImGui::BeginTooltip();
                ImGui::Text("Hole #%d (D=%.2f mm)", hoveredHole->id, 2.0 * hoveredHole->radiusMm);
                if (!hoveredHole->touchingBodyName.empty()) {
                    ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.5f, 1.0f), "Touches: %s", hoveredHole->touchingBodyName.c_str());
                }
                if (tool_ == CanvasTool::TagHoleRole) {
                    bool isFix = std::find(setup.autoFixedHoleIds.begin(), setup.autoFixedHoleIds.end(), hoveredHole->id) != setup.autoFixedHoleIds.end();
                    bool isLd  = std::find(setup.autoLoadedHoleIds.begin(), setup.autoLoadedHoleIds.end(), hoveredHole->id) != setup.autoLoadedHoleIds.end();
                    if (isFix) {
                        ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.45f, 1.0f), "Role: FIXED ANCHOR (Click -> Change to LOAD)");
                    } else if (isLd) {
                        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.42f, 1.0f), "Role: LOAD INTERFACE (Click -> Change to FREE)");
                    } else {
                        ImGui::TextColored(ImVec4(0.75f, 0.80f, 0.88f, 1.0f), "Role: FREE (Click -> Change to FIXED ANCHOR)");
                    }
                    if (hoveredHole->touchingBodyId >= 0) {
                        ImGui::TextDisabled("Tip: Cycles whole '%s' group (Shift+Click for single hole)",
                                            hoveredHole->touchingBodyName.c_str());
                    }
                }
                ImGui::EndTooltip();
            }
        }

        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !running_.load()) {
            if (tool_ == CanvasTool::Erase) {
                if (hoveredEraseRegionIdx >= 0) {
                    pushUndoSnapshot(rec);
                    std::string erasedLbl = setup.customRegions[static_cast<size_t>(hoveredEraseRegionIdx)].label;
                    setup.customRegions.erase(setup.customRegions.begin() + static_cast<ptrdiff_t>(hoveredEraseRegionIdx));
                    statusOut = "Erased " + erasedLbl + " (Ctrl+Z to undo). Click 'Re-Run Optimization' to apply.";
                    statusIsErrorOut = false;
                } else if (hoveredEraseSupIdx >= 0) {
                    pushUndoSnapshot(rec);
                    setup.supports.erase(setup.supports.begin() + static_cast<ptrdiff_t>(hoveredEraseSupIdx));
                    statusOut = "Erased support (Ctrl+Z to undo).";
                    statusIsErrorOut = false;
                } else if (hoveredEraseLoadIdx >= 0) {
                    pushUndoSnapshot(rec);
                    setup.loads.erase(setup.loads.begin() + static_cast<ptrdiff_t>(hoveredEraseLoadIdx));
                    statusOut = "Erased load (Ctrl+Z to undo).";
                    statusIsErrorOut = false;
                } else if (hoveredEraseSym) {
                    pushUndoSnapshot(rec);
                    setup.config.customSymmetryAxis = TrussOptimizer::detectSymmetryAxis(board);
                    setup.config.useCustomSymmetry = false;
                    statusOut = "Reset custom symmetry line (Ctrl+Z to undo).";
                    statusIsErrorOut = false;
                }
            } else if (tool_ == CanvasTool::ToggleCutout && hoveredCutoutIdx >= 0 && rec.optResult.has_value() && rec.optResult->valid) {
                pushUndoSnapshot(rec);
                auto& res = *rec.optResult;
                auto& flag = res.cutoutEnabled[static_cast<size_t>(hoveredCutoutIdx)];
                flag = flag ? 0 : 1;
                if (setup.config.enforceSymmetry && setup.config.mirrorPocketEdits &&
                    static_cast<size_t>(hoveredCutoutIdx) < res.pocketCells.size()) {
                    int grpId = res.pocketCells[static_cast<size_t>(hoveredCutoutIdx)].symGroupId;
                    if (grpId >= 0) {
                        for (size_t idx = 0; idx < res.pocketCells.size() && idx < res.cutoutEnabled.size(); ++idx) {
                            if (res.pocketCells[idx].symGroupId == grpId) {
                                res.cutoutEnabled[idx] = flag;
                            }
                        }
                    } else {
                        int twin = res.pocketCells[static_cast<size_t>(hoveredCutoutIdx)].mirrorTwinIdx;
                        if (twin >= 0 && static_cast<size_t>(twin) < res.cutoutEnabled.size()) {
                            res.cutoutEnabled[static_cast<size_t>(twin)] = flag;
                        }
                    }
                }
                TrussOptimizer::reverifyActiveCutouts(board, setup, res);
                lastUploadedBoardId_ = -1;
                if (autoApplyToSimilarBoards_) {
                    std::vector<int> syncedIds;
                    syncToSimilarBoards(session, rec, syncedIds);
                }
            } else if (tool_ == CanvasTool::CombinePockets && hoveredCutoutIdx >= 0 && rec.optResult.has_value() && rec.optResult->valid) {
                if (pendingCombineIdx_ < 0) {
                    pendingCombineIdx_ = hoveredCutoutIdx;
                } else if (pendingCombineIdx_ == hoveredCutoutIdx) {
                    pendingCombineIdx_ = -1;
                } else {
                    pushUndoSnapshot(rec);
                    std::string err;
                    if (TrussOptimizer::combinePockets(board, setup, *rec.optResult, pendingCombineIdx_, hoveredCutoutIdx, err)) {
                        statusOut = "Combined adjacent contours! Pockets remaining: " +
                                    std::to_string(rec.optResult->smoothedCutouts2d.size());
                        statusIsErrorOut = false;
                        lastUploadedBoardId_ = -1;
                        if (autoApplyToSimilarBoards_) {
                            std::vector<int> syncedIds;
                            syncToSimilarBoards(session, rec, syncedIds);
                        }
                    } else {
                        if (!undoHistory_[rec.id].empty()) undoHistory_[rec.id].pop_back();
                        statusOut = err;
                        statusIsErrorOut = true;
                    }
                    pendingCombineIdx_ = -1;
                }
            } else if (tool_ == CanvasTool::DrawSymmetry) {
                Vec2 pt = hoveredHole ? hoveredHole->center2d : hoverWorld;
                if (!hasPendingSymStart_) {
                    hasPendingSymStart_ = true;
                    pendingSymPt_ = pt;
                } else {
                    double dx = pt.x - pendingSymPt_.x;
                    double dy = pt.y - pendingSymPt_.y;
                    double len = std::hypot(dx, dy);
                    if (len > 2.0) {
                        pushUndoSnapshot(rec);
                        setup.config.customSymmetryAxis.valid = true;
                        setup.config.customSymmetryAxis.origin = {0.5 * (pendingSymPt_.x + pt.x), 0.5 * (pendingSymPt_.y + pt.y)};
                        setup.config.customSymmetryAxis.dir = {dx / len, dy / len};
                        setup.config.customSymmetryAxis.errorMm = 0.0;
                        setup.config.useCustomSymmetry = true;
                        setup.config.enforceSymmetry = true;
                        statusOut = "Custom symmetry line set! Click 'Re-Run Optimization' to apply.";
                        statusIsErrorOut = false;
                    }
                    hasPendingSymStart_ = false;
                }
            } else if (tool_ == CanvasTool::TagHoleRole && hoveredHole) {
                pushUndoSnapshot(rec);
                std::vector<int> targetIds;
                if (!ImGui::GetIO().KeyShift && hoveredHole->touchingBodyId >= 0) {
                    for (const auto& bh : board.holes) {
                        if (bh.touchingBodyId == hoveredHole->touchingBodyId) {
                            targetIds.push_back(bh.id);
                        }
                    }
                } else {
                    targetIds.push_back(hoveredHole->id);
                }

                auto containsId = [](const std::vector<int>& v, int id) {
                    return std::find(v.begin(), v.end(), id) != v.end();
                };
                auto eraseIds = [&](std::vector<int>& v) {
                    v.erase(std::remove_if(v.begin(), v.end(), [&](int id) { return containsId(targetIds, id); }), v.end());
                };

                bool wasFixed = containsId(setup.autoFixedHoleIds, hoveredHole->id);
                bool wasLoaded = containsId(setup.autoLoadedHoleIds, hoveredHole->id);
                eraseIds(setup.autoFixedHoleIds);
                eraseIds(setup.autoLoadedHoleIds);

                const char* newRoleTxt = "FIXED ANCHOR";
                if (wasFixed) {
                    for (int id : targetIds) setup.autoLoadedHoleIds.push_back(id);
                    newRoleTxt = "LOAD INTERFACE";
                } else if (wasLoaded) {
                    newRoleTxt = "FREE";
                } else {
                    for (int id : targetIds) setup.autoFixedHoleIds.push_back(id);
                }
                setup.autoRolesInitialized = true;
                setup.config.autoSimpEnabled = true;
                SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
                statusOut = "Set " + std::to_string(targetIds.size()) + " hole(s) to " + newRoleTxt + ".";
                statusIsErrorOut = false;
            } else if (tool_ == CanvasTool::AddSupport) {
                pushUndoSnapshot(rec);
                setup.config.autoSimpEnabled = false;
                Vec2 pos = hoveredHole ? hoveredHole->center2d : hoverWorld;
                double rad = hoveredHole ? (hoveredHole->radiusMm + 1.5) : static_cast<double>(newRegionRadius_);
                BoardSupport sup;
                sup.id = static_cast<int>(setup.supports.size()) + 1;
                sup.holeId = hoveredHole ? hoveredHole->id : -1;
                sup.center2d = pos;
                sup.radiusMm = rad;
                sup.label = hoveredHole ? ("H" + std::to_string(hoveredHole->id) + " Support")
                                        : ("Support #" + std::to_string(sup.id));
                setup.supports.push_back(std::move(sup));
            } else if (tool_ == CanvasTool::AddLoad) {
                pushUndoSnapshot(rec);
                setup.config.autoSimpEnabled = false;
                Vec2 pos = hoveredHole ? hoveredHole->center2d : hoverWorld;
                double rad = hoveredHole ? (hoveredHole->radiusMm + 1.5) : static_cast<double>(newRegionRadius_);
                BoardLoad ld;
                ld.id = static_cast<int>(setup.loads.size()) + 1;
                ld.loadCaseIndex = newLoadCase_;
                ld.holeId = hoveredHole ? hoveredHole->id : -1;
                ld.center2d = pos;
                ld.radiusMm = rad;
                ld.fxN = newLoadFx_;
                ld.fyN = newLoadFy_;
                ld.fzN = newLoadFz_;
                ld.label = hoveredHole ? ("H" + std::to_string(hoveredHole->id) + " Load")
                                       : ("Load #" + std::to_string(ld.id));
                setup.loads.push_back(std::move(ld));
            } else if (tool_ == CanvasTool::AddKeepIn || tool_ == CanvasTool::AddVoid) {
                pushUndoSnapshot(rec);
                Vec2 pos = hoveredHole ? hoveredHole->center2d : hoverWorld;
                BoardCustomRegion reg;
                reg.id = static_cast<int>(setup.customRegions.size()) + 1;
                reg.isVoid = (tool_ == CanvasTool::AddVoid);
                reg.center2d = pos;
                reg.radiusMm = static_cast<double>(newRegionRadius_);
                reg.label = reg.isVoid ? ("Void #" + std::to_string(reg.id))
                                       : ("Keep-In #" + std::to_string(reg.id));
                setup.customRegions.push_back(std::move(reg));
            }
        }
    }

    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(cPos, ImVec2(cPos.x + cSize.x, cPos.y + cSize.y), true);

    // Background + grid
    dl->AddRectFilled(cPos, ImVec2(cPos.x + cSize.x, cPos.y + cSize.y), IM_COL32(22, 26, 33, 255));
    double gridStep = (pixelsPerMm_ >= 3.0f) ? 10.0 : 25.0;
    Vec2 wTL = screenToWorld(cPos);
    Vec2 wBR = screenToWorld(ImVec2(cPos.x + cSize.x, cPos.y + cSize.y));
    double uStart = std::floor(std::min(wTL.x, wBR.x) / gridStep) * gridStep;
    double uEnd   = std::ceil(std::max(wTL.x, wBR.x) / gridStep) * gridStep;
    double vStart = std::floor(std::min(wTL.y, wBR.y) / gridStep) * gridStep;
    double vEnd   = std::ceil(std::max(wTL.y, wBR.y) / gridStep) * gridStep;
    for (double u = uStart; u <= uEnd; u += gridStep) {
        dl->AddLine(worldToScreen(u, vStart), worldToScreen(u, vEnd), IM_COL32(38, 44, 54, 255), 1.0f);
    }
    for (double v = vStart; v <= vEnd; v += gridStep) {
        dl->AddLine(worldToScreen(uStart, v), worldToScreen(uEnd, v), IM_COL32(38, 44, 54, 255), 1.0f);
    }

    // Density / FEA heatmap texture
    if (texValid_ && fieldTex_) {
        ImVec2 pMin = worldToScreen(texOriginU_, texOriginV_ + texH_ * texCellSize_);
        ImVec2 pMax = worldToScreen(texOriginU_ + texW_ * texCellSize_, texOriginV_);
        dl->AddImage(static_cast<ImTextureID>(static_cast<uintptr_t>(fieldTex_)),
                     pMin, pMax, ImVec2(0, 1), ImVec2(1, 0));
    }

    // Board outer contour
    if (board.outerContour2d.size() >= 3) {
        std::vector<ImVec2> pts;
        pts.reserve(board.outerContour2d.size());
        for (const auto& p : board.outerContour2d) pts.push_back(worldToScreen(p.x, p.y));
        dl->AddPolyline(pts.data(), static_cast<int>(pts.size()), IM_COL32(90, 180, 255, 255), ImDrawFlags_Closed, 2.2f);
    }

    // Existing CAD inner loops
    for (const auto& loop : board.innerLoops2d) {
        if (loop.size() < 3) continue;
        std::vector<ImVec2> pts;
        pts.reserve(loop.size());
        for (const auto& p : loop) pts.push_back(worldToScreen(p.x, p.y));
        dl->AddPolyline(pts.data(), static_cast<int>(pts.size()), IM_COL32(180, 195, 215, 220), ImDrawFlags_Closed, 1.5f);
    }

    // Holes + Keep-In rings (showing live 1.5x-2.0x D or fixed margin!)
    std::set<int> selHoleSet(setup.selectedTrussHoleIds.begin(), setup.selectedTrussHoleIds.end());
    for (const auto& h : board.holes) {
        ImVec2 hc = worldToScreen(h.center2d.x, h.center2d.y);
        float rPx = static_cast<float>(h.radiusMm) * pixelsPerMm_;
        bool isHov = (hoveredHole && hoveredHole->id == h.id);
        bool isSelForTruss = (!setup.config.useOnlySelectedHoles || selHoleSet.count(h.id) > 0);

        if (showKeepInRings_ && (h.keepIn || h.radiusMm > 10.0)) {
            float outerR = static_cast<float>(effectiveHoleKeepInRadius(h, setup.config)) * pixelsPerMm_;
            dl->AddCircle(hc, outerR, IM_COL32(75, 220, 130, 170), 32, 1.5f);
        }
        ImU32 hCol = isHov ? IM_COL32(255, 235, 60, 255)
                   : (h.radiusMm <= 12.0 && !isSelForTruss) ? IM_COL32(130, 135, 145, 170)
                                                            : IM_COL32(230, 235, 245, 230);
        dl->AddCircle(hc, std::max(2.0f, rPx), hCol, 28, isHov ? 2.8f : 1.4f);
        if (showHoleLabels_) {
            char lbl[32];
            std::snprintf(lbl, sizeof(lbl), "H%d", h.id);
            float halfH = ImGui::GetTextLineHeight() * 0.5f;
            dl->AddText(ImVec2(hc.x + rPx + 3.0f, hc.y - halfH), IM_COL32(215, 230, 255, 210), lbl);
        }
    }

    // Custom user Keep-In / Void pads
    for (size_t i = 0; i < setup.customRegions.size(); ++i) {
        const auto& reg = setup.customRegions[i];
        bool isEraseHov = (static_cast<int>(i) == hoveredEraseRegionIdx);
        ImVec2 rc = worldToScreen(reg.center2d.x, reg.center2d.y);
        float rPx = static_cast<float>(reg.radiusMm) * pixelsPerMm_;
        ImU32 col = isEraseHov ? IM_COL32(255, 235, 60, 255)
                               : (reg.isVoid ? IM_COL32(255, 95, 95, 200) : IM_COL32(60, 230, 140, 210));
        dl->AddCircle(rc, rPx, col, 28, isEraseHov ? 3.5f : 2.0f);
    }

    // Truss / Isogrid skeleton lines
    if (!isSimp && showTrussLines_ && rec.optResult.has_value() && rec.optResult->valid) {
        for (const auto& seg : rec.optResult->trussLines2d) {
            dl->AddLine(worldToScreen(seg.first.x, seg.first.y),
                        worldToScreen(seg.second.x, seg.second.y),
                        IM_COL32(255, 205, 65, 105), 1.1f);
        }
    }

    // Symmetry Line(s) overlay (1 mirror line or N radial rotational symmetry lines)
    if (showSymmetryLine_) {
        SymmetryAxis2D sym = (setup.config.useCustomSymmetry && setup.config.customSymmetryAxis.valid)
                                 ? setup.config.customSymmetryAxis
                                 : (rec.optResult.has_value() && rec.optResult->detectedSymmetry.valid
                                        ? rec.optResult->detectedSymmetry
                                        : setup.config.customSymmetryAxis);
        if (sym.valid) {
            double halfSpan = std::max(board.widthMm, board.heightMm) * 0.85 + 20.0;
            ImU32 sCol = hoveredEraseSym ? IM_COL32(255, 235, 60, 255)
                                         : (setup.config.enforceSymmetry ? IM_COL32(255, 75, 75, 230) : IM_COL32(255, 75, 75, 95));
            float sThick = hoveredEraseSym ? 3.5f : 2.0f;
            if (setup.config.enforceSymmetry && setup.config.useRotationalSymmetry && setup.config.rotationalSymmetryLines >= 2) {
                constexpr double kPiSym = 3.14159265358979323846;
                int rotN = std::clamp(setup.config.rotationalSymmetryLines, 2, 12);
                double baseAng = std::atan2(sym.dir.y, sym.dir.x) + setup.config.rotationalAngleDeg * (kPiSym / 180.0);
                for (int k = 0; k < rotN; ++k) {
                    double a = baseAng + (kPiSym * static_cast<double>(k)) / static_cast<double>(rotN);
                    Vec2 d{std::cos(a), std::sin(a)};
                    Vec2 p1{sym.origin.x - halfSpan * d.x, sym.origin.y - halfSpan * d.y};
                    Vec2 p2{sym.origin.x + halfSpan * d.x, sym.origin.y + halfSpan * d.y};
                    drawDashedLine(dl, worldToScreen(p1.x, p1.y), worldToScreen(p2.x, p2.y),
                                   sCol, sThick, 12.0f, 6.0f);
                }
                dl->AddCircleFilled(worldToScreen(sym.origin.x, sym.origin.y), 4.0f * uiScale_, sCol);
            } else {
                Vec2 p1{sym.origin.x - halfSpan * sym.dir.x, sym.origin.y - halfSpan * sym.dir.y};
                Vec2 p2{sym.origin.x + halfSpan * sym.dir.x, sym.origin.y + halfSpan * sym.dir.y};
                drawDashedLine(dl, worldToScreen(p1.x, p1.y), worldToScreen(p2.x, p2.y),
                               sCol, sThick, 12.0f, 6.0f);
            }
        }
    }
    if (tool_ == CanvasTool::DrawSymmetry && hasPendingSymStart_ && hasHoverWorld) {
        Vec2 endPt = hoveredHole ? hoveredHole->center2d : hoverWorld;
        drawDashedLine(dl, worldToScreen(pendingSymPt_.x, pendingSymPt_.y),
                       worldToScreen(endPt.x, endPt.y), IM_COL32(255, 90, 90, 255), 2.5f);
    }

    // Cutout / Pocket Contours (Cyan for 2D Through-Cut, Amber-Gold for 2.5D Milled Pockets)
    if (showCutouts_ && rec.optResult.has_value() && rec.optResult->valid) {
        const auto& res = *rec.optResult;
        bool is25DResult = (res.mfgModeUsed == ManufacturingMode::Pocket25D);
        ImU32 defaultActiveCol = is25DResult ? IM_COL32(255, 185, 60, 255) : IM_COL32(0, 240, 255, 255);

        for (size_t k = 0; k < res.smoothedCutouts2d.size(); ++k) {
            const auto& loop = res.smoothedCutouts2d[k];
            if (loop.size() < 3) continue;
            bool isEn = (k >= res.cutoutEnabled.size() || res.cutoutEnabled[k] != 0);
            bool isHov = (static_cast<int>(k) == hoveredCutoutIdx);
            bool isCombSel = (tool_ == CanvasTool::CombinePockets && pendingCombineIdx_ == static_cast<int>(k));
            bool isCombAdj = (tool_ == CanvasTool::CombinePockets && pendingCombineIdx_ >= 0 &&
                              TrussOptimizer::arePocketsAdjacent(res, pendingCombineIdx_, static_cast<int>(k), 3.5));

            std::vector<ImVec2> pts;
            pts.reserve(loop.size());
            Vec2 cen{0.0, 0.0};
            for (const auto& p : loop) {
                pts.push_back(worldToScreen(p.x, p.y));
                cen.x += p.x; cen.y += p.y;
            }
            cen.x /= static_cast<double>(loop.size());
            cen.y /= static_cast<double>(loop.size());

            ImU32 lineCol = isCombSel ? IM_COL32(255, 235, 50, 255)
                          : isCombAdj ? IM_COL32(80, 255, 115, 255)
                          : isHov     ? IM_COL32(255, 235, 65, 255)
                          : isEn      ? defaultActiveCol
                                      : IM_COL32(150, 110, 80, 120);
            float thick = (isCombSel || isCombAdj || isHov) ? 3.2f : (isEn ? 2.3f : 1.2f);
            dl->AddPolyline(pts.data(), static_cast<int>(pts.size()), lineCol, ImDrawFlags_Closed, thick);

            if (tool_ == CanvasTool::ToggleCutout || tool_ == CanvasTool::CombinePockets) {
                ImVec2 sc = worldToScreen(cen.x, cen.y);
                char tag[16];
                std::snprintf(tag, sizeof(tag), isEn ? "#%zu" : "#%zu (X)", k + 1);
                ImVec2 tsz = ImGui::CalcTextSize(tag);
                dl->AddText(ImVec2(sc.x - tsz.x * 0.5f, sc.y - tsz.y * 0.5f), lineCol, tag);
            }
        }
    }

    // Supports & Loads overlay (shown ONLY in SIMP FEA layout mode)
    if (isSimp) {
        for (const auto& sup : setup.supports) {
            ImVec2 sc = worldToScreen(sup.center2d.x, sup.center2d.y);
            float rPx = std::max(5.0f, static_cast<float>(sup.radiusMm) * pixelsPerMm_);
            dl->AddCircleFilled(sc, rPx, IM_COL32(40, 210, 95, 75), 24);
            dl->AddCircle(sc, rPx, IM_COL32(60, 245, 115, 255), 24, 2.2f);
            dl->AddTriangleFilled(ImVec2(sc.x, sc.y + 4.0f * uiScale_),
                                  ImVec2(sc.x - 8.0f * uiScale_, sc.y + 16.0f * uiScale_),
                                  ImVec2(sc.x + 8.0f * uiScale_, sc.y + 16.0f * uiScale_),
                                  IM_COL32(60, 245, 115, 235));
        }

        // Group loads by center coordinate so Omnidirectional multi-case loads render cleanly
        struct LoadSite {
            Vec2 center{};
            double radiusMm = 4.0;
            bool hasMultiDir = false;
            bool hasOutOfPlane = false;
            std::vector<const BoardLoad*> singleLoads;
        };
        std::map<std::pair<long long, long long>, LoadSite> loadSites;
        for (const auto& ld : setup.loads) {
            auto key = std::make_pair(std::llround(ld.center2d.x * 2.0), std::llround(ld.center2d.y * 2.0));
            auto& site = loadSites[key];
            site.center = ld.center2d;
            site.radiusMm = std::max(site.radiusMm, ld.radiusMm);
            if (std::abs(ld.fzN) > 1e-6) site.hasOutOfPlane = true;
            site.singleLoads.push_back(&ld);
        }

        for (auto& [key, site] : loadSites) {
            (void)key;
            ImVec2 lc = worldToScreen(site.center.x, site.center.y);
            float rPx = std::max(4.0f, static_cast<float>(site.radiusMm) * pixelsPerMm_);
            dl->AddCircleFilled(lc, rPx, IM_COL32(255, 70, 70, 75), 24);
            dl->AddCircle(lc, rPx, IM_COL32(255, 85, 85, 255), 24, 2.0f);

            int inPlaneCount = 0;
            for (const auto* ld : site.singleLoads) {
                if (std::hypot(ld->fxN, ld->fyN) > 1e-6) inPlaneCount++;
            }
            if (inPlaneCount >= 3) site.hasMultiDir = true;

            if (site.hasMultiDir) {
                const float arm = 18.0f * uiScale_;
                const float head = 5.0f * uiScale_;
                const ImVec2 dirs[4] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                for (const auto& d : dirs) {
                    ImVec2 tip(lc.x + d.x * arm, lc.y + d.y * arm);
                    dl->AddLine(lc, tip, IM_COL32(255, 95, 95, 235), 2.2f);
                    ImVec2 n(-d.y, d.x);
                    dl->AddTriangleFilled(
                        tip,
                        ImVec2(tip.x - d.x * head + n.x * head * 0.6f, tip.y - d.y * head + n.y * head * 0.6f),
                        ImVec2(tip.x - d.x * head - n.x * head * 0.6f, tip.y - d.y * head - n.y * head * 0.6f),
                        IM_COL32(255, 95, 95, 235));
                }
            } else {
                for (const auto* ld : site.singleLoads) {
                    double fInPlane = std::hypot(ld->fxN, ld->fyN);
                    if (fInPlane > 1e-6) {
                        float arm = 34.0f * uiScale_;
                        float ux = static_cast<float>(ld->fxN / fInPlane);
                        float uy = static_cast<float>(-ld->fyN / fInPlane);
                        float dx = ux * arm;
                        float dy = uy * arm;
                        ImVec2 tip(lc.x + dx, lc.y + dy);
                        dl->AddLine(lc, tip, IM_COL32(255, 75, 75, 255), 2.8f);
                        float nx = -uy, ny = ux;
                        float head = 9.0f * uiScale_;
                        float side = 5.5f * uiScale_;
                        dl->AddTriangleFilled(tip,
                                              ImVec2(tip.x - ux * head + nx * side, tip.y - uy * head + ny * side),
                                              ImVec2(tip.x - ux * head - nx * side, tip.y - uy * head - ny * side),
                                              IM_COL32(255, 75, 75, 255));
                    }
                }
            }
            if (site.hasOutOfPlane) {
                dl->AddCircle(lc, 9.0f * uiScale_, IM_COL32(255, 165, 40, 255), 20, 2.2f);
            }
        }
    }

    // Top-left Mode Badge inside Canvas
    {
        char badge[256];
        ImU32 bgCol = IM_COL32(18, 34, 52, 210);
        ImU32 txCol = IM_COL32(105, 210, 255, 255);
        if (setup.config.mfgMode == ManufacturingMode::Pocket25D) {
            double depth = (setup.config.pocketSides == PocketSideMode::DoubleSided)
                               ? std::max(0.0, 0.5 * (board.thicknessMm - setup.config.pocketFloorMm))
                               : std::max(0.0, board.thicknessMm - setup.config.pocketFloorMm);
            std::snprintf(badge, sizeof(badge),
                          tr("MODE 2: 2.5D %s | Floor %.2fmm | Pocket Depth %.2fmm"),
                          (setup.config.pocketSides == PocketSideMode::DoubleSided) ? tr("Double-Sided") : tr("Single-Sided"),
                          setup.config.pocketFloorMm, depth);
            bgCol = IM_COL32(45, 34, 18, 215);
            txCol = IM_COL32(255, 195, 75, 255);
        } else {
            std::snprintf(badge, sizeof(badge), tr("MODE 1: 2D In-Plane Through-Cut (t=%.2fmm)"), board.thicknessMm);
        }
        const float padX = 8.0f * uiScale_;
        const float padY = 4.0f * uiScale_;
        const float margin = 8.0f * uiScale_;
        ImVec2 tsz = ImGui::CalcTextSize(badge);
        ImVec2 rMin(cPos.x + margin, cPos.y + margin);
        ImVec2 rMax(std::min(cPos.x + cSize.x - margin, rMin.x + tsz.x + padX * 2.0f),
                    rMin.y + tsz.y + padY * 2.0f);
        dl->AddRectFilled(rMin, rMax, bgCol, 4.0f * uiScale_);
        dl->AddText(ImVec2(rMin.x + padX, rMin.y + padY), txCol, badge);
    }

    // Bottom hint bar inside canvas
    const char* hint = tr("Right-drag: Pan | Scroll: Zoom");
    if (tool_ == CanvasTool::ToggleCutout)        hint = tr("Toggle Cutout: Click any pocket to cancel (keep solid) or restore it");
    else if (tool_ == CanvasTool::CombinePockets) hint = tr("Combine Pockets: Click Pocket A, then an adjacent GREEN Pocket B to merge");
    else if (tool_ == CanvasTool::DrawSymmetry)   hint = tr("Symmetry Line: Click 2 points/holes to set a custom symmetry axis");
    else if (tool_ == CanvasTool::AddSupport)     hint = tr("Add Support: Click bolt holes to fix boundary nodes for FEA");
    else if (tool_ == CanvasTool::AddLoad)        hint = tr("Add Load: Click hole/point to apply (Fx, Fy, Fz) force for FEA");
    else if (tool_ == CanvasTool::TagHoleRole)    hint = tr("Tag Hole Role: Click a hole/group to cycle Fixed (Green) -> Load (Red) -> Free");
    else if (tool_ == CanvasTool::Erase)          hint = tr("Eraser: Click any void/keep-in circle, support/load, or custom symmetry line to delete (Ctrl+Z to undo)");
    {
        const float lineH = ImGui::GetTextLineHeight();
        const float padX = 6.0f * uiScale_;
        const float padY = 3.0f * uiScale_;
        const float margin = 8.0f * uiScale_;
        ImVec2 hsz = ImGui::CalcTextSize(hint);
        ImVec2 hPos(cPos.x + margin + padX, cPos.y + cSize.y - lineH - margin - padY);
        dl->AddRectFilled(
            ImVec2(cPos.x + margin, hPos.y - padY),
            ImVec2(std::min(cPos.x + cSize.x - margin, hPos.x + hsz.x + padX), cPos.y + cSize.y - margin),
            IM_COL32(16, 20, 26, 185), 3.0f * uiScale_);
        dl->AddText(hPos, IM_COL32(195, 210, 230, 235), hint);
    }

    dl->PopClipRect();
}

void BoardOptView::renderRightControls(LoadedSession& session, BodyRecord& rec, std::string& statusOut, bool& statusIsErrorOut) {
    auto& setup = *rec.optSetup;
    auto& board = *rec.boardInfo;
    bool busy = running_.load();
    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    const bool is25D     = (setup.config.mfgMode == ManufacturingMode::Pocket25D);
    const bool isSimp    = (setup.config.method == OptMethod::Simp);
    const bool isTruss   = (setup.config.method == OptMethod::HoleTruss);
    const bool isIsogrid = (setup.config.method == OptMethod::Isogrid);
    const TopOptConfig sysCfg = makeSystemDefaultConfig(rec);

    // Reserve horizontal room on the right for the per-parameter Fusion-style ⋮ menu button
    ImGui::PushItemWidth(std::clamp(ImGui::GetContentRegionAvail().x * 0.42f, 96.0f * fs, 215.0f * fs));

    // Local helpers attaching the Fusion 360-style ⋮ default menu to any preceding setting
    auto handleDoubleParam = [&](const char* key, const char* dispName,
                                 double& val, double sysVal, const char* fmt,
                                 double clampMin, double clampMax, bool& rebuildFlag) {
        auto it = userNumDefaults_.find(key);
        bool hasU = (it != userNumDefaults_.end());
        char uBuf[48] = "";
        char sBuf[48] = "";
        if (hasU) std::snprintf(uBuf, sizeof(uBuf), fmt, it->second);
        std::snprintf(sBuf, sizeof(sBuf), fmt, sysVal);
        auto act = ui::paramDefaultMenu(key, dispName, hasU, hasU ? uBuf : nullptr, sBuf);
        if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
            userNumDefaults_[key] = val;
            persistUserDefaults();
            defaultsFeedbackMsg_ = std::string("Saved '") + dispName + "' as User Default.";
            statusOut = defaultsFeedbackMsg_;
            statusIsErrorOut = false;
        } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
            val = std::clamp(it->second, clampMin, clampMax);
            rebuildFlag = true;
        } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
            val = std::clamp(sysVal, clampMin, clampMax);
            rebuildFlag = true;
        }
    };

    auto handleBoolParam = [&](const char* key, const char* dispName,
                               bool& val, bool sysVal, bool& rebuildFlag) {
        auto it = userNumDefaults_.find(key);
        bool hasU = (it != userNumDefaults_.end());
        const char* uTxt = hasU ? ((it->second != 0.0) ? tr("ON") : tr("OFF")) : nullptr;
        const char* sTxt = sysVal ? tr("ON") : tr("OFF");
        auto act = ui::paramDefaultMenu(key, dispName, hasU, uTxt, sTxt);
        if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
            userNumDefaults_[key] = val ? 1.0 : 0.0;
            persistUserDefaults();
            defaultsFeedbackMsg_ = std::string("Saved '") + dispName + "' as User Default.";
            statusOut = defaultsFeedbackMsg_;
            statusIsErrorOut = false;
        } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
            val = (it->second != 0.0);
            rebuildFlag = true;
        } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
            val = sysVal;
            rebuildFlag = true;
        }
    };

    auto handleIntParam = [&](const char* key, const char* dispName,
                              int& val, int sysVal, int clampMin, int clampMax, bool& rebuildFlag) {
        auto it = userNumDefaults_.find(key);
        bool hasU = (it != userNumDefaults_.end());
        char uBuf[32] = "";
        char sBuf[32] = "";
        if (hasU) std::snprintf(uBuf, sizeof(uBuf), "%d", static_cast<int>(std::lround(it->second)));
        std::snprintf(sBuf, sizeof(sBuf), "%d", sysVal);
        auto act = ui::paramDefaultMenu(key, dispName, hasU, hasU ? uBuf : nullptr, sBuf);
        if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
            userNumDefaults_[key] = static_cast<double>(val);
            persistUserDefaults();
            defaultsFeedbackMsg_ = std::string("Saved '") + dispName + "' as User Default.";
            statusOut = defaultsFeedbackMsg_;
            statusIsErrorOut = false;
        } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
            val = std::clamp(static_cast<int>(std::lround(it->second)), clampMin, clampMax);
            rebuildFlag = true;
        } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
            val = std::clamp(sysVal, clampMin, clampMax);
            rebuildFlag = true;
        }
    };

    ImGui::Checkbox((std::string(tr("Advanced")) + "###btoAdv").c_str(), &showAdvancedSettings_);
    if (ImGui::IsItemHovered()) {
        ui::showRichTooltip(tr("Show Advanced Settings"), nullptr,
                            tr("Simple (Unchecked): Essential controls only.\nAdvanced (Checked): Hole keep-in, skin width, pitch, manual FEA, and solver tuning."));
    }

    ImGui::SameLine(0.0f, 10.0f * uiScale_);
    ImGui::BeginDisabled(busy);
    if (ImGui::SmallButton((std::string(tr("Defaults")) + "##btoDefs").c_str())) {
        ImGui::OpenPopup("##AllDefaultsPopup");
    }
    if (ImGui::IsItemHovered()) {
        ui::showRichTooltip(tr("User Default Settings"), nullptr,
                            tr("Click any 3-dot icon (or right-click a control) to Save/Reset that parameter, or click here to Save/Reset all parameters at once."));
    }
    if (ImGui::BeginPopup("##AllDefaultsPopup")) {
        if (ImGui::MenuItem((std::string(tr("Save All as User Default")) + "###defSaveAll").c_str())) {
            saveAllAsUserDefaults(setup.config);
            defaultsFeedbackMsg_ = "Saved all defaults.";
            statusOut = defaultsFeedbackMsg_;
            statusIsErrorOut = false;
        }
        if (ImGui::MenuItem((std::string(tr("Reset All to User Default")) + "###defResetUser").c_str(), nullptr, false, hasAnyUserDefaults())) {
            applyUserDefaultsToConfig(setup.config, &board);
            if (setup.config.method == OptMethod::Simp && setup.config.autoSimpEnabled) {
                SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
            }
            defaultsFeedbackMsg_ = "Applied User Defaults.";
        }
        if (ImGui::MenuItem((std::string(tr("Reset All to System Default")) + "###defResetSys").c_str())) {
            TopOptConfig curKeep = setup.config;
            setup.config = sysCfg;
            setup.config.useCustomSymmetry = curKeep.useCustomSymmetry;
            setup.config.customSymmetryAxis = curKeep.customSymmetryAxis;
            if (setup.config.method == OptMethod::Simp && setup.config.autoSimpEnabled) {
                SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
            }
            defaultsFeedbackMsg_ = "Reset to System Defaults.";
        }
        ImGui::Separator();
        if (ImGui::MenuItem((std::string(tr("Clear Saved User Defaults")) + "###defClear").c_str(), nullptr, false, hasAnyUserDefaults())) {
            clearUserDefaults();
            defaultsFeedbackMsg_ = "Cleared User Defaults.";
        }
        ImGui::EndPopup();
    }
    ImGui::EndDisabled();

    if (!defaultsFeedbackMsg_.empty()) {
        ImGui::TextColored(ImVec4(0.45f, 0.88f, 0.60f, 1.0f), "%s", defaultsFeedbackMsg_.c_str());
    }
    ImGui::Separator();

    // 1. Material Preset (Physical constants locked and shown on hover)
    if (ImGui::CollapsingHeader((std::string(tr("Material")) + "###hdrMaterial").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
        auto presets = defaultMaterialPresets();
        setup.config.material = resolveLockedMaterialPreset(setup.config.material.name);
        ImGui::BeginDisabled(busy);
        if (ImGui::BeginCombo((std::string(tr("Material")) + "###cmbMaterial").c_str(), setup.config.material.name.c_str())) {
            for (const auto& p : presets) {
                if (ImGui::Selectable(p.name.c_str(), p.name == setup.config.material.name)) {
                    setup.config.material = p;
                }
            }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) {
            char matTip[192];
            std::snprintf(matTip, sizeof(matTip),
                          "E = %.0f MPa  |  Poisson = %.2f\nDensity = %.0f kg/m3  |  Yield = %.0f MPa\n"
                          "(Locked to verified engineering preset values.)",
                          setup.config.material.youngsModulusMPa,
                          setup.config.material.poissonRatio,
                          setup.config.material.densityKgM3,
                          setup.config.material.yieldStressMPa);
            ui::showRichTooltip(setup.config.material.name.c_str(), nullptr, matTip);
        }
        {
            auto itMat = userStrDefaults_.find("materialName");
            bool hasU = (itMat != userStrDefaults_.end());
            const char* uTxt = hasU ? itMat->second.c_str() : nullptr;
            const char* sTxt = sysCfg.material.name.c_str();
            auto act = ui::paramDefaultMenu("materialName", tr("Material Preset"), hasU, uTxt, sTxt);
            if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
                userStrDefaults_["materialName"] = setup.config.material.name;
                persistUserDefaults();
                defaultsFeedbackMsg_ = "Saved Material '" + setup.config.material.name + "' as User Default.";
                statusOut = defaultsFeedbackMsg_;
                statusIsErrorOut = false;
            } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
                setup.config.material = resolveLockedMaterialPreset(itMat->second);
            } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
                setup.config.material = sysCfg.material;
            }
        }
        if (ImGui::SmallButton((std::string(tr("Apply CNC Defaults")) + "##btoCncDef").c_str())) {
            setup.config.pocketFloorMm = setup.config.material.recMinFloorMm;
            setup.config.holeDiameterMult = setup.config.material.recHoleMult;
            setup.config.useHoleDiameterMult = true;
            setup.config.minRibWidthMm = std::max(setup.config.material.recMinRibMm, 4.0 * setup.config.cncToolRadiusMm);
            if (!setup.config.material.allow25DPocketing) {
                setup.config.mfgMode = ManufacturingMode::Cutout2D;
            }
            if (isSimp && setup.config.autoSimpEnabled) {
                SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
            }
        }
        if (ImGui::IsItemHovered()) {
            ui::showRichTooltip(tr("Apply Material CNC Defaults"), nullptr,
                                tr("Set Pocket Floor, Hole Keep-In, and Min Rib Width to recommended defaults for the selected material."));
        }
        if (is25D && !setup.config.material.allow25DPocketing) {
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f),
                               tr("Warning: %s is laminated - 2D Cutout is recommended to avoid delamination."),
                               setup.config.material.name.c_str());
        }
        ImGui::EndDisabled();
    }

    // 2. Manufacturing Rules & Clearances
    if (ImGui::CollapsingHeader((std::string(tr("CNC & Thickness")) + "###hdrCnc").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::BeginDisabled(busy);
        bool autoNeedsRebuild = false;

        if (is25D) {
            ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.30f, 1.0f), "%s", tr("2.5D Pocketing Setup:"));
            int sIdx = static_cast<int>(setup.config.pocketSides);
            if (ImGui::RadioButton((std::string(tr("Double-Sided (Anti-Warp)")) + "##btoSideDbl").c_str(), &sIdx, 0)) setup.config.pocketSides = PocketSideMode::DoubleSided;
            ImGui::SameLine();
            if (ImGui::RadioButton((std::string(tr("Single-Sided (Flat Back)")) + "##btoSideSgl").c_str(), &sIdx, 1)) setup.config.pocketSides = PocketSideMode::SingleSided;
            {
                auto sideLabel = [](int v) -> const char* { return (v == 1) ? tr("Single-Sided") : tr("Double-Sided"); };
                auto it = userNumDefaults_.find("pocketSides");
                bool hasU = (it != userNumDefaults_.end());
                const char* uTxt = hasU ? sideLabel(static_cast<int>(std::lround(it->second))) : nullptr;
                const char* sTxt = sideLabel(static_cast<int>(sysCfg.pocketSides));
                auto act = ui::paramDefaultMenu("pocketSides", tr("2.5D Pocketing Setup:"), hasU, uTxt, sTxt);
                if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
                    userNumDefaults_["pocketSides"] = static_cast<double>(setup.config.pocketSides);
                    persistUserDefaults();
                    defaultsFeedbackMsg_ = "Saved '2.5D Pocket Sides' as User Default.";
                    statusOut = defaultsFeedbackMsg_;
                    statusIsErrorOut = false;
                } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
                    setup.config.pocketSides = static_cast<PocketSideMode>(std::clamp(static_cast<int>(std::lround(it->second)), 0, 1));
                } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
                    setup.config.pocketSides = sysCfg.pocketSides;
                }
            }

            float fl = static_cast<float>(setup.config.pocketFloorMm);
            if (ImGui::InputFloat((std::string(tr("Pocket Floor (mm)")) + "###inFloor").c_str(), &fl, 0.25f, 0.5f, "%.2f")) {
                setup.config.pocketFloorMm = std::clamp(static_cast<double>(fl), 0.5, std::max(0.5, board.thicknessMm - 0.5));
            }
            {
                bool dummyRebuild = false;
                handleDoubleParam("pocketFloorMm", tr("Pocket Floor (mm)"), setup.config.pocketFloorMm,
                                  sysCfg.pocketFloorMm, "%.2f mm", 0.5, std::max(0.5, board.thicknessMm - 0.5), dummyRebuild);
            }
            if (setup.config.pocketFloorMm < 1.5) {
                ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.25f, 1.0f),
                                   "%s", tr("Chatter Warning: CNC Al floor should be >= 1.50 mm."));
            }
            if (board.thicknessMm <= setup.config.pocketFloorMm + 0.4) {
                ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.32f, 1.0f),
                                   tr("Board is too thin (t=%.2fmm) for %.2fmm floor; will cut through."),
                                   board.thicknessMm, setup.config.pocketFloorMm);
            } else {
                double depth = (setup.config.pocketSides == PocketSideMode::DoubleSided)
                                   ? 0.5 * (board.thicknessMm - setup.config.pocketFloorMm)
                                   : (board.thicknessMm - setup.config.pocketFloorMm);
                ImGui::Text(tr("  Pocket Depth: %.2f mm (%s)"),
                            depth, (setup.config.pocketSides == PocketSideMode::DoubleSided) ? tr("per side") : tr("top side"));
            }
            ImGui::Separator();
        }

        if (showAdvancedSettings_) {
            // Hole Keep-In Rule (1.5x-2.0x D vs Fixed mm)
            if (ImGui::Checkbox((std::string(tr("Freeze Hole Keep-In (1.5x-2.0x D)")) + "###chkHoleMult").c_str(), &setup.config.useHoleDiameterMult)) {
                autoNeedsRebuild = true;
            }
            handleBoolParam("useHoleDiameterMult", tr("Freeze Hole Keep-In"),
                            setup.config.useHoleDiameterMult, sysCfg.useHoleDiameterMult, autoNeedsRebuild);
            if (setup.config.useHoleDiameterMult) {
                float mult = static_cast<float>(setup.config.holeDiameterMult);
                if (ImGui::SliderFloat((std::string(tr("Hole Keep-In Mult")) + "###slHoleMult").c_str(), &mult, 1.40f, 2.20f, "%.2fx Dia")) {
                    setup.config.holeDiameterMult = mult;
                    autoNeedsRebuild = true;
                }
                handleDoubleParam("holeDiameterMult", tr("Hole Keep-In Mult"), setup.config.holeDiameterMult,
                                  sysCfg.holeDiameterMult, "%.2fx", 1.40, 2.20, autoNeedsRebuild);
            } else {
                float hMarg = static_cast<float>(setup.config.holeMarginMm);
                if (ImGui::InputFloat((std::string(tr("Hole Boundary Dist (mm)")) + "###inHoleDist").c_str(), &hMarg, 0.5f, 1.0f, "%.2f")) {
                    setup.config.holeMarginMm = std::clamp(static_cast<double>(hMarg), 0.5, 25.0);
                    autoNeedsRebuild = true;
                }
                handleDoubleParam("holeMarginMm", tr("Hole Boundary Dist (mm)"), setup.config.holeMarginMm,
                                  sysCfg.holeMarginMm, "%.2f mm", 0.5, 25.0, autoNeedsRebuild);
            }

            float rim = static_cast<float>(setup.config.edgeKeepInMm);
            if (ImGui::InputFloat((std::string(tr("Outer Skin Width (mm)")) + "###inEdgeSkin").c_str(), &rim, 0.5f, 1.0f, "%.2f")) {
                setup.config.edgeKeepInMm = std::clamp(static_cast<double>(rim), 0.0, 30.0);
            }
            {
                bool dummyRebuild = false;
                handleDoubleParam("edgeKeepInMm", tr("Outer Skin Width (mm)"), setup.config.edgeKeepInMm,
                                  sysCfg.edgeKeepInMm, "%.2f mm", 0.0, 30.0, dummyRebuild);
            }
        }

        float toolR = static_cast<float>(setup.config.cncToolRadiusMm);
        if (ImGui::InputFloat((std::string(tr("Min Cutout R (Endmill)")) + "###inToolR").c_str(), &toolR, 0.25f, 1.0f, "%.2f")) {
            setup.config.cncToolRadiusMm = std::clamp(static_cast<double>(toolR), 0.2, 15.0);
        }
        {
            bool dummyRebuild = false;
            handleDoubleParam("cncToolRadiusMm", tr("Min Cutout R (Endmill)"), setup.config.cncToolRadiusMm,
                              sysCfg.cncToolRadiusMm, "%.2f mm", 0.2, 15.0, dummyRebuild);
        }
        float rib = static_cast<float>(setup.config.minRibWidthMm);
        if (ImGui::InputFloat((std::string(tr("Strut / Rib Width (mm)")) + "###inRibW").c_str(), &rib, 0.5f, 1.0f, "%.2f")) {
            setup.config.minRibWidthMm = std::clamp(static_cast<double>(rib), 1.5, 30.0);
            autoNeedsRebuild = true;
        }
        handleDoubleParam("minRibWidthMm", tr("Strut / Rib Width (mm)"), setup.config.minRibWidthMm,
                          sysCfg.minRibWidthMm, "%.2f mm", 1.5, 30.0, autoNeedsRebuild);

        // Design Rule check: minimum strut width >= 2 * tool diameter (= 4 * R_min)
        double minRecRib = 4.0 * setup.config.cncToolRadiusMm;
        if (setup.config.minRibWidthMm + 0.05 < minRecRib) {
            ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.25f, 1.0f),
                               tr("Rule: Rib (%.1fmm) < 2x Tool Dia (%.1fmm)"),
                               setup.config.minRibWidthMm, minRecRib);
            ImGui::SameLine();
            if (ImGui::SmallButton((std::string(tr("Fix")) + "##btoFixRib").c_str())) {
                setup.config.minRibWidthMm = minRecRib;
                autoNeedsRebuild = true;
            }
        }

        if (isSimp && setup.config.autoSimpEnabled) {
            ImGui::Separator();
            ImGui::Text("%s", tr("Weight Goal:"));
            const char* goalNames[] = {tr("Heavy (60%)"), tr("Balanced (45%)"), tr("Light (30%)")};
            for (int gi = 0; gi < 3; ++gi) {
                if (gi > 0) ImGui::SameLine();
                bool active = (static_cast<int>(setup.config.autoSimpGoal) == gi);
                if (active) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.54f, 0.84f, 1.0f));
                char gBtn[96];
                std::snprintf(gBtn, sizeof(gBtn), "%s###goal_%d", goalNames[gi], gi);
                if (ImGui::SmallButton(gBtn)) {
                    setup.config.autoSimpGoal = static_cast<AutoSimpWeightGoal>(gi);
                    autoNeedsRebuild = true;
                }
                if (active) ImGui::PopStyleColor();
            }
            {
                auto it = userNumDefaults_.find("autoSimpGoal");
                bool hasU = (it != userNumDefaults_.end());
                const char* uTxt = hasU ? goalNames[std::clamp(static_cast<int>(std::lround(it->second)), 0, 2)] : nullptr;
                const char* sTxt = goalNames[static_cast<int>(sysCfg.autoSimpGoal)];
                auto act = ui::paramDefaultMenu("autoSimpGoal", tr("Weight Goal:"), hasU, uTxt, sTxt, false);
                if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
                    userNumDefaults_["autoSimpGoal"] = static_cast<double>(setup.config.autoSimpGoal);
                    persistUserDefaults();
                    defaultsFeedbackMsg_ = "Saved 'Weight Goal' as User Default.";
                    statusOut = defaultsFeedbackMsg_;
                    statusIsErrorOut = false;
                } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
                    setup.config.autoSimpGoal = static_cast<AutoSimpWeightGoal>(std::clamp(static_cast<int>(std::lround(it->second)), 0, 2));
                    autoNeedsRebuild = true;
                } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
                    setup.config.autoSimpGoal = sysCfg.autoSimpGoal;
                    autoNeedsRebuild = true;
                }
            }
            if (showAdvancedSettings_) {
                ImGui::TextDisabled(tr("Auto Mesh: %.1f mm | %d iters | Heaviside 0/1"),
                                    setup.config.elementSizeMm, setup.config.maxIterations);
            }
        } else if (showAdvancedSettings_) {
            ImGui::Separator();
            if (isTruss) {
                float bStep = static_cast<float>(setup.config.trussBoundaryStepMm);
                if (ImGui::SliderFloat((std::string(tr("Edge Node Step (mm)")) + "###slBStep").c_str(), &bStep, 20.0f, 100.0f, "%.0f")) {
                    setup.config.trussBoundaryStepMm = bStep;
                }
                bool dummyRebuild = false;
                handleDoubleParam("trussBoundaryStepMm", tr("Edge Node Step (mm)"), setup.config.trussBoundaryStepMm,
                                  sysCfg.trussBoundaryStepMm, "%.0f mm", 20.0, 100.0, dummyRebuild);
            } else if (isIsogrid) {
                float pitch = static_cast<float>(setup.config.isogridPitchMm);
                if (ImGui::SliderFloat((std::string(tr("Isogrid Pitch (mm)")) + "###slIsoPitch").c_str(), &pitch, 12.0f, 70.0f, "%.1f")) {
                    setup.config.isogridPitchMm = pitch;
                }
                bool dummyRebuild = false;
                handleDoubleParam("isogridPitchMm", tr("Isogrid Pitch (mm)"), setup.config.isogridPitchMm,
                                  sysCfg.isogridPitchMm, "%.1f mm", 12.0, 70.0, dummyRebuild);
                if (!setup.config.enforceSymmetry) {
                    float ang = static_cast<float>(setup.config.isogridAngleDeg);
                    if (ImGui::SliderFloat((std::string(tr("Lattice Angle (deg)")) + "###slLatAng").c_str(), &ang, -60.0f, 60.0f, "%.0f")) {
                        setup.config.isogridAngleDeg = ang;
                    }
                    handleDoubleParam("isogridAngleDeg", tr("Lattice Angle (deg)"), setup.config.isogridAngleDeg,
                                      sysCfg.isogridAngleDeg, "%.0f deg", -60.0, 60.0, dummyRebuild);
                }
            } else if (isSimp) {
                float vf = static_cast<float>(setup.config.volumeFraction * 100.0);
                if (ImGui::SliderFloat((std::string(tr("Target Solid %")) + "###slVf").c_str(), &vf, 15.0f, 85.0f, "%.0f%%")) {
                    setup.config.volumeFraction = vf / 100.0;
                }
                bool dummyRebuild = false;
                {
                    auto it = userNumDefaults_.find("volumeFraction");
                    bool hasU = (it != userNumDefaults_.end());
                    char uBuf[32] = "", sBuf[32] = "";
                    if (hasU) std::snprintf(uBuf, sizeof(uBuf), "%.0f%%", it->second * 100.0);
                    std::snprintf(sBuf, sizeof(sBuf), "%.0f%%", sysCfg.volumeFraction * 100.0);
                    auto act = ui::paramDefaultMenu("volumeFraction", tr("Target Solid %"), hasU, hasU ? uBuf : nullptr, sBuf);
                    if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
                        userNumDefaults_["volumeFraction"] = setup.config.volumeFraction;
                        persistUserDefaults();
                        defaultsFeedbackMsg_ = "Saved 'Target Solid %' as User Default.";
                        statusOut = defaultsFeedbackMsg_;
                        statusIsErrorOut = false;
                    } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
                        setup.config.volumeFraction = std::clamp(it->second, 0.15, 0.85);
                    } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
                        setup.config.volumeFraction = sysCfg.volumeFraction;
                    }
                }
                float h = static_cast<float>(setup.config.elementSizeMm);
                if (ImGui::SliderFloat((std::string(tr("Mesh Size (mm)")) + "###slMeshSz").c_str(), &h, 0.6f, 4.0f, "%.2f")) {
                    setup.config.elementSizeMm = h;
                }
                handleDoubleParam("elementSizeMm", tr("Mesh Size (mm)"), setup.config.elementSizeMm,
                                  sysCfg.elementSizeMm, "%.2f mm", 0.6, 4.0, dummyRebuild);
                ImGui::SliderInt((std::string(tr("Max Iterations")) + "###slMaxIt").c_str(), &setup.config.maxIterations, 20, 140);
                handleIntParam("maxIterations", tr("Max Iterations"), setup.config.maxIterations,
                               sysCfg.maxIterations, 20, 140, dummyRebuild);
                ImGui::Checkbox((std::string(tr("Heaviside 0/1 Projection")) + "###chkHeav").c_str(), &setup.config.useHeavisideProjection);
                handleBoolParam("useHeavisideProjection", tr("Heaviside 0/1 Projection"),
                                setup.config.useHeavisideProjection, sysCfg.useHeavisideProjection, dummyRebuild);
            }
        }

        if (autoNeedsRebuild && isSimp && setup.config.autoSimpEnabled) {
            SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
        }

        if (showAdvancedSettings_ && (tool_ == CanvasTool::AddKeepIn || tool_ == CanvasTool::AddVoid)) {
            ImGui::SliderFloat((std::string(tr("Custom Pad Radius (mm)")) + "###slPadR").c_str(), &newRegionRadius_, 2.0f, 25.0f, "%.1f");
        }
        if (showAdvancedSettings_ && !setup.customRegions.empty()) {
            ImGui::Text(tr("Custom Keep-In / Void Pads (%zu):"), setup.customRegions.size());
            for (size_t i = 0; i < setup.customRegions.size(); ++i) {
                ImGui::PushID(static_cast<int>(3000 + i));
                auto& r = setup.customRegions[i];
                ImGui::Text("%s R=%.1fmm", r.label.c_str(), r.radiusMm);
                ImGui::SameLine();
                if (ImGui::SmallButton("X")) {
                    setup.customRegions.erase(setup.customRegions.begin() + static_cast<ptrdiff_t>(i));
                    ImGui::PopID();
                    break;
                }
                ImGui::PopID();
            }
        }
        ImGui::EndDisabled();
    }

    // Shared Symmetry UI helper (used by both Truss/Isogrid and Auto-SIMP sections)
    auto renderSymmetryControls = [&](const char* uidTag, bool allowEditMirrorToggle) {
        bool dummyRebuild = false;
        std::string symChk = std::string(tr("Symmetry (C1=C2)")) + "###sym_" + uidTag;
        ImGui::Checkbox(symChk.c_str(), &setup.config.enforceSymmetry);
        if (ImGui::IsItemHovered()) {
            ui::showRichTooltip(tr("Enforce Symmetric Contours (C1 = C2 / D_N)"), nullptr,
                                tr("Mirror or rotationally replicate cutouts across symmetry lines."));
        }
        handleBoolParam("enforceSymmetry", tr("Symmetry (C1=C2)"),
                        setup.config.enforceSymmetry, sysCfg.enforceSymmetry, dummyRebuild);
        if (!setup.config.enforceSymmetry) return;

        SymmetryAxis2D curSym = (setup.config.useCustomSymmetry && setup.config.customSymmetryAxis.valid)
                                    ? setup.config.customSymmetryAxis
                                    : (rec.optResult.has_value() && rec.optResult->detectedSymmetry.valid
                                           ? rec.optResult->detectedSymmetry
                                           : setup.config.customSymmetryAxis);
        if (!curSym.valid && !setup.config.useCustomSymmetry) {
            curSym = TrussOptimizer::detectSymmetryAxis(board);
        }

        if (curSym.isCircular && curSym.detectedRotOrder == 0) {
            ImGui::TextColored(ImVec4(0.38f, 0.90f, 1.0f, 1.0f),
                               "%s", tr("Shape: Circular (infinite lines) — select N below"));
        } else if (curSym.isCircular && curSym.detectedRotOrder >= 2) {
            ImGui::TextColored(ImVec4(0.38f, 0.90f, 1.0f, 1.0f),
                               tr("Shape: Circular + %d-fold Bolt Symmetry"), curSym.detectedRotOrder);
        } else if (curSym.detectedRotOrder >= 2) {
            ImGui::TextColored(ImVec4(0.40f, 0.90f, 0.55f, 1.0f),
                               tr("Axis: %d-fold Rotational (err=%.2f mm)"), curSym.detectedRotOrder, curSym.errorMm);
        } else if (curSym.valid) {
            ImGui::TextColored(ImVec4(0.40f, 0.90f, 0.55f, 1.0f), tr("Axis: %s (err=%.2f mm)"),
                               setup.config.useCustomSymmetry ? tr("Custom User Line") : tr("Auto-Detected (1 line)"),
                               curSym.errorMm);
        } else {
            ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.30f, 1.0f),
                               "%s", tr("No auto-symmetry found. Click 'Draw Line' to set one."));
        }

        std::string rotChk = std::string(tr("Rotational (N-fold)")) + "###rot_" + uidTag;
        ImGui::Checkbox(rotChk.c_str(), &setup.config.useRotationalSymmetry);
        if (ImGui::IsItemHovered()) {
            ui::showRichTooltip(tr("Rotational / Radial Symmetry (D_N)"), nullptr,
                                tr("Use N radial symmetry lines around the board center (spokes/sectors).\nEssential for circular disks, hubs, flanges, and wheels."));
        }
        handleBoolParam("useRotationalSymmetry", tr("Rotational (N-fold)"),
                        setup.config.useRotationalSymmetry, sysCfg.useRotationalSymmetry, dummyRebuild);

        if (setup.config.useRotationalSymmetry) {
            std::string nLbl = std::string(tr("Sym Lines (N)")) + "###symN_" + uidTag;
            if (ImGui::SliderInt(nLbl.c_str(), &setup.config.rotationalSymmetryLines, 2, 12)) {
                setup.config.rotationalSymmetryLines = std::clamp(setup.config.rotationalSymmetryLines, 2, 12);
            }
            handleIntParam("rotationalSymmetryLines", tr("Sym Lines (N)"),
                           setup.config.rotationalSymmetryLines, sysCfg.rotationalSymmetryLines, 2, 12, dummyRebuild);

            ImGui::TextDisabled("%s", tr("Quick:"));
            for (int q : {3, 4, 5, 6, 8}) {
                ImGui::SameLine(0.0f, 4.0f * uiScale_);
                char qBuf[16];
                std::snprintf(qBuf, sizeof(qBuf), "%d##%s_%d", q, uidTag, q);
                bool activeQ = (setup.config.rotationalSymmetryLines == q);
                if (activeQ) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.50f, 0.85f, 1.0f));
                if (ImGui::SmallButton(qBuf)) setup.config.rotationalSymmetryLines = q;
                if (activeQ) ImGui::PopStyleColor();
            }

            if (showAdvancedSettings_) {
                std::string angLbl = std::string(tr("Axis Angle (deg)")) + "###symAng_" + uidTag;
                float angDeg = static_cast<float>(setup.config.rotationalAngleDeg);
                if (ImGui::SliderFloat(angLbl.c_str(), &angDeg, 0.0f, 180.0f, "%.0f deg")) {
                    setup.config.rotationalAngleDeg = std::clamp(static_cast<double>(angDeg), 0.0, 180.0);
                }
                handleDoubleParam("rotationalAngleDeg", tr("Axis Angle (deg)"),
                                  setup.config.rotationalAngleDeg, sysCfg.rotationalAngleDeg, "%.0f deg", 0.0, 180.0, dummyRebuild);
            }
        }

        if (allowEditMirrorToggle && showAdvancedSettings_) {
            std::string mirLbl = std::string(tr("Mirror Cancel & Combine Edits")) + "###mir_" + uidTag;
            ImGui::Checkbox(mirLbl.c_str(), &setup.config.mirrorPocketEdits);
            handleBoolParam("mirrorPocketEdits", tr("Mirror Cancel & Combine Edits"),
                            setup.config.mirrorPocketEdits, sysCfg.mirrorPocketEdits, dummyRebuild);
        }

        std::string autoBtn = std::string(tr("Auto-Detect Axis")) + "###symAuto_" + uidTag;
        if (ImGui::SmallButton(autoBtn.c_str())) {
            setup.config.customSymmetryAxis = TrussOptimizer::detectSymmetryAxis(board);
            setup.config.useCustomSymmetry = false;
            if (setup.config.customSymmetryAxis.isCircular || setup.config.customSymmetryAxis.detectedRotOrder >= 2) {
                setup.config.useRotationalSymmetry = true;
                int ord = setup.config.customSymmetryAxis.detectedRotOrder;
                if (ord >= 2 && ord <= 12) setup.config.rotationalSymmetryLines = ord;
            }
        }
        ImGui::SameLine();
        std::string drawBtn = std::string(tr("Draw Line")) + "###symDraw_" + uidTag;
        if (ImGui::SmallButton(drawBtn.c_str())) {
            tool_ = CanvasTool::DrawSymmetry;
            hasPendingSymStart_ = false;
        }
    };

    // 3. Context-Sensitive Panel: Symmetry & Holes (Truss/Isogrid) OR Auto-SIMP (SIMP FEA)
    if (!isSimp) {
        if (ImGui::CollapsingHeader((std::string(tr("Symmetry")) + "###hdrSym").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::BeginDisabled(busy);
            bool dummyRebuild = false;
            renderSymmetryControls("truss", true);

            if (isTruss && showAdvancedSettings_) {
                ImGui::Checkbox((std::string(tr("Auto-Merge Skinny Slivers (Uniform)")) + "###chkSliver").c_str(), &setup.config.trussUniformSliverMerge);
                handleBoolParam("trussUniformSliverMerge", tr("Auto-Merge Skinny Slivers"),
                                setup.config.trussUniformSliverMerge, sysCfg.trussUniformSliverMerge, dummyRebuild);
                ImGui::Checkbox((std::string(tr("Only Connect Selected Holes")) + "###chkSelHoles").c_str(), &setup.config.useOnlySelectedHoles);
                handleBoolParam("useOnlySelectedHoles", tr("Only Connect Selected Holes"),
                                setup.config.useOnlySelectedHoles, sysCfg.useOnlySelectedHoles, dummyRebuild);
                if (ImGui::TreeNode((std::string(tr("Select Truss Holes")) + "###tnTrussHoles").c_str())) {
                    if (ImGui::SmallButton((std::string(tr("Select All")) + "##btoSelAll").c_str())) {
                        setup.selectedTrussHoleIds.clear();
                        for (const auto& h : board.holes) {
                            if (h.radiusMm <= 12.0) setup.selectedTrussHoleIds.push_back(h.id);
                        }
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton((std::string(tr("Clear All")) + "##btoClrAll").c_str())) setup.selectedTrussHoleIds.clear();

                    const float treeW = ImGui::GetContentRegionAvail().x;
                    const bool twoCols = (treeW >= 260.0f * fs);
                    const float col2X = ImGui::GetCursorPosX() + std::max(140.0f * fs, treeW * 0.50f);
                    int colIdx = 0;
                    for (const auto& h : board.holes) {
                        if (h.radiusMm > 12.0) continue;
                        auto it = std::find(setup.selectedTrussHoleIds.begin(), setup.selectedTrussHoleIds.end(), h.id);
                        bool sel = (it != setup.selectedTrussHoleIds.end());
                        char lbl[48];
                        std::snprintf(lbl, sizeof(lbl), "H%d (D%.1f)##sh%d", h.id, 2.0 * h.radiusMm, h.id);
                        if (ImGui::Checkbox(lbl, &sel)) {
                            if (sel && it == setup.selectedTrussHoleIds.end()) setup.selectedTrussHoleIds.push_back(h.id);
                            else if (!sel && it != setup.selectedTrussHoleIds.end()) setup.selectedTrussHoleIds.erase(it);
                        }
                        if (twoCols && (colIdx % 2) == 0) ImGui::SameLine(col2X);
                        colIdx++;
                    }
                    if (twoCols && (colIdx % 2) == 1) ImGui::NewLine();
                    ImGui::TreePop();
                }
            }
            ImGui::EndDisabled();
        }
    } else {
        if (ImGui::CollapsingHeader((std::string(tr("Auto-SIMP")) + "###hdrAutoSimp").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::BeginDisabled(busy);
            if (showAdvancedSettings_) {
                bool autoModeRebuild = false;
                if (ImGui::Checkbox((std::string(tr("Auto-SIMP Mode (Recommended)")) + "###chkAutoSimp").c_str(), &setup.config.autoSimpEnabled)) {
                    autoModeRebuild = true;
                }
                handleBoolParam("autoSimpEnabled", tr("Auto-SIMP Mode"),
                                setup.config.autoSimpEnabled, sysCfg.autoSimpEnabled, autoModeRebuild);
                if (autoModeRebuild && setup.config.autoSimpEnabled) {
                    if (!setup.autoRolesInitialized) {
                        SimpOptimizer::initializeAutoSetup(board, setup);
                    } else {
                        SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
                    }
                }
            } else if (!setup.config.autoSimpEnabled) {
                ImGui::TextDisabled("%s", tr("Manual FEA boundary conditions active."));
                if (ImGui::SmallButton((std::string(tr("Reset to 1-Click Auto-SIMP")) + "###btnRstAutoSimp").c_str())) {
                    setup.config.autoSimpEnabled = true;
                    SimpOptimizer::initializeAutoSetup(board, setup);
                }
            }

            if (setup.config.autoSimpEnabled) {
                const char* scenNames[] = {
                    tr("Omnidirectional Stiffness (Default)"),
                    tr("In-Plane Pull / Push (Axial)"),
                    tr("Transverse Shear / Bending"),
                    tr("Bearing / Shaft Torque"),
                    tr("Out-of-Plane Bending (2.5D)")
                };
                int sIdx = static_cast<int>(setup.config.autoSimpScenario);
                if (ImGui::Combo((std::string(tr("Load Scenario")) + "###cmbLoadScen").c_str(), &sIdx, scenNames, 5)) {
                    setup.config.autoSimpScenario = static_cast<AutoSimpScenario>(sIdx);
                    SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
                }
                {
                    auto it = userNumDefaults_.find("autoSimpScenario");
                    bool hasU = (it != userNumDefaults_.end());
                    const char* uTxt = hasU ? scenNames[std::clamp(static_cast<int>(std::lround(it->second)), 0, 4)] : nullptr;
                    const char* sTxt = scenNames[static_cast<int>(sysCfg.autoSimpScenario)];
                    auto act = ui::paramDefaultMenu("autoSimpScenario", tr("Load Scenario"), hasU, uTxt, sTxt);
                    if (act == ui::ParamDefaultAction::SaveAsUserDefault) {
                        userNumDefaults_["autoSimpScenario"] = static_cast<double>(setup.config.autoSimpScenario);
                        persistUserDefaults();
                        defaultsFeedbackMsg_ = "Saved 'Load Scenario' as User Default.";
                        statusOut = defaultsFeedbackMsg_;
                        statusIsErrorOut = false;
                    } else if (act == ui::ParamDefaultAction::ResetToUserDefault && hasU) {
                        setup.config.autoSimpScenario = static_cast<AutoSimpScenario>(std::clamp(static_cast<int>(std::lround(it->second)), 0, 4));
                        SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
                    } else if (act == ui::ParamDefaultAction::ResetToSystemDefault) {
                        setup.config.autoSimpScenario = sysCfg.autoSimpScenario;
                        SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
                    }
                }

                if (showAdvancedSettings_) {
                    float magN = static_cast<float>(setup.config.autoSimpLoadMagN);
                    bool loadRebuild = false;
                    if (ImGui::InputFloat((std::string(tr("Working Load (N)")) + "###inWorkLd").c_str(), &magN, 50.0f, 100.0f, "%.0f")) {
                        setup.config.autoSimpLoadMagN = std::clamp(static_cast<double>(magN), 10.0, 50000.0);
                        loadRebuild = true;
                    }
                    handleDoubleParam("autoSimpLoadMagN", tr("Working Load (N)"), setup.config.autoSimpLoadMagN,
                                      sysCfg.autoSimpLoadMagN, "%.0f N", 10.0, 50000.0, loadRebuild);
                    if (loadRebuild) {
                        SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
                    }
                }

                // Symmetry Enforcement in SIMP
                renderSymmetryControls("simp", false);

                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.45f, 1.0f), tr("Fixed: %zu"), setup.autoFixedHoleIds.size());
                ImGui::SameLine(0.0f, 14.0f * uiScale_);
                ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.42f, 1.0f), tr("Loaded: %zu"), setup.autoLoadedHoleIds.size());

                if (ImGui::SmallButton((std::string(tr("Tag Holes on Canvas")) + "##btoTagHoles").c_str())) {
                    tool_ = CanvasTool::TagHoleRole;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton((std::string(tr("Re-Detect Roles")) + "##btoRedetect").c_str())) {
                    SimpOptimizer::initializeAutoSetup(board, setup);
                }

                // 1-click role cycling per touching neighbor group or large bore
                std::map<int, std::pair<std::string, std::vector<int>>> roleGroups;
                std::vector<int> largeBoreIds;
                for (const auto& h : board.holes) {
                    if (h.touchingBodyId >= 0) {
                        auto& g = roleGroups[h.touchingBodyId];
                        if (g.first.empty()) {
                            g.first = h.touchingBodyName.empty() ? ("Part #" + std::to_string(h.touchingBodyId)) : h.touchingBodyName;
                        }
                        g.second.push_back(h.id);
                    } else if (h.radiusMm > 10.0) {
                        largeBoreIds.push_back(h.id);
                    }
                }

                auto cycleGroupIds = [&](const std::vector<int>& ids) {
                    auto hasId = [](const std::vector<int>& v, int id) {
                        return std::find(v.begin(), v.end(), id) != v.end();
                    };
                    bool anyFixed = false, anyLoaded = false;
                    for (int id : ids) {
                        if (hasId(setup.autoFixedHoleIds, id)) anyFixed = true;
                        if (hasId(setup.autoLoadedHoleIds, id)) anyLoaded = true;
                    }
                    auto stripIds = [&](std::vector<int>& v) {
                        v.erase(std::remove_if(v.begin(), v.end(), [&](int id) { return hasId(ids, id); }), v.end());
                    };
                    stripIds(setup.autoFixedHoleIds);
                    stripIds(setup.autoLoadedHoleIds);
                    if (anyFixed) {
                        for (int id : ids) setup.autoLoadedHoleIds.push_back(id);
                    } else if (!anyLoaded) {
                        for (int id : ids) setup.autoFixedHoleIds.push_back(id);
                    }
                    setup.autoRolesInitialized = true;
                    SimpOptimizer::rebuildAutoBoundaryConditions(board, setup);
                };

                auto renderRoleButton = [&](const char* groupLabel, const std::vector<int>& ids, int uid) {
                    if (ids.empty()) return;
                    auto hasId = [](const std::vector<int>& v, int id) {
                        return std::find(v.begin(), v.end(), id) != v.end();
                    };
                    int nFix = 0, nLd = 0;
                    for (int id : ids) {
                        if (hasId(setup.autoFixedHoleIds, id)) nFix++;
                        else if (hasId(setup.autoLoadedHoleIds, id)) nLd++;
                    }
                    const char* roleTag = (nFix > 0 && nLd == 0) ? tr("FIXED")
                                        : (nLd > 0 && nFix == 0) ? tr("LOAD")
                                        : (nFix > 0 && nLd > 0)  ? tr("MIXED")
                                                                 : tr("FREE");
                    ImVec4 btnCol = (nFix > 0 && nLd == 0) ? ImVec4(0.16f, 0.56f, 0.28f, 1.0f)
                                  : (nLd > 0 && nFix == 0) ? ImVec4(0.74f, 0.22f, 0.22f, 1.0f)
                                                           : ImVec4(0.32f, 0.36f, 0.42f, 1.0f);
                    ImGui::PushID(uid);
                    ImGui::Text("  %s (%zu):", groupLabel, ids.size());
                    ImGui::SameLine();
                    ImGui::PushStyleColor(ImGuiCol_Button, btnCol);
                    if (ImGui::SmallButton(roleTag)) {
                        cycleGroupIds(ids);
                    }
                    ImGui::PopStyleColor();
                    ImGui::PopID();
                };

                int uid = 5100;
                for (const auto& [bid, gInfo] : roleGroups) {
                    (void)bid;
                    renderRoleButton(gInfo.first.c_str(), gInfo.second, uid++);
                }
                if (!largeBoreIds.empty()) {
                    renderRoleButton(tr("Large Bores"), largeBoreIds, uid++);
                }
            }

            // Advanced Manual FEA Drawer (shown when Show Advanced Settings is enabled)
            if (showAdvancedSettings_ && ImGui::TreeNode((std::string(tr("Advanced Manual FEA (Fx/Fy/Fz, Mesh)")) + "###tnAdvFea").c_str())) {
                showAdvancedSimp_ = true;
                if (setup.config.autoSimpEnabled) {
                    if (ImGui::SmallButton((std::string(tr("Switch to Full Manual FEA")) + "###btnFullManFea").c_str())) {
                        setup.config.autoSimpEnabled = false;
                    }
                    float vf = static_cast<float>(setup.config.volumeFraction * 100.0);
                    if (ImGui::SliderFloat((std::string(tr("Target Solid %")) + "##adv").c_str(), &vf, 15.0f, 85.0f, "%.0f%%")) {
                        setup.config.volumeFraction = vf / 100.0;
                        setup.config.autoSimpEnabled = false;
                    }
                    float h = static_cast<float>(setup.config.elementSizeMm);
                    if (ImGui::SliderFloat((std::string(tr("Mesh Size (mm)")) + "##adv").c_str(), &h, 0.6f, 4.0f, "%.2f")) {
                        setup.config.elementSizeMm = h;
                        setup.config.autoSimpEnabled = false;
                    }
                    if (ImGui::SliderInt((std::string(tr("Max Iterations")) + "##adv").c_str(), &setup.config.maxIterations, 20, 140)) {
                        setup.config.autoSimpEnabled = false;
                    }
                    if (ImGui::Checkbox((std::string(tr("Heaviside 0/1 Projection")) + "##adv").c_str(), &setup.config.useHeavisideProjection)) {
                        setup.config.autoSimpEnabled = false;
                    }
                    ImGui::Separator();
                }

                ImGui::InputFloat("Fx (N)##nl", &newLoadFx_, 10.0f, 50.0f, "%.1f");
                ImGui::InputFloat("Fy (N)##nl", &newLoadFy_, 10.0f, 50.0f, "%.1f");
                ImGui::InputFloat("Fz Out-of-Plane (N)##nl", &newLoadFz_, 10.0f, 50.0f, "%.1f");
                ImGui::InputInt("Load Case##nl", &newLoadCase_);
                newLoadCase_ = std::max(0, newLoadCase_);
                ImGui::Separator();

                std::map<std::string, std::vector<const HoleFeature*>> neighborGroups;
                for (const auto& h : board.holes) {
                    if (!h.touchingBodyName.empty() && h.radiusMm <= 8.0) {
                        neighborGroups[h.touchingBodyName].push_back(&h);
                    }
                }
                if (!neighborGroups.empty()) {
                    ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "%s", tr("Quick-Assign Hole Groups:"));
                    for (const auto& [gName, gHoles] : neighborGroups) {
                        ImGui::PushID(gName.c_str());
                        ImGui::Text("  %s (%zu)", gName.c_str(), gHoles.size());
                        ImGui::SameLine();
                        if (ImGui::SmallButton((std::string(tr("Fix All")) + "##btoFixAll").c_str())) {
                            setup.config.autoSimpEnabled = false;
                            for (const auto* h : gHoles) {
                                BoardSupport s;
                                s.id = static_cast<int>(setup.supports.size()) + 1;
                                s.holeId = h->id;
                                s.center2d = h->center2d;
                                s.radiusMm = h->radiusMm + 1.5;
                                s.label = "H" + std::to_string(h->id);
                                setup.supports.push_back(std::move(s));
                            }
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton((std::string(tr("Load All")) + "##btoLoadAll").c_str())) {
                            setup.config.autoSimpEnabled = false;
                            double invN = 1.0 / static_cast<double>(gHoles.size());
                            for (const auto* h : gHoles) {
                                BoardLoad l;
                                l.id = static_cast<int>(setup.loads.size()) + 1;
                                l.loadCaseIndex = newLoadCase_;
                                l.holeId = h->id;
                                l.center2d = h->center2d;
                                l.radiusMm = h->radiusMm + 1.5;
                                l.fxN = newLoadFx_ * invN;
                                l.fyN = newLoadFy_ * invN;
                                l.fzN = newLoadFz_ * invN;
                                l.label = "H" + std::to_string(h->id);
                                setup.loads.push_back(std::move(l));
                            }
                        }
                        ImGui::PopID();
                    }
                    ImGui::Separator();
                }

                ImGui::Text(tr("Supports (%zu)"), setup.supports.size());
                if (!setup.supports.empty()) {
                    ImGui::SameLine();
                    if (ImGui::SmallButton((std::string(tr("Clear")) + "##sup").c_str())) {
                        setup.config.autoSimpEnabled = false;
                        setup.supports.clear();
                    }
                }
                ImGui::SameLine(0.0f, 16.0f * uiScale_);
                ImGui::Text(tr("Loads (%zu)"), setup.loads.size());
                if (!setup.loads.empty()) {
                    ImGui::SameLine();
                    if (ImGui::SmallButton((std::string(tr("Clear")) + "##ld").c_str())) {
                        setup.config.autoSimpEnabled = false;
                        setup.loads.clear();
                    }
                }
                ImGui::TreePop();
            } else {
                showAdvancedSimp_ = false;
            }
            ImGui::EndDisabled();
        }
    }

    ImGui::Spacing();
    const bool recDone = (rec.optResult.has_value() && rec.optResult->valid);
    if (busy && runningBoardId_ == rec.id) {
        ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "%s", tr("Status: OPTIMIZING..."));
    } else if (recDone) {
        ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f),
                           tr("DONE  -%.1f%% | %zu cuts"),
                           rec.optResult->massReductionPct,
                           rec.optResult->smoothedCutouts2d.size());
        auto nit = syncedFromNote_.find(rec.id);
        if (nit != syncedFromNote_.end() && !nit->second.empty()) {
            ImGui::SameLine(0.0f, 8.0f * uiScale_);
            ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "(%s)", nit->second.c_str());
        }
    } else {
        ImGui::TextColored(ImVec4(0.95f, 0.72f, 0.28f, 1.0f), "%s", tr("PENDING"));
    }

    const float runBtnH = std::max(36.0f * uiScale_, ImGui::GetFrameHeight() * 1.45f);
    if (!busy) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.56f, 0.28f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.68f, 0.36f, 1.0f));
        std::string runLbl = std::string(recDone ? tr("Re-Run Optimization") : tr("Run Optimization")) + "###btoRunBtn";
        if (ImGui::Button(runLbl.c_str(), ImVec2(-1.0f, runBtnH))) {
            startOptimization(rec);
        }
        ImGui::PopStyleColor(2);
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.22f, 0.22f, 1.0f));
        if (ImGui::Button((std::string(tr("Cancel")) + "###btoCancelBtn").c_str(), ImVec2(-1.0f, runBtnH))) {
            cancelOptimization();
        }
        ImGui::PopStyleColor();
    }

    if (isSimp) {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!liveCompliancePlot_.empty()) {
            ImGui::PlotLines(tr("Compliance"), liveCompliancePlot_.data(),
                             static_cast<int>(liveCompliancePlot_.size()), 0, nullptr,
                             FLT_MAX, FLT_MAX, ImVec2(-1.0f, 55.0f * uiScale_));
        }
    }

    // 4. Results & Pocket Editing
    if (rec.optResult.has_value() && rec.optResult->valid) {
        auto& r = *rec.optResult;
        ImGui::Separator();

        if (r.cutoutEnabled.size() != r.smoothedCutouts2d.size()) {
            r.cutoutEnabled.assign(r.smoothedCutouts2d.size(), 1);
        }
        int activeCutouts = 0;
        for (uint8_t f : r.cutoutEnabled) if (f) activeCutouts++;

        ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f),
                           tr("Mass: %.1f g -> %.1f g (-%.1f%%)  |  Pockets: %d / %zu"),
                           r.originalMassGrams, r.optimizedMassGrams, r.massReductionPct,
                           activeCutouts, r.smoothedCutouts2d.size());
        if (r.hasFeaVerification) {
            ImGui::Text(tr("Stress: %.1f MPa (SF %.2f)  |  Disp: %.4f mm"),
                        r.optimizedMaxStressMPa, r.safetyFactor, r.optimizedMaxDispMm);
        }

        if (!r.smoothedCutouts2d.empty() && !busy) {
            if (!r.pocketCells.empty()) {
                if (ImGui::SmallButton((std::string(tr("Combine Adjacent")) + "##btoCombAdj").c_str())) {
                    tool_ = CanvasTool::CombinePockets;
                    pendingCombineIdx_ = -1;
                }
                ImGui::SameLine();
            }
            if (ImGui::SmallButton((std::string(tr("Restore All")) + "##btoRestAll").c_str())) {
                pushUndoSnapshot(rec);
                std::fill(r.cutoutEnabled.begin(), r.cutoutEnabled.end(), 1);
                TrussOptimizer::reverifyActiveCutouts(board, setup, r);
                lastUploadedBoardId_ = -1;
                if (autoApplyToSimilarBoards_) {
                    std::vector<int> syncedIds;
                    syncToSimilarBoards(session, rec, syncedIds);
                }
            }
            ImGui::SameLine();
            if (ImGui::SmallButton((std::string(tr("Cancel All")) + "##btoCanAll").c_str())) {
                pushUndoSnapshot(rec);
                std::fill(r.cutoutEnabled.begin(), r.cutoutEnabled.end(), 0);
                TrussOptimizer::reverifyActiveCutouts(board, setup, r);
                lastUploadedBoardId_ = -1;
                if (autoApplyToSimilarBoards_) {
                    std::vector<int> syncedIds;
                    syncToSimilarBoards(session, rec, syncedIds);
                }
            }
            if (showAdvancedSettings_ && ImGui::TreeNode((std::string(tr("Manage Individual Pockets")) + "###tnManagePkt").c_str())) {
                bool changed = false;
                const float treeW = ImGui::GetContentRegionAvail().x;
                const bool twoCols = (treeW >= 260.0f * fs);
                const float col2X = ImGui::GetCursorPosX() + std::max(140.0f * fs, treeW * 0.50f);
                for (size_t k = 0; k < r.smoothedCutouts2d.size(); ++k) {
                    bool en = (r.cutoutEnabled[k] != 0);
                    char lbl[96];
                    std::snprintf(lbl, sizeof(lbl), tr("Pocket #%zu"), k + 1);
                    std::string pktChk = std::string(lbl) + "###pk" + std::to_string(k);
                    if (ImGui::Checkbox(pktChk.c_str(), &en)) {
                        if (!changed) pushUndoSnapshot(rec);
                        r.cutoutEnabled[k] = en ? 1 : 0;
                        changed = true;
                    }
                    if (twoCols && (k % 2) == 0 && k + 1 < r.smoothedCutouts2d.size()) {
                        ImGui::SameLine(col2X);
                    }
                }
                if (changed) {
                    TrussOptimizer::reverifyActiveCutouts(board, setup, r);
                    lastUploadedBoardId_ = -1;
                    if (autoApplyToSimilarBoards_) {
                        std::vector<int> syncedIds;
                        syncToSimilarBoards(session, rec, syncedIds);
                    }
                }
                ImGui::TreePop();
            }
        }
    }
    ImGui::PopItemWidth();
    (void)statusOut;
    (void)statusIsErrorOut;
}

void BoardOptView::renderDemoModal() {
    if (openDemoModal_) {
        ImGui::OpenPopup("Step 3 — Interactive Quick Demo");
        openDemoModal_ = false;
    }

    const ImGuiIO& io = ImGui::GetIO();
    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    ImVec2 maxWin(std::min(720.0f * fs, io.DisplaySize.x * 0.90f),
                std::min(560.0f * fs, io.DisplaySize.y * 0.88f));
    ImVec2 center = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(maxWin, ImGuiCond_Always);

    if (!ImGui::BeginPopupModal("Step 3 — Interactive Quick Demo", nullptr, ImGuiWindowFlags_NoResize)) {
        return;
    }

    constexpr float kChapDuration = 6.5f;
    if (demoPlaying_) {
        demoClock_ += io.DeltaTime;
        if (demoClock_ >= kChapDuration) {
            demoClock_ = 0.0f;
            demoChapter_ = (demoChapter_ + 1) % 4;
        }
    }
    const float tNorm = std::clamp(demoClock_ / kChapDuration, 0.0f, 1.0f);

    const char* chapters[4] = {
        "1. 2D Cutout vs 2.5D Pocket",
        "2. 3 Layout Methods",
        "3. Cancel & Combine Pockets",
        "4. Fast Export & Older SW"
    };

    for (int i = 0; i < 4; ++i) {
        if (i > 0) ImGui::SameLine();
        bool cur = (demoChapter_ == i);
        if (cur) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.52f, 0.86f, 1.0f));
        if (ImGui::SmallButton(chapters[i])) {
            demoChapter_ = i;
            demoClock_ = 0.0f;
        }
        if (cur) ImGui::PopStyleColor();
    }

    if (ImGui::SmallButton(demoPlaying_ ? "Pause" : "Play")) {
        demoPlaying_ = !demoPlaying_;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton((std::string(tr("< Prev")) + "##btoDemoPrev").c_str())) {
        demoChapter_ = (demoChapter_ + 3) % 4;
        demoClock_ = 0.0f;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton((std::string(tr("Next >")) + "##btoDemoNext").c_str())) {
        demoChapter_ = (demoChapter_ + 1) % 4;
        demoClock_ = 0.0f;
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::ProgressBar(tNorm, ImVec2(-1.0f, ImGui::GetFrameHeight() * 0.85f), "");

    // Vector animation canvas
    const float captionReserve = ImGui::GetTextLineHeightWithSpacing() * 3.8f + ImGui::GetFrameHeightWithSpacing();
    ImVec2 cPos = ImGui::GetCursorScreenPos();
    ImVec2 avail = ImGui::GetContentRegionAvail();
    ImVec2 cSize(std::max(120.0f, avail.x), std::max(140.0f, avail.y - captionReserve));
    ImGui::Dummy(cSize);

    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(cPos, ImVec2(cPos.x + cSize.x, cPos.y + cSize.y), true);
    dl->AddRectFilled(cPos, ImVec2(cPos.x + cSize.x, cPos.y + cSize.y), IM_COL32(20, 24, 31, 255), 6.0f);
    dl->AddRect(cPos, ImVec2(cPos.x + cSize.x, cPos.y + cSize.y), IM_COL32(60, 72, 92, 255), 6.0f);

    const float cx = cPos.x + cSize.x * 0.5f;
    const float cy = cPos.y + cSize.y * 0.5f;
    const float sc = std::min(cSize.x / 520.0f, cSize.y / 250.0f);
    auto pt = [&](float dx, float dy) -> ImVec2 { return ImVec2(cx + dx * sc, cy + dy * sc); };

    if (demoChapter_ == 0) {
        // Chapter 1: 2D Through-Cut vs 2.5D Double-Sided Pocketing cross-section
        bool show25D = (tNorm >= 0.45f);
        float pCut = show25D ? std::clamp((tNorm - 0.45f) / 0.35f, 0.0f, 1.0f)
                             : std::clamp(tNorm / 0.35f, 0.0f, 1.0f);

        // Plate side profile
        dl->AddRectFilled(pt(-200, -45), pt(200, 45), IM_COL32(62, 130, 210, 230), 3.0f);
        dl->AddRect(pt(-200, -45), pt(200, 45), IM_COL32(130, 200, 255, 255), 3.0f, 0, 2.0f);

        if (!show25D) {
            float cutH = 90.0f * pCut;
            dl->AddRectFilled(pt(-130, -46), pt(-35, -46 + cutH), IM_COL32(20, 24, 31, 255));
            dl->AddRectFilled(pt(35, -46), pt(130, -46 + cutH), IM_COL32(20, 24, 31, 255));
            // Laser/waterjet beam
            float beamX = (tNorm < 0.22f) ? -82.0f : 82.0f;
            dl->AddLine(pt(beamX, -95), pt(beamX, -46 + cutH), IM_COL32(0, 240, 255, 235), 3.0f * sc);
            dl->AddCircleFilled(pt(beamX, -46 + cutH), 5.0f * sc, IM_COL32(140, 250, 255, 255));
            dl->AddText(pt(-190, -98), IM_COL32(0, 235, 255, 255), "MODE 1: 2D Through-Cut (Laser / Waterjet / 2-Axis CNC)");
            dl->AddText(pt(-190, 62), IM_COL32(200, 215, 235, 230), "Full-depth pockets removed uniformly through flat sheet stock.");
        } else {
            float depth = 30.0f * pCut;
            // Top & bottom symmetric pockets leaving 30px (~1.5mm+) core web!
            dl->AddRectFilled(pt(-130, -46), pt(-35, -45 + depth), IM_COL32(20, 24, 31, 255));
            dl->AddRectFilled(pt(35, -46), pt(130, -45 + depth), IM_COL32(20, 24, 31, 255));
            dl->AddRectFilled(pt(-130, 45 - depth), pt(-35, 46), IM_COL32(20, 24, 31, 255));
            dl->AddRectFilled(pt(35, 45 - depth), pt(130, 46), IM_COL32(20, 24, 31, 255));
            // Highlight remaining floor web in warm amber
            dl->AddRect(pt(-130, -15), pt(-35, 15), IM_COL32(255, 190, 65, 240), 0.0f, 0, 2.0f);
            dl->AddRect(pt(35, -15), pt(130, 15), IM_COL32(255, 190, 65, 240), 0.0f, 0, 2.0f);
            dl->AddText(pt(-118, -8), IM_COL32(255, 215, 110, 255), "Floor >= 1.5mm");
            dl->AddText(pt(47, -8), IM_COL32(255, 215, 110, 255), "Outer Skin Intact");
            dl->AddText(pt(-190, -98), IM_COL32(255, 195, 75, 255), "MODE 2: 2.5D Double-Sided Pocketing (CNC Bending / Torsion)");
            dl->AddText(pt(-190, 62), IM_COL32(200, 215, 235, 230), "Carves pockets while keeping a continuous web + full-height ribs (I ~ h^3).");
        }
    } else if (demoChapter_ == 1) {
        // Chapter 2: 3 Layout Methods cycling every ~2.1s
        int stage = std::min(2, static_cast<int>(tNorm * 3.0f));
        // Triangular gusset board outline
        ImVec2 tri[3] = {pt(0, -85), pt(145, 72), pt(-145, 72)};
        dl->AddConvexPolyFilled(tri, 3, IM_COL32(36, 95, 74, 215));
        dl->AddPolyline(tri, 3, IM_COL32(95, 190, 255, 255), ImDrawFlags_Closed, 2.5f);

        if (stage == 0) {
            // Hole-to-Hole Truss + symmetry line
            ImVec2 p1[3] = {pt(-15, -45), pt(-15, 45), pt(-95, 45)};
            ImVec2 p2[3] = {pt(15, -45), pt(95, 45), pt(15, 45)};
            dl->AddConvexPolyFilled(p1, 3, IM_COL32(20, 24, 31, 255));
            dl->AddPolyline(p1, 3, IM_COL32(0, 240, 255, 255), ImDrawFlags_Closed, 2.5f);
            dl->AddConvexPolyFilled(p2, 3, IM_COL32(20, 24, 31, 255));
            dl->AddPolyline(p2, 3, IM_COL32(0, 240, 255, 255), ImDrawFlags_Closed, 2.5f);
            dl->AddLine(pt(0, -100), pt(0, 92), IM_COL32(255, 80, 80, 230), 2.0f);
            dl->AddText(pt(-200, -105), IM_COL32(105, 235, 255, 255), "Layout 1: Hole-to-Hole Truss (Delaunay + C1=C2 Symmetry)");
        } else if (stage == 1) {
            // Isogrid 60 deg triangles
            for (int r = 0; r < 2; ++r) {
                float y0 = -30.0f + r * 42.0f;
                float span = (r == 0) ? 28.0f : 65.0f;
                for (float x = -span; x <= span + 1.0f; x += 48.0f) {
                    ImVec2 tp[3] = {pt(x, y0), pt(x + 20, y0 + 34), pt(x - 20, y0 + 34)};
                    dl->AddConvexPolyFilled(tp, 3, IM_COL32(20, 24, 31, 255));
                    dl->AddPolyline(tp, 3, IM_COL32(0, 240, 255, 255), ImDrawFlags_Closed, 2.0f);
                }
            }
            dl->AddText(pt(-200, -105), IM_COL32(105, 255, 175, 255), "Layout 2: Isogrid Lattice (60-deg Uniform Equilateral Mesh)");
        } else {
            // Auto-SIMP with green anchors + red compass load + curved pockets
            dl->AddCircleFilled(pt(-105, 52), 14.0f * sc, IM_COL32(50, 220, 100, 120));
            dl->AddCircle(pt(-105, 52), 14.0f * sc, IM_COL32(60, 250, 120, 255), 24, 2.2f);
            dl->AddCircleFilled(pt(105, 52), 14.0f * sc, IM_COL32(50, 220, 100, 120));
            dl->AddCircle(pt(105, 52), 14.0f * sc, IM_COL32(60, 250, 120, 255), 24, 2.2f);
            // Red top load compass
            dl->AddCircleFilled(pt(0, -48), 14.0f * sc, IM_COL32(255, 75, 75, 130));
            dl->AddCircle(pt(0, -48), 14.0f * sc, IM_COL32(255, 90, 90, 255), 24, 2.2f);
            dl->AddLine(pt(-24, -48), pt(24, -48), IM_COL32(255, 90, 90, 255), 2.5f);
            dl->AddLine(pt(0, -72), pt(0, -24), IM_COL32(255, 90, 90, 255), 2.5f);
            ImVec2 cL[4] = {pt(-12, -16), pt(-12, 46), pt(-70, 46), pt(-45, 10)};
            ImVec2 cR[4] = {pt(12, -16), pt(45, 10), pt(70, 46), pt(12, 46)};
            dl->AddConvexPolyFilled(cL, 4, IM_COL32(20, 24, 31, 255));
            dl->AddPolyline(cL, 4, IM_COL32(255, 195, 75, 255), ImDrawFlags_Closed, 2.5f);
            dl->AddConvexPolyFilled(cR, 4, IM_COL32(20, 24, 31, 255));
            dl->AddPolyline(cR, 4, IM_COL32(255, 195, 75, 255), ImDrawFlags_Closed, 2.5f);
            dl->AddText(pt(-200, -105), IM_COL32(255, 195, 75, 255), "Layout 3: Auto-SIMP (1-Click Auto Anchors, Multi-Load & Symmetry)");
        }
        // Hole pins
        for (ImVec2 h : {pt(0, -48), pt(-105, 52), pt(105, 52)}) {
            dl->AddCircleFilled(h, 6.0f * sc, IM_COL32(20, 24, 31, 255));
            dl->AddCircle(h, 6.0f * sc, IM_COL32(235, 240, 250, 255), 20, 1.8f);
        }
    } else if (demoChapter_ == 2) {
        // Chapter 3: Interactive Toggle Cutout + Combine Pockets animation
        dl->AddRectFilled(pt(-160, -75), pt(160, 75), IM_COL32(36, 95, 74, 215), 8.0f);
        dl->AddRect(pt(-160, -75), pt(160, 75), IM_COL32(95, 190, 255, 255), 8.0f, 0, 2.2f);

        bool merged = (tNorm >= 0.65f);
        bool canceled3 = (tNorm >= 0.25f && tNorm < 0.85f);

        if (!merged) {
            // #1 and #2 adjacent
            dl->AddRectFilled(pt(-135, -52), pt(-20, 52), IM_COL32(20, 24, 31, 255), 6.0f);
            dl->AddRect(pt(-135, -52), pt(-20, 52),
                        (tNorm > 0.42f) ? IM_COL32(255, 235, 65, 255) : IM_COL32(0, 240, 255, 255), 6.0f, 0, 2.5f);
            dl->AddText(pt(-85, -8), IM_COL32(0, 240, 255, 255), "#1");

            dl->AddRectFilled(pt(-4, -52), pt(65, 52), IM_COL32(20, 24, 31, 255), 6.0f);
            dl->AddRect(pt(-4, -52), pt(65, 52),
                        (tNorm > 0.50f) ? IM_COL32(80, 255, 115, 255) : IM_COL32(0, 240, 255, 255), 6.0f, 0, 2.5f);
            dl->AddText(pt(24, -8), IM_COL32(80, 255, 115, 255), "#2");
        } else {
            // #1 + #2 Combined into one smooth pocket!
            dl->AddRectFilled(pt(-135, -52), pt(65, 52), IM_COL32(20, 24, 31, 255), 10.0f);
            dl->AddRect(pt(-135, -52), pt(65, 52), IM_COL32(80, 255, 130, 255), 10.0f, 0, 3.0f);
            dl->AddText(pt(-62, -8), IM_COL32(80, 255, 130, 255), "Combined #1 + #2");
        }

        // #3 Toggle Cutout demonstration
        dl->AddRectFilled(pt(82, -52), pt(138, 52),
                          canceled3 ? IM_COL32(55, 105, 85, 160) : IM_COL32(20, 24, 31, 255), 6.0f);
        dl->AddRect(pt(82, -52), pt(138, 52),
                    canceled3 ? IM_COL32(150, 110, 80, 160) : IM_COL32(0, 240, 255, 255), 6.0f, 0, 2.0f);
        dl->AddText(pt(96, -8), IM_COL32(220, 230, 240, 230), canceled3 ? "#3 (X)" : "#3");

        // Animated cursor pointer
        ImVec2 curPos = pt(110, 20);
        if (tNorm < 0.25f) {
            float u = tNorm / 0.25f;
            curPos = pt(-20 + 130 * u, 20);
        } else if (tNorm < 0.55f) {
            float u = (tNorm - 0.25f) / 0.30f;
            curPos = pt(110 - 185 * u, 10);
        } else if (tNorm < 0.75f) {
            float u = (tNorm - 0.55f) / 0.20f;
            curPos = pt(-75 + 105 * u, 10);
        } else {
            curPos = pt(30, 10);
        }
        dl->AddCircleFilled(curPos, 6.5f * sc, IM_COL32(255, 235, 80, 240));
        dl->AddCircle(curPos, 11.0f * sc, IM_COL32(255, 235, 80, 180), 20, 2.0f);
        dl->AddText(pt(-200, -105), IM_COL32(255, 225, 110, 255),
                    "Post-Edit: 'Toggle Cutout' cancels unwanted pockets | 'Combine Pockets' merges adjacent ones");
    } else {
        // Chapter 4: Step 4 Organized Export & Older SolidWorks compatibility
        float pulse = 0.5f + 0.5f * std::sin(tNorm * 6.28318f);
        dl->AddRectFilled(pt(-215, -55), pt(-95, 55), IM_COL32(36, 75, 125, 220), 6.0f);
        dl->AddRect(pt(-215, -55), pt(-95, 55), IM_COL32(95, 190, 255, 255), 6.0f, 0, 2.0f);
        dl->AddText(pt(-198, -16), IM_COL32(235, 245, 255, 255), "Optimized");
        dl->AddText(pt(-192, 4), IM_COL32(150, 220, 255, 255), "Boards");

        float ax = -90.0f + 65.0f * std::fmod(tNorm * 2.0f, 1.0f);
        dl->AddLine(pt(-88, 0), pt(-22, 0), IM_COL32(95, 235, 145, 220), 3.0f);
        dl->AddCircleFilled(pt(ax, 0), 5.0f * sc, IM_COL32(140, 255, 180, 255));

        const char* boxes[4] = {
            "dxf\\     -> 2D Laser / CNC CAM",
            "step\\    -> 3D Solids + Assembly",
            "sldprt\\  -> Native + Prev Ver + .x_t",
            "report   -> Mass & Stress Summary"
        };
        for (int i = 0; i < 4; ++i) {
            float y0 = -80.0f + i * 42.0f;
            ImU32 border = (i == 2) ? IM_COL32(255, 190, 75, static_cast<int>(180 + 75 * pulse))
                                    : IM_COL32(90, 140, 195, 220);
            dl->AddRectFilled(pt(-10, y0), pt(225, y0 + 32), IM_COL32(28, 36, 48, 240), 5.0f);
            dl->AddRect(pt(-10, y0), pt(225, y0 + 32), border, 5.0f, 0, 1.8f);
            dl->AddText(pt(2, y0 + 8), IM_COL32(225, 238, 250, 255), boxes[i]);
        }
        dl->AddText(pt(-215, -105), IM_COL32(100, 235, 150, 255),
                    "Step 4 Export: All formats organized automatically beside your original part!");
    }

    dl->PopClipRect();

    ImGui::Spacing();
    const char* captions[4] = {
        "Step 1: Choose Mode 1 (2D Through-Cut for sheet metal/carbon) OR Mode 2 (2.5D Pocketing for thick CNC plates).",
        "Step 2: Choose Hole-to-Hole Truss, Isogrid (60 deg), or 1-Click Auto-SIMP (auto-detects anchors & loads).",
        "Step 3: Click 'Run Optimization', then fine-tune with Toggle Cutout (cancel/restore) or Combine Pockets.",
        "Step 4: Click Export -> Choose older SolidWorks version (.SLDPRT -1/-2 yrs) + Universal Parasolid (.x_t)."
    };
    ImGui::TextWrapped("%s", captions[demoChapter_]);
    ImGui::Spacing();
    if (ImGui::Button((std::string(tr("Got It — Start Optimizing")) + "##btoGotIt").c_str(), ImVec2(210.0f * fs, 0.0f))) {
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

} // namespace bto
