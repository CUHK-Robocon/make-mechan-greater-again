#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "ui/AppWindow.hpp"
#include "ui/PlatformDialogs.hpp"
#include "ui/UiIcons.hpp"

#include "cad/BodyClassifier.hpp"
#include "cad/PartDeduplicator.hpp"
#include "core/I18n.hpp"
#include "core/SessionManager.hpp"
#include "core/Utf8.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <unordered_set>
#include <vector>

namespace bto {

namespace {

std::string toLowerAscii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string normalizeUiPathKey(const std::filesystem::path& p) {
    std::error_code ec;
    std::filesystem::path absP = std::filesystem::absolute(p, ec);
    if (ec) absP = p;
    return toLowerAscii(pathToUtf8(absP.lexically_normal()));
}

std::filesystem::path resolveWindowsCjkFontPath(UiLanguage lang) {
#ifdef _WIN32
    wchar_t winDir[MAX_PATH] = L"C:\\Windows";
    GetWindowsDirectoryW(winDir, MAX_PATH);
    std::filesystem::path fontsDir = std::filesystem::path(winDir) / "Fonts";
    const char* candsEn[]   = {"msyh.ttc", "msjh.ttc", "YuGothM.ttc", "simhei.ttf", "msgothic.ttc"};
    const char* candsZhCN[] = {"msyh.ttc", "simhei.ttf", "simsun.ttc", "msjh.ttc", "YuGothM.ttc"};
    const char* candsZhTW[] = {"msjh.ttc", "mingliu.ttc", "msyh.ttc", "YuGothM.ttc", "simhei.ttf"};
    const char* candsJaJP[] = {"YuGothM.ttc", "YuGothR.ttc", "msgothic.ttc", "msyh.ttc", "msjh.ttc"};
    const char* const* list = candsEn;
    if (lang == UiLanguage::ZhCN) list = candsZhCN;
    else if (lang == UiLanguage::ZhTW) list = candsZhTW;
    else if (lang == UiLanguage::JaJP) list = candsJaJP;

    std::error_code ec;
    for (int i = 0; i < 5; ++i) {
        auto p = fontsDir / list[i];
        if (std::filesystem::exists(p, ec)) return p;
    }
#else
    (void)lang;
#endif
    return {};
}

void collectUtf8NonAscii(const std::string& s, std::vector<uint32_t>& out) {
    const unsigned char* p = reinterpret_cast<const unsigned char*>(s.data());
    const unsigned char* end = p + s.size();
    while (p < end) {
        uint32_t cp = 0;
        if (*p < 0x80) { ++p; continue; }
        else if ((*p & 0xE0) == 0xC0 && p + 1 < end) { cp = ((p[0] & 0x1F) << 6) | (p[1] & 0x3F); p += 2; }
        else if ((*p & 0xF0) == 0xE0 && p + 2 < end) { cp = ((p[0] & 0x0F) << 12) | ((p[1] & 0x3F) << 6) | (p[2] & 0x3F); p += 3; }
        else if ((*p & 0xF8) == 0xF0 && p + 3 < end) { cp = ((p[0] & 0x07) << 18) | ((p[1] & 0x3F) << 12) | ((p[2] & 0x3F) << 6) | (p[3] & 0x3F); p += 4; }
        else { ++p; continue; }
        if (cp >= 0x80 && cp <= 0xFFFF) out.push_back(cp);
    }
}

std::vector<std::filesystem::path> browseImportCadFiles() {
    return ui::browseOpenFiles(
        L"CAD Files (*.sldprt;*.sldasm;*.step;*.stp)\0*.sldprt;*.sldasm;*.step;*.stp\0"
        L"SolidWorks Part / Assembly (*.sldprt;*.sldasm)\0*.sldprt;*.sldasm\0"
        L"SolidWorks Part (*.sldprt)\0*.sldprt\0"
        L"SolidWorks Assembly (*.sldasm)\0*.sldasm\0"
        L"STEP Files (*.step;*.stp)\0*.step;*.stp\0All Files (*.*)\0*.*\0",
        L"Select SolidWorks Part(s), Assembly, or STEP File(s)");
}

std::filesystem::path uiPrefsPath() {
#ifdef _WIN32
    wchar_t buf[MAX_PATH] = {};
    DWORD len = GetEnvironmentVariableW(L"LOCALAPPDATA", buf, MAX_PATH);
    if (len > 0 && len < MAX_PATH) {
        return std::filesystem::path(buf) / "MechKit" / "ui_prefs.json";
    }
#endif
    std::error_code ec;
    auto tmp = std::filesystem::temp_directory_path(ec);
    if (!ec && !tmp.empty()) {
        return tmp / "MechKit_ui_prefs.json";
    }
    return {};
}

std::filesystem::path legacyUiPrefsPath() {
#ifdef _WIN32
    wchar_t buf[MAX_PATH] = {};
    DWORD len = GetEnvironmentVariableW(L"LOCALAPPDATA", buf, MAX_PATH);
    if (len > 0 && len < MAX_PATH) {
        return std::filesystem::path(buf) / "Tunpo" / "ui_prefs.json";
    }
#endif
    std::error_code ec;
    auto tmp = std::filesystem::temp_directory_path(ec);
    if (!ec && !tmp.empty()) {
        return tmp / "Tunpo_ui_prefs.json";
    }
    return {};
}

std::filesystem::path resolveWindowsFontPath(int fontChoice) {
    if (fontChoice == 4) return {};
#ifdef _WIN32
    wchar_t winDir[MAX_PATH] = L"C:\\Windows";
    GetWindowsDirectoryW(winDir, MAX_PATH);
    std::filesystem::path fontsDir = std::filesystem::path(winDir) / "Fonts";
    const char* candidates[4] = {"segoeui.ttf", "arial.ttf", "calibri.ttf", "consola.ttf"};
    int idx = std::clamp(fontChoice, 0, 3);
    std::error_code ec;
    auto primary = fontsDir / candidates[idx];
    if (std::filesystem::exists(primary, ec)) return primary;
    auto fallback = fontsDir / "arial.ttf";
    if (std::filesystem::exists(fallback, ec)) return fallback;
#else
    (void)fontChoice;
#endif
    return {};
}

} // namespace

AppWindow::~AppWindow() {
    shutdown();
}

bool AppWindow::init(int width, int height) {
    if (!glfwInit()) return false;

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    window_ = glfwCreateWindow(width, height, "MechKit v" MECHKIT_VERSION_STR " — CAD Automation & Fabrication Suite", nullptr, nullptr);
    if (!window_) {
        glfwTerminate();
        return false;
    }

    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);

    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) {
        shutdown();
        return false;
    }

    if (!viewport_.init()) {
        shutdown();
        return false;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 4.0f;
    style.FrameRounding = 3.0f;
    style.GrabRounding = 3.0f;
    baseStyle_ = style;

    float xscale = 1.0f, yscale = 1.0f;
    glfwGetWindowContentScale(window_, &xscale, &yscale);
    uiScale_ = std::clamp(std::round(xscale * 20.0f) / 20.0f, 0.75f, 2.00f);
    baseFontPx_ = 16.0f;
    fontChoice_ = 0;
    loadUiPrefs();

    ImGui_ImplGlfw_InitForOpenGL(window_, true);
    ImGui_ImplOpenGL3_Init("#version 330");
    applyUiScaleAndFont();

    swYear_ = SolidWorksBridge::detectInstalledSolidWorksYear();
    swAvailable_ = (swYear_ != 0);
    return true;
}

void AppWindow::loadUiPrefs() {
    auto p = uiPrefsPath();
    std::error_code ec;
    if (p.empty() || !std::filesystem::exists(p, ec)) {
        auto legacy = legacyUiPrefsPath();
        if (legacy.empty() || !std::filesystem::exists(legacy, ec)) return;
        p = legacy;
    }
    try {
        std::ifstream ifs(p);
        if (!ifs.is_open()) return;
        nlohmann::json j;
        ifs >> j;
        if (j.contains("uiScale") && j["uiScale"].is_number()) {
            uiScale_ = std::clamp(j["uiScale"].get<float>(), 0.75f, 2.00f);
        }
        if (j.contains("baseFontPx") && j["baseFontPx"].is_number()) {
            baseFontPx_ = std::clamp(j["baseFontPx"].get<float>(), 12.0f, 28.0f);
        }
        if (j.contains("fontChoice") && j["fontChoice"].is_number_integer()) {
            fontChoice_ = std::clamp(j["fontChoice"].get<int>(), 0, 4);
        }
        if (j.contains("language") && j["language"].is_string()) {
            uiLang_ = i18n::languageFromCode(j["language"].get<std::string>());
            i18n::setLanguage(uiLang_);
        }
        if (j.contains("updateManifestPath") && j["updateManifestPath"].is_string()) {
            std::string m = j["updateManifestPath"].get<std::string>();
            std::snprintf(updateManifestBuf_, sizeof(updateManifestBuf_), "%s", m.c_str());
        }
        if (j.contains("exportStl") && j["exportStl"].is_boolean()) {
            exportStl_ = j["exportStl"].get<bool>();
        }
        if (j.contains("stlBinaryFormat") && j["stlBinaryFormat"].is_boolean()) {
            exportStlOpts_.binaryFormat = j["stlBinaryFormat"].get<bool>();
        }
        if (j.contains("stlUnit") && j["stlUnit"].is_number_integer()) {
            exportStlOpts_.unit = static_cast<StlUnit>(std::clamp(j["stlUnit"].get<int>(), 0, 3));
        }
        if (j.contains("stlPreset") && j["stlPreset"].is_number_integer()) {
            exportStlOpts_.preset = static_cast<StlResolutionPreset>(std::clamp(j["stlPreset"].get<int>(), 0, 2));
        }
        if (j.contains("stlDeviationMm") && j["stlDeviationMm"].is_number()) {
            exportStlOpts_.deviationMm = std::clamp(j["stlDeviationMm"].get<double>(), 0.001, 2.0);
        }
        if (j.contains("stlAngleDeg") && j["stlAngleDeg"].is_number()) {
            exportStlOpts_.angleDeg = std::clamp(j["stlAngleDeg"].get<double>(), 0.5, 45.0);
        }
        if (j.contains("stlKeepOriginalCoords") && j["stlKeepOriginalCoords"].is_boolean()) {
            exportStlOpts_.keepOriginalCoordinates = j["stlKeepOriginalCoords"].get<bool>();
        }
        if (j.contains("stlExportAssembly") && j["stlExportAssembly"].is_boolean()) {
            exportStlOpts_.exportAssemblyStl = j["stlExportAssembly"].get<bool>();
        }
    } catch (...) {
        // Ignore malformed preference file and keep defaults.
    }
}

void AppWindow::saveUiPrefs() const {
    auto p = uiPrefsPath();
    if (p.empty()) return;
    try {
        std::error_code ec;
        if (p.has_parent_path()) {
            std::filesystem::create_directories(p.parent_path(), ec);
        }
        nlohmann::json j = {
            {"uiScale", uiScale_},
            {"baseFontPx", baseFontPx_},
            {"fontChoice", fontChoice_},
            {"language", std::string(i18n::languageCode(uiLang_))},
            {"updateManifestPath", std::string(updateManifestBuf_)},
            {"exportStl", exportStl_},
            {"stlBinaryFormat", exportStlOpts_.binaryFormat},
            {"stlUnit", static_cast<int>(exportStlOpts_.unit)},
            {"stlPreset", static_cast<int>(exportStlOpts_.preset)},
            {"stlDeviationMm", exportStlOpts_.deviationMm},
            {"stlAngleDeg", exportStlOpts_.angleDeg},
            {"stlKeepOriginalCoords", exportStlOpts_.keepOriginalCoordinates},
            {"stlExportAssembly", exportStlOpts_.exportAssemblyStl}
        };
        std::ofstream ofs(p);
        if (ofs.is_open()) {
            ofs << j.dump(2);
        }
    } catch (...) {
        // Non-fatal if settings path is read-only.
    }
}

void AppWindow::setUiLanguage(UiLanguage lang) {
    if (uiLang_ == lang && i18n::currentLanguage() == lang) return;
    uiLang_ = lang;
    i18n::setLanguage(lang);
    uiStyleDirty_ = true;
    saveUiPrefs();
}

void AppWindow::ensureSessionGlyphsLoaded() {
    if (!hasSession_) return;
    std::vector<uint32_t> cps;
    collectUtf8NonAscii(session_.manifest.sourcePartName, cps);
    for (const auto& sp : session_.manifest.sourceFilePaths) {
        collectUtf8NonAscii(sp, cps);
    }
    for (const auto& b : session_.manifest.bodies) {
        collectUtf8NonAscii(b.name, cps);
        collectUtf8NonAscii(b.sourcePartName, cps);
        collectUtf8NonAscii(b.material, cps);
    }
    bool addedAny = false;
    for (uint32_t cp : cps) {
        if (atlasCodepoints_.insert(cp).second) {
            addedAny = true;
        }
    }
    if (addedAny) {
        uiStyleDirty_ = true;
    }
}

void AppWindow::applyUiScaleAndFont() {
    uiScale_ = std::clamp(uiScale_, 0.75f, 2.00f);
    baseFontPx_ = std::clamp(baseFontPx_, 12.0f, 28.0f);
    fontChoice_ = std::clamp(fontChoice_, 0, 4);
    i18n::setLanguage(uiLang_);

    ImGuiIO& io = ImGui::GetIO();
    const float fontPx = std::round(std::clamp(baseFontPx_ * uiScale_, 10.0f, 56.0f));
    io.Fonts->Clear();
    io.Fonts->TexGlyphPadding = 1;

    bool loadedTtf = false;
    auto fontPath = resolveWindowsFontPath(fontChoice_);
    if (!fontPath.empty()) {
        std::string pathStr = fontPath.string();
        ImFontConfig cfg;
        cfg.OversampleH = 2;
        cfg.OversampleV = 2;
        cfg.PixelSnapH = true;
        ImFont* font = io.Fonts->AddFontFromFileTTF(pathStr.c_str(), fontPx, &cfg);
        if (font != nullptr) {
            io.FontGlobalScale = 1.0f;
            loadedTtf = true;
        }
    }
    if (!loadedTtf) {
        io.Fonts->AddFontDefault();
        io.FontGlobalScale = fontPx / 13.0f;
    }

    // Merge Windows CJK fallback font so UI translations (SC/TC/JA) and CJK CAD names render cleanly
    auto cjkPath = resolveWindowsCjkFontPath(uiLang_);
    if (!cjkPath.empty()) {
        ImFontGlyphRangesBuilder builder;
        builder.AddRanges(io.Fonts->GetGlyphRangesDefault());
        if (uiLang_ == UiLanguage::JaJP) {
            builder.AddRanges(io.Fonts->GetGlyphRangesJapanese());
        } else {
            builder.AddRanges(io.Fonts->GetGlyphRangesChineseSimplifiedCommon());
        }

        std::vector<uint32_t> required;
        i18n::appendAllTranslatedCodepoints(required);
        if (hasSession_) {
            for (const auto& sp : session_.manifest.sourceFilePaths) {
                collectUtf8NonAscii(sp, required);
            }
            for (const auto& b : session_.manifest.bodies) {
                collectUtf8NonAscii(b.name, required);
                collectUtf8NonAscii(b.material, required);
            }
        }
        atlasCodepoints_.clear();
        for (uint32_t cp : required) {
            if (cp >= 0x80 && cp <= 0xFFFF) {
                builder.AddChar(static_cast<ImWchar>(cp));
                atlasCodepoints_.insert(cp);
            }
        }

        ImVector<ImWchar> mergedRanges;
        builder.BuildRanges(&mergedRanges);

        ImFontConfig mergeCfg;
        mergeCfg.MergeMode = true;
        mergeCfg.OversampleH = 1;
        mergeCfg.OversampleV = 1;
        mergeCfg.PixelSnapH = true;
        const float cjkPx = loadedTtf ? fontPx : 13.0f;
        std::string cjkStr = cjkPath.string();
        io.Fonts->AddFontFromFileTTF(cjkStr.c_str(), cjkPx, &mergeCfg, mergedRanges.Data);
        io.Fonts->Build();
    } else {
        io.Fonts->Build();
    }

    ImGui_ImplOpenGL3_DestroyFontsTexture();
    ImGui_ImplOpenGL3_CreateFontsTexture();

    ImGui::GetStyle() = baseStyle_;
    ImGui::GetStyle().ScaleAllSizes(uiScale_);
    uiStyleDirty_ = false;
}

void AppWindow::handleUiScaleShortcuts() {
    ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput) return;

    if (!io.KeyCtrl && !io.KeyAlt && hasSession_ && activeFunction_ != AppFunction::BoardTopOpt) {
        if (ImGui::IsKeyPressed(ImGuiKey_H, false)) {
            if (io.KeyShift) {
                showAllBodies();
            } else if (selectedBodyId_ >= 0) {
                hideOrToggleBody(selectedBodyId_, false);
            }
        }
    }

    if (!io.KeyCtrl) return;

    if (ImGui::IsKeyPressed(ImGuiKey_O, false) && !ioBusy_.load()) {
        auto files = browseImportCadFiles();
        if (!files.empty()) openFilesAction(files);
    } else if (ImGui::IsKeyPressed(ImGuiKey_S, false) && hasSession_ && !ioBusy_.load()) {
        saveVerifiedSession(false);
    }

    bool changed = false;
    if (ImGui::IsKeyPressed(ImGuiKey_Equal, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadAdd, false)) {
        uiScale_ = std::clamp(std::round((uiScale_ + 0.10f) * 20.0f) / 20.0f, 0.75f, 2.00f);
        changed = true;
    } else if (ImGui::IsKeyPressed(ImGuiKey_Minus, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadSubtract, false)) {
        uiScale_ = std::clamp(std::round((uiScale_ - 0.10f) * 20.0f) / 20.0f, 0.75f, 2.00f);
        changed = true;
    } else if (ImGui::IsKeyPressed(ImGuiKey_0, false) || ImGui::IsKeyPressed(ImGuiKey_Keypad0, false)) {
        uiScale_ = 1.0f;
        baseFontPx_ = 16.0f;
        changed = true;
    }
    if (changed) {
        uiStyleDirty_ = true;
        saveUiPrefs();
    }
}

void AppWindow::shutdown() {
    if (ioWorker_.joinable()) {
        ioWorker_.join();
    }
    ioBusy_.store(false);
    boardOptView_.shutdown();
    viewport_.shutdown();
    SolidWorksBridge::shutdownBackgroundInstance();
    if (ImGui::GetCurrentContext()) {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
    }
    if (window_) {
        glfwDestroyWindow(window_);
        window_ = nullptr;
    }
    glfwTerminate();
}

int AppWindow::run(const std::vector<std::filesystem::path>& initialFiles) {
    if (initialFiles.size() == 1) {
        const auto& initialFile = initialFiles.front();
        auto ext = initialFile.extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        if (ext == ".json" || std::filesystem::is_directory(initialFile)) {
            openSessionAction(initialFile);
        } else {
            openFilesAction(initialFiles);
        }
    } else if (!initialFiles.empty()) {
        openFilesAction(initialFiles);
    }

    while (!glfwWindowShouldClose(window_)) {
        glfwPollEvents();
        if (uiStyleDirty_) {
            applyUiScaleAndFont();
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        renderUi();

        ImGui::Render();
        int dispW = 0, dispH = 0;
        glfwGetFramebufferSize(window_, &dispW, &dispH);
        glViewport(0, 0, dispW, dispH);
        glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window_);
    }
    return 0;
}

void AppWindow::openFileAction(const std::filesystem::path& path) {
    if (path.empty()) return;
    openFilesAction({path});
}

void AppWindow::openFilesAction(const std::vector<std::filesystem::path>& paths) {
    if (paths.empty() || ioBusy_.load()) return;

    std::vector<std::filesystem::path> uniqueIncoming;
    std::unordered_set<std::string> seenIncoming;
    for (const auto& p : paths) {
        if (p.empty()) continue;
        std::error_code ec;
        std::filesystem::path absP = std::filesystem::absolute(p, ec);
        if (ec) absP = p;
        if (seenIncoming.insert(normalizeUiPathKey(absP)).second) {
            uniqueIncoming.push_back(absP);
        }
    }
    if (uniqueIncoming.empty()) return;

    if (hasSession_ && !session_.manifest.sourceFilePaths.empty()) {
        std::unordered_set<std::string> existingKeys;
        for (const auto& sp : session_.manifest.sourceFilePaths) {
            existingKeys.insert(normalizeUiPathKey(sp));
        }
        std::vector<std::filesystem::path> newFiles;
        std::vector<std::filesystem::path> dupFiles;
        for (const auto& p : uniqueIncoming) {
            if (existingKeys.find(normalizeUiPathKey(p)) != existingKeys.end()) {
                dupFiles.push_back(p);
            } else {
                newFiles.push_back(p);
            }
        }
        if (!dupFiles.empty()) {
            pendingImportNewFiles_ = std::move(newFiles);
            pendingImportDuplicateFiles_ = std::move(dupFiles);
            openImportOverwriteModal_ = true;
            return;
        }
        startImportFilesTask(newFiles, true, {}, false);
    } else {
        startImportFilesTask(uniqueIncoming, false, {}, false);
    }
}

void AppWindow::startImportFilesTask(const std::vector<std::filesystem::path>& paths,
                                     bool appendToCurrent,
                                     const std::vector<std::string>& replacePaths,
                                     bool bypassSwCache) {
    if (paths.empty() || ioBusy_.load()) return;
    if (ioWorker_.joinable()) ioWorker_.join();

    ioAppendMode_ = appendToCurrent;
    ioReplacePaths_ = replacePaths;

    std::string label = (paths.size() == 1)
                            ? paths.front().filename().string()
                            : (std::to_string(paths.size()) + " files");
    ioBusy_.store(true);
    {
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioKind_ = IoTaskKind::ImportFile;
        ioStatus_ = (appendToCurrent ? "Importing " : "Opening ") + label + "...";
        ioProgress_ = 0.04f;
        ioFinished_ = false;
        ioSuccess_ = false;
        ioError_.clear();
    }
    statusMsg_ = (appendToCurrent ? "Importing " : "Opening ") + label + "...";
    lastStatusIsError_ = false;

    ioWorker_ = std::thread([this, paths, bypassSwCache]() {
        LoadedSession loaded;
        std::string err;
        bool ok = CadImporter::importSourceFiles(
            paths, loaded, err,
            [this](const std::string& msg, float p) {
                std::lock_guard<std::mutex> lk(ioMutex_);
                ioStatus_ = msg;
                ioProgress_ = p;
            },
            bypassSwCache);
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioSuccess_ = ok;
        ioError_ = err;
        if (ok) ioLoadedSession_ = std::move(loaded);
        ioFinished_ = true;
        ioBusy_.store(false);
    });
}

void AppWindow::reloadImportedFileAction(const std::string& sourceFilePath) {
    if (sourceFilePath.empty() || ioBusy_.load()) return;
    startImportFilesTask({std::filesystem::path(sourceFilePath)}, true, {sourceFilePath}, true);
}

void AppWindow::removeImportedFileAction(const std::string& sourceFilePath) {
    if (!hasSession_ || sourceFilePath.empty() || ioBusy_.load()) return;
    std::string removedName = std::filesystem::path(sourceFilePath).filename().string();
    CadImporter::removeSourceFileFromSession(session_, sourceFilePath);

    if (session_.manifest.sourceFilePaths.empty()) {
        clearAllImportedFilesAction();
        statusMsg_ = "Removed '" + removedName + "'. No imported files remaining.";
        lastStatusIsError_ = false;
        return;
    }

    bool selExists = false;
    for (const auto& b : session_.manifest.bodies) {
        if (b.id == selectedBodyId_) { selExists = true; break; }
    }
    if (!selExists) {
        selectedBodyId_ = session_.manifest.bodies.empty() ? -1 : session_.manifest.bodies.front().id;
        for (const auto& b : session_.manifest.bodies) {
            if (b.verifiedCategory == BodyCategory::Board && b.boardInfo.has_value()) {
                boardOptView_.selectBoard(b.id, session_);
                break;
            }
        }
    }
    sourceFileFilterIdx_ = std::clamp(sourceFileFilterIdx_, 0, static_cast<int>(session_.manifest.sourceFilePaths.size()));
    syncViewportTabSelection_ = true;
    viewport_.setMeshes(session_.meshes);
    fitCameraToSession();
    dirty_ = true;
    statusMsg_ = "Removed '" + removedName + "' (" +
                 std::to_string(session_.manifest.sourceFilePaths.size()) + " file(s), " +
                 std::to_string(session_.manifest.bodies.size()) + " bodies remaining).";
    lastStatusIsError_ = false;
}

void AppWindow::clearAllImportedFilesAction() {
    if (ioBusy_.load()) return;
    session_ = LoadedSession{};
    hasSession_ = false;
    selectedBodyId_ = -1;
    sourceFileFilterIdx_ = 0;
    syncViewportTabSelection_ = true;
    partSwitcherOpen_ = false;
    partSwitcherHoldSpace_ = false;
    dirty_ = false;
    hasLastExport_ = false;
    hasLastFabExport_ = false;
    lastExportError_.clear();
    lastFabError_.clear();
    viewport_.setMeshes({});
    activeFunction_ = AppFunction::Import;
    statusMsg_ = "Cleared all imported files. Import a .SLDPRT, .SLDASM, or .STEP file (Ctrl+O) to begin.";
    lastStatusIsError_ = false;
}

void AppWindow::openSessionAction(const std::filesystem::path& path) {
    if (ioBusy_.load()) return;
    if (ioWorker_.joinable()) ioWorker_.join();

    ioBusy_.store(true);
    {
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioKind_ = IoTaskKind::LoadSession;
        ioStatus_ = "Loading temp session...";
        ioProgress_ = 0.05f;
        ioFinished_ = false;
        ioSuccess_ = false;
        ioError_.clear();
    }
    statusMsg_ = "Loading temp session...";
    lastStatusIsError_ = false;

    ioWorker_ = std::thread([this, path]() {
        LoadedSession loaded;
        std::string err;
        bool ok = CadImporter::loadExistingSession(
            path, loaded, err,
            [this](const std::string& msg, float p) {
                std::lock_guard<std::mutex> lk(ioMutex_);
                ioStatus_ = msg;
                ioProgress_ = p;
            });
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioSuccess_ = ok;
        ioError_ = err;
        if (ok) ioLoadedSession_ = std::move(loaded);
        ioFinished_ = true;
        ioBusy_.store(false);
    });
}

void AppWindow::startExportAction() {
    if (ioBusy_.load() || !hasSession_) return;
    if (ioWorker_.joinable()) ioWorker_.join();

    ExportOptions opts;
    opts.exportSldprtOnly = true;
    opts.exportSldprtViaCom = true;
    opts.exportAssemblyStep = false;
    opts.exportStl = false;
    opts.customOutputDir = activeExportOutputDir_;
    opts.cleanExistingOutputs = activeExportCleanExisting_;
    opts.skipExistingParts = activeExportSkipExisting_;
    opts.swOpts.versionMode = static_cast<SwExportVersionMode>(std::clamp(exportSwVerMode_, 0, 2));
    opts.swOpts.alsoExportParasolidXt = false;

    LoadedSession sessionSnapshot = session_;

    ioBusy_.store(true);
    {
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioKind_ = IoTaskKind::ExportAll;
        ioStatus_ = "Starting Step 4 export (.SLDPRT only)...";
        ioProgress_ = 0.04f;
        ioFinished_ = false;
        ioSuccess_ = false;
        ioError_.clear();
    }
    statusMsg_ = "Exporting optimized SolidWorks .SLDPRT...";
    lastStatusIsError_ = false;

    ioWorker_ = std::thread([this, sessionSnapshot, opts]() {
        ExportSummary sum;
        std::string err;
        bool ok = CadExporter::exportAll(
            sessionSnapshot, opts, sum, err,
            [this](const std::string& msg, float p) {
                std::lock_guard<std::mutex> lk(ioMutex_);
                ioStatus_ = msg;
                ioProgress_ = p;
            });
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioSuccess_ = ok;
        ioError_ = err;
        if (ok) ioExportSummary_ = std::move(sum);
        ioFinished_ = true;
        ioBusy_.store(false);
    });
}

void AppWindow::startFabricateExportAction() {
    if (ioBusy_.load() || !hasSession_) return;
    if (ioWorker_.joinable()) ioWorker_.join();

    FabricationExportOptions opts;
    opts.customOutputDir = activeFabOutputDir_;
    opts.cleanExistingOutputs = true;
    opts.skipExistingParts = activeFabSkipExisting_;
    opts.stlOpts = exportStlOpts_;

    LoadedSession sessionSnapshot = session_;

    ioBusy_.store(true);
    {
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioKind_ = IoTaskKind::ExportFabricate;
        ioStatus_ = "Starting fabrication format conversion...";
        ioProgress_ = 0.04f;
        ioFinished_ = false;
        ioSuccess_ = false;
        ioError_.clear();
    }
    statusMsg_ = "Exporting into MechKit_Export/ (STEP / DXF / STL / PDF)...";
    lastStatusIsError_ = false;

    ioWorker_ = std::thread([this, sessionSnapshot, opts]() {
        FabricationExportSummary sum;
        std::string err;
        bool ok = CadExporter::exportFabrication(
            sessionSnapshot, opts, sum, err,
            [this](const std::string& msg, float p) {
                std::lock_guard<std::mutex> lk(ioMutex_);
                ioStatus_ = msg;
                ioProgress_ = p;
            });
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioSuccess_ = ok;
        ioError_ = err;
        if (ok) ioFabSummary_ = std::move(sum);
        ioFinished_ = true;
        ioBusy_.store(false);
    });
}

void AppWindow::exportSingleTubePdfAction(int bodyId) {
    if (!hasSession_ || ioBusy_.load()) return;

    size_t targetIdx = session_.manifest.bodies.size();
    for (size_t i = 0; i < session_.manifest.bodies.size(); ++i) {
        if (session_.manifest.bodies[i].id == bodyId) {
            targetIdx = i;
            break;
        }
    }
    if (targetIdx >= session_.manifest.bodies.size() ||
        targetIdx >= session_.shapes.size() ||
        session_.shapes[targetIdx].IsNull()) {
        statusMsg_ = "Cannot export Tube PDF: invalid or empty body shape.";
        lastStatusIsError_ = true;
        return;
    }

    const auto& targetRec = session_.manifest.bodies[targetIdx];
    std::string targetSrc = targetRec.sourceFilePath.empty()
                                ? session_.manifest.sourceFilePath
                                : targetRec.sourceFilePath;

    // Count geometrically identical bodies in the same source file to determine X<qty>_<part_name>
    std::vector<size_t> matchingIndices{targetIdx};
    auto sigTarget = cad_detail::computeShape3DSignature(session_.shapes[targetIdx]);
    for (size_t i = 0; i < session_.manifest.bodies.size(); ++i) {
        if (i == targetIdx) continue;
        const auto& b = session_.manifest.bodies[i];
        if (b.verifiedCategory != BodyCategory::Tube) continue;
        std::string bSrc = b.sourceFilePath.empty() ? session_.manifest.sourceFilePath : b.sourceFilePath;
        if (bSrc != targetSrc) continue;
        if (i < session_.shapes.size() && !session_.shapes[i].IsNull()) {
            auto sigOther = cad_detail::computeShape3DSignature(session_.shapes[i]);
            if (cad_detail::areShapes3DGeometricallySame(targetRec, sigTarget, b, sigOther)) {
                matchingIndices.push_back(i);
            }
        }
    }

    int qty = static_cast<int>(matchingIndices.size());
    std::string cleanRaw = cad_detail::deriveGroupRawName(matchingIndices, session_.manifest.bodies);
    std::string safeName = SessionManager::makeSafeFilename(cleanRaw);
    if (safeName.empty()) safeName = "tube_" + std::to_string(targetRec.id);
    std::string fileBase = (qty > 1) ? ("X" + std::to_string(qty) + "_" + safeName) : safeName;

    std::filesystem::path srcPath = utf8ToPath(targetSrc);
    std::filesystem::path exportRoot = SessionManager::getExportRootForSource(srcPath);
    std::string partStem = SessionManager::makeSafeFilename(
        !targetRec.sourcePartName.empty() ? targetRec.sourcePartName : pathToUtf8(srcPath.stem()));
    if (partStem.empty()) partStem = "part";
    std::filesystem::path tubeDir = exportRoot / partStem / "Tube";
    std::error_code ec;
    std::filesystem::path initDir = std::filesystem::exists(tubeDir, ec)
                                        ? tubeDir
                                        : (std::filesystem::exists(exportRoot, ec) ? exportRoot : srcPath.parent_path());
    std::filesystem::path defaultPath = initDir / utf8ToPath(fileBase + ".pdf");

    auto outPath = ui::browseSaveFile(
        L"PDF Drawing (*.pdf)\0*.pdf\0All Files (*.*)\0*.*\0",
        L"Export Tube Engineering Drawing (PDF)",
        L"pdf",
        defaultPath);
    if (outPath.empty()) return;

    TubePdfOptions opts;
    opts.quantity = qty;
    opts.partTitle = "X" + std::to_string(qty) + "_" + cleanRaw;
    std::string err;
    if (CadExporter::writeTubePdf(session_.shapes[targetIdx], targetRec, outPath, opts, err)) {
        statusMsg_ = "Exported Tube PDF: " + pathToUtf8(outPath.filename()) + " (" + pathToUtf8(outPath.parent_path()) + ")";
        lastStatusIsError_ = false;
    } else {
        statusMsg_ = "Tube PDF export failed: " + err;
        lastStatusIsError_ = true;
    }
}

void AppWindow::pollIoWorker() {
    bool finished = false;
    IoTaskKind kind = IoTaskKind::None;
    bool ok = false;
    std::string err;
    std::string liveMsg;
    LoadedSession loadedCopy;
    ExportSummary exportCopy;
    FabricationExportSummary fabCopy;

    {
        std::lock_guard<std::mutex> lk(ioMutex_);
        if (ioBusy_.load()) {
            liveMsg = ioStatus_;
        }
        if (ioFinished_) {
            finished = true;
            kind = ioKind_;
            ok = ioSuccess_;
            err = ioError_;
            if (ok && (kind == IoTaskKind::ImportFile || kind == IoTaskKind::LoadSession)) {
                loadedCopy = std::move(ioLoadedSession_);
            } else if (ok && kind == IoTaskKind::ExportAll) {
                exportCopy = std::move(ioExportSummary_);
            } else if (ok && kind == IoTaskKind::ExportFabricate) {
                fabCopy = std::move(ioFabSummary_);
            }
            ioFinished_ = false;
            ioKind_ = IoTaskKind::None;
        }
    }

    if (!liveMsg.empty()) {
        statusMsg_ = liveMsg;
        lastStatusIsError_ = false;
    }

    if (!finished) return;
    if (ioWorker_.joinable()) ioWorker_.join();

    if (kind == IoTaskKind::ImportFile || kind == IoTaskKind::LoadSession) {
        const bool wasAppend = (kind == IoTaskKind::ImportFile && ioAppendMode_ && hasSession_);
        const size_t replacedCnt = ioReplacePaths_.size();
        const std::vector<std::string> replacePathsCopy = ioReplacePaths_;
        ioAppendMode_ = false;
        ioReplacePaths_.clear();

        if (!ok) {
            statusMsg_ = (kind == IoTaskKind::ImportFile ? "Import failed: " : "Load session failed: ") + err;
            lastStatusIsError_ = true;
            return;
        }

        if (wasAppend) {
            const size_t addedBodies = loadedCopy.manifest.bodies.size();
            const size_t incomingFileCnt = loadedCopy.manifest.sourceFilePaths.size();
            CadImporter::mergeImportedSession(session_, std::move(loadedCopy), replacePathsCopy);
            ensureSessionGlyphsLoaded();
            hasLastExport_ = false;
            hasLastFabExport_ = false;
            dirty_ = true;
            viewport_.setMeshes(session_.meshes);

            bool selExists = false;
            for (const auto& b : session_.manifest.bodies) {
                if (b.id == selectedBodyId_) { selExists = true; break; }
            }
            if (!selExists) {
                selectedBodyId_ = session_.manifest.bodies.empty() ? -1 : session_.manifest.bodies.front().id;
                for (const auto& b : session_.manifest.bodies) {
                    if (b.verifiedCategory == BodyCategory::Board && b.boardInfo.has_value()) {
                        boardOptView_.selectBoard(b.id, session_);
                        break;
                    }
                }
            }

            selectPartFilter(static_cast<int>(session_.manifest.sourceFilePaths.size()), true);
            statusMsg_ = (replacedCnt > 0 ? "Updated " : "Added ") + std::to_string(incomingFileCnt) +
                         " file(s) (" + std::to_string(addedBodies) + " bodies). Total: " +
                         std::to_string(session_.manifest.sourceFilePaths.size()) + " file(s), " +
                         std::to_string(session_.manifest.bodies.size()) + " bodies.";
            lastStatusIsError_ = false;
        } else {
            session_ = std::move(loadedCopy);
            hasSession_ = true;
            ensureSessionGlyphsLoaded();
            if (kind == IoTaskKind::LoadSession) {
                activeFunction_ = AppFunction::Parts;
            }
            sourceFileFilterIdx_ = (session_.manifest.sourceFilePaths.size() > 1) ? 1 : 0;
            syncViewportTabSelection_ = true;
            partSwitcherOpen_ = false;
            partSwitcherHoldSpace_ = false;
            selectedBodyId_ = session_.manifest.bodies.empty() ? -1 : session_.manifest.bodies.front().id;
            for (const auto& b : session_.manifest.bodies) {
                if (b.verifiedCategory == BodyCategory::Board && b.boardInfo.has_value()) {
                    boardOptView_.selectBoard(b.id, session_);
                    break;
                }
            }
            for (int i = 0; i < 4; ++i) catFilter_[i] = true;
            dirty_ = false;
            hasLastExport_ = false;
            hasLastFabExport_ = false;
            viewport_.setMeshes(session_.meshes);
            fitCameraToSession();
            std::string fileInfo = (session_.manifest.sourceFilePaths.size() > 1)
                                       ? (std::to_string(session_.manifest.sourceFilePaths.size()) + " files")
                                       : session_.manifest.sourcePartName;
            statusMsg_ = "Loaded " + std::to_string(session_.manifest.bodies.size()) +
                         " bodies (" + fileInfo + "). Choose Parts, Board TopOpt, or Auto-Fabricate.";
            lastStatusIsError_ = false;
        }
    } else if (kind == IoTaskKind::ExportAll) {
        if (ok) {
            lastExport_ = std::move(exportCopy);
            hasLastExport_ = true;
            lastExportError_.clear();
            if (!lastExport_.sldprtExported && lastExport_.skippedExistingParts > 0) {
                statusMsg_ = "Skipped " + std::to_string(lastExport_.skippedExistingParts) +
                             " existing .SLDPRT part(s) in: " + lastExport_.outputRootDir.string();
            } else {
                statusMsg_ = "Exported .SLDPRT to: " + lastExport_.outputRootDir.string() +
                             (lastExport_.skippedExistingParts > 0
                                  ? (" (skipped " + std::to_string(lastExport_.skippedExistingParts) + " existing)")
                                  : "");
            }
            lastStatusIsError_ = false;
        } else {
            hasLastExport_ = false;
            lastExportError_ = err;
            statusMsg_ = "Export failed: " + err;
            lastStatusIsError_ = true;
        }
    } else if (kind == IoTaskKind::ExportFabricate) {
        if (ok) {
            lastFabExport_ = std::move(fabCopy);
            hasLastFabExport_ = true;
            lastFabError_.clear();
            if (lastFabExport_.exportedFiles.empty() && lastFabExport_.skippedExistingParts > 0) {
                statusMsg_ = "Skipped " + std::to_string(lastFabExport_.skippedExistingParts) +
                             " existing part(s) in: " + lastFabExport_.outputRootDir.string();
            } else {
                statusMsg_ = "MechKit_Export complete (" + std::to_string(lastFabExport_.exportedFiles.size()) +
                             " file(s) across " + std::to_string(std::max(1, lastFabExport_.sourceFileCount)) +
                             " part folder(s))" +
                             (lastFabExport_.skippedExistingParts > 0
                                  ? (" [skipped " + std::to_string(lastFabExport_.skippedExistingParts) + " existing]")
                                  : "") +
                             " -> " + lastFabExport_.outputRootDir.string();
            }
            lastStatusIsError_ = false;
        } else {
            hasLastFabExport_ = false;
            lastFabError_ = err;
            statusMsg_ = "Fabricate export failed: " + err;
            lastStatusIsError_ = true;
        }
    }
}

void AppWindow::saveVerifiedSession(bool markAllVerified) {
    if (!hasSession_) return;
    if (markAllVerified) {
        for (auto& b : session_.manifest.bodies) b.userVerified = true;
        session_.manifest.allVerified = true;
    }
    CadImporter::refreshAfterCategoryEdit(session_);
    CadImporter::ensurePerBodyStepsStaged(session_);

    std::string err;
    if (!SessionManager::saveManifest(session_.manifest, err)) {
        statusMsg_ = "Save failed: " + err;
        lastStatusIsError_ = true;
        return;
    }
    SessionManager::syncCategoryFolders(session_.manifest, err);
    dirty_ = false;

    int optCount = 0;
    for (const auto& b : session_.manifest.bodies) {
        if (b.verifiedCategory == BodyCategory::Board && b.optimizeTarget) optCount++;
    }
    statusMsg_ = markAllVerified
                     ? ("Saved! " + std::to_string(optCount) + " board(s) ready for Board TopOpt.")
                     : "Saved manifest.json & by_category/ folders.";
    lastStatusIsError_ = false;
}

void AppWindow::renderUi() {
    handleUiScaleShortcuts();
    handlePartSwitcherInput();
    pollIoWorker();

    ImGuiIO& io = ImGui::GetIO();
    const ImGuiStyle& style = ImGui::GetStyle();
    const float s = uiScale_;
    const float fs = std::max(s, ImGui::GetFontSize() / 16.0f);
    const float fullW = io.DisplaySize.x;
    const float fullH = io.DisplaySize.y;
    const float minTopH = ImGui::GetFrameHeight() * 2.0f + style.WindowPadding.y * 2.0f + 8.0f;
    const float topH = std::clamp(measuredTopBarH_, minTopH, std::max(minTopH, fullH * 0.34f));
    const float statusH = std::max(26.0f * s, ImGui::GetTextLineHeight() + style.WindowPadding.y * 2.0f + 2.0f);
    const float mainH = std::max(100.0f, fullH - topH - statusH);

    // Top bar (Quick Access Bar + CommandManager Ribbon)
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(fullW, topH));
    ImGui::Begin("##TopBar", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                     ImGuiWindowFlags_NoScrollWithMouse);
    renderTopBar();
    ImGui::End();

    // Main Workspace Area: Import CAD, Parts view, or selected Function workspace
    if (activeFunction_ == AppFunction::Import) {
        renderImportWorkspace(topH, fullW, mainH, fs);
    } else if (activeFunction_ == AppFunction::BoardTopOpt) {
        renderBoardTopOptWorkspace(topH, fullW, mainH, fs);
    } else if (activeFunction_ == AppFunction::Fabricate) {
        renderFabricateWorkspace(topH, fullW, mainH, fs);
    } else {
        renderPartsWorkspace(topH, fullW, mainH, fs);
    }

    // Bottom Status Bar
    ImGui::SetNextWindowPos(ImVec2(0, fullH - statusH));
    ImGui::SetNextWindowSize(ImVec2(fullW, statusH));
    ImGui::Begin("##StatusBar", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                     ImGuiWindowFlags_NoScrollWithMouse);
    if (lastStatusIsError_) {
        ImGui::TextColored(ImVec4(1.0f, 0.42f, 0.38f, 1.0f), "%s", statusMsg_.c_str());
    } else {
        ImGui::TextUnformatted(statusMsg_.c_str());
    }
    ImGui::End();

    renderExportModal();
    renderStlSettingsModal();
    renderOverwriteModals();
    renderBodyContextMenu();
    renderPartSwitcherOverlay();

    if (ioBusy_.load()) {
        std::string curMsg;
        float curProg = 0.0f;
        IoTaskKind curKind = IoTaskKind::None;
        {
            std::lock_guard<std::mutex> lk(ioMutex_);
            curMsg = ioStatus_;
            curProg = ioProgress_;
            curKind = ioKind_;
        }
        if (curKind != IoTaskKind::ExportAll && curKind != IoTaskKind::ExportFabricate) {
            ImVec2 center = ImGui::GetMainViewport()->GetCenter();
            ImGui::SetNextWindowPos(center, ImGuiCond_Always, ImVec2(0.5f, 0.5f));
            ImGui::SetNextWindowSize(ImVec2(430.0f * fs, 0.0f));
            if (ImGui::Begin("##IoProgressOverlay", nullptr,
                             ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize)) {
                ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "%s", tr("Processing CAD Data..."));
                ImGui::TextWrapped("%s", curMsg.c_str());
                ImGui::ProgressBar(curProg, ImVec2(-1.0f, 18.0f * fs));
            }
            ImGui::End();
        }
    }
}

int AppWindow::countOptimizedBoards() const {
    if (!hasSession_) return 0;
    int cnt = 0;
    for (const auto& b : session_.manifest.bodies) {
        if (b.verifiedCategory == BodyCategory::Board &&
            b.boardInfo.has_value() &&
            b.optResult.has_value() &&
            b.optResult->valid) {
            cnt++;
        }
    }
    return cnt;
}

void AppWindow::renderTopBar() {
    const ImGuiStyle& style = ImGui::GetStyle();
    renderQuickAccessBar();
    ImGui::Separator();
    renderFunctionRibbon();
    renderUiScalePopup();
    renderAboutUpdatePopup();

    float minH = ImGui::GetFrameHeight() * 2.0f + style.WindowPadding.y * 2.0f + 8.0f;
    float contentH = ImGui::GetCursorPosY() - style.ItemSpacing.y + style.WindowPadding.y + 3.0f;
    measuredTopBarH_ = std::max(minH, contentH);
}

void AppWindow::renderQuickAccessBar() {
    const ImGuiStyle& style = ImGui::GetStyle();
    const float limitX = ImGui::GetWindowContentRegionMax().x;
    const float rowStartX = ImGui::GetCursorPosX();
    float curRightX = rowStartX;
    bool firstItem = true;

    auto placeItem = [&](float nextW, float customGap = -1.0f) {
        float gap = (customGap >= 0.0f) ? customGap : style.ItemSpacing.x;
        if (firstItem) {
            firstItem = false;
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

    const float btnPx = std::max(24.0f, 27.0f * uiScale_);
    const bool ioBusyNow = ioBusy_.load();

    // Brand label
    const char* brand = "MECHKIT";
    float brandW = ImGui::CalcTextSize(brand).x + 4.0f;
    placeItem(brandW);
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(ImVec4(0.45f, 0.78f, 1.00f, 1.0f), "%s", brand);
    if (ImGui::IsItemHovered()) {
        ui::showRichTooltip("MechKit — CAD Automation & Fabrication Suite", nullptr,
                            "Modular C++ CAD automation, optimization & fabrication suite.\n"
                            "Import CAD files first, then switch tools on the ribbon below.");
    }

    placeItem(btnPx, 8.0f * uiScale_);
    if (ui::iconButton(ui::IconId::Home, "##qa_home", btnPx,
                       tr("Parts Overview"), nullptr,
                       "View imported 3D assembly, hide/inspect bodies, and choose optimization or fabrication.",
                       activeFunction_ == AppFunction::Parts)) {
        activeFunction_ = AppFunction::Parts;
    }

    placeItem(btnPx);
    ImGui::BeginDisabled(ioBusyNow);
    if (ui::iconButton(ui::IconId::OpenFile, "##qa_open", btnPx,
                       tr("Import CAD File(s)"), "Ctrl+O",
                       "Open one or more SolidWorks .SLDPRT, .SLDASM, or .STEP/.STP files and add them to the current session.")) {
        auto files = browseImportCadFiles();
        if (!files.empty()) {
            openFilesAction(files);
        }
    }

    placeItem(btnPx);
    if (ui::iconButton(ui::IconId::LoadSession, "##qa_load_sess", btnPx,
                       tr("Load Temp Session"), nullptr,
                       "Resume a previously imported session from manifest.json.")) {
        auto p = ui::browseOpenFile(
            L"Session Manifest (manifest.json)\0manifest.json\0JSON Files (*.json)\0*.json\0",
            L"Select Temp Session manifest.json");
        if (!p.empty()) {
            openSessionAction(p);
        }
    }
    ImGui::EndDisabled();

    placeItem(btnPx);
    ImGui::BeginDisabled(!hasSession_ || ioBusyNow);
    if (ui::iconButton(ui::IconId::TempFolder, "##qa_folder", btnPx,
                       tr("Open Temp Folder"), nullptr,
                       "Open the temporary working folder storing extracted bodies and manifest.json.")) {
        ui::openFolderInExplorer(session_.manifest.sessionDir);
    }

    placeItem(btnPx);
    if (ui::iconButton(ui::IconId::Save, "##qa_save", btnPx,
                       tr("Save Changes"), "Ctrl+S",
                       "Stage per-body STEP files and save verified categories to manifest.json.",
                       false, ImVec4(0.20f, 0.48f, 0.85f, 1.0f), dirty_)) {
        saveVerifiedSession(false);
    }
    ImGui::EndDisabled();

    int optCount = countOptimizedBoards();
    placeItem(btnPx);
    ImGui::BeginDisabled(!hasSession_ || boardOptView_.isRunning() || ioBusyNow);
    if (ui::iconButton(ui::IconId::Export, "##qa_export", btnPx,
                       tr("Export"), nullptr,
                       "Export Optimized .SLDPRT or MechKit_Export/ (STEP, DXF, STL & Tube PDF).",
                       false, ImVec4(0.76f, 0.42f, 0.12f, 1.0f))) {
        hasLastExport_ = false;
        lastExportError_.clear();
        hasLastFabExport_ = false;
        lastFabError_.clear();
        exportModalSelectTab_ = (activeFunction_ == AppFunction::Fabricate) ? 1
                              : (optCount > 0 ? 0 : 1);
        openExportModal_ = true;
    }
    ImGui::EndDisabled();

    placeItem(7.0f, 6.0f * uiScale_);
    ui::ribbonSeparator(btnPx);

    placeItem(btnPx, 6.0f * uiScale_);
    char uiTipTitle[96];
    std::snprintf(uiTipTitle, sizeof(uiTipTitle), "%s (%d%%)",
                  tr("Display: Font & Relative UI Size"),
                  static_cast<int>(std::lround(uiScale_ * 100.0f)));
    if (ui::iconButton(ui::IconId::UiScale, "##qa_uiscale", btnPx,
                       uiTipTitle, "Ctrl+/Ctrl-/Ctrl0",
                       "Customize interface font family, font pixel size, and relative UI scaling.")) {
        ImGui::OpenPopup("##UiScalePopup");
    }

    placeItem(btnPx);
    char verTitle[64];
    std::snprintf(verTitle, sizeof(verTitle), "About MechKit v%s", MECHKIT_VERSION_STR);
    if (ui::iconButton(ui::IconId::VersionInfo, "##qa_version", btnPx,
                       verTitle, nullptr,
                       "View installed version, build info, changelog, and check shared folder for updates.")) {
        ImGui::OpenPopup("##AboutUpdatePopup");
    }

    // Compact Language selector (EN / 简 / 繁 / 日)
    const float langComboW = 54.0f * uiScale_;
    placeItem(langComboW, 6.0f * uiScale_);
    ImGui::SetNextItemWidth(langComboW);
    if (ImGui::BeginCombo("##qa_lang", i18n::languageShortName(uiLang_))) {
        for (int li = 0; li < 4; ++li) {
            auto candidate = static_cast<UiLanguage>(li);
            bool isSelected = (uiLang_ == candidate);
            if (ImGui::Selectable(i18n::languageDisplayName(candidate), isSelected)) {
                setUiLanguage(candidate);
            }
            if (isSelected) ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) {
        ui::showRichTooltip(tr("Language"), nullptr, "English / 简体中文 / 繁體中文 / 日本語");
    }

    // Right-aligned active file + SolidWorks COM status
    std::string docName = tr("No active part");
    if (hasSession_) {
        if (session_.manifest.sourceFilePaths.size() > 1) {
            std::string firstFn = pathToUtf8(utf8ToPath(session_.manifest.sourceFilePaths.front()).filename());
            docName = std::to_string(session_.manifest.sourceFilePaths.size()) + " " + tr("Files") + " (" + firstFn + ", ...)";
        } else {
            docName = pathToUtf8(utf8ToPath(session_.manifest.sourceFilePath).filename());
        }
    }
    char swTxt[256];
    if (swYear_ >= 2000) {
        std::snprintf(swTxt, sizeof(swTxt), "%s  |  SolidWorks %d COM: Ready", docName.c_str(), swYear_);
    } else if (swAvailable_) {
        std::snprintf(swTxt, sizeof(swTxt), "%s  |  SolidWorks COM: Ready", docName.c_str());
    } else {
        std::snprintf(swTxt, sizeof(swTxt), "%s  |  STEP Mode (SW COM N/A)", docName.c_str());
    }
    float swW = ImGui::CalcTextSize(swTxt).x;
    float rightStart = limitX - swW;
    if (rightStart >= curRightX + style.ItemSpacing.x) {
        ImGui::SameLine(rightStart);
    }
    ImGui::AlignTextToFramePadding();
    if (swAvailable_) {
        ImGui::TextColored(ImVec4(0.45f, 0.88f, 0.55f, 1.0f), "%s", swTxt);
    } else {
        ImGui::TextColored(ImVec4(0.95f, 0.72f, 0.30f, 1.0f), "%s", swTxt);
    }
}

void AppWindow::renderFunctionRibbon() {
    const ImGuiStyle& style = ImGui::GetStyle();
    const float limitX = ImGui::GetWindowContentRegionMax().x;
    const float rowStartX = ImGui::GetCursorPosX();
    float curRightX = rowStartX;
    bool firstItem = true;

    auto calcRibbonW = [&](const char* line1, const char* line2) -> float {
        float w1 = (line1 && line1[0]) ? ImGui::CalcTextSize(line1).x : 0.0f;
        float w2 = (line2 && line2[0]) ? ImGui::CalcTextSize(line2).x : 0.0f;
        return std::max(60.0f * uiScale_, std::max(w1, w2) + 18.0f * uiScale_);
    };
    const float ribbonH = 26.0f * uiScale_ + ImGui::GetTextLineHeight() * 2.0f + 14.0f * uiScale_;

    auto placeRibbon = [&](float nextW, float customGap = -1.0f) {
        float gap = (customGap >= 0.0f) ? customGap : style.ItemSpacing.x;
        if (firstItem) {
            firstItem = false;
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

    const bool ioBusyNow = ioBusy_.load();

    // 1. General Import Workspace
    char fileCountBadge[16] = "";
    if (hasSession_ && !session_.manifest.sourceFilePaths.empty()) {
        std::snprintf(fileCountBadge, sizeof(fileCountBadge), "%zu", session_.manifest.sourceFilePaths.size());
    }
    placeRibbon(calcRibbonW(tr("Import"), tr("CAD")));
    if (ui::ribbonButton(ui::IconId::OpenFile, "##rb_import", tr("Import"), tr("CAD"), uiScale_,
                         tr("Import CAD Files"), "Ctrl+O",
                         "Manage imported .SLDPRT, .SLDASM, and .STEP/.STP files, add new files, reload, or remove.",
                         activeFunction_ == AppFunction::Import, ImVec4(0.18f, 0.48f, 0.82f, 1.0f), fileCountBadge)) {
        activeFunction_ = AppFunction::Import;
    }

    placeRibbon(7.0f, 8.0f * uiScale_);
    ui::ribbonSeparator(ribbonH);

    // 2. General Parts & Visibility Workspace
    placeRibbon(calcRibbonW(tr("Parts"), tr("Bodies")), 8.0f * uiScale_);
    if (ui::ribbonButton(ui::IconId::StepVerify, "##rb_parts", tr("Parts"), tr("Bodies"), uiScale_,
                         tr("Parts & Bodies"), nullptr,
                         "Inspect 3D bodies, right-click or press H/Tab to hide bodies, verify categories, and pick a function.",
                         activeFunction_ == AppFunction::Parts)) {
        activeFunction_ = AppFunction::Parts;
    }

    // 3. Board Topology Optimization
    placeRibbon(calcRibbonW(tr("Board"), tr("TopOpt")));
    if (ui::ribbonButton(ui::IconId::FuncBoardTopOpt, "##rb_topopt", tr("Board"), tr("TopOpt"), uiScale_,
                         tr("Board Topology Optimization"), nullptr,
                         "2D Through-Cut & 2.5D Pocketing optimization, pocket editing, and .SLDPRT export.",
                         activeFunction_ == AppFunction::BoardTopOpt)) {
        if (hasSession_ && selectedBodyId_ >= 0) {
            for (const auto& b : session_.manifest.bodies) {
                if (b.id == selectedBodyId_ && b.verifiedCategory == BodyCategory::Board && b.boardInfo.has_value()) {
                    boardOptView_.selectBoard(b.id, session_);
                    break;
                }
            }
        }
        activeFunction_ = AppFunction::BoardTopOpt;
    }

    // 4. Auto-Fabricate
    placeRibbon(calcRibbonW(tr("Auto-"), tr("Fabricate")));
    if (ui::ribbonButton(ui::IconId::FuncFabricate, "##rb_fab", tr("Auto-"), tr("Fabricate"), uiScale_,
                         tr("Auto-Fabricate Converter"), nullptr,
                         "Automatically sort 2D (STEP+DXF), 2.5D (STEP+STL), 3D (STEP+STL), and Tube (PDF) into MechKit_Export/<part>/.",
                         activeFunction_ == AppFunction::Fabricate)) {
        if (hasSession_) {
            for (size_t i = 0; i < session_.manifest.bodies.size() && i < session_.shapes.size(); ++i) {
                BodyClassifier::classifyFabricationKind(session_.shapes[i], session_.manifest.bodies[i]);
            }
        }
        activeFunction_ = AppFunction::Fabricate;
    }

    placeRibbon(7.0f, 8.0f * uiScale_);
    ui::ribbonSeparator(ribbonH);

    // 5. Unified Simplified Export
    const int optCount = countOptimizedBoards();
    char countBadge[16] = "";
    if (optCount > 0) std::snprintf(countBadge, sizeof(countBadge), "%d", optCount);
    placeRibbon(calcRibbonW(tr("Export"), tr("Output")), 8.0f * uiScale_);
    ImGui::BeginDisabled(!hasSession_ || ioBusyNow || boardOptView_.isRunning());
    if (ui::ribbonButton(ui::IconId::StepExport, "##rb_export", tr("Export"), tr("Output"), uiScale_,
                         tr("Export Output Files"), nullptr,
                         "Export Optimized .SLDPRT or MechKit_Export/ (STEP, DXF, STL, Tube PDF).",
                         false, ImVec4(0.76f, 0.42f, 0.12f, 1.0f), countBadge)) {
        hasLastExport_ = false;
        lastExportError_.clear();
        hasLastFabExport_ = false;
        lastFabError_.clear();
        exportModalSelectTab_ = (activeFunction_ == AppFunction::Fabricate) ? 1
                              : (optCount > 0 ? 0 : 1);
        openExportModal_ = true;
    }
    ImGui::EndDisabled();
}

void AppWindow::renderImportWorkspace(float topH, float fullW, float mainH, float fs) {
    const float rLo = std::min(340.0f * fs, fullW * 0.46f);
    const float rHi = std::max(rLo, std::min(560.0f * fs, fullW * 0.50f));
    const float rightW = std::clamp(std::max(fullW * 0.34f, 380.0f * fs), rLo, rHi);
    const float viewW = std::max(200.0f, fullW - rightW);

    ImGui::SetNextWindowPos(ImVec2(0, topH));
    ImGui::SetNextWindowSize(ImVec2(viewW, mainH));
    std::string impVpTitle = std::string(hasSession_ ? tr("3D Assembly") : tr("3D Preview")) + "###ImportViewport";
    ImGui::Begin(impVpTitle.c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);
    renderViewportPanel();
    ImGui::End();

    ImGui::SetNextWindowPos(ImVec2(viewW, topH));
    ImGui::SetNextWindowSize(ImVec2(rightW, mainH));
    std::string impPanelTitle = std::string(tr("Import CAD")) + "###ImportCadPanel";
    ImGui::Begin(impPanelTitle.c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);

    const bool busy = ioBusy_.load();
    ImGui::TextColored(ImVec4(0.45f, 0.80f, 1.0f, 1.0f), "%s", tr("Import CAD"));
    ImGui::SameLine();
    ImGui::TextDisabled("|  SLDPRT / SLDASM / STEP");
    ImGui::Spacing();

    ImGui::BeginDisabled(busy);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.48f, 0.84f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.58f, 0.96f, 1.0f));
    if (ImGui::Button((std::string(tr("+  Import .SLDPRT / .SLDASM / .STEP...")) + "###impAddBtn").c_str(), ImVec2(-1.0f, 36.0f * fs))) {
        auto files = browseImportCadFiles();
        if (!files.empty()) openFilesAction(files);
    }
    ImGui::PopStyleColor(2);

    if (ImGui::SmallButton((std::string(tr("Load Session...")) + "###impLoadSess").c_str())) {
        auto p = ui::browseOpenFile(
            L"Session Manifest (manifest.json)\0manifest.json\0JSON Files (*.json)\0*.json\0",
            L"Select Temp Session manifest.json");
        if (!p.empty()) openSessionAction(p);
    }
    if (hasSession_ && !session_.manifest.sourceFilePaths.empty()) {
        ImGui::SameLine();
        if (ImGui::SmallButton((std::string(tr("Clear All")) + "##impClear").c_str())) {
            clearAllImportedFilesAction();
        }
        if (sourceFileFilterIdx_ > 0 && session_.manifest.sourceFilePaths.size() > 1) {
            ImGui::SameLine();
            if (ImGui::SmallButton((std::string(tr("Show All 3D")) + "##impShowAll").c_str())) {
                selectPartFilter(0, true);
            }
        }
    }
    ImGui::EndDisabled();

    ImGui::Spacing();
    ImGui::Separator();

    const size_t fileCount = hasSession_ ? session_.manifest.sourceFilePaths.size() : 0;
    const size_t bodyCount = hasSession_ ? session_.manifest.bodies.size() : 0;
    ImGui::Text("%s (%zu)", tr("Files"), fileCount);
    if (hasSession_) {
        ImGui::SameLine();
        ImGui::TextDisabled("|  %zu %s", bodyCount, tr("bodies"));
    }
    if (fileCount > 0) {
        ImGui::SameLine();
        ImGui::TextDisabled("|");
        ImGui::SameLine();
        const float dotR = 4.0f * fs;
        const float dy = ImGui::GetTextLineHeight() * 0.5f;
        ImDrawList* hdl = ImGui::GetWindowDrawList();
        const char* legLbl[4] = {"B", "T", "S", "O"};
        for (int c = 0; c < 4; ++c) {
            auto col = categoryColor(static_cast<BodyCategory>(c));
            ImU32 cu = IM_COL32(static_cast<int>(col[0] * 255),
                                static_cast<int>(col[1] * 255),
                                static_cast<int>(col[2] * 255), 255);
            ImVec2 cur = ImGui::GetCursorScreenPos();
            hdl->AddCircleFilled(ImVec2(cur.x + dotR, cur.y + dy), dotR, cu);
            ImGui::Dummy(ImVec2(dotR * 2.0f + 2.0f, ImGui::GetTextLineHeight()));
            ImGui::SameLine(0.0f, 1.0f);
            ImGui::TextDisabled("%s", legLbl[c]);
            if (c < 3) ImGui::SameLine(0.0f, 6.0f * fs);
        }
    }

    const float footerReserve = hasSession_ ? (46.0f * fs) : (6.0f * fs);
    const float listH = std::max(120.0f * fs, ImGui::GetContentRegionAvail().y - footerReserve);

    ImGui::BeginChild("##ImportedFilesList", ImVec2(0.0f, listH), true, ImGuiWindowFlags_AlwaysUseWindowPadding);
    if (fileCount == 0) {
        const float availH = ImGui::GetContentRegionAvail().y;
        ImGui::SetCursorPosY(std::max(16.0f * fs, availH * 0.34f));
        const char* emptyTitle = tr("No CAD files imported yet");
        const char* emptySub = tr("Click Import above to add parts or assemblies.\nNew files are appended automatically.");
        float tw = ImGui::CalcTextSize(emptyTitle).x;
        ImGui::SetCursorPosX(std::max(0.0f, (ImGui::GetContentRegionAvail().x - tw) * 0.5f));
        ImGui::TextDisabled("%s", emptyTitle);
        ImGui::Spacing();
        std::string subStr(emptySub);
        size_t nl = subStr.find('\n');
        std::string firstLine = (nl == std::string::npos) ? subStr : subStr.substr(0, nl);
        float sw = ImGui::CalcTextSize(firstLine.c_str()).x;
        ImGui::SetCursorPosX(std::max(0.0f, (ImGui::GetContentRegionAvail().x - sw) * 0.5f));
        ImGui::TextDisabled("%s", emptySub);
    } else {
        std::string removeTarget;
        std::string reloadTarget;
        const float thumbW = 74.0f * fs;
        const float thumbH = 48.0f * fs;
        const float rowPadY = 6.0f * fs;
        const float rowH = thumbH + rowPadY * 2.0f;
        const float actBtnPx = std::max(22.0f, 24.0f * fs);
        ImDrawList* dl = ImGui::GetWindowDrawList();

        for (size_t i = 0; i < fileCount; ++i) {
            const std::string& fullPath = session_.manifest.sourceFilePaths[i];
            std::filesystem::path fp = utf8ToPath(fullPath);
            std::string stemName = pathToUtf8(fp.stem());
            std::string fileName = pathToUtf8(fp.filename());
            std::string extLow = toLowerAscii(pathToUtf8(fp.extension()));

            int cntTotal = 0, cntCat[4] = {0, 0, 0, 0};
            for (const auto& b : session_.manifest.bodies) {
                if (b.sourceFilePath == fullPath) {
                    cntTotal++;
                    cntCat[static_cast<int>(b.verifiedCategory)]++;
                }
            }

            const bool isSel = (sourceFileFilterIdx_ == static_cast<int>(i + 1));
            const float availW = ImGui::GetContentRegionAvail().x;
            const ImVec2 rowMin = ImGui::GetCursorScreenPos();
            const ImVec2 rowMax(rowMin.x + availW, rowMin.y + rowH);

            ImGui::PushID(static_cast<int>(9000 + i));

            // Background card + left accent bar for selected file
            const ImU32 cardBg = isSel ? IM_COL32(34, 54, 78, 255)
                                       : ((i % 2 == 0) ? IM_COL32(28, 32, 40, 255) : IM_COL32(24, 28, 35, 255));
            const ImU32 borderCol = isSel ? IM_COL32(72, 168, 248, 235) : IM_COL32(52, 60, 74, 180);
            dl->AddRectFilled(rowMin, rowMax, cardBg, 5.0f * fs);
            if (isSel) {
                dl->AddRectFilled(rowMin, ImVec2(rowMin.x + 3.5f * fs, rowMax.y),
                                  IM_COL32(78, 178, 255, 255), 2.0f * fs);
            }

            // Clickable area covering thumbnail + info (excludes right action buttons)
            const float actAreaW = actBtnPx * 2.0f + 14.0f * fs;
            const float clickW = std::max(80.0f * fs, availW - actAreaW);
            ImGui::SetCursorScreenPos(rowMin);
            if (ImGui::InvisibleButton("##rowSel", ImVec2(clickW, rowH))) {
                selectPartFilter(static_cast<int>(i + 1), true);
            }
            const bool rowHovered = ImGui::IsItemHovered();
            if (rowHovered && !isSel) {
                dl->AddRectFilled(rowMin, rowMax, IM_COL32(42, 54, 70, 95), 5.0f * fs);
            }
            if (rowHovered) {
                char tip[512];
                std::snprintf(tip, sizeof(tip),
                              "Path: %s\n%s: %d\n%s: %d  |  %s: %d  |  %s: %d  |  %s: %d",
                              fullPath.c_str(), tr("Bodies"), cntTotal,
                              tr("Board"), cntCat[0], tr("Tube"), cntCat[1],
                              tr("Shaft"), cntCat[2], tr("Other"), cntCat[3]);
                ui::showRichTooltip(fileName.c_str(), nullptr, tip);
            }
            dl->AddRect(rowMin, rowMax, rowHovered ? IM_COL32(95, 160, 225, 210) : borderCol, 5.0f * fs, 0, isSel ? 1.4f : 1.0f);

            // Live 3D thumbnail + index badge
            const ImVec2 tMin(rowMin.x + 6.0f * fs, rowMin.y + rowPadY);
            const ImVec2 tMax(tMin.x + thumbW, tMin.y + thumbH);
            dl->AddRectFilled(tMin, tMax, IM_COL32(20, 23, 29, 255), 3.0f * fs);
            unsigned int texId = viewport_.getPartThumbnail(fullPath, 144, 90, session_.manifest.bodies, showEdges_);
            if (texId != 0) {
                dl->AddImage(static_cast<ImTextureID>(static_cast<uintptr_t>(texId)),
                             tMin, tMax, ImVec2(0, 1), ImVec2(1, 0));
            }
            dl->AddRect(tMin, tMax, IM_COL32(62, 72, 88, 200), 3.0f * fs, 0, 1.0f);

            char idxBuf[12];
            std::snprintf(idxBuf, sizeof(idxBuf), "%zu", i + 1);
            ImVec2 idxSz = ImGui::CalcTextSize(idxBuf);
            ImVec2 bMin(tMin.x + 2.0f * fs, tMin.y + 2.0f * fs);
            ImVec2 bMax(bMin.x + std::max(14.0f * fs, idxSz.x + 6.0f * fs), bMin.y + idxSz.y + 1.0f * fs);
            dl->AddRectFilled(bMin, bMax, isSel ? IM_COL32(42, 138, 228, 235) : IM_COL32(16, 20, 26, 210), 3.0f * fs);
            dl->AddText(ImVec2(bMin.x + (bMax.x - bMin.x - idxSz.x) * 0.5f, bMin.y + 0.5f * fs),
                        IM_COL32(245, 248, 255, 255), idxBuf);

            // Middle info block: filename + type pill + count + category micro-bar
            const float textX = tMax.x + 9.0f * fs;
            const float textMaxX = rowMax.x - actAreaW - 4.0f * fs;
            dl->PushClipRect(ImVec2(textX, rowMin.y + 2.0f), ImVec2(std::max(textX + 20.0f, textMaxX), rowMax.y - 2.0f), true);

            const float line1Y = rowMin.y + rowPadY + 1.0f * fs;
            dl->AddText(ImVec2(textX, line1Y),
                        isSel ? IM_COL32(255, 255, 255, 255) : IM_COL32(226, 232, 242, 255),
                        stemName.c_str());

            const char* pillTxt = (extLow == ".sldasm") ? "ASM" : ((extLow == ".sldprt") ? "PRT" : "STEP");
            ImU32 pillBg = (extLow == ".sldasm") ? IM_COL32(158, 108, 26, 220)
                           : (extLow == ".sldprt") ? IM_COL32(34, 104, 168, 220)
                           : IM_COL32(42, 132, 74, 220);
            ImU32 pillFg = IM_COL32(245, 249, 255, 255);
            const float line2Y = line1Y + ImGui::GetTextLineHeight() + 4.0f * fs;
            ImVec2 pillSz = ImGui::CalcTextSize(pillTxt);
            const float pillPadX = 5.0f * fs;
            ImVec2 pMax(textX + pillSz.x + pillPadX * 2.0f, line2Y + pillSz.y + 1.0f * fs);
            dl->AddRectFilled(ImVec2(textX, line2Y), pMax, pillBg, 3.0f * fs);
            dl->AddText(ImVec2(textX + pillPadX, line2Y + 0.5f * fs), pillFg, pillTxt);

            char cntBuf[48];
            std::snprintf(cntBuf, sizeof(cntBuf), "%d %s", cntTotal, tr(cntTotal == 1 ? "body" : "bodies"));
            dl->AddText(ImVec2(pMax.x + 7.0f * fs, line2Y + 0.5f * fs),
                        IM_COL32(168, 180, 198, 255), cntBuf);

            // Proportional category composition micro-bar
            const float barY = rowMax.y - rowPadY - 5.0f * fs;
            const float barW = std::max(36.0f * fs, textMaxX - textX - 4.0f * fs);
            const float barH = 4.0f * fs;
            dl->AddRectFilled(ImVec2(textX, barY), ImVec2(textX + barW, barY + barH),
                              IM_COL32(18, 21, 27, 220), 2.0f * fs);
            if (cntTotal > 0) {
                float bx = textX;
                for (int c = 0; c < 4; ++c) {
                    if (cntCat[c] <= 0) continue;
                    float segW = barW * (static_cast<float>(cntCat[c]) / static_cast<float>(cntTotal));
                    auto col = categoryColor(static_cast<BodyCategory>(c));
                    ImU32 segCol = IM_COL32(static_cast<int>(col[0] * 255),
                                            static_cast<int>(col[1] * 255),
                                            static_cast<int>(col[2] * 255), 235);
                    dl->AddRectFilled(ImVec2(bx, barY), ImVec2(std::min(textX + barW, bx + segW), barY + barH),
                                      segCol, 1.5f * fs);
                    bx += segW;
                }
            }
            dl->PopClipRect();

            // Right vector icon buttons (Reload / Remove)
            const float actY = rowMin.y + (rowH - actBtnPx) * 0.5f;
            const float actX = rowMax.x - actBtnPx * 2.0f - 10.0f * fs;
            ImGui::BeginDisabled(busy);
            ImGui::SetCursorScreenPos(ImVec2(actX, actY));
            if (ui::iconButton(ui::IconId::Reload, "##impReload", actBtnPx,
                               tr("Reload from Disk"), nullptr,
                               tr("Re-read this file from disk (bypassing cache) and replace its bodies."))) {
                reloadTarget = fullPath;
            }
            ImGui::SetCursorScreenPos(ImVec2(actX + actBtnPx + 4.0f * fs, actY));
            if (ui::iconButton(ui::IconId::Remove, "##impRemove", actBtnPx,
                               tr("Remove File"), nullptr,
                               tr("Remove this file and its bodies from the current session."))) {
                removeTarget = fullPath;
            }
            ImGui::EndDisabled();

            ImGui::PopID();
            ImGui::SetCursorScreenPos(ImVec2(rowMin.x, rowMax.y + 6.0f * fs));
            ImGui::Dummy(ImVec2(0.0f, 0.0f));
        }

        if (fileCount <= 4) {
            ImGui::Spacing();
            const char* hint = tr("Add more files with + Import above (existing files are kept).");
            float hw = ImGui::CalcTextSize(hint).x;
            float availX = ImGui::GetContentRegionAvail().x;
            if (availX > hw) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (availX - hw) * 0.5f);
            ImGui::TextDisabled("%s", hint);
        }

        if (!reloadTarget.empty()) {
            reloadImportedFileAction(reloadTarget);
        } else if (!removeTarget.empty()) {
            removeImportedFileAction(removeTarget);
        }
    }
    ImGui::EndChild();

    if (hasSession_) {
        ImGui::Spacing();
        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float avail = ImGui::GetContentRegionAvail().x;
        const float btnW = std::max(88.0f * fs, (avail - gap * 2.0f) / 3.0f);
        const float btnH = 30.0f * fs;

        if (ImGui::Button((std::string(tr("Parts ->")) + "###impGoParts").c_str(), ImVec2(btnW, btnH))) {
            activeFunction_ = AppFunction::Parts;
        }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.48f, 0.84f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.58f, 0.96f, 1.0f));
        if (ImGui::Button((std::string(tr("Board TopOpt ->")) + "###impGoOpt").c_str(), ImVec2(btnW, btnH))) {
            activeFunction_ = AppFunction::BoardTopOpt;
        }
        ImGui::PopStyleColor(2);
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.56f, 0.32f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.68f, 0.40f, 1.0f));
        if (ImGui::Button((std::string(tr("Fabricate ->")) + "###impGoFab").c_str(), ImVec2(-1.0f, btnH))) {
            for (size_t i = 0; i < session_.manifest.bodies.size() && i < session_.shapes.size(); ++i) {
                BodyClassifier::classifyFabricationKind(session_.shapes[i], session_.manifest.bodies[i]);
            }
            activeFunction_ = AppFunction::Fabricate;
        }
        ImGui::PopStyleColor(2);
    }

    ImGui::End();
}

void AppWindow::renderImportPlaceholderPanel(const char* panelTitle,
                                             float viewW,
                                             float topH,
                                             float rightW,
                                             float mainH,
                                             float fs) {
    (void)panelTitle;
    (void)viewW;
    (void)rightW;
    renderImportWorkspace(topH, ImGui::GetIO().DisplaySize.x, mainH, fs);
}

void AppWindow::renderBoardTopOptWorkspace(float topH, float fullW, float mainH, float fs) {
    if (!hasSession_) {
        const float rLo = std::min(340.0f * fs, fullW * 0.46f);
        const float rHi = std::max(rLo, std::min(560.0f * fs, fullW * 0.50f));
        const float rightW = std::clamp(std::max(fullW * 0.34f, 380.0f * fs), rLo, rHi);
        const float viewW = std::max(200.0f, fullW - rightW);
        renderImportPlaceholderPanel("Board Topology Optimization", viewW, topH, rightW, mainH, fs);
        return;
    }

    ImGui::SetNextWindowPos(ImVec2(0, topH));
    ImGui::SetNextWindowSize(ImVec2(fullW, mainH));
    std::string btoTitle = std::string(tr("Board Topology Optimization")) + "###BoardTopOptPanel";
    ImGui::Begin(btoTitle.c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);
    boardOptView_.render(session_, statusMsg_, lastStatusIsError_, uiScale_);
    ImGui::End();
}

} // namespace bto
