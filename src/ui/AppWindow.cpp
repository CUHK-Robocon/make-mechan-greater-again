#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#include <shellapi.h>
#endif

#include "ui/AppWindow.hpp"
#include "ui/UiIcons.hpp"

#include "core/SessionManager.hpp"
#include "sw_bridge/SolidWorksBridge.hpp"

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>

namespace bto {

namespace {

std::array<int, 3> parseSemver(const std::string& v) {
    std::array<int, 3> parts{0, 0, 0};
    std::sscanf(v.c_str(), "%d.%d.%d", &parts[0], &parts[1], &parts[2]);
    return parts;
}

bool isNewerVersion(const std::string& candidate, const std::string& current) {
    auto a = parseSemver(candidate);
    auto b = parseSemver(current);
    return a > b;
}

std::filesystem::path uiPrefsPath() {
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

std::filesystem::path browseOpenFile(const wchar_t* filter, const wchar_t* title) {
#ifdef _WIN32
    wchar_t buf[MAX_PATH * 4] = {};
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = buf;
    ofn.nMaxFile = static_cast<DWORD>(sizeof(buf) / sizeof(wchar_t));
    ofn.lpstrTitle = title;
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
    if (GetOpenFileNameW(&ofn)) {
        return std::filesystem::path(buf);
    }
#endif
    return {};
}

void openFolderInExplorer(const std::filesystem::path& dir) {
#ifdef _WIN32
    ShellExecuteW(nullptr, L"open", dir.wstring().c_str(), nullptr, nullptr, SW_SHOWDEFAULT);
#else
    (void)dir;
#endif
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

    window_ = glfwCreateWindow(width, height, "Tunpo v" TUNPO_VERSION_STR " — Board Parts Topology Optimization", nullptr, nullptr);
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
    if (p.empty()) return;
    std::error_code ec;
    if (!std::filesystem::exists(p, ec)) return;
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
        if (j.contains("updateManifestPath") && j["updateManifestPath"].is_string()) {
            std::string m = j["updateManifestPath"].get<std::string>();
            std::snprintf(updateManifestBuf_, sizeof(updateManifestBuf_), "%s", m.c_str());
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
            {"updateManifestPath", std::string(updateManifestBuf_)}
        };
        std::ofstream ofs(p);
        if (ofs.is_open()) {
            ofs << j.dump(2);
        }
    } catch (...) {
        // Non-fatal if settings path is read-only.
    }
}

void AppWindow::applyUiScaleAndFont() {
    uiScale_ = std::clamp(uiScale_, 0.75f, 2.00f);
    baseFontPx_ = std::clamp(baseFontPx_, 12.0f, 28.0f);
    fontChoice_ = std::clamp(fontChoice_, 0, 4);

    ImGuiIO& io = ImGui::GetIO();
    const float fontPx = std::round(std::clamp(baseFontPx_ * uiScale_, 10.0f, 56.0f));
    io.Fonts->Clear();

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

    io.Fonts->Build();
    ImGui_ImplOpenGL3_DestroyFontsTexture();
    ImGui_ImplOpenGL3_CreateFontsTexture();

    ImGui::GetStyle() = baseStyle_;
    ImGui::GetStyle().ScaleAllSizes(uiScale_);
    uiStyleDirty_ = false;
}

void AppWindow::handleUiScaleShortcuts() {
    ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput || !io.KeyCtrl) return;

    if (ImGui::IsKeyPressed(ImGuiKey_O, false) && !ioBusy_.load()) {
        auto p = browseOpenFile(
            L"CAD Parts (*.sldprt;*.step;*.stp)\0*.sldprt;*.step;*.stp\0"
            L"SolidWorks Part (*.sldprt)\0*.sldprt\0"
            L"STEP Files (*.step;*.stp)\0*.step;*.stp\0All Files (*.*)\0*.*\0",
            L"Select SolidWorks Part or STEP File");
        if (!p.empty()) openFileAction(p);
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

void AppWindow::renderUiScalePopup() {
    ImGui::SetNextWindowSizeConstraints(ImVec2(320.0f * uiScale_, 0.0f), ImVec2(560.0f * uiScale_, 520.0f * uiScale_));
    if (!ImGui::BeginPopup("##UiScalePopup")) return;

    bool changed = false;
    ImGui::TextUnformatted("Display: Font & Relative UI Size");
    ImGui::Separator();

    const char* fontNames[] = {"Segoe UI (Default)", "Arial", "Calibri", "Consolas", "ImGui Bitmap"};
    ImGui::SetNextItemWidth(190.0f * uiScale_);
    if (ImGui::Combo("Font", &fontChoice_, fontNames, 5)) {
        changed = true;
    }

    ImGui::SetNextItemWidth(135.0f * uiScale_);
    if (ImGui::SliderFloat("##FontPx", &baseFontPx_, 12.0f, 28.0f, "%.0f px")) {
        baseFontPx_ = std::round(baseFontPx_);
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("-##fpx")) {
        baseFontPx_ = std::clamp(std::round(baseFontPx_ - 1.0f), 12.0f, 28.0f);
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("+##fpx")) {
        baseFontPx_ = std::clamp(std::round(baseFontPx_ + 1.0f), 12.0f, 28.0f);
        changed = true;
    }
    ImGui::SameLine();
    ImGui::TextUnformatted("Font Size");

    float scalePct = uiScale_ * 100.0f;
    ImGui::SetNextItemWidth(135.0f * uiScale_);
    if (ImGui::SliderFloat("##UiPct", &scalePct, 75.0f, 200.0f, "%.0f%%")) {
        uiScale_ = std::clamp(std::round(scalePct / 5.0f) * 0.05f, 0.75f, 2.00f);
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("-##uis")) {
        uiScale_ = std::clamp(std::round((uiScale_ - 0.10f) * 20.0f) / 20.0f, 0.75f, 2.00f);
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("+##uis")) {
        uiScale_ = std::clamp(std::round((uiScale_ + 0.10f) * 20.0f) / 20.0f, 0.75f, 2.00f);
        changed = true;
    }
    ImGui::SameLine();
    ImGui::TextUnformatted("UI Scale");

    ImGui::Spacing();
    const float presets[] = {0.85f, 1.00f, 1.25f, 1.50f, 1.75f};
    for (int i = 0; i < 5; ++i) {
        if (i > 0) ImGui::SameLine();
        char lbl[16];
        std::snprintf(lbl, sizeof(lbl), "%d%%", static_cast<int>(std::lround(presets[i] * 100.0f)));
        bool active = std::abs(uiScale_ - presets[i]) < 0.02f;
        if (active) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.48f, 0.85f, 1.0f));
        if (ImGui::SmallButton(lbl)) {
            uiScale_ = presets[i];
            changed = true;
        }
        if (active) ImGui::PopStyleColor();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Reset Default")) {
        uiScale_ = 1.0f;
        baseFontPx_ = 16.0f;
        fontChoice_ = 0;
        changed = true;
    }

    ImGui::TextDisabled("Shortcuts: Ctrl + / Ctrl - (UI Scale) | Ctrl + 0 (Reset)");
    if (changed) {
        uiStyleDirty_ = true;
        saveUiPrefs();
    }
    ImGui::EndPopup();
}

void AppWindow::renderAboutUpdatePopup() {
    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    ImGui::SetNextWindowSizeConstraints(ImVec2(430.0f * fs, 0.0f), ImVec2(640.0f * fs, 560.0f * fs));
    if (!ImGui::BeginPopup("##AboutUpdatePopup")) return;

    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "Tunpo v%s — Board Parts Topology Optimization", TUNPO_VERSION_STR);
    if (swYear_ >= 2000) {
        ImGui::Text("SolidWorks COM Detected: SolidWorks %d", swYear_);
    } else if (swAvailable_) {
        ImGui::TextUnformatted("SolidWorks COM Detected: Ready");
    } else {
        ImGui::TextDisabled("SolidWorks COM: Not detected (.STEP standalone mode active)");
    }
    ImGui::TextDisabled("User UI preferences are stored in %%LOCALAPPDATA%%\\Tunpo\\ui_prefs.json (kept across upgrades).");
    ImGui::Separator();

    ImGui::TextUnformatted("What's New in v" TUNPO_VERSION_STR ":");
    ImGui::BulletText("Async Open/Export + parallel CAD processing + persistent SW COM session");
    ImGui::BulletText("Multi-version SolidWorks export (.SLDPRT previous version + universal .x_t)");
    ImGui::BulletText("Simplified Step 3 UI + Auto-SIMP (1-Click FEA) + Built-in Quick Demo");
    ImGui::BulletText("Adjustable Font Family, Font Size & UI Scale (UI %% / Ctrl+ / Ctrl-)");
    ImGui::Separator();

    ImGui::TextUnformatted("Check Shared Release Folder / latest.json:");
    ImGui::SetNextItemWidth(300.0f * fs);
    if (ImGui::InputText("##updPath", updateManifestBuf_, sizeof(updateManifestBuf_))) {
        saveUiPrefs();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Browse...")) {
        auto p = browseOpenFile(L"Update Manifest (latest.json)\0latest.json\0JSON (*.json)\0*.json\0",
                                L"Select Tunpo latest.json");
        if (!p.empty()) {
            std::snprintf(updateManifestBuf_, sizeof(updateManifestBuf_), "%s", p.string().c_str());
            saveUiPrefs();
        }
    }

    if (ImGui::Button("Check for Update")) {
        updateAvailable_ = false;
        updateInstallerDir_.clear();
        std::filesystem::path p(updateManifestBuf_);
        std::error_code ec;
        if (std::filesystem::is_directory(p, ec)) {
            p /= "latest.json";
        }
        if (p.empty() || !std::filesystem::exists(p, ec)) {
            updateCheckMsg_ = "Manifest file not found. Point to dist\\latest.json or your team share.";
        } else {
            try {
                std::ifstream ifs(p);
                nlohmann::json j;
                ifs >> j;
                std::string ver = j.value("version", "");
                std::string notes = j.value("notes", "");
                if (ver.empty()) {
                    updateCheckMsg_ = "Invalid latest.json (missing 'version' field).";
                } else if (isNewerVersion(ver, TUNPO_VERSION_STR)) {
                    updateAvailable_ = true;
                    updateInstallerDir_ = p.parent_path();
                    updateCheckMsg_ = "New version available: v" + ver +
                                      (notes.empty() ? "" : (" (" + notes + ")"));
                } else {
                    updateCheckMsg_ = "Up to date! Installed v" + std::string(TUNPO_VERSION_STR) +
                                      " (latest on share: v" + ver + ").";
                }
            } catch (...) {
                updateCheckMsg_ = "Failed to parse latest.json.";
            }
        }
    }
    if (updateAvailable_ && !updateInstallerDir_.empty()) {
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.56f, 0.28f, 1.0f));
        if (ImGui::Button("Open Update Folder")) {
            openFolderInExplorer(updateInstallerDir_);
        }
        ImGui::PopStyleColor();
    }
    if (!updateCheckMsg_.empty()) {
        ImGui::TextColored(updateAvailable_ ? ImVec4(0.35f, 0.92f, 0.48f, 1.0f) : ImVec4(0.80f, 0.86f, 0.94f, 1.0f),
                           "%s", updateCheckMsg_.c_str());
    }

    ImGui::Spacing();
    if (ImGui::Button("Close##about")) {
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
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

int AppWindow::run(const std::filesystem::path& initialFile) {
    if (!initialFile.empty()) {
        auto ext = initialFile.extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        if (ext == ".json" || std::filesystem::is_directory(initialFile)) {
            openSessionAction(initialFile);
        } else {
            openFileAction(initialFile);
        }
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

void AppWindow::fitCameraToSession() {
    if (!hasSession_ || session_.manifest.bodies.empty()) return;
    Vec3 bmin{1e18, 1e18, 1e18};
    Vec3 bmax{-1e18, -1e18, -1e18};
    for (const auto& b : session_.manifest.bodies) {
        bmin.x = std::min(bmin.x, b.bboxMin.x);
        bmin.y = std::min(bmin.y, b.bboxMin.y);
        bmin.z = std::min(bmin.z, b.bboxMin.z);
        bmax.x = std::max(bmax.x, b.bboxMax.x);
        bmax.y = std::max(bmax.y, b.bboxMax.y);
        bmax.z = std::max(bmax.z, b.bboxMax.z);
    }
    viewport_.fitToBounds(bmin, bmax);
}

void AppWindow::openFileAction(const std::filesystem::path& path) {
    if (ioBusy_.load()) return;
    if (ioWorker_.joinable()) ioWorker_.join();

    ioBusy_.store(true);
    {
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioKind_ = IoTaskKind::ImportFile;
        ioStatus_ = "Opening " + path.filename().string() + "...";
        ioProgress_ = 0.04f;
        ioFinished_ = false;
        ioSuccess_ = false;
        ioError_.clear();
    }
    statusMsg_ = "Opening " + path.filename().string() + "...";
    lastStatusIsError_ = false;

    ioWorker_ = std::thread([this, path]() {
        LoadedSession loaded;
        std::string err;
        bool ok = CadImporter::importSourceFile(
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
    opts.exportSldprtViaCom = exportIncludeSldprt_;
    opts.exportAssemblyStep = exportAssemblyStep_;
    opts.swOpts.versionMode = static_cast<SwExportVersionMode>(std::clamp(exportSwVerMode_, 0, 2));
    opts.swOpts.alsoExportParasolidXt = exportParasolidXt_;

    LoadedSession sessionSnapshot = session_;

    ioBusy_.store(true);
    {
        std::lock_guard<std::mutex> lk(ioMutex_);
        ioKind_ = IoTaskKind::ExportAll;
        ioStatus_ = "Starting Step 4 export...";
        ioProgress_ = 0.04f;
        ioFinished_ = false;
        ioSuccess_ = false;
        ioError_.clear();
    }
    statusMsg_ = "Exporting DXF, STEP, and SolidWorks files...";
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

void AppWindow::pollIoWorker() {
    bool finished = false;
    IoTaskKind kind = IoTaskKind::None;
    bool ok = false;
    std::string err;
    std::string liveMsg;
    LoadedSession loadedCopy;
    ExportSummary exportCopy;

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
        if (!ok) {
            statusMsg_ = (kind == IoTaskKind::ImportFile ? "Import failed: " : "Load session failed: ") + err;
            lastStatusIsError_ = true;
            return;
        }
        session_ = std::move(loadedCopy);
        hasSession_ = true;
        selectedBodyId_ = session_.manifest.bodies.empty() ? -1 : session_.manifest.bodies.front().id;
        dirty_ = false;
        viewport_.setMeshes(session_.meshes);
        fitCameraToSession();
        statusMsg_ = (kind == IoTaskKind::ImportFile ? "Imported " : "Loaded session (") +
                     std::to_string(session_.manifest.bodies.size()) +
                     (kind == IoTaskKind::ImportFile ? " bodies into temp session: " : " bodies): ") +
                     session_.manifest.sessionDir;
        lastStatusIsError_ = false;
    } else if (kind == IoTaskKind::ExportAll) {
        if (ok) {
            lastExport_ = std::move(exportCopy);
            hasLastExport_ = true;
            lastExportError_.clear();
            statusMsg_ = "Exported " + std::to_string(lastExport_.optimizedBoardCount) +
                         " optimized board(s) to: " + lastExport_.outputRootDir.string();
            lastStatusIsError_ = false;
        } else {
            hasLastExport_ = false;
            lastExportError_ = err;
            statusMsg_ = "Export failed: " + err;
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
                     ? ("Verified & saved! " + std::to_string(optCount) +
                        " board(s) ready for Step 3 optimization. Temp session updated.")
                     : "Saved changes to manifest.json & by_category/ folders.";
    lastStatusIsError_ = false;
}

void AppWindow::renderUi() {
    handleUiScaleShortcuts();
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

    // Top bar (SolidWorks-style Quick Access Bar + CommandManager Ribbon)
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(fullW, topH));
    ImGui::Begin("##TopBar", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                     ImGuiWindowFlags_NoScrollWithMouse);
    renderTopBar();
    ImGui::End();

    // Main Workspace Area dispatched by active top-level function (f1, f2, ...)
    if (activeFunction_ == AppFunction::Home) {
        renderFunctionHomePanel(topH, fullW, mainH);
    } else {
        renderBoardTopOptWorkspace(topH, fullW, mainH, fs);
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
        if (curKind != IoTaskKind::ExportAll) {
            ImVec2 center = ImGui::GetMainViewport()->GetCenter();
            ImGui::SetNextWindowPos(center, ImGuiCond_Always, ImVec2(0.5f, 0.5f));
            ImGui::SetNextWindowSize(ImVec2(430.0f * fs, 0.0f));
            if (ImGui::Begin("##IoProgressOverlay", nullptr,
                             ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize)) {
                ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "Processing CAD Data...");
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

void AppWindow::renderExportModal() {
    if (openExportModal_) {
        ImGui::OpenPopup("Step 4: Export Optimized Parts");
        openExportModal_ = false;
    }

    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    ImVec2 center = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(640.0f * fs, 410.0f * fs), ImGuiCond_Appearing);

    if (ImGui::BeginPopupModal("Step 4: Export Optimized Parts", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (!hasSession_) {
            ImGui::TextUnformatted("No active session.");
            if (ImGui::Button("Close")) ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
            return;
        }

        auto outDir = SessionManager::getOutputDirForSource(session_.manifest.sourceFilePath);
        int optCount = countOptimizedBoards();

        ImGui::Text("Optimized Boards Ready: %d", optCount);
        ImGui::TextWrapped("Output Root (at original path): %s", outDir.string().c_str());
        ImGui::Separator();

        ImGui::Text("Files will be organized into separate subfolders:");
        ImGui::BulletText("dxf\\     -> 2D CNC / laser / waterjet profiles (.dxf)");
        ImGui::BulletText("step\\    -> 3D cut board solids + updated full assembly (.step)");
        ImGui::BulletText("sldprt\\  -> Native SolidWorks copy with Sketch + Cut-Extrude (.SLDPRT)");
        ImGui::BulletText("report.html -> Before/After mass & cutout summary report");

        ImGui::Spacing();
        bool exporting = ioBusy_.load();
        ImGui::BeginDisabled(exporting);
        ImGui::Checkbox("Generate native SolidWorks .SLDPRT copy via COM (for .SLDPRT inputs)", &exportIncludeSldprt_);
        if (exportIncludeSldprt_) {
            ImGui::Indent(16.0f * fs);
            const char* verModes[] = {
                "Current Installed SolidWorks",
                "1 Year Older (SW 2024+, e.g. 2026 -> 2025)",
                "2 Years Older (SW 2024+, e.g. 2026 -> 2024)"
            };
            ImGui::SetNextItemWidth(285.0f * fs);
            ImGui::Combo("Target .SLDPRT Version", &exportSwVerMode_, verModes, 3);
            ImGui::Checkbox("Also export Universal Parasolid (.x_t) for ALL older SolidWorks", &exportParasolidXt_);
            ImGui::Unindent(16.0f * fs);
        }
        ImGui::Checkbox("Include full multi-body assembly .STEP (uncheck for faster export)", &exportAssemblyStep_);
        ImGui::EndDisabled();

        ImGui::Spacing();
        ImGui::BeginDisabled(optCount == 0 || boardOptView_.isRunning() || exporting);
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.56f, 0.28f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.68f, 0.36f, 1.0f));
        if (ImGui::Button("Export All Now", ImVec2(170.0f * fs, 34.0f * fs))) {
            hasLastExport_ = false;
            lastExportError_.clear();
            startExportAction();
        }
        ImGui::PopStyleColor(2);
        ImGui::EndDisabled();

        ImGui::SameLine();
        ImGui::BeginDisabled(exporting);
        if (ImGui::Button("Close", ImVec2(90.0f * fs, 34.0f * fs))) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndDisabled();

        if (exporting) {
            std::string curMsg;
            float curProg = 0.0f;
            {
                std::lock_guard<std::mutex> lk(ioMutex_);
                curMsg = ioStatus_;
                curProg = ioProgress_;
            }
            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "%s", curMsg.c_str());
            ImGui::ProgressBar(curProg, ImVec2(-1.0f, 18.0f * fs));
        }

        if (!lastExportError_.empty()) {
            ImGui::Separator();
            ImGui::TextColored(ImVec4(1.0f, 0.42f, 0.38f, 1.0f), "Error: %s", lastExportError_.c_str());
        }

        if (hasLastExport_) {
            ImGui::Separator();
            double savedG = lastExport_.totalOriginalMassGrams - lastExport_.totalOptimizedMassGrams;
            double savedPct = (lastExport_.totalOriginalMassGrams > 1e-6)
                                  ? (100.0 * savedG / lastExport_.totalOriginalMassGrams)
                                  : 0.0;
            ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f),
                               "Export Complete! Mass: %.1fg -> %.1fg (-%.1f%% / -%.1fg)",
                               lastExport_.totalOriginalMassGrams,
                               lastExport_.totalOptimizedMassGrams,
                               savedPct, savedG);
            ImGui::Text("  dxf\\    : %zu file(s)", lastExport_.exportedDxfs.size());
            ImGui::Text("  step\\   : %zu board(s) + %s",
                        lastExport_.exportedBoardSteps.size(),
                        lastExport_.exportedAssemblyStep.empty() ? "no assembly" : "full assembly");
            ImGui::TextWrapped("  sldprt\\ : %s", lastExport_.sldprtNote.c_str());
            if (!lastExport_.exportedParasolidXt.empty()) {
                ImGui::Text("  .x_t    : %s (opens in all SW versions)",
                            lastExport_.exportedParasolidXt.filename().string().c_str());
            }

            ImGui::Spacing();
            if (ImGui::Button("Open Output Folder")) {
                openFolderInExplorer(lastExport_.outputRootDir);
            }
            ImGui::SameLine();
            if (ImGui::Button("Open HTML Report")) {
                openFolderInExplorer(lastExport_.reportHtmlPath);
            }
        }

        ImGui::EndPopup();
    }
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
    const char* brand = "TUNPO";
    float brandW = ImGui::CalcTextSize(brand).x + 4.0f;
    placeItem(brandW);
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(ImVec4(0.45f, 0.78f, 1.00f, 1.0f), "%s", brand);
    if (ImGui::IsItemHovered()) {
        ui::showRichTooltip("Tunpo Mechanical Design Suite", nullptr,
                            "Multi-function C++ CAD optimization platform.\n"
                            "Switch modules (f1, f2...) on the CommandManager ribbon below.");
    }

    placeItem(btnPx, 8.0f * uiScale_);
    if (ui::iconButton(ui::IconId::Home, "##qa_home", btnPx,
                       "Function Hub (Home)", nullptr,
                       "View installed Tunpo engineering modules (f1, f2, ...).",
                       activeFunction_ == AppFunction::Home)) {
        activeFunction_ = AppFunction::Home;
    }

    placeItem(btnPx);
    ImGui::BeginDisabled(ioBusyNow);
    if (ui::iconButton(ui::IconId::OpenFile, "##qa_open", btnPx,
                       "Open CAD Part", "Ctrl+O",
                       "Open a SolidWorks .SLDPRT or .STEP/.STP file to extract and classify solid bodies.")) {
        auto p = browseOpenFile(
            L"CAD Parts (*.sldprt;*.step;*.stp)\0*.sldprt;*.step;*.stp\0"
            L"SolidWorks Part (*.sldprt)\0*.sldprt\0"
            L"STEP Files (*.step;*.stp)\0*.step;*.stp\0All Files (*.*)\0*.*\0",
            L"Select SolidWorks Part or STEP File");
        if (!p.empty()) {
            activeFunction_ = AppFunction::BoardTopOpt;
            openFileAction(p);
        }
    }

    placeItem(btnPx);
    if (ui::iconButton(ui::IconId::LoadSession, "##qa_load_sess", btnPx,
                       "Load Temp Session", nullptr,
                       "Resume a previously extracted temp session from manifest.json.")) {
        auto p = browseOpenFile(
            L"Session Manifest (manifest.json)\0manifest.json\0JSON Files (*.json)\0*.json\0",
            L"Select Temp Session manifest.json");
        if (!p.empty()) {
            activeFunction_ = AppFunction::BoardTopOpt;
            openSessionAction(p);
        }
    }
    ImGui::EndDisabled();

    placeItem(btnPx);
    ImGui::BeginDisabled(!hasSession_ || ioBusyNow);
    if (ui::iconButton(ui::IconId::TempFolder, "##qa_folder", btnPx,
                       "Open Temp Folder", nullptr,
                       "Open the temporary working folder storing extracted bodies and manifest.json.")) {
        openFolderInExplorer(session_.manifest.sessionDir);
    }

    placeItem(btnPx);
    if (ui::iconButton(ui::IconId::Save, "##qa_save", btnPx,
                       "Save Changes", "Ctrl+S",
                       "Write verified body categories and optimization setups into manifest.json and by_category/ folders.",
                       false, ImVec4(0.20f, 0.48f, 0.85f, 1.0f), dirty_)) {
        saveVerifiedSession(false);
    }
    ImGui::EndDisabled();

    int optCount = countOptimizedBoards();
    placeItem(btnPx);
    ImGui::BeginDisabled(optCount == 0 || boardOptView_.isRunning() || ioBusyNow);
    if (ui::iconButton(ui::IconId::Export, "##qa_export", btnPx,
                       "Export Optimized Parts", nullptr,
                       "Generate final .DXF, .STEP, Parasolid .x_t, HTML report, and .SLDPRT cut features into subfolders.",
                       false, ImVec4(0.76f, 0.42f, 0.12f, 1.0f))) {
        hasLastExport_ = false;
        lastExportError_.clear();
        openExportModal_ = true;
    }
    ImGui::EndDisabled();

    placeItem(7.0f, 6.0f * uiScale_);
    ui::ribbonSeparator(btnPx);

    placeItem(btnPx, 6.0f * uiScale_);
    char uiTipTitle[64];
    std::snprintf(uiTipTitle, sizeof(uiTipTitle), "Display Scale & Font (%d%%)",
                  static_cast<int>(std::lround(uiScale_ * 100.0f)));
    if (ui::iconButton(ui::IconId::UiScale, "##qa_uiscale", btnPx,
                       uiTipTitle, "Ctrl+/Ctrl-/Ctrl0",
                       "Customize interface font family, font pixel size, and relative UI scaling.")) {
        ImGui::OpenPopup("##UiScalePopup");
    }

    placeItem(btnPx);
    char verTitle[64];
    std::snprintf(verTitle, sizeof(verTitle), "About Tunpo v%s", TUNPO_VERSION_STR);
    if (ui::iconButton(ui::IconId::VersionInfo, "##qa_version", btnPx,
                       verTitle, nullptr,
                       "View installed version, build info, changelog, and check shared folder for updates.")) {
        ImGui::OpenPopup("##AboutUpdatePopup");
    }

    // Right-aligned active file + SolidWorks COM status
    std::string docName = hasSession_ ? std::filesystem::path(session_.manifest.sourceFilePath).filename().string() : "No active part";
    char swTxt[128];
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
        return std::max(58.0f * uiScale_, std::max(w1, w2) + 16.0f * uiScale_);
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

    // --- Function Switcher Group (f1, f2, ...) ---
    placeRibbon(calcRibbonW("f1: Board", "TopOpt"));
    if (ui::ribbonButton(ui::IconId::FuncBoardTopOpt, "##fn_board", "f1: Board", "TopOpt", uiScale_,
                         "f1: Board Topology Optimization", nullptr,
                         "Multi-body SolidWorks/STEP classification, 2D In-Plane & 2.5D Pocket topology optimization, and multi-format export.",
                         activeFunction_ == AppFunction::BoardTopOpt)) {
        activeFunction_ = AppFunction::BoardTopOpt;
    }

    placeRibbon(calcRibbonW("f2: More", "Tools"));
    if (ui::ribbonButton(ui::IconId::FuncSlotFuture, "##fn_more", "f2: More", "Tools", uiScale_,
                         "Function Hub & Future Modules (f2, f3...)", nullptr,
                         "Open the Tunpo module launcher to view f1 and upcoming engineering modules (Tube/Frame, Shaft/Bearing, etc.).",
                         activeFunction_ == AppFunction::Home,
                         ImVec4(0.24f, 0.42f, 0.62f, 1.0f))) {
        activeFunction_ = AppFunction::Home;
    }

    if (activeFunction_ == AppFunction::BoardTopOpt) {
        placeRibbon(7.0f, 8.0f * uiScale_);
        ui::ribbonSeparator(ribbonH);

        const bool ioBusyNow = ioBusy_.load();
        placeRibbon(calcRibbonW("Step 1&2", "Verify Bodies"), 8.0f * uiScale_);
        if (ui::ribbonButton(ui::IconId::StepVerify, "##st_verify", "Step 1&2", "Verify Bodies", uiScale_,
                             "Step 1 & 2: Inspect & Verify Bodies", nullptr,
                             "Inspect solid bodies in 3D, check auto-detected categories (Board / Tube / Shaft / Other), and select optimization targets.",
                             activeStageTab_ == 0)) {
            activeStageTab_ = 0;
        }

        placeRibbon(calcRibbonW("Confirm", "-> Step 3"));
        ImGui::BeginDisabled(!hasSession_ || ioBusyNow);
        if (ui::ribbonButton(ui::IconId::StepConfirm, "##st_confirm", "Confirm", "-> Step 3", uiScale_,
                             "Confirm Categories & Enter Step 3", nullptr,
                             "Mark all body categories verified, save the temporary session, and jump straight into Step 3 per-board optimization.",
                             false, ImVec4(0.16f, 0.56f, 0.28f, 1.0f))) {
            saveVerifiedSession(true);
            if (selectedBodyId_ >= 0) {
                for (const auto& b : session_.manifest.bodies) {
                    if (b.id == selectedBodyId_ && b.verifiedCategory == BodyCategory::Board) {
                        boardOptView_.selectBoard(b.id, session_);
                        break;
                    }
                }
            }
            activeStageTab_ = 1;
        }
        ImGui::EndDisabled();

        placeRibbon(calcRibbonW("Step 3", "Optimize Board"));
        if (ui::ribbonButton(ui::IconId::StepOptimize, "##st_opt", "Step 3", "Optimize Board", uiScale_,
                             "Step 3: Per-Board Topology Optimization", nullptr,
                             "Configure 2D Through-Cut or 2.5D Pocketing, select Truss / Isogrid / Auto-SIMP, and inspect stress & CNC cutouts.",
                             activeStageTab_ == 1)) {
            activeStageTab_ = 1;
        }

        int optCount = countOptimizedBoards();
        char countBadge[16] = "";
        if (optCount > 0) std::snprintf(countBadge, sizeof(countBadge), "%d", optCount);
        placeRibbon(calcRibbonW("Step 4", "Export All"));
        ImGui::BeginDisabled(optCount == 0 || boardOptView_.isRunning() || ioBusyNow);
        if (ui::ribbonButton(ui::IconId::StepExport, "##st_export", "Step 4", "Export All", uiScale_,
                             "Step 4: Export Optimized Outputs", nullptr,
                             "Export .DXF contours, 3D .STEP solids, universal .x_t Parasolid, HTML engineering report, and SolidWorks .SLDPRT cut features.",
                             false, ImVec4(0.76f, 0.42f, 0.12f, 1.0f), countBadge)) {
            hasLastExport_ = false;
            lastExportError_.clear();
            openExportModal_ = true;
        }
        ImGui::EndDisabled();
    }
}

void AppWindow::renderFunctionHomePanel(float topH, float fullW, float mainH) {
    ImGui::SetNextWindowPos(ImVec2(0, topH));
    ImGui::SetNextWindowSize(ImVec2(fullW, mainH));
    ImGui::Begin("Tunpo Engineering Function Hub", nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);

    const float s = uiScale_;
    ImGui::TextColored(ImVec4(0.45f, 0.80f, 1.00f, 1.0f),
                       "Tunpo Modular Engineering Workbench (v%s)", TUNPO_VERSION_STR);
    ImGui::TextWrapped("Select an engineering function module below or from the top CommandManager ribbon. "
                       "New functions (f2, f3, f4...) plug into this hub as independent workspaces while sharing "
                       "the SolidWorks COM bridge and OpenCASCADE geometry kernel.");
    ImGui::Separator();
    ImGui::Spacing();

    const float availW = ImGui::GetContentRegionAvail().x;
    const float cardW = std::clamp((availW - ImGui::GetStyle().ItemSpacing.x) * 0.48f, 280.0f * s, 520.0f * s);
    const float cardH = 195.0f * s;

    // Card f1: Active Board Topology Optimization Module
    ImGui::BeginChild("##card_f1", ImVec2(cardW, cardH), true);
    ImDrawList* dl1 = ImGui::GetWindowDrawList();
    ImVec2 p1 = ImGui::GetCursorScreenPos();
    ui::drawVectorIcon(dl1, ui::IconId::FuncBoardTopOpt,
                       ImVec2(p1.x + 22.0f * s, p1.y + 20.0f * s), 36.0f * s, false);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 50.0f * s);
    ImGui::TextColored(ImVec4(0.35f, 0.88f, 0.55f, 1.0f), "f1: Board Topology Optimization  [Active]");
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 50.0f * s);
    ImGui::TextDisabled("Multi-Body Classification  |  2D Cutout & 2.5D Pocketing  |  DXF / STEP / SLDPRT");
    ImGui::Spacing();
    ImGui::TextWrapped("Automatically separates SolidWorks/STEP bodies into Boards, Tubes, and Shafts, "
                       "generates CNC-ready Hole-to-Hole Truss, 60-deg Isogrid, or 1-Click Auto-SIMP pockets, "
                       "and writes optimized cutouts back into SolidWorks.");
    ImGui::Spacing();
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.48f, 0.82f, 1.0f));
    if (ImGui::Button("Launch f1: Board TopOpt ->", ImVec2(220.0f * s, 0))) {
        activeFunction_ = AppFunction::BoardTopOpt;
    }
    ImGui::PopStyleColor();
    ImGui::EndChild();

    ImGui::SameLine();

    // Card f2/f3/f4 Placeholder Slot
    ImGui::BeginChild("##card_f2_slot", ImVec2(cardW, cardH), true);
    ImDrawList* dl2 = ImGui::GetWindowDrawList();
    ImVec2 p2 = ImGui::GetCursorScreenPos();
    ui::drawVectorIcon(dl2, ui::IconId::FuncSlotFuture,
                       ImVec2(p2.x + 22.0f * s, p2.y + 20.0f * s), 36.0f * s, false);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 50.0f * s);
    ImGui::TextColored(ImVec4(0.65f, 0.78f, 0.95f, 1.0f), "f2 / f3 / f4: Future Engineering Modules");
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 50.0f * s);
    ImGui::TextDisabled("Plugin Slot Ready  |  Shared SolidWorks COM & OCCT Kernel");
    ImGui::Spacing();
    ImGui::TextWrapped("Reserved module slot for upcoming capabilities such as Tube/Frame Stiffness Analysis, "
                       "Shaft/Bearing Sizing, and Automated Assembly BOM Checks.");
    ImGui::Spacing();
    ImGui::BeginDisabled(true);
    ImGui::Button("Coming Soon in Next Release", ImVec2(220.0f * s, 0));
    ImGui::EndDisabled();
    ImGui::EndChild();

    ImGui::End();
}

void AppWindow::renderBoardTopOptWorkspace(float topH, float fullW, float mainH, float fs) {
    const float rLo = std::min(360.0f * fs, fullW * 0.50f);
    const float rHi = std::max(rLo, std::min(680.0f * fs, fullW * 0.55f));
    const float rightW = std::clamp(std::max(fullW * 0.34f, 410.0f * fs), rLo, rHi);
    const float viewW = std::max(200.0f, fullW - rightW);

    if (activeStageTab_ == 0) {
        // Left 3D Viewport
        ImGui::SetNextWindowPos(ImVec2(0, topH));
        ImGui::SetNextWindowSize(ImVec2(viewW, mainH));
        ImGui::Begin("3D Assembly Verification Viewport", nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                         ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);
        renderViewportPanel();
        ImGui::End();

        // Right Top: Body Category Verification Table
        const float tableH = mainH * 0.54f;
        ImGui::SetNextWindowPos(ImVec2(viewW, topH));
        ImGui::SetNextWindowSize(ImVec2(rightW, tableH));
        ImGui::Begin("Step 2: Verify Body Categories", nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
        renderBodyTablePanel();
        ImGui::End();

        // Right Bottom: Selected Body Inspector
        ImGui::SetNextWindowPos(ImVec2(viewW, topH + tableH));
        ImGui::SetNextWindowSize(ImVec2(rightW, mainH - tableH));
        ImGui::Begin("Body Inspector & Contacts", nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
        renderInspectorPanel();
        ImGui::End();
    } else {
        ImGui::SetNextWindowPos(ImVec2(0, topH));
        ImGui::SetNextWindowSize(ImVec2(fullW, mainH));
        ImGui::Begin("Step 3: Per-Board Topology Optimization", nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                         ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);
        if (hasSession_) {
            boardOptView_.render(session_, statusMsg_, lastStatusIsError_, uiScale_);
        } else {
            ImGui::TextWrapped("Open a .SLDPRT or .STEP file first in Step 1 & 2.");
        }
        ImGui::End();
    }
}

void AppWindow::renderViewportPanel() {
    const ImGuiStyle& style = ImGui::GetStyle();
    const float limitX = ImGui::GetWindowContentRegionMax().x;
    const float rowStartX = ImGui::GetCursorPosX();
    float curRightX = rowStartX;
    bool firstItem = true;

    auto placeWrap = [&](float nextW, float customGap = -1.0f) {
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
    auto checkW = [&](const char* lbl) -> float {
        return ImGui::GetFrameHeight() + style.ItemInnerSpacing.x + ImGui::CalcTextSize(lbl, nullptr, true).x;
    };

    const float vBtnPx = std::max(24.0f, 26.0f * uiScale_);

    // View controls toolbar with SolidWorks-style vector icons & rich tooltips
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::FitView, "##vp_fit", vBtnPx,
                       "Zoom to Fit", nullptr,
                       "Frame all visible assembly bodies inside the 3D viewport.")) {
        fitCameraToSession();
    }
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::ViewIso, "##vp_iso", vBtnPx,
                       "Isometric View", nullptr,
                       "Orient camera to standard 3D isometric angle.")) {
        viewport_.setPresetView(0);
    }
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::ViewFront, "##vp_front", vBtnPx,
                       "Front View", nullptr,
                       "Align camera normal to the front (+Z) plane.")) {
        viewport_.setPresetView(1);
    }
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::ViewTop, "##vp_top", vBtnPx,
                       "Top View", nullptr,
                       "Align camera normal to the top (+Y) plane.")) {
        viewport_.setPresetView(2);
    }
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::ViewRight, "##vp_right", vBtnPx,
                       "Right View", nullptr,
                       "Align camera normal to the right (+X) plane.")) {
        viewport_.setPresetView(3);
    }

    placeWrap(checkW("Edges"), 10.0f * uiScale_);
    ImGui::Checkbox("Edges", &showEdges_);
    if (ImGui::IsItemHovered()) {
        ui::showRichTooltip("Show CAD B-Rep Edges", nullptr,
                            "Toggle dark crisp silhouette & feature edge overlays on 3D solid bodies.");
    }

    // Category visibility filters with color swatches
    int counts[4] = {0, 0, 0, 0};
    if (hasSession_) {
        for (const auto& b : session_.manifest.bodies) {
            counts[static_cast<int>(b.verifiedCategory)]++;
        }
    }
    const char* labels[4] = {"Board", "Tube", "Shaft", "Other"};
    for (int i = 0; i < 4; ++i) {
        char chk[64];
        std::snprintf(chk, sizeof(chk), "%s (%d)##cat%d", labels[i], counts[i], i);
        placeWrap(checkW(chk));
        auto col = categoryColor(static_cast<BodyCategory>(i));
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(col[0], col[1], col[2], 1.0f));
        if (ImGui::Checkbox(chk, &catFilter_[i]) && hasSession_) {
            for (auto& b : session_.manifest.bodies) {
                if (static_cast<int>(b.verifiedCategory) == i) {
                    b.visible = catFilter_[i];
                }
            }
        }
        ImGui::PopStyleColor();
    }

    ImVec2 avail = ImGui::GetContentRegionAvail();
    int w = std::max(1, static_cast<int>(avail.x));
    int h = std::max(1, static_cast<int>(avail.y));

    unsigned int texId = viewport_.render(
        w, h,
        hasSession_ ? session_.manifest.bodies : std::vector<BodyRecord>{},
        selectedBodyId_, showEdges_);

    ImVec2 imgPos = ImGui::GetCursorScreenPos();
    ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(texId)),
                 ImVec2(static_cast<float>(w), static_cast<float>(h)),
                 ImVec2(0, 1), ImVec2(1, 0));

    // Handle mouse orbit/pan/zoom/picking when hovering viewport
    if (ImGui::IsItemHovered()) {
        ImGuiIO& io = ImGui::GetIO();
        if (io.MouseWheel != 0.0f) {
            viewport_.zoom(io.MouseWheel);
        }
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Right) ||
            (ImGui::IsMouseDragging(ImGuiMouseButton_Middle) && !io.KeyShift)) {
            viewport_.orbit(io.MouseDelta.x, io.MouseDelta.y);
        }
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Middle) && io.KeyShift) {
            viewport_.pan(io.MouseDelta.x, io.MouseDelta.y, w, h);
        }
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && hasSession_) {
            float lx = io.MousePos.x - imgPos.x;
            float ly = io.MousePos.y - imgPos.y;
            int picked = viewport_.pickBody(lx, ly, w, h, session_.manifest.bodies);
            if (picked >= 0) selectedBodyId_ = picked;
        }
    }
}

void AppWindow::renderBodyTablePanel() {
    if (!hasSession_) {
        ImGui::TextWrapped("No part loaded yet.\n\n1. Click 'Open .SLDPRT / .STEP...' to extract and classify solid bodies.\n2. Review and fix categories here or by clicking bodies in 3D.\n3. Check 'Opt' on boards you want to topology-optimize.");
        return;
    }

    ImGui::Text("Part: %s  |  Bodies: %zu  |  Verified: %s",
                session_.manifest.sourcePartName.c_str(),
                session_.manifest.bodies.size(),
                session_.manifest.allVerified ? "YES" : "Pending");
    ImGui::Separator();

    const char* catItems[] = {"Board", "Tube", "Shaft", "Other"};

    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    if (ImGui::BeginTable("BodiesTable", 7,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable |
                              ImGuiTableFlags_NoSavedSettings)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("ID", ImGuiTableColumnFlags_WidthFixed, 32.0f * fs);
        ImGui::TableSetupColumn("Vis", ImGuiTableColumnFlags_WidthFixed, 34.0f * fs);
        ImGui::TableSetupColumn("Body Name", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("Category", ImGuiTableColumnFlags_WidthFixed, 88.0f * fs);
        ImGui::TableSetupColumn("Conf", ImGuiTableColumnFlags_WidthFixed, 48.0f * fs);
        ImGui::TableSetupColumn("Opt", ImGuiTableColumnFlags_WidthFixed, 36.0f * fs);
        ImGui::TableSetupColumn("Status", ImGuiTableColumnFlags_WidthFixed, 64.0f * fs);
        ImGui::TableHeadersRow();

        for (auto& b : session_.manifest.bodies) {
            ImGui::TableNextRow();
            ImGui::PushID(b.id);

            bool isSel = (b.id == selectedBodyId_);
            ImGui::TableSetColumnIndex(0);
            char idStr[16];
            std::snprintf(idStr, sizeof(idStr), "%d", b.id);
            if (ImGui::Selectable(idStr, isSel, ImGuiSelectableFlags_None)) {
                selectedBodyId_ = b.id;
            }

            ImGui::TableSetColumnIndex(1);
            ImGui::Checkbox("##vis", &b.visible);

            ImGui::TableSetColumnIndex(2);
            if (ImGui::Selectable(b.name.c_str(), isSel)) {
                selectedBodyId_ = b.id;
            }

            ImGui::TableSetColumnIndex(3);
            int curCat = static_cast<int>(b.verifiedCategory);
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::Combo("##cat", &curCat, catItems, 4)) {
                b.verifiedCategory = static_cast<BodyCategory>(curCat);
                b.userVerified = true;
                if (b.verifiedCategory == BodyCategory::Board) {
                    b.optimizeTarget = true;
                } else {
                    b.optimizeTarget = false;
                }
                CadImporter::refreshAfterCategoryEdit(session_);
                dirty_ = true;
            }

            ImGui::TableSetColumnIndex(4);
            if (b.confidence < 0.80) {
                ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.25f, 1.0f), "%.0f%%", b.confidence * 100.0);
            } else {
                ImGui::Text("%.0f%%", b.confidence * 100.0);
            }

            ImGui::TableSetColumnIndex(5);
            ImGui::BeginDisabled(b.verifiedCategory != BodyCategory::Board);
            if (ImGui::Checkbox("##opt", &b.optimizeTarget)) {
                dirty_ = true;
            }
            ImGui::EndDisabled();

            ImGui::TableSetColumnIndex(6);
            if (b.optResult.has_value() && b.optResult->valid) {
                ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f), "DONE");
            } else if (b.verifiedCategory == BodyCategory::Board && b.optimizeTarget) {
                ImGui::TextColored(ImVec4(0.95f, 0.72f, 0.28f, 1.0f), "Pending");
            } else {
                ImGui::TextDisabled("-");
            }

            ImGui::PopID();
        }
        ImGui::EndTable();
    }
}

void AppWindow::renderInspectorPanel() {
    if (!hasSession_ || selectedBodyId_ < 0) {
        ImGui::TextDisabled("Click any body in the 3D viewport or table to inspect its features.");
        return;
    }

    BodyRecord* rec = nullptr;
    for (auto& b : session_.manifest.bodies) {
        if (b.id == selectedBodyId_) {
            rec = &b;
            break;
        }
    }
    if (!rec) return;

    ImGui::Text("Body #%d: %s", rec->id, rec->name.c_str());
    ImGui::Text("Predicted: %s (%.0f%%)  ->  Verified: %s",
                categoryDisplayName(rec->predictedCategory),
                rec->confidence * 100.0,
                categoryDisplayName(rec->verifiedCategory));
    if (!rec->material.empty()) {
        ImGui::Text("Material: %s", rec->material.c_str());
    }
    ImGui::Text("OBB: %.1f x %.1f x %.1f mm  |  Vol: %.1f cm^3",
                rec->obbExtents[0], rec->obbExtents[1], rec->obbExtents[2],
                rec->volumeMm3 / 1000.0);
    ImGui::TextWrapped("Classifier Note: %s", rec->classificationReason.c_str());
    ImGui::TextDisabled("Temp STEP: %s", rec->stepFile.c_str());

    ImGui::Separator();
    if (rec->verifiedCategory == BodyCategory::Board && rec->boardInfo.has_value()) {
        auto& bi = *rec->boardInfo;
        ImGui::TextColored(ImVec4(0.35f, 0.72f, 1.0f, 1.0f),
                           "Board Geometry: t = %.2f mm | 2D Size: %.1f x %.1f mm | Holes: %zu",
                           bi.thicknessMm, bi.widthMm, bi.heightMm, bi.holes.size());

        if (!bi.contacts.empty()) {
            ImGui::Text("Touching Neighbors (%zu):", bi.contacts.size());
            for (const auto& c : bi.contacts) {
                ImGui::BulletText("%s [%s] (%s, d=%.2fmm, %zu aligned holes)",
                                  c.otherBodyName.c_str(),
                                  categoryDisplayName(c.otherCategory),
                                  c.contactType.c_str(),
                                  c.minDistanceMm,
                                  c.alignedHoleIds.size());
            }
        } else {
            ImGui::TextDisabled("No touching neighbor bodies detected.");
        }

        if (!bi.holes.empty() && ImGui::TreeNode("Detected Holes & Keep-In Rings")) {
            for (auto& h : bi.holes) {
                ImGui::PushID(h.id);
                if (ImGui::Checkbox("##ki", &h.keepIn)) dirty_ = true;
                ImGui::SameLine();
                ImGui::Text("Hole #%d: D=%.2fmm @ (%.1f, %.1f)",
                            h.id, 2.0 * h.radiusMm, h.center2d.x, h.center2d.y);
                if (!h.touchingBodyName.empty()) {
                    ImGui::SameLine();
                    ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.5f, 1.0f), "[%s]", h.touchingBodyName.c_str());
                }
                ImGui::PopID();
            }
            ImGui::TreePop();
        }
    } else if (rec->verifiedCategory == BodyCategory::Tube && rec->tubeInfo.has_value()) {
        const auto& ti = *rec->tubeInfo;
        ImGui::Text("Tube: %s  |  L=%.1f mm  |  Section=%.1f x %.1f mm  |  Wall~%.2f mm",
                    ti.isRound ? "Round" : "Rect/Square",
                    ti.lengthMm, ti.widthMm, ti.heightMm, ti.wallThicknessMm);
    } else if (rec->verifiedCategory == BodyCategory::Shaft && rec->shaftInfo.has_value()) {
        const auto& si = *rec->shaftInfo;
        ImGui::Text("Shaft: L=%.1f mm  |  OD=%.2f mm  |  ID=%.2f mm",
                    si.lengthMm, si.outerDiameterMm, si.innerDiameterMm);
    }
}

} // namespace bto
