#pragma once

#include "cad/CadExporter.hpp"
#include "cad/CadImporter.hpp"
#include "ui/BoardOptView.hpp"
#include "ui/Viewport3D.hpp"
#include <imgui.h>
#include <atomic>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>

struct GLFWwindow;

namespace bto {

class AppWindow {
public:
    AppWindow() = default;
    ~AppWindow();

    bool init(int width = 1480, int height = 900);
    int run(const std::filesystem::path& initialFile = {});
    void shutdown();

private:
    enum class AppFunction { Home = 0, BoardTopOpt = 1 };
    enum class IoTaskKind { None, ImportFile, LoadSession, ExportAll };

    void openFileAction(const std::filesystem::path& path);
    void openSessionAction(const std::filesystem::path& path);
    void startExportAction();
    void pollIoWorker();
    void saveVerifiedSession(bool markAllVerified);
    void fitCameraToSession();
    void renderUi();
    void renderTopBar();
    void renderQuickAccessBar();
    void renderFunctionRibbon();
    void renderFunctionHomePanel(float topH, float fullW, float mainH);
    void renderBoardTopOptWorkspace(float topH, float fullW, float mainH, float fs);
    void renderUiScalePopup();
    void renderAboutUpdatePopup();
    void renderViewportPanel();
    void renderBodyTablePanel();
    void renderInspectorPanel();
    void renderExportModal();
    void loadUiPrefs();
    void saveUiPrefs() const;
    void applyUiScaleAndFont();
    void handleUiScaleShortcuts();
    int countOptimizedBoards() const;

    GLFWwindow* window_ = nullptr;
    Viewport3D viewport_;
    BoardOptView boardOptView_;
    LoadedSession session_;
    bool hasSession_ = false;
    bool swAvailable_ = false;
    int swYear_ = 0;
    AppFunction activeFunction_ = AppFunction::BoardTopOpt;
    int activeStageTab_ = 0; // 0 = Step 1 & 2 Verification, 1 = Step 3 Topology Optimization

    ImGuiStyle baseStyle_{};
    float uiScale_ = 1.0f;
    float baseFontPx_ = 16.0f;
    int fontChoice_ = 0; // 0=Segoe UI, 1=Arial, 2=Calibri, 3=Consolas, 4=ImGui Default
    bool uiStyleDirty_ = true;
    float measuredTopBarH_ = 104.0f;

    int selectedBodyId_ = -1;
    bool showEdges_ = true;
    bool catFilter_[4] = {true, true, true, true}; // Board, Tube, Shaft, Other
    bool dirty_ = false;
    bool openExportModal_ = false;
    bool exportIncludeSldprt_ = true;
    bool exportAssemblyStep_ = true;
    bool exportParasolidXt_ = true;
    int exportSwVerMode_ = 0; // 0=Current, 1=-1 Year, 2=-2 Years
    bool hasLastExport_ = false;
    ExportSummary lastExport_;
    std::string lastExportError_;

    // Async Open / Export background worker
    std::thread ioWorker_;
    std::atomic<bool> ioBusy_{false};
    std::mutex ioMutex_;
    IoTaskKind ioKind_ = IoTaskKind::None;
    std::string ioStatus_;
    float ioProgress_ = 0.0f;
    bool ioFinished_ = false;
    bool ioSuccess_ = false;
    std::string ioError_;
    LoadedSession ioLoadedSession_;
    ExportSummary ioExportSummary_;

    // Shared update manifest check
    char updateManifestBuf_[512] = "";
    std::string updateCheckMsg_;
    bool updateAvailable_ = false;
    std::filesystem::path updateInstallerDir_;

    std::string statusMsg_ = "Open a SolidWorks .SLDPRT or .STEP file to begin Step 1 & Step 2.";
    bool lastStatusIsError_ = false;
};

} // namespace bto
