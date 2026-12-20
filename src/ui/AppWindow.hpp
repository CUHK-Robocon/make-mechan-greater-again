#pragma once

#include "cad/CadExporter.hpp"
#include "cad/CadImporter.hpp"
#include "core/I18n.hpp"
#include "ui/BoardOptView.hpp"
#include "ui/Viewport3D.hpp"
#include <imgui.h>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

struct GLFWwindow;

namespace bto {

class AppWindow {
public:
    AppWindow() = default;
    ~AppWindow();

    bool init(int width = 1480, int height = 900);
    int run(const std::vector<std::filesystem::path>& initialFiles = {});
    void shutdown();

private:
    enum class AppFunction { Import = 0, Parts = 1, BoardTopOpt = 2, Fabricate = 3 };
    enum class IoTaskKind { None, ImportFile, LoadSession, ExportAll, ExportFabricate };

    void openFileAction(const std::filesystem::path& path);
    void openFilesAction(const std::vector<std::filesystem::path>& paths);
    void startImportFilesTask(const std::vector<std::filesystem::path>& paths,
                              bool appendToCurrent,
                              const std::vector<std::string>& replacePaths,
                              bool bypassSwCache);
    void reloadImportedFileAction(const std::string& sourceFilePath);
    void removeImportedFileAction(const std::string& sourceFilePath);
    void clearAllImportedFilesAction();
    void openSessionAction(const std::filesystem::path& path);
    void startExportAction();
    void startFabricateExportAction();
    void exportSingleTubePdfAction(int bodyId);
    void pollIoWorker();
    void saveVerifiedSession(bool markAllVerified);
    void fitCameraToSession();
    void hideOrToggleBody(int bodyId, bool forceHide);
    void isolateBody(int bodyId);
    void showAllBodies();
    int countHiddenBodies() const;
    void renderUi();
    void renderTopBar();
    void renderQuickAccessBar();
    void renderFunctionRibbon();
    void renderImportWorkspace(float topH, float fullW, float mainH, float fs);
    void renderPartsWorkspace(float topH, float fullW, float mainH, float fs);
    void renderBoardTopOptWorkspace(float topH, float fullW, float mainH, float fs);
    void renderFabricateWorkspace(float topH, float fullW, float mainH, float fs);
    void renderImportPlaceholderPanel(const char* panelTitle, float viewW, float topH, float rightW, float mainH, float fs);
    void renderBodyContextMenu();
    void renderOverwriteModals();
    void renderUiScalePopup();
    void renderStlSettingsControls(float fs, bool& changedOut);
    void renderStlSettingsModal();
    void renderAboutUpdatePopup();
    void renderViewportPanel();
    void renderExportModal();
    void loadUiPrefs();
    void saveUiPrefs() const;
    void applyUiScaleAndFont();
    void setUiLanguage(UiLanguage lang);
    void ensureSessionGlyphsLoaded();
    void handleUiScaleShortcuts();
    int countOptimizedBoards() const;
    std::string activeSourceFileFilter() const;
    int getPartTabCount() const;
    int filterIdxToTabIdx(int filterIdx) const;
    int tabIdxToFilterIdx(int tabIdx) const;
    void selectPartFilter(int newFilterIdx, bool fitCamera = true);
    void handlePartSwitcherInput();
    void renderPartSwitcherOverlay();

    GLFWwindow* window_ = nullptr;
    Viewport3D viewport_;
    BoardOptView boardOptView_;
    LoadedSession session_;
    bool hasSession_ = false;
    bool swAvailable_ = false;
    int swYear_ = 0;
    AppFunction activeFunction_ = AppFunction::Import;

    ImGuiStyle baseStyle_{};
    float uiScale_ = 1.0f;
    float baseFontPx_ = 16.0f;
    int fontChoice_ = 0; // 0=Segoe UI, 1=Arial, 2=Calibri, 3=Consolas, 4=ImGui Default
    UiLanguage uiLang_ = UiLanguage::En;
    std::unordered_set<uint32_t> atlasCodepoints_;
    bool uiStyleDirty_ = true;
    float measuredTopBarH_ = 104.0f;

    int selectedBodyId_ = -1;
    int sourceFileFilterIdx_ = 0; // 0 = All Files, 1..N = index+1 into sourceFilePaths
    bool syncViewportTabSelection_ = false;
    bool partSwitcherOpen_ = false;
    bool partSwitcherHoldSpace_ = false;
    int partSwitcherIdx_ = 0;
    ImVec2 viewportRectMin_{0.0f, 0.0f};
    ImVec2 viewportRectMax_{0.0f, 0.0f};
    int contextMenuBodyId_ = -1;
    bool openBodyContextPopup_ = false;
    bool showEdges_ = true;
    bool catFilter_[4] = {true, true, true, true}; // Board, Tube, Shaft, Other
    bool dirty_ = false;
    bool openExportModal_ = false;
    int exportModalSelectTab_ = -1; // -1=keep current, 0=SLDPRT, 1=fabricate/
    bool openExportOverwriteModal_ = false;
    std::filesystem::path pendingExportTargetDir_;
    std::vector<std::string> pendingExportConflicts_;
    bool openImportOverwriteModal_ = false;
    std::vector<std::filesystem::path> pendingImportNewFiles_;
    std::vector<std::filesystem::path> pendingImportDuplicateFiles_;
    bool ioAppendMode_ = false;
    std::vector<std::string> ioReplacePaths_;
    std::filesystem::path activeExportOutputDir_;
    bool activeExportCleanExisting_ = true;
    bool activeExportSkipExisting_ = false;
    bool exportIncludeSldprt_ = true;
    bool exportAssemblyStep_ = true;
    bool exportParasolidXt_ = true;
    int exportSwVerMode_ = 0; // 0=Current, 1=-1 Year, 2=-2 Years
    bool exportStl_ = true;
    StlExportOptions exportStlOpts_{};
    bool openStlSettingsModal_ = false;
    bool hasLastExport_ = false;
    ExportSummary lastExport_;
    std::string lastExportError_;

    // Auto-Fabricate export state
    bool openFabOverwriteModal_ = false;
    std::filesystem::path pendingFabTargetDir_;
    std::vector<std::string> pendingFabConflicts_;
    std::filesystem::path activeFabOutputDir_;
    bool activeFabSkipExisting_ = false;
    bool hasLastFabExport_ = false;
    FabricationExportSummary lastFabExport_;
    std::string lastFabError_;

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
    FabricationExportSummary ioFabSummary_;

    // Shared update manifest check
    char updateManifestBuf_[512] = "";
    std::string updateCheckMsg_;
    bool updateAvailable_ = false;
    std::filesystem::path updateInstallerDir_;

    std::string statusMsg_ = "Import a .SLDPRT, .SLDASM, or .STEP file (Ctrl+O) to begin.";
    bool lastStatusIsError_ = false;
};

} // namespace bto
