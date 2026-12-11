#pragma once

#include "cad/CadImporter.hpp"
#include "core/BoardSimilarity.hpp"
#include "solver/SimpOptimizer.hpp"

#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace bto {

class BoardOptView {
public:
    BoardOptView() = default;
    ~BoardOptView();

    void shutdown();

    void selectBoard(int bodyId, LoadedSession& session);
    int activeBoardId() const { return activeBoardId_; }
    bool isRunning() const { return running_.load(); }

    void render(LoadedSession& session, std::string& statusOut, bool& statusIsErrorOut, float uiScale = 1.0f);

private:
    enum class CanvasTool {
        Inspect = 0,
        ToggleCutout = 2,
        CombinePockets = 3,
        DrawSymmetry = 4,
        AddKeepIn = 5,
        AddVoid = 6,
        AddSupport = 7,
        AddLoad = 8,
        TagHoleRole = 9,
        Erase = 10
    };

    enum class OverlayMode {
        Density = 0,
        Stress = 1,
        Displacement = 2
    };

    void ensureBoardSetup(BodyRecord& rec);
    void fitCanvasToBoard(const BoardGeometryInfo& board);
    void loadUserDefaults();
    void persistUserDefaults() const;
    void saveAllAsUserDefaults(const TopOptConfig& cfg);
    void clearUserDefaults();
    bool hasAnyUserDefaults() const { return !userNumDefaults_.empty() || !userStrDefaults_.empty(); }
    TopOptConfig makeSystemDefaultConfig(const BodyRecord& rec) const;
    void applyUserDefaultsToConfig(TopOptConfig& cfg, const BoardGeometryInfo* board) const;
    void refreshSimilarityCache(const LoadedSession& session);
    int syncToSimilarBoards(LoadedSession& session, const BodyRecord& srcRec, std::vector<int>& syncedIdsOut);
    void pushUndoSnapshot(const BodyRecord& rec);
    bool undoLastEdit(LoadedSession& session, BodyRecord& rec, std::string& statusOut, bool& statusIsErrorOut);
    void startOptimization(BodyRecord& rec);
    void cancelOptimization();
    void pollWorkerAndUpdateTexture(LoadedSession& session, BodyRecord* activeRec, std::string& statusOut, bool& statusIsErrorOut);
    void uploadFieldTexture(int nx,
                            int ny,
                            const std::vector<uint8_t>& cellState,
                            const std::vector<float>& values,
                            OverlayMode mode,
                            ManufacturingMode mfgMode,
                            float maxVal);

    void renderLeftCanvas(LoadedSession& session, BodyRecord& rec, std::string& statusOut, bool& statusIsErrorOut);
    void renderRightControls(LoadedSession& session, BodyRecord& rec, std::string& statusOut, bool& statusIsErrorOut);
    void renderDemoModal();

    int activeBoardId_ = -1;
    float uiScale_ = 1.0f;
    CanvasTool tool_ = CanvasTool::Inspect;
    OverlayMode overlayMode_ = OverlayMode::Density;

    bool showCutouts_ = true;
    bool showTrussLines_ = true;
    bool showKeepInRings_ = true;
    bool showHoleLabels_ = true;
    bool showSymmetryLine_ = true;
    bool showAdvancedSimp_ = false;
    bool showAdvancedSettings_ = false;
    bool autoApplyToSimilarBoards_ = true;

    bool userDefaultsLoaded_ = false;
    std::unordered_map<std::string, double> userNumDefaults_;
    std::unordered_map<std::string, std::string> userStrDefaults_;
    std::string defaultsFeedbackMsg_;

    std::string cachedSimKey_;
    std::unordered_map<int, std::vector<BoardMatchEntry>> similarityMap_;
    std::unordered_map<int, std::string> syncedFromNote_;

    bool openDemoModal_ = false;
    int demoChapter_ = 0; // 0=Modes, 1=Layouts, 2=Edit Pockets, 3=Export & SW
    bool demoPlaying_ = true;
    float demoClock_ = 0.0f;

    // Interactive two-click states
    int pendingCombineIdx_ = -1;

    bool hasPendingSymStart_ = false;
    Vec2 pendingSymPt_{};

    // SIMP FEA load parameters (shown only in SIMP FEA layout mode)
    float newLoadFx_ = 0.0f;
    float newLoadFy_ = -200.0f;
    float newLoadFz_ = 0.0f;
    int newLoadCase_ = 0;

    float newRegionRadius_ = 6.0f;

    struct BoardEditSnapshot {
        BoardOptSetup setup;
        bool hasResult = false;
        TopOptResult result;
    };
    std::unordered_map<int, std::vector<BoardEditSnapshot>> undoHistory_;

    // 2D canvas camera (world UV mm -> screen px)
    float panU_ = 0.0f;
    float panV_ = 0.0f;
    float pixelsPerMm_ = 4.0f;
    bool needsFit_ = true;

    // OpenGL 2D texture for live density / stress / displacement field
    unsigned int fieldTex_ = 0;
    int texW_ = 0;
    int texH_ = 0;
    double texOriginU_ = 0.0;
    double texOriginV_ = 0.0;
    double texCellSize_ = 1.0;
    bool texValid_ = false;
    int lastUploadedBoardId_ = -1;
    OverlayMode lastUploadedMode_ = OverlayMode::Density;

    // Async optimization worker state
    std::thread worker_;
    std::atomic<bool> running_{false};
    std::atomic<bool> cancelFlag_{false};
    std::mutex mutex_;
    bool hasNewSnapshot_ = false;
    OptIterationSnapshot latestSnap_;
    bool workerFinished_ = false;
    bool workerSuccess_ = false;
    std::string workerError_;
    TopOptResult finishedResult_;
    int runningBoardId_ = -1;
    std::vector<float> liveCompliancePlot_;
};

} // namespace bto
