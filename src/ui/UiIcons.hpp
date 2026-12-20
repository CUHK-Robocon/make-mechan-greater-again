#pragma once

#include <imgui.h>

namespace bto::ui {

enum class IconId {
    // Quick Access / Document Actions
    Home,
    OpenFile,
    LoadSession,
    TempFolder,
    Save,
    Export,
    UiScale,
    DemoPlay,
    VersionInfo,

    // Function Switcher (f1, f2, ...)
    FuncBoardTopOpt,
    FuncFabricate,
    FuncSlotFuture,

    // Workflow Steps (inside f1: Board TopOpt)
    StepVerify,
    StepConfirm,
    StepOptimize,
    StepExport,

    // 3D Viewport Navigation
    FitView,
    ViewIso,
    ViewFront,
    ViewTop,
    ViewRight,

    // Step 3 Canvas Tools & Modes
    ToolInspect,
    ToolConnectHoles,
    ToolCombinePockets,
    ToolSymmetry,
    ToolTagRole,
    ToolToggleCutout,
    ToolKeepIn,
    ToolVoid,
    ToolEraser,
    Undo,
    ClearEdits,
    ToolSupport,
    ToolLoad,
    Mode2D,
    Mode25D,
    LayoutTruss,
    LayoutIsogrid,
    LayoutSimp,
    AutoSync,
    SyncNow,
    Reload,
    Remove
};

// Draws a crisp multi-color CAD vector icon centered at `center` inside a `sizePx x sizePx` box.
void drawVectorIcon(ImDrawList* dl, IconId id, ImVec2 center, float sizePx, bool disabled = false);

// SolidWorks-style rich hover popup: bold title + optional shortcut + separator + wrapped details.
void showRichTooltip(const char* title, const char* shortcut, const char* details);

// Compact icon button (e.g. Quick Access Toolbar, 3D Viewport bar, Step 3 tool strip).
bool iconButton(IconId icon,
                const char* id,
                float sizePx,
                const char* title,
                const char* shortcut,
                const char* details,
                bool active = false,
                ImVec4 activeCol = ImVec4(0.20f, 0.48f, 0.85f, 1.0f),
                bool badgeDot = false);

// SolidWorks CommandManager-style tall button: large icon on top, 1-2 centered label lines below.
bool ribbonButton(IconId icon,
                  const char* id,
                  const char* line1,
                  const char* line2,
                  float uiScale,
                  const char* title,
                  const char* shortcut,
                  const char* details,
                  bool active = false,
                  ImVec4 activeCol = ImVec4(0.20f, 0.48f, 0.85f, 1.0f),
                  const char* badgeText = nullptr);

// Subtle vertical divider between CommandManager groups on the same horizontal line.
void ribbonSeparator(float heightPx);

enum class ParamDefaultAction {
    None = 0,
    SaveAsUserDefault,
    ResetToUserDefault,
    ResetToSystemDefault
};

// Fusion 360-style vertical 3-dot (kebab) button placed right after a setting control
// (also supports right-clicking the preceding control when allowPrevItemRightClick is true).
ParamDefaultAction paramDefaultMenu(const char* paramId,
                                    const char* displayName,
                                    bool hasUserDefault,
                                    const char* userDefaultSummary = nullptr,
                                    const char* systemDefaultSummary = nullptr,
                                    bool allowPrevItemRightClick = true);

} // namespace bto::ui
