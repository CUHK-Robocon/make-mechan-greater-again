#include "ui/AppWindow.hpp"
#include "ui/UiIcons.hpp"

#include "core/I18n.hpp"
#include "core/Utf8.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace bto {

void AppWindow::fitCameraToSession() {
    if (!hasSession_ || session_.manifest.bodies.empty()) return;
    std::string filter = activeSourceFileFilter();
    Vec3 bmin{1e18, 1e18, 1e18};
    Vec3 bmax{-1e18, -1e18, -1e18};
    bool anyVisible = false;
    for (const auto& b : session_.manifest.bodies) {
        if (!b.visible) continue;
        if (!filter.empty() && b.sourceFilePath != filter) continue;
        anyVisible = true;
        bmin.x = std::min(bmin.x, b.bboxMin.x);
        bmin.y = std::min(bmin.y, b.bboxMin.y);
        bmin.z = std::min(bmin.z, b.bboxMin.z);
        bmax.x = std::max(bmax.x, b.bboxMax.x);
        bmax.y = std::max(bmax.y, b.bboxMax.y);
        bmax.z = std::max(bmax.z, b.bboxMax.z);
    }
    if (!anyVisible) {
        for (const auto& b : session_.manifest.bodies) {
            if (!filter.empty() && b.sourceFilePath != filter) continue;
            anyVisible = true;
            bmin.x = std::min(bmin.x, b.bboxMin.x);
            bmin.y = std::min(bmin.y, b.bboxMin.y);
            bmin.z = std::min(bmin.z, b.bboxMin.z);
            bmax.x = std::max(bmax.x, b.bboxMax.x);
            bmax.y = std::max(bmax.y, b.bboxMax.y);
            bmax.z = std::max(bmax.z, b.bboxMax.z);
        }
    }
    if (!anyVisible) return;
    viewport_.fitToBounds(bmin, bmax);
}

std::string AppWindow::activeSourceFileFilter() const {
    if (!hasSession_) return {};
    if (sourceFileFilterIdx_ <= 0 ||
        sourceFileFilterIdx_ > static_cast<int>(session_.manifest.sourceFilePaths.size())) {
        return {};
    }
    return session_.manifest.sourceFilePaths[static_cast<size_t>(sourceFileFilterIdx_ - 1)];
}

int AppWindow::getPartTabCount() const {
    if (!hasSession_) return 0;
    int n = static_cast<int>(session_.manifest.sourceFilePaths.size());
    return (n > 1) ? (n + 1) : 1;
}

int AppWindow::filterIdxToTabIdx(int filterIdx) const {
    int n = static_cast<int>(session_.manifest.sourceFilePaths.size());
    if (n <= 1) return 0;
    if (filterIdx <= 0 || filterIdx > n) return n; // "All Parts" tab is last
    return filterIdx - 1;
}

int AppWindow::tabIdxToFilterIdx(int tabIdx) const {
    int n = static_cast<int>(session_.manifest.sourceFilePaths.size());
    if (n <= 1) return 0;
    if (tabIdx < 0 || tabIdx >= n) return 0; // "All Parts"
    return tabIdx + 1;
}

void AppWindow::selectPartFilter(int newFilterIdx, bool fitCamera) {
    if (!hasSession_) return;
    int n = static_cast<int>(session_.manifest.sourceFilePaths.size());
    sourceFileFilterIdx_ = (n <= 1) ? 0 : std::clamp(newFilterIdx, 0, n);
    syncViewportTabSelection_ = true;

    std::string filter = activeSourceFileFilter();
    if (!filter.empty()) {
        bool selValid = false;
        int firstMatchingId = -1;
        for (const auto& b : session_.manifest.bodies) {
            if (b.sourceFilePath == filter) {
                if (firstMatchingId < 0) firstMatchingId = b.id;
                if (b.id == selectedBodyId_) {
                    selValid = true;
                    break;
                }
            }
        }
        if (!selValid && firstMatchingId >= 0) {
            selectedBodyId_ = firstMatchingId;
        }
    }

    if (fitCamera) {
        fitCameraToSession();
    }
}

void AppWindow::handlePartSwitcherInput() {
    ImGuiIO& io = ImGui::GetIO();
    const int tabCount = getPartTabCount();
    if (!hasSession_ || activeFunction_ == AppFunction::BoardTopOpt || io.WantTextInput || ioBusy_.load() ||
        tabCount <= 1 || ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId)) {
        partSwitcherOpen_ = false;
        partSwitcherHoldSpace_ = false;
        return;
    }

    const bool spaceDown = ImGui::IsKeyDown(ImGuiKey_Space);
    const int cols = (tabCount <= 2) ? std::max(1, tabCount) : 3;

    if (!partSwitcherOpen_) {
        if (spaceDown && ImGui::IsKeyPressed(ImGuiKey_Tab, false)) {
            int curTab = filterIdxToTabIdx(sourceFileFilterIdx_);
            int step = io.KeyShift ? -1 : 1;
            partSwitcherIdx_ = (curTab + step + tabCount) % tabCount;
            partSwitcherOpen_ = true;
            partSwitcherHoldSpace_ = true;
        }
        return;
    }

    if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
        partSwitcherOpen_ = false;
        partSwitcherHoldSpace_ = false;
        return;
    }

    if (ImGui::IsKeyPressed(ImGuiKey_Tab, true)) {
        int step = io.KeyShift ? -1 : 1;
        partSwitcherIdx_ = (partSwitcherIdx_ + step + tabCount) % tabCount;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_RightArrow, true)) {
        partSwitcherIdx_ = (partSwitcherIdx_ + 1) % tabCount;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow, true)) {
        partSwitcherIdx_ = (partSwitcherIdx_ - 1 + tabCount) % tabCount;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_DownArrow, true)) {
        if (partSwitcherIdx_ + cols < tabCount) partSwitcherIdx_ += cols;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_UpArrow, true)) {
        if (partSwitcherIdx_ - cols >= 0) partSwitcherIdx_ -= cols;
    }

    static constexpr ImGuiKey kNumKeys[9] = {
        ImGuiKey_1, ImGuiKey_2, ImGuiKey_3, ImGuiKey_4, ImGuiKey_5,
        ImGuiKey_6, ImGuiKey_7, ImGuiKey_8, ImGuiKey_9
    };
    for (int k = 0; k < std::min(tabCount, 9); ++k) {
        if (ImGui::IsKeyPressed(kNumKeys[k], false)) {
            selectPartFilter(tabIdxToFilterIdx(k), true);
            partSwitcherOpen_ = false;
            partSwitcherHoldSpace_ = false;
            return;
        }
    }

    if (ImGui::IsKeyPressed(ImGuiKey_Enter, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false) ||
        (partSwitcherHoldSpace_ && !spaceDown)) {
        selectPartFilter(tabIdxToFilterIdx(partSwitcherIdx_), true);
        partSwitcherOpen_ = false;
        partSwitcherHoldSpace_ = false;
    }
}

void AppWindow::renderPartSwitcherOverlay() {
    if (!partSwitcherOpen_ || !hasSession_ || activeFunction_ == AppFunction::BoardTopOpt) return;
    const int tabCount = getPartTabCount();
    if (tabCount <= 1) {
        partSwitcherOpen_ = false;
        return;
    }
    partSwitcherIdx_ = std::clamp(partSwitcherIdx_, 0, tabCount - 1);

    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    const int nFiles = static_cast<int>(session_.manifest.sourceFilePaths.size());
    const int cols = (tabCount <= 2) ? std::max(1, tabCount) : 3;
    const int curActiveTabIdx = filterIdxToTabIdx(sourceFileFilterIdx_);

    ImVec2 vpMin = viewportRectMin_;
    ImVec2 vpMax = viewportRectMax_;
    if (vpMax.x - vpMin.x < 160.0f || vpMax.y - vpMin.y < 140.0f) {
        ImVec2 disp = ImGui::GetIO().DisplaySize;
        vpMin = ImVec2(0.0f, 0.0f);
        vpMax = disp;
    }
    float vpW = vpMax.x - vpMin.x;
    float vpH = vpMax.y - vpMin.y;
    float winW = std::clamp(vpW - 36.0f * fs, 320.0f * fs, 840.0f * fs);
    float maxWinH = std::max(220.0f * fs, vpH - 36.0f * fs);

    float padX = 14.0f * fs;
    float gap = 12.0f * fs;
    float innerW = std::max(180.0f, winW - padX * 2.0f);
    float cardW = (innerW - gap * static_cast<float>(cols - 1)) / static_cast<float>(cols);
    float thumbH = std::clamp(cardW * 0.62f, 96.0f * fs, 185.0f * fs);
    float cardFooterH = ImGui::GetTextLineHeight() * 1.9f + 10.0f * fs;
    float cardH = thumbH + cardFooterH;
    int rows = (tabCount + cols - 1) / cols;
    float headerH = ImGui::GetFrameHeightWithSpacing() + 14.0f * fs;
    float desiredH = headerH + rows * cardH + std::max(0, rows - 1) * gap + 24.0f * fs;
    float winH = std::min(desiredH, maxWinH);

    ImVec2 center(0.5f * (vpMin.x + vpMax.x), 0.5f * (vpMin.y + vpMax.y));
    ImGui::SetNextWindowPos(center, ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(winW, winH), ImGuiCond_Always);
    ImGui::SetNextWindowFocus();

    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.08f, 0.10f, 0.14f, 0.95f));
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0.32f, 0.68f, 0.96f, 0.85f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 2.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.0f * fs);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(padX, 10.0f * fs));

    if (ImGui::Begin("##PartSwitcherOverlay", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                         ImGuiWindowFlags_NoSavedSettings)) {
        ImGui::TextColored(ImVec4(0.45f, 0.82f, 1.0f, 1.0f), "%s", tr("Switch Part"));
        ImGui::SameLine(0.0f, 12.0f * fs);
        ImGui::TextDisabled("Space+Tab / Arrows / 1-9 to select   |   Release Space or Click to open");
        if (!partSwitcherHoldSpace_) {
            float closeW = 68.0f * fs;
            float rightX = ImGui::GetWindowContentRegionMax().x - closeW;
            if (rightX > ImGui::GetCursorPosX()) ImGui::SameLine(rightX);
            if (ImGui::SmallButton((std::string(tr("Close")) + "##sw").c_str())) {
                partSwitcherOpen_ = false;
            }
        }
        ImGui::Separator();

        ImGui::BeginChild("##SwitcherGridScroll", ImVec2(0.0f, 0.0f), false);
        ImDrawList* dl = ImGui::GetWindowDrawList();

        for (int i = 0; i < tabCount; ++i) {
            if (i > 0 && (i % cols) != 0) {
                ImGui::SameLine(0.0f, gap);
            }

            std::string cardFilter;
            std::string title;
            int bodyCount = 0;
            if (nFiles > 1 && i == nFiles) {
                cardFilter.clear();
                title = std::string(tr("All Parts")) + " (" + std::to_string(nFiles) + ")";
                bodyCount = static_cast<int>(session_.manifest.bodies.size());
            } else {
                cardFilter = session_.manifest.sourceFilePaths[static_cast<size_t>(i)];
                title = pathToUtf8(utf8ToPath(cardFilter).stem());
                for (const auto& b : session_.manifest.bodies) {
                    if (b.sourceFilePath == cardFilter) bodyCount++;
                }
            }

            unsigned int thumbTex = viewport_.getPartThumbnail(
                cardFilter, 320, 200, session_.manifest.bodies, showEdges_);

            char btnId[32];
            std::snprintf(btnId, sizeof(btnId), "##swCard_%d", i);
            bool clicked = ImGui::InvisibleButton(btnId, ImVec2(cardW, cardH));
            bool hovered = ImGui::IsItemHovered();
            if (hovered && !partSwitcherHoldSpace_) {
                partSwitcherIdx_ = i;
            }

            ImVec2 pMin = ImGui::GetItemRectMin();
            ImVec2 pMax = ImGui::GetItemRectMax();
            ImVec2 tMin(pMin.x + 2.0f, pMin.y + 2.0f);
            ImVec2 tMax(pMax.x - 2.0f, pMin.y + thumbH);

            bool isSelected = (i == partSwitcherIdx_);
            bool isActive = (i == curActiveTabIdx);

            dl->AddRectFilled(pMin, pMax,
                              isSelected ? IM_COL32(34, 52, 74, 255) : IM_COL32(24, 28, 36, 255),
                              6.0f * fs);
            if (thumbTex != 0) {
                dl->AddImage(static_cast<ImTextureID>(static_cast<uintptr_t>(thumbTex)),
                             tMin, tMax, ImVec2(0, 1), ImVec2(1, 0));
            }

            // Top-left number badge (1..N)
            char numBuf[16];
            std::snprintf(numBuf, sizeof(numBuf), "%d", i + 1);
            ImVec2 numSz = ImGui::CalcTextSize(numBuf);
            ImVec2 bMin(tMin.x + 6.0f * fs, tMin.y + 6.0f * fs);
            ImVec2 bMax(bMin.x + std::max(20.0f * fs, numSz.x + 10.0f * fs), bMin.y + numSz.y + 4.0f * fs);
            dl->AddRectFilled(bMin, bMax,
                              isSelected ? IM_COL32(55, 165, 245, 235) : IM_COL32(18, 22, 28, 210),
                              4.0f * fs);
            dl->AddText(ImVec2(bMin.x + (bMax.x - bMin.x - numSz.x) * 0.5f, bMin.y + 2.0f * fs),
                        IM_COL32(255, 255, 255, 255), numBuf);

            if (isActive) {
                const char* actTxt = "ACTIVE";
                ImVec2 aSz = ImGui::CalcTextSize(actTxt);
                ImVec2 aMax(tMax.x - 6.0f * fs, tMin.y + 6.0f * fs + aSz.y + 4.0f * fs);
                ImVec2 aMin(aMax.x - aSz.x - 10.0f * fs, tMin.y + 6.0f * fs);
                dl->AddRectFilled(aMin, aMax, IM_COL32(34, 138, 72, 230), 4.0f * fs);
                dl->AddText(ImVec2(aMin.x + 5.0f * fs, aMin.y + 2.0f * fs), IM_COL32(255, 255, 255, 255), actTxt);
            }

            // Bottom label (clipped inside card bounds)
            dl->PushClipRect(ImVec2(pMin.x + 6.0f * fs, tMax.y),
                             ImVec2(pMax.x - 6.0f * fs, pMax.y - 3.0f * fs), true);
            dl->AddText(ImVec2(pMin.x + 8.0f * fs, tMax.y + 4.0f * fs),
                        isSelected ? IM_COL32(255, 255, 255, 255) : IM_COL32(215, 224, 235, 255),
                        title.c_str());
            char subBuf[64];
            std::snprintf(subBuf, sizeof(subBuf), "%d %s", bodyCount, tr(bodyCount == 1 ? "body" : "bodies"));
            dl->AddText(ImVec2(pMin.x + 8.0f * fs, tMax.y + 4.0f * fs + ImGui::GetTextLineHeight()),
                        IM_COL32(145, 160, 180, 255), subBuf);
            dl->PopClipRect();

            if (isSelected) {
                dl->AddRect(pMin, pMax, IM_COL32(72, 182, 255, 255), 6.0f * fs, 0, 2.8f * fs);
            } else {
                dl->AddRect(pMin, pMax, IM_COL32(66, 76, 92, 190), 6.0f * fs, 0, 1.0f);
            }

            if (clicked) {
                selectPartFilter(tabIdxToFilterIdx(i), true);
                partSwitcherOpen_ = false;
                partSwitcherHoldSpace_ = false;
                break;
            }
        }
        ImGui::EndChild();
    }
    ImGui::End();

    ImGui::PopStyleVar(3);
    ImGui::PopStyleColor(2);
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

    // View controls toolbar with vector icons & rich tooltips
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::FitView, "##vp_fit", vBtnPx,
                       tr("Zoom to Fit"), nullptr,
                       "Frame all visible assembly bodies inside the 3D viewport.")) {
        fitCameraToSession();
    }
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::ViewIso, "##vp_iso", vBtnPx,
                       tr("Isometric View"), nullptr,
                       "Orient camera to standard 3D isometric angle.")) {
        viewport_.setPresetView(0);
    }
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::ViewFront, "##vp_front", vBtnPx,
                       tr("Front View"), nullptr,
                       "Align camera normal to the front (+Z) plane.")) {
        viewport_.setPresetView(1);
    }
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::ViewTop, "##vp_top", vBtnPx,
                       tr("Top View"), nullptr,
                       "Align camera normal to the top (+Y) plane.")) {
        viewport_.setPresetView(2);
    }
    placeWrap(vBtnPx);
    if (ui::iconButton(ui::IconId::ViewRight, "##vp_right", vBtnPx,
                       tr("Right View"), nullptr,
                       "Align camera normal to the right (+X) plane.")) {
        viewport_.setPresetView(3);
    }

    const std::string edgesLbl = std::string(tr("Edges")) + "##vp_edges";
    placeWrap(checkW(edgesLbl.c_str()), 10.0f * uiScale_);
    ImGui::Checkbox(edgesLbl.c_str(), &showEdges_);
    if (ImGui::IsItemHovered()) {
        ui::showRichTooltip(tr("Show CAD B-Rep Edges"), nullptr,
                            "Toggle dark crisp silhouette & feature edge overlays on 3D solid bodies.");
    }

    const std::string activeFilter = activeSourceFileFilter();
    const int tabCount = getPartTabCount();

    // Category visibility filters with color swatches (scoped to active part tab)
    int counts[4] = {0, 0, 0, 0};
    if (hasSession_) {
        for (const auto& b : session_.manifest.bodies) {
            if (!activeFilter.empty() && b.sourceFilePath != activeFilter) continue;
            counts[static_cast<int>(b.verifiedCategory)]++;
        }
    }
    const char* labels[4] = {tr("Board"), tr("Tube"), tr("Shaft"), tr("Other")};
    for (int i = 0; i < 4; ++i) {
        char chk[96];
        std::snprintf(chk, sizeof(chk), "%s (%d)##cat%d", labels[i], counts[i], i);
        placeWrap(checkW(chk));
        auto col = categoryColor(static_cast<BodyCategory>(i));
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(col[0], col[1], col[2], 1.0f));
        if (ImGui::Checkbox(chk, &catFilter_[i]) && hasSession_) {
            for (auto& b : session_.manifest.bodies) {
                if (!activeFilter.empty() && b.sourceFilePath != activeFilter) continue;
                if (static_cast<int>(b.verifiedCategory) == i) {
                    b.visible = catFilter_[i];
                }
            }
        }
        ImGui::PopStyleColor();
    }

    const int hiddenCnt = countHiddenBodies();
    if (hiddenCnt > 0) {
        char showBtn[64];
        std::snprintf(showBtn, sizeof(showBtn), "%s (%d)##vpShowAll", tr("Show All"), hiddenCnt);
        float swBtnW = ImGui::CalcTextSize(showBtn, nullptr, true).x + style.FramePadding.x * 2.0f;
        placeWrap(swBtnW, 8.0f * uiScale_);
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.46f, 0.78f, 1.0f));
        if (ImGui::SmallButton(showBtn)) {
            showAllBodies();
        }
        ImGui::PopStyleColor();
    }

    if (tabCount > 1) {
        const std::string gridLbl = std::string(tr("Switch Part")) + "##vpGrid";
        float gridBtnW = ImGui::CalcTextSize(gridLbl.c_str(), nullptr, true).x + style.FramePadding.x * 2.0f;
        placeWrap(gridBtnW, 8.0f * uiScale_);
        if (ImGui::SmallButton(gridLbl.c_str())) {
            partSwitcherOpen_ = !partSwitcherOpen_;
            partSwitcherHoldSpace_ = false;
            partSwitcherIdx_ = filterIdxToTabIdx(sourceFileFilterIdx_);
        }
        if (ImGui::IsItemHovered()) {
            ui::showRichTooltip(tr("Switch Part"), "Space + Tab",
                                "Open a visual preview grid to switch between imported parts (just like Alt+Tab).");
        }
    }

    // Part Selector Tab Bar right above the 3D scene
    if (hasSession_ && tabCount >= 1) {
        const int nFiles = static_cast<int>(session_.manifest.sourceFilePaths.size());
        const int curTabIdx = filterIdxToTabIdx(sourceFileFilterIdx_);
        if (ImGui::BeginTabBar("##ViewportPartTabs", ImGuiTabBarFlags_FittingPolicyScroll)) {
            for (int t = 0; t < tabCount; ++t) {
                std::string tabLabel;
                std::string tabTipTitle;
                int tabBodies = 0;
                if (nFiles <= 1) {
                    tabTipTitle = session_.manifest.sourcePartName;
                    tabLabel = tabTipTitle + "###vtab_0";
                    tabBodies = static_cast<int>(session_.manifest.bodies.size());
                } else if (t == nFiles) {
                    tabTipTitle = std::string(tr("All Parts")) + " (" + std::to_string(nFiles) + ")";
                    tabLabel = tabTipTitle + "###vtab_all";
                    tabBodies = static_cast<int>(session_.manifest.bodies.size());
                } else {
                    const std::string& fullPath = session_.manifest.sourceFilePaths[static_cast<size_t>(t)];
                    std::filesystem::path fp = utf8ToPath(fullPath);
                    tabTipTitle = pathToUtf8(fp.filename());
                    tabLabel = pathToUtf8(fp.stem()) + "###vtab_" + std::to_string(t);
                    for (const auto& b : session_.manifest.bodies) {
                        if (b.sourceFilePath == fullPath) tabBodies++;
                    }
                }

                ImGuiTabItemFlags tFlags = (syncViewportTabSelection_ && t == curTabIdx)
                                               ? ImGuiTabItemFlags_SetSelected
                                               : ImGuiTabItemFlags_None;
                if (ImGui::BeginTabItem(tabLabel.c_str(), nullptr, tFlags)) {
                    if (!syncViewportTabSelection_ && t != curTabIdx) {
                        selectPartFilter(tabIdxToFilterIdx(t), true);
                    }
                    ImGui::EndTabItem();
                }
                if (ImGui::IsItemHovered()) {
                    char tipBody[192];
                    std::snprintf(tipBody, sizeof(tipBody),
                                  "%d body(ies)\nShortcut: Hold Space + Tab to open preview grid switcher.",
                                  tabBodies);
                    ui::showRichTooltip(tabTipTitle.c_str(), tabCount > 1 ? "Space + Tab" : nullptr, tipBody);
                }
            }
            ImGui::EndTabBar();
        }
        syncViewportTabSelection_ = false;
    }

    ImVec2 avail = ImGui::GetContentRegionAvail();
    int w = std::max(1, static_cast<int>(avail.x));
    int h = std::max(1, static_cast<int>(avail.y));

    unsigned int texId = viewport_.render(
        w, h,
        hasSession_ ? session_.manifest.bodies : std::vector<BodyRecord>{},
        selectedBodyId_, showEdges_, activeFilter);

    ImVec2 imgPos = ImGui::GetCursorScreenPos();
    ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(texId)),
                 ImVec2(static_cast<float>(w), static_cast<float>(h)),
                 ImVec2(0, 1), ImVec2(1, 0));
    viewportRectMin_ = ImGui::GetItemRectMin();
    viewportRectMax_ = ImGui::GetItemRectMax();

    // Handle mouse orbit/pan/zoom/picking, right-click Hide menu, and H/Tab hide shortcuts
    if (!partSwitcherOpen_ && ImGui::IsItemHovered()) {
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
            int picked = viewport_.pickBody(lx, ly, w, h, session_.manifest.bodies, activeFilter);
            if (picked >= 0) selectedBodyId_ = picked;
        }
        if (hasSession_ && ImGui::IsMouseReleased(ImGuiMouseButton_Right) &&
            io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Right] < 25.0f) {
            float lx = io.MousePos.x - imgPos.x;
            float ly = io.MousePos.y - imgPos.y;
            int picked = viewport_.pickBody(lx, ly, w, h, session_.manifest.bodies, activeFilter);
            if (picked >= 0) {
                selectedBodyId_ = picked;
                contextMenuBodyId_ = picked;
            } else {
                contextMenuBodyId_ = selectedBodyId_;
            }
            openBodyContextPopup_ = true;
        }
        if (hasSession_ && !io.WantTextInput && !io.KeyCtrl && !io.KeyAlt && !ImGui::IsKeyDown(ImGuiKey_Space)) {
            if (ImGui::IsKeyPressed(ImGuiKey_Tab, false)) {
                if (io.KeyShift) {
                    showAllBodies();
                } else {
                    float lx = io.MousePos.x - imgPos.x;
                    float ly = io.MousePos.y - imgPos.y;
                    int picked = viewport_.pickBody(lx, ly, w, h, session_.manifest.bodies, activeFilter);
                    if (picked >= 0) {
                        selectedBodyId_ = picked;
                        hideOrToggleBody(picked, true);
                    } else if (selectedBodyId_ >= 0) {
                        hideOrToggleBody(selectedBodyId_, true);
                    }
                }
            }
        }
    }
}

} // namespace bto
