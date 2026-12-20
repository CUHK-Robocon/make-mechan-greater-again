#include "ui/AppWindow.hpp"
#include "ui/UiIcons.hpp"

#include "cad/BodyClassifier.hpp"
#include "cad/CadImporter.hpp"
#include "core/I18n.hpp"
#include "core/Utf8.hpp"

#include <imgui.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace bto {

void AppWindow::hideOrToggleBody(int bodyId, bool forceHide) {
    if (!hasSession_) return;
    for (auto& b : session_.manifest.bodies) {
        if (b.id == bodyId) {
            b.visible = forceHide ? false : !b.visible;
            statusMsg_ = (b.visible ? "Shown: #" : "Hidden: #") + std::to_string(b.id) + " " + b.name +
                         " (Shift+H to show all)";
            lastStatusIsError_ = false;
            return;
        }
    }
}

void AppWindow::isolateBody(int bodyId) {
    if (!hasSession_) return;
    std::string targetName;
    for (auto& b : session_.manifest.bodies) {
        b.visible = (b.id == bodyId);
        if (b.id == bodyId) targetName = b.name;
    }
    if (!targetName.empty()) {
        selectedBodyId_ = bodyId;
        statusMsg_ = "Isolated #" + std::to_string(bodyId) + " " + targetName + " (Shift+H to show all)";
        lastStatusIsError_ = false;
    }
}

void AppWindow::showAllBodies() {
    if (!hasSession_) return;
    std::string filter = activeSourceFileFilter();
    size_t shown = 0;
    for (auto& b : session_.manifest.bodies) {
        if (filter.empty() || b.sourceFilePath == filter) {
            b.visible = true;
            shown++;
        }
    }
    for (int i = 0; i < 4; ++i) catFilter_[i] = true;
    statusMsg_ = "All " + std::to_string(shown) + " bodies visible.";
    lastStatusIsError_ = false;
}

int AppWindow::countHiddenBodies() const {
    if (!hasSession_) return 0;
    std::string filter = activeSourceFileFilter();
    int cnt = 0;
    for (const auto& b : session_.manifest.bodies) {
        if (!filter.empty() && b.sourceFilePath != filter) continue;
        if (!b.visible) cnt++;
    }
    return cnt;
}

void AppWindow::renderBodyContextMenu() {
    if (openBodyContextPopup_) {
        ImGui::OpenPopup("##BodyContextMenu");
        openBodyContextPopup_ = false;
    }
    if (!ImGui::BeginPopup("##BodyContextMenu")) return;

    BodyRecord* target = nullptr;
    if (hasSession_) {
        int lookupId = (contextMenuBodyId_ >= 0) ? contextMenuBodyId_ : selectedBodyId_;
        for (auto& b : session_.manifest.bodies) {
            if (b.id == lookupId) {
                target = &b;
                break;
            }
        }
    }

    if (target) {
        ImGui::TextDisabled("#%d %s", target->id, target->name.c_str());
        ImGui::Separator();
        if (ImGui::MenuItem(target->visible ? tr("Hide Body") : tr("Show Body"), "H / Tab")) {
            hideOrToggleBody(target->id, false);
        }
        if (ImGui::MenuItem(tr("Isolate Body (Hide Others)"))) {
            isolateBody(target->id);
        }
        if (target->verifiedCategory == BodyCategory::Tube) {
            if (ImGui::MenuItem(tr("Export Tube PDF..."))) {
                exportSingleTubePdfAction(target->id);
            }
        }
        if (ImGui::BeginMenu(tr("Set Category"))) {
            const char* catNames[4] = {tr("Board"), tr("Tube"), tr("Shaft"), tr("Other")};
            for (int c = 0; c < 4; ++c) {
                bool sel = (static_cast<int>(target->verifiedCategory) == c);
                if (ImGui::MenuItem(catNames[c], nullptr, sel)) {
                    target->verifiedCategory = static_cast<BodyCategory>(c);
                    target->userVerified = true;
                    target->optimizeTarget = (target->verifiedCategory == BodyCategory::Board);
                    CadImporter::refreshAfterCategoryEdit(session_);
                    dirty_ = true;
                }
            }
            ImGui::EndMenu();
        }
        ImGui::Separator();
    }

    int hiddenCnt = countHiddenBodies();
    char showAllLbl[80];
    std::snprintf(showAllLbl, sizeof(showAllLbl), "%s (%d)", tr("Show All"), hiddenCnt);
    if (ImGui::MenuItem(showAllLbl, "Shift+H", false, hiddenCnt > 0)) {
        showAllBodies();
    }
    if (ImGui::MenuItem(tr("Zoom to Fit"), nullptr, false, hasSession_)) {
        fitCameraToSession();
    }
    ImGui::EndPopup();
}

void AppWindow::renderPartsWorkspace(float topH, float fullW, float mainH, float fs) {
    const float rLo = std::min(340.0f * fs, fullW * 0.46f);
    const float rHi = std::max(rLo, std::min(560.0f * fs, fullW * 0.50f));
    const float rightW = std::clamp(std::max(fullW * 0.34f, 380.0f * fs), rLo, rHi);
    const float viewW = std::max(200.0f, fullW - rightW);

    if (!hasSession_) {
        renderImportPlaceholderPanel("Parts", viewW, topH, rightW, mainH, fs);
        return;
    }

    // Left 3D Assembly Viewport
    ImGui::SetNextWindowPos(ImVec2(0, topH));
    ImGui::SetNextWindowSize(ImVec2(viewW, mainH));
    std::string vpTitle = std::string(tr("3D Assembly")) + "###PartsViewport";
    ImGui::Begin(vpTitle.c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);
    renderViewportPanel();
    ImGui::End();

    // Unified Simplified Right Panel: Choose Function + Verify/Hide Bodies
    ImGui::SetNextWindowPos(ImVec2(viewW, topH));
    ImGui::SetNextWindowSize(ImVec2(rightW, mainH));
    std::string panelTitle = std::string(tr("Parts & Function")) + "###PartsFunctionPanel";
    ImGui::Begin(panelTitle.c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);

    int boardTargets = 0;
    for (const auto& b : session_.manifest.bodies) {
        if (b.verifiedCategory == BodyCategory::Board && b.optimizeTarget) boardTargets++;
    }

    const float halfBtnW = std::max(120.0f * fs, (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f);
    const float btnH = 34.0f * fs;

    char optBtnLbl[96];
    std::snprintf(optBtnLbl, sizeof(optBtnLbl), "%s %s (%d) ->###partsGoOpt", tr("Board"), tr("TopOpt"), boardTargets);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.48f, 0.84f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.58f, 0.96f, 1.0f));
    if (ImGui::Button(optBtnLbl, ImVec2(halfBtnW, btnH))) {
        if (selectedBodyId_ >= 0) {
            for (const auto& b : session_.manifest.bodies) {
                if (b.id == selectedBodyId_ && b.verifiedCategory == BodyCategory::Board && b.boardInfo.has_value()) {
                    boardOptView_.selectBoard(b.id, session_);
                    break;
                }
            }
        }
        activeFunction_ = AppFunction::BoardTopOpt;
    }
    ImGui::PopStyleColor(2);
    ImGui::SameLine();

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.56f, 0.32f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.68f, 0.40f, 1.0f));
    std::string fabBtnLbl = std::string(tr("Auto-Fabricate ->")) + "###partsGoFab";
    if (ImGui::Button(fabBtnLbl.c_str(), ImVec2(-1.0f, btnH))) {
        for (size_t i = 0; i < session_.manifest.bodies.size() && i < session_.shapes.size(); ++i) {
            BodyClassifier::classifyFabricationKind(session_.shapes[i], session_.manifest.bodies[i]);
        }
        activeFunction_ = AppFunction::Fabricate;
    }
    ImGui::PopStyleColor(2);

    ImGui::Separator();

    const int hiddenCnt = countHiddenBodies();
    ImGui::Text("%s  (%zu %s)", session_.manifest.sourcePartName.c_str(), session_.manifest.bodies.size(), tr("bodies"));
    if (hiddenCnt > 0) {
        ImGui::SameLine();
        char showLbl[64];
        std::snprintf(showLbl, sizeof(showLbl), "%s (%d)##partsShowAll", tr("Show All"), hiddenCnt);
        if (ImGui::SmallButton(showLbl)) showAllBodies();
    }
    const bool isMultiFile = (session_.manifest.sourceFilePaths.size() > 1);
    std::string activeSourceFilter;
    if (isMultiFile) {
        if (sourceFileFilterIdx_ < 0 ||
            sourceFileFilterIdx_ > static_cast<int>(session_.manifest.sourceFilePaths.size())) {
            sourceFileFilterIdx_ = 0;
        }
        std::vector<std::string> filterLabels;
        filterLabels.reserve(session_.manifest.sourceFilePaths.size() + 1);
        filterLabels.push_back(std::string(tr("All Parts")) + " (" + std::to_string(session_.manifest.sourceFilePaths.size()) + ")");
        for (const auto& sp : session_.manifest.sourceFilePaths) {
            filterLabels.push_back(pathToUtf8(utf8ToPath(sp).filename()));
        }
        std::vector<const char*> filterPtrs;
        filterPtrs.reserve(filterLabels.size());
        for (const auto& s : filterLabels) filterPtrs.push_back(s.c_str());
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", tr("File:"));
        ImGui::SameLine();
        ImGui::SetNextItemWidth(-1.0f);
        if (ImGui::Combo("##partsFileFilter", &sourceFileFilterIdx_, filterPtrs.data(), static_cast<int>(filterPtrs.size()))) {
            selectPartFilter(sourceFileFilterIdx_, true);
        }
        if (sourceFileFilterIdx_ > 0) {
            activeSourceFilter = session_.manifest.sourceFilePaths[static_cast<size_t>(sourceFileFilterIdx_ - 1)];
        }
    }
    ImGui::TextDisabled("%s", tr("Right-click or press H / Tab to hide a body"));

    const char* catItems[] = {tr("Board"), tr("Tube"), tr("Shaft"), tr("Other")};
    const float footerH = ImGui::GetTextLineHeightWithSpacing() * 1.8f + ImGui::GetStyle().ItemSpacing.y;
    const float tableH = std::max(140.0f * fs, ImGui::GetContentRegionAvail().y - footerH);

    if (ImGui::BeginTable("BodiesTable", 4,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable |
                              ImGuiTableFlags_NoSavedSettings,
                          ImVec2(0.0f, tableH))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn(tr("Vis"), ImGuiTableColumnFlags_WidthFixed, 38.0f * fs);
        ImGui::TableSetupColumn(tr("Body"), ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn(tr("Category"), ImGuiTableColumnFlags_WidthFixed, 86.0f * fs);
        ImGui::TableSetupColumn(tr("Opt"), ImGuiTableColumnFlags_WidthFixed, 38.0f * fs);
        ImGui::TableHeadersRow();

        for (auto& b : session_.manifest.bodies) {
            if (!activeSourceFilter.empty() && b.sourceFilePath != activeSourceFilter) continue;
            ImGui::TableNextRow();
            ImGui::PushID(b.id);
            bool isSel = (b.id == selectedBodyId_);

            ImGui::TableSetColumnIndex(0);
            ImGui::Checkbox("##vis", &b.visible);

            ImGui::TableSetColumnIndex(1);
            char bLbl[384];
            bool isDone = (b.optResult.has_value() && b.optResult->valid);
            if (isMultiFile && !b.sourcePartName.empty()) {
                if (isDone) {
                    std::snprintf(bLbl, sizeof(bLbl), "#%d [%s] %s [DONE]", b.id, b.sourcePartName.c_str(), b.name.c_str());
                } else {
                    std::snprintf(bLbl, sizeof(bLbl), "#%d [%s] %s", b.id, b.sourcePartName.c_str(), b.name.c_str());
                }
            } else {
                if (isDone) {
                    std::snprintf(bLbl, sizeof(bLbl), "#%d %s [DONE]", b.id, b.name.c_str());
                } else {
                    std::snprintf(bLbl, sizeof(bLbl), "#%d %s", b.id, b.name.c_str());
                }
            }
            if (!b.visible) ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            else if (isDone) ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.38f, 0.92f, 0.50f, 1.0f));
            if (ImGui::Selectable(bLbl, isSel)) selectedBodyId_ = b.id;
            if (!b.visible || isDone) ImGui::PopStyleColor();
            if (ImGui::IsItemHovered()) {
                char bTip[320];
                std::snprintf(bTip, sizeof(bTip),
                              "Source: %s\n"
                              "Size: %.1f x %.1f x %.1f mm  |  Vol: %.1f cm^3\n"
                              "Material: %s\n%s\n"
                              "(Right-click to Hide / Isolate / Change Category)",
                              b.sourcePartName.empty() ? session_.manifest.sourcePartName.c_str() : b.sourcePartName.c_str(),
                              b.obbExtents[0], b.obbExtents[1], b.obbExtents[2],
                              b.volumeMm3 / 1000.0,
                              b.material.empty() ? "Default" : b.material.c_str(),
                              b.classificationReason.c_str());
                ui::showRichTooltip(b.name.c_str(), nullptr, bTip);
            }
            if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) {
                selectedBodyId_ = b.id;
                contextMenuBodyId_ = b.id;
                openBodyContextPopup_ = true;
            }

            ImGui::TableSetColumnIndex(2);
            int curCat = static_cast<int>(b.verifiedCategory);
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::Combo("##cat", &curCat, catItems, 4)) {
                b.verifiedCategory = static_cast<BodyCategory>(curCat);
                b.userVerified = true;
                b.optimizeTarget = (b.verifiedCategory == BodyCategory::Board);
                CadImporter::refreshAfterCategoryEdit(session_);
                dirty_ = true;
            }

            ImGui::TableSetColumnIndex(3);
            ImGui::BeginDisabled(b.verifiedCategory != BodyCategory::Board);
            if (ImGui::Checkbox("##opt", &b.optimizeTarget)) dirty_ = true;
            ImGui::EndDisabled();

            ImGui::PopID();
        }
        ImGui::EndTable();
    }

    // Compact 1-line selected body summary footer
    ImGui::Separator();
    const BodyRecord* selRec = nullptr;
    for (const auto& b : session_.manifest.bodies) {
        if (b.id == selectedBodyId_) { selRec = &b; break; }
    }
    if (selRec) {
        if (selRec->verifiedCategory == BodyCategory::Board && selRec->boardInfo.has_value()) {
            ImGui::TextDisabled("#%d %s  |  t=%.2fmm  |  %.0fx%.0fmm  |  %zu holes, %zu contacts",
                                selRec->id, selRec->name.c_str(),
                                selRec->boardInfo->thicknessMm,
                                selRec->boardInfo->widthMm, selRec->boardInfo->heightMm,
                                selRec->boardInfo->holes.size(), selRec->boardInfo->contacts.size());
        } else if (selRec->verifiedCategory == BodyCategory::Tube) {
            ImGui::TextDisabled("#%d %s  |  %.1f x %.1f x %.1f mm  |  %s",
                                selRec->id, selRec->name.c_str(),
                                selRec->obbExtents[0], selRec->obbExtents[1], selRec->obbExtents[2],
                                tr("Tube"));
            ImGui::SameLine();
            if (ImGui::SmallButton((std::string(tr("Export PDF...")) + "##partsTubePdf").c_str())) {
                exportSingleTubePdfAction(selRec->id);
            }
            if (ImGui::IsItemHovered()) {
                ui::showRichTooltip(tr("Export Tube Drawing PDF"), nullptr,
                                    tr("Generate an A4 engineering drawing PDF for this tube."));
            }
        } else {
            ImGui::TextDisabled("#%d %s  |  %.1f x %.1f x %.1f mm  |  %s",
                                selRec->id, selRec->name.c_str(),
                                selRec->obbExtents[0], selRec->obbExtents[1], selRec->obbExtents[2],
                                tr(categoryDisplayName(selRec->verifiedCategory)));
        }
    } else {
        ImGui::TextDisabled("%s", tr("Click any body in 3D or the list."));
    }

    ImGui::End();
}

} // namespace bto
