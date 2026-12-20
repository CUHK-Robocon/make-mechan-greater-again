#include "ui/AppWindow.hpp"
#include "ui/PlatformDialogs.hpp"
#include "ui/UiIcons.hpp"

#include "cad/BodyClassifier.hpp"
#include "core/I18n.hpp"
#include "core/SessionManager.hpp"
#include "core/Utf8.hpp"

#include <imgui.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace bto {

void AppWindow::renderFabricateWorkspace(float topH, float fullW, float mainH, float fs) {
    const float rLo = std::min(340.0f * fs, fullW * 0.46f);
    const float rHi = std::max(rLo, std::min(560.0f * fs, fullW * 0.50f));
    const float rightW = std::clamp(std::max(fullW * 0.34f, 380.0f * fs), rLo, rHi);
    const float viewW = std::max(200.0f, fullW - rightW);

    if (!hasSession_) {
        renderImportPlaceholderPanel("Auto-Fabricate", viewW, topH, rightW, mainH, fs);
        return;
    }

    // Left 3D Assembly Viewport
    ImGui::SetNextWindowPos(ImVec2(0, topH));
    ImGui::SetNextWindowSize(ImVec2(viewW, mainH));
    std::string vpTitle = std::string(tr("3D Assembly")) + "###FabViewport";
    ImGui::Begin(vpTitle.c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);
    renderViewportPanel();
    ImGui::End();

    // Right Simplified Auto-Fabricate Panel
    ImGui::SetNextWindowPos(ImVec2(viewW, topH));
    ImGui::SetNextWindowSize(ImVec2(rightW, mainH));
    std::string fabTitle = std::string(tr("Auto-Fabricate")) + "###FabPanel";
    ImGui::Begin(fabTitle.c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);

    const bool exporting = ioBusy_.load();
    int n2D = 0, n25D = 0, n3D = 0, nTube = 0, nSkip = 0;
    for (const auto& b : session_.manifest.bodies) {
        if (!b.fabInclude || b.fabKind == FabricationKind::TubeSkip) { nSkip++; continue; }
        if (b.fabKind == FabricationKind::Board2D) n2D++;
        else if (b.fabKind == FabricationKind::Board25D) n25D++;
        else if (b.fabKind == FabricationKind::TubePdf) nTube++;
        else n3D++;
    }

    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "2D: %d", n2D);
    ImGui::SameLine(0.0f, 8.0f * fs);
    ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.35f, 1.0f), "2.5D: %d", n25D);
    ImGui::SameLine(0.0f, 8.0f * fs);
    ImGui::TextColored(ImVec4(0.55f, 0.92f, 0.55f, 1.0f), "3D: %d", n3D);
    ImGui::SameLine(0.0f, 8.0f * fs);
    ImGui::TextColored(ImVec4(0.60f, 0.84f, 1.0f, 1.0f), "%s: %d", tr("Tube"), nTube);
    ImGui::SameLine(0.0f, 8.0f * fs);
    ImGui::TextDisabled("%s: %d", tr("Skip"), nSkip);
    ImGui::SameLine(0.0f, 10.0f * fs);
    ImGui::BeginDisabled(exporting);
    if (ImGui::SmallButton((std::string(tr("Reset")) + "##fabReset").c_str())) {
        for (size_t i = 0; i < session_.manifest.bodies.size() && i < session_.shapes.size(); ++i) {
            BodyClassifier::classifyFabricationKind(session_.shapes[i], session_.manifest.bodies[i]);
        }
    }
    ImGui::EndDisabled();
    ImGui::Separator();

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
        if (ImGui::Combo("##fabFileFilter", &sourceFileFilterIdx_, filterPtrs.data(), static_cast<int>(filterPtrs.size()))) {
            selectPartFilter(sourceFileFilterIdx_, true);
        }
        if (sourceFileFilterIdx_ > 0) {
            activeSourceFilter = session_.manifest.sourceFilePaths[static_cast<size_t>(sourceFileFilterIdx_ - 1)];
        }
    }

    const char* fabTypeNames[] = {"2D", "2.5D", "3D", tr("Tube (PDF)"), tr("Skip")};
    const float footerReserve = (isMultiFile ? 98.0f : 78.0f) * fs + (hasLastFabExport_ ? 26.0f * fs : 0.0f) + (!lastFabError_.empty() ? 24.0f * fs : 0.0f);
    const float tableH = std::max(140.0f * fs, ImGui::GetContentRegionAvail().y - footerReserve);
    if (ImGui::BeginTable("FabBodiesTable", 4,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable |
                              ImGuiTableFlags_NoSavedSettings,
                          ImVec2(0.0f, tableH))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn(tr("Inc"), ImGuiTableColumnFlags_WidthFixed, 38.0f * fs);
        ImGui::TableSetupColumn(tr("Body"), ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn(tr("Type"), ImGuiTableColumnFlags_WidthFixed, 102.0f * fs);
        ImGui::TableSetupColumn(tr("Output"), ImGuiTableColumnFlags_WidthFixed, 82.0f * fs);
        ImGui::TableHeadersRow();

        for (auto& b : session_.manifest.bodies) {
            if (!activeSourceFilter.empty() && b.sourceFilePath != activeSourceFilter) continue;
            ImGui::TableNextRow();
            ImGui::PushID(5000 + b.id);
            bool isSel = (b.id == selectedBodyId_);

            ImGui::TableSetColumnIndex(0);
            ImGui::BeginDisabled(exporting || b.fabKind == FabricationKind::TubeSkip);
            ImGui::Checkbox("##inc", &b.fabInclude);
            ImGui::EndDisabled();

            ImGui::TableSetColumnIndex(1);
            char lbl[384];
            if (isMultiFile && !b.sourcePartName.empty()) {
                std::snprintf(lbl, sizeof(lbl), "#%d [%s] %s", b.id, b.sourcePartName.c_str(), b.name.c_str());
            } else {
                std::snprintf(lbl, sizeof(lbl), "#%d %s", b.id, b.name.c_str());
            }
            if (!b.visible) ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            if (ImGui::Selectable(lbl, isSel)) selectedBodyId_ = b.id;
            if (!b.visible) ImGui::PopStyleColor();
            if (ImGui::IsItemHovered()) {
                std::string tip = (isMultiFile && !b.sourcePartName.empty())
                                      ? ("File: " + b.sourcePartName + "\n" + b.fabReason)
                                      : b.fabReason;
                ui::showRichTooltip(b.name.c_str(), nullptr, tip.c_str());
            }
            if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) {
                selectedBodyId_ = b.id;
                contextMenuBodyId_ = b.id;
                openBodyContextPopup_ = true;
            }

            ImGui::TableSetColumnIndex(2);
            int kIdx = static_cast<int>(b.fabKind);
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::BeginDisabled(exporting);
            if (ImGui::Combo("##fk", &kIdx, fabTypeNames, 5)) {
                b.fabKind = static_cast<FabricationKind>(std::clamp(kIdx, 0, 4));
                b.fabInclude = (b.fabKind != FabricationKind::TubeSkip);
            }
            ImGui::EndDisabled();

            ImGui::TableSetColumnIndex(3);
            if (!b.fabInclude || b.fabKind == FabricationKind::TubeSkip) {
                ImGui::TextDisabled("%s", tr("Skipped"));
            } else if (b.fabKind == FabricationKind::Board2D) {
                ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "STEP+DXF");
            } else if (b.fabKind == FabricationKind::TubePdf) {
                ImGui::TextColored(ImVec4(0.60f, 0.84f, 1.0f, 1.0f), "PDF");
            } else {
                ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.35f, 1.0f), "STEP+STL");
            }

            ImGui::PopID();
        }
        ImGui::EndTable();
    }

    ImGui::Separator();
    const bool hasAnyFab = (n2D + n25D + n3D + nTube) > 0;
    std::filesystem::path defaultExportRoot = SessionManager::getExportRootForSource(session_.manifest.sourceFilePath);
    if (isMultiFile) {
        ImGui::TextDisabled("Output: MechKit_Export\\<part_name>\\{2D, 2.5D, 3D, Tube}");
    }

    ImGui::BeginDisabled(!hasAnyFab || boardOptView_.isRunning() || exporting);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.56f, 0.28f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.68f, 0.36f, 1.0f));
    if (ImGui::Button((std::string(tr("Export MechKit_Export/")) + "###fabExpBtn").c_str(), ImVec2(170.0f * fs, 32.0f * fs))) {
        hasLastFabExport_ = false;
        lastFabError_.clear();
        auto conflicts = CadExporter::findExistingFabricationExports(session_, defaultExportRoot);
        if (!conflicts.empty()) {
            pendingFabTargetDir_ = defaultExportRoot;
            pendingFabConflicts_ = std::move(conflicts);
            openFabOverwriteModal_ = true;
        } else {
            activeFabOutputDir_ = defaultExportRoot;
            activeFabSkipExisting_ = false;
            startFabricateExportAction();
        }
    }
    ImGui::PopStyleColor(2);
    ImGui::EndDisabled();

    bool selIsTube = false;
    for (const auto& b : session_.manifest.bodies) {
        if (b.id == selectedBodyId_) {
            selIsTube = (b.verifiedCategory == BodyCategory::Tube || b.fabKind == FabricationKind::TubePdf);
            break;
        }
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!selIsTube || exporting);
    if (ImGui::Button((std::string(tr("Tube PDF...")) + "###fabTubePdfBtn").c_str(), ImVec2(104.0f * fs, 32.0f * fs))) {
        exportSingleTubePdfAction(selectedBodyId_);
    }
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        ui::showRichTooltip(tr("Export Selected Tube PDF"), nullptr,
                            tr("Export a standalone A4 engineering drawing PDF (with X<#>_<part> box) for the selected Tube."));
    }
    ImGui::EndDisabled();

    ImGui::SameLine();
    ImGui::BeginDisabled(exporting);
    if (ImGui::Button((std::string(tr("STL Settings...")) + "###fabStlBtn").c_str(), ImVec2(114.0f * fs, 32.0f * fs))) {
        openStlSettingsModal_ = true;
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
        ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "%s", curMsg.c_str());
        ImGui::ProgressBar(curProg, ImVec2(-1.0f, 14.0f * fs));
    } else if (!lastFabError_.empty()) {
        ImGui::TextColored(ImVec4(1.0f, 0.42f, 0.38f, 1.0f), "Error: %s", lastFabError_.c_str());
    } else if (hasLastFabExport_) {
        if (lastFabExport_.exportedFiles.empty() && lastFabExport_.skippedExistingParts > 0) {
            ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f),
                               "Skipped %d existing part(s)",
                               lastFabExport_.skippedExistingParts);
        } else {
            ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f),
                               "Saved %zu files (%llu STL tris)",
                               lastFabExport_.exportedFiles.size(),
                               static_cast<unsigned long long>(lastFabExport_.totalStlTriangles));
        }
        ImGui::SameLine();
        if (ImGui::SmallButton((std::string(tr("Open Folder")) + "##fabOpenDir").c_str())) {
            ui::openFolderInExplorer(lastFabExport_.outputRootDir);
        }
    }

    ImGui::End();
}

} // namespace bto
