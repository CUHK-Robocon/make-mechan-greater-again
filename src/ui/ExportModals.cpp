#include "ui/AppWindow.hpp"
#include "ui/PlatformDialogs.hpp"

#include "cad/CadExporter.hpp"
#include "core/I18n.hpp"
#include "core/SessionManager.hpp"
#include "core/Utf8.hpp"

#include <imgui.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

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

} // namespace

void AppWindow::renderUiScalePopup() {
    ImGui::SetNextWindowSizeConstraints(ImVec2(320.0f * uiScale_, 0.0f), ImVec2(560.0f * uiScale_, 520.0f * uiScale_));
    if (!ImGui::BeginPopup("##UiScalePopup")) return;

    bool changed = false;
    ImGui::TextUnformatted(tr("Display: Font & Relative UI Size"));
    ImGui::Separator();

    ImGui::SetNextItemWidth(190.0f * uiScale_);
    if (ImGui::BeginCombo(tr("Language"), i18n::languageDisplayName(uiLang_))) {
        for (int li = 0; li < 4; ++li) {
            auto candidate = static_cast<UiLanguage>(li);
            bool sel = (uiLang_ == candidate);
            if (ImGui::Selectable(i18n::languageDisplayName(candidate), sel)) {
                setUiLanguage(candidate);
            }
            if (sel) ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }

    const char* fontNames[] = {"Segoe UI (Default)", "Arial", "Calibri", "Consolas", "ImGui Bitmap"};
    ImGui::SetNextItemWidth(190.0f * uiScale_);
    if (ImGui::Combo((std::string(tr("Font")) + "##uiFont").c_str(), &fontChoice_, fontNames, 5)) {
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
    ImGui::TextUnformatted(tr("Font Size"));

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
    ImGui::TextUnformatted(tr("UI Scale"));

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
    if (ImGui::SmallButton((std::string(tr("Reset Default")) + "##uiReset").c_str())) {
        uiScale_ = 1.0f;
        baseFontPx_ = 16.0f;
        fontChoice_ = 0;
        changed = true;
    }

    ImGui::TextDisabled("Shortcuts: Ctrl + / Ctrl - (UI Scale) | Ctrl + 0 (Reset)");
    ImGui::Separator();
    if (ImGui::SmallButton((std::string(tr("STL Export Settings...")) + "##uiStlBtn").c_str())) {
        openStlSettingsModal_ = true;
        ImGui::CloseCurrentPopup();
    }
    if (changed) {
        uiStyleDirty_ = true;
        saveUiPrefs();
    }
    ImGui::EndPopup();
}

void AppWindow::renderStlSettingsControls(float fs, bool& changedOut) {
    ImGui::TextColored(ImVec4(0.45f, 0.80f, 1.0f, 1.0f), "%s", tr("Output Format & Units"));
    int fmtIdx = exportStlOpts_.binaryFormat ? 0 : 1;
    if (ImGui::RadioButton((std::string(tr("Binary (Compact, Recommended)")) + "##stlfmt").c_str(), &fmtIdx, 0)) {
        exportStlOpts_.binaryFormat = true;
        changedOut = true;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton((std::string(tr("ASCII (Plain Text)")) + "##stlfmt").c_str(), &fmtIdx, 1)) {
        exportStlOpts_.binaryFormat = false;
        changedOut = true;
    }

    const char* unitNames[] = {"Millimeters (mm)", "Centimeters (cm)", "Meters (m)", "Inches (in)"};
    int unitIdx = static_cast<int>(exportStlOpts_.unit);
    ImGui::SetNextItemWidth(175.0f * fs);
    if (ImGui::Combo("Unit##stlUnit", &unitIdx, unitNames, 4)) {
        exportStlOpts_.unit = static_cast<StlUnit>(std::clamp(unitIdx, 0, 3));
        changedOut = true;
    }

    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.45f, 0.80f, 1.0f, 1.0f), "%s", tr("Resolution (Facet Deviation & Angle)"));
    int resIdx = static_cast<int>(exportStlOpts_.preset);
    if (ImGui::RadioButton((std::string(tr("Coarse")) + "##stlres").c_str(), &resIdx, 0)) {
        exportStlOpts_.preset = StlResolutionPreset::Coarse;
        exportStlOpts_.deviationMm = 0.15;
        exportStlOpts_.angleDeg = 30.0;
        changedOut = true;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton((std::string(tr("Fine")) + "##stlres").c_str(), &resIdx, 1)) {
        exportStlOpts_.preset = StlResolutionPreset::Fine;
        exportStlOpts_.deviationMm = 0.025;
        exportStlOpts_.angleDeg = 10.0;
        changedOut = true;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton((std::string(tr("Custom")) + "##stlres").c_str(), &resIdx, 2)) {
        exportStlOpts_.preset = StlResolutionPreset::Custom;
        changedOut = true;
    }

    // Deviation Tolerance (mm) - Logarithmic slider + exact input box
    float devF = static_cast<float>(exportStlOpts_.deviationMm);
    ImGui::SetNextItemWidth(175.0f * fs);
    if (ImGui::SliderFloat("##stlDevSlider", &devF, 0.001f, 0.500f, "%.4f mm", ImGuiSliderFlags_Logarithmic)) {
        exportStlOpts_.deviationMm = std::clamp(static_cast<double>(devF), 0.001, 2.0);
        exportStlOpts_.preset = StlResolutionPreset::Custom;
        changedOut = true;
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(120.0f * fs);
    double devD = exportStlOpts_.deviationMm;
    if (ImGui::InputDouble("Deviation (mm)##stlDevIn", &devD, 0.005, 0.025, "%.5f")) {
        exportStlOpts_.deviationMm = std::clamp(devD, 0.001, 2.0);
        exportStlOpts_.preset = StlResolutionPreset::Custom;
        changedOut = true;
    }

    // Angle Tolerance (deg)
    float angF = static_cast<float>(exportStlOpts_.angleDeg);
    ImGui::SetNextItemWidth(175.0f * fs);
    if (ImGui::SliderFloat("##stlAngSlider", &angF, 0.5f, 35.0f, "%.1f deg")) {
        exportStlOpts_.angleDeg = std::clamp(static_cast<double>(angF), 0.5, 45.0);
        exportStlOpts_.preset = StlResolutionPreset::Custom;
        changedOut = true;
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(120.0f * fs);
    double angD = exportStlOpts_.angleDeg;
    if (ImGui::InputDouble("Angle (deg)##stlAngIn", &angD, 1.0, 5.0, "%.2f")) {
        exportStlOpts_.angleDeg = std::clamp(angD, 0.5, 45.0);
        exportStlOpts_.preset = StlResolutionPreset::Custom;
        changedOut = true;
    }

    ImGui::Spacing();
    if (ImGui::Checkbox("Do not translate STL output data to positive space", &exportStlOpts_.keepOriginalCoordinates)) {
        changedOut = true;
    }
    if (ImGui::Checkbox("Also export full updated assembly as a single STL file", &exportStlOpts_.exportAssemblyStl)) {
        changedOut = true;
    }

    if (ImGui::SmallButton((std::string(tr("Reset STL Defaults")) + "##stlReset").c_str())) {
        exportStlOpts_ = StlExportOptions{};
        changedOut = true;
    }
}

void AppWindow::renderStlSettingsModal() {
    const std::string modalTitle = std::string(tr("STL Export Settings...")) + "###StlSettingsModal";
    if (openStlSettingsModal_) {
        ImGui::OpenPopup(modalTitle.c_str());
        openStlSettingsModal_ = false;
    }
    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    ImVec2 center = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal(modalTitle.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        bool changed = false;
        ImGui::TextDisabled("Configure STL mesh resolution & export options (saved automatically).");
        ImGui::Separator();
        renderStlSettingsControls(fs, changed);
        if (changed) saveUiPrefs();

        ImGui::Separator();
        if (ImGui::Button((std::string(tr("Done")) + "##stlDone").c_str(), ImVec2(110.0f * fs, 30.0f * fs))) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
}

void AppWindow::renderAboutUpdatePopup() {
    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    ImGui::SetNextWindowSizeConstraints(ImVec2(430.0f * fs, 0.0f), ImVec2(640.0f * fs, 560.0f * fs));
    if (!ImGui::BeginPopup("##AboutUpdatePopup")) return;

    ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "MechKit v%s — CAD Automation & Fabrication Suite", MECHKIT_VERSION_STR);
    if (swYear_ >= 2000) {
        ImGui::Text("SolidWorks COM Detected: SolidWorks %d", swYear_);
    } else if (swAvailable_) {
        ImGui::TextUnformatted("SolidWorks COM Detected: Ready");
    } else {
        ImGui::TextDisabled("SolidWorks COM: Not detected (.STEP standalone mode active)");
    }
    ImGui::TextDisabled("User UI preferences are stored in %%LOCALAPPDATA%%\\MechKit\\ui_prefs.json (kept across upgrades).");
    ImGui::Separator();

    ImGui::TextUnformatted("What's New in v" MECHKIT_VERSION_STR ":");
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
    if (ImGui::SmallButton((std::string(tr("Browse...")) + "##updBrowse").c_str())) {
        auto p = ui::browseOpenFile(L"Update Manifest (latest.json)\0latest.json\0JSON (*.json)\0*.json\0",
                                    L"Select MechKit latest.json");
        if (!p.empty()) {
            std::snprintf(updateManifestBuf_, sizeof(updateManifestBuf_), "%s", pathToUtf8(p).c_str());
            saveUiPrefs();
        }
    }

    if (ImGui::Button((std::string(tr("Check for Update")) + "##updCheck").c_str())) {
        updateAvailable_ = false;
        updateInstallerDir_.clear();
        std::filesystem::path p = utf8ToPath(updateManifestBuf_);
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
                } else if (isNewerVersion(ver, MECHKIT_VERSION_STR)) {
                    updateAvailable_ = true;
                    updateInstallerDir_ = p.parent_path();
                    updateCheckMsg_ = "New version available: v" + ver +
                                      (notes.empty() ? "" : (" (" + notes + ")"));
                } else {
                    updateCheckMsg_ = "Up to date! Installed v" + std::string(MECHKIT_VERSION_STR) +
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
            ui::openFolderInExplorer(updateInstallerDir_);
        }
        ImGui::PopStyleColor();
    }
    if (!updateCheckMsg_.empty()) {
        ImGui::TextColored(updateAvailable_ ? ImVec4(0.35f, 0.92f, 0.48f, 1.0f) : ImVec4(0.80f, 0.86f, 0.94f, 1.0f),
                           "%s", updateCheckMsg_.c_str());
    }

    ImGui::Spacing();
    if (ImGui::Button((std::string(tr("Close")) + "##about").c_str())) {
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

void AppWindow::renderOverwriteModals() {
    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);

    if (openExportOverwriteModal_) {
        ImGui::OpenPopup("Update Existing .SLDPRT?##ExportOverwritePopup");
        openExportOverwriteModal_ = false;
    }
    ImVec2 ovCenter = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(ovCenter, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSizeConstraints(ImVec2(420.0f * fs, 0.0f), ImVec2(580.0f * fs, 420.0f * fs));
    if (ImGui::BeginPopupModal("Update Existing .SLDPRT?##ExportOverwritePopup", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextColored(ImVec4(1.0f, 0.80f, 0.30f, 1.0f), "%s", tr("Existing optimized .SLDPRT file(s) found in:"));
        ImGui::TextWrapped("%s", pathToUtf8(pendingExportTargetDir_).c_str());
        ImGui::Spacing();
        for (const auto& name : pendingExportConflicts_) {
            ImGui::BulletText("%s\\%s_optimized.SLDPRT", name.c_str(), name.c_str());
        }
        ImGui::Spacing();
        ImGui::TextDisabled("Other parts and 2D/2.5D/3D/Tube folders inside MechKit_Export will not be touched.");
        ImGui::Separator();

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.36f, 0.14f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.88f, 0.44f, 0.18f, 1.0f));
        if (ImGui::Button((std::string(tr("Update Existing")) + "##expUpd").c_str(), ImVec2(145.0f * fs, 30.0f * fs))) {
            activeExportOutputDir_ = pendingExportTargetDir_;
            activeExportCleanExisting_ = true;
            activeExportSkipExisting_ = false;
            ImGui::CloseCurrentPopup();
            startExportAction();
        }
        ImGui::PopStyleColor(2);
        ImGui::SameLine();

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.50f, 0.72f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.60f, 0.85f, 1.0f));
        if (ImGui::Button((std::string(tr("Skip Existing")) + "##expSkip").c_str(), ImVec2(130.0f * fs, 30.0f * fs))) {
            activeExportOutputDir_ = pendingExportTargetDir_;
            activeExportCleanExisting_ = true;
            activeExportSkipExisting_ = true;
            ImGui::CloseCurrentPopup();
            startExportAction();
        }
        ImGui::PopStyleColor(2);
        ImGui::SameLine();

        if (ImGui::Button((std::string(tr("Cancel")) + "##expCancel").c_str(), ImVec2(85.0f * fs, 30.0f * fs))) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    if (openFabOverwriteModal_) {
        ImGui::OpenPopup("Update Existing Fabrication Files?##FabOverwritePopup");
        openFabOverwriteModal_ = false;
    }
    ImVec2 fabCenter = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(fabCenter, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSizeConstraints(ImVec2(440.0f * fs, 0.0f), ImVec2(600.0f * fs, 440.0f * fs));
    if (ImGui::BeginPopupModal("Update Existing Fabrication Files?##FabOverwritePopup", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextColored(ImVec4(1.0f, 0.80f, 0.30f, 1.0f), "%s", tr("Fabrication files already exist for part(s) in:"));
        ImGui::TextWrapped("%s", pathToUtf8(pendingFabTargetDir_).c_str());
        ImGui::Spacing();
        for (const auto& name : pendingFabConflicts_) {
            ImGui::BulletText("%s\\{2D, 2.5D, 3D, Tube}", name.c_str());
        }
        ImGui::Spacing();
        ImGui::TextDisabled("Only the listed part(s)' 2D/2.5D/3D/Tube folders will be refreshed.\nOther parts and .SLDPRT files remain untouched.");
        ImGui::Separator();

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.36f, 0.14f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.88f, 0.44f, 0.18f, 1.0f));
        if (ImGui::Button((std::string(tr("Update Existing")) + "##fabUpd").c_str(), ImVec2(145.0f * fs, 30.0f * fs))) {
            activeFabOutputDir_ = pendingFabTargetDir_;
            activeFabSkipExisting_ = false;
            ImGui::CloseCurrentPopup();
            startFabricateExportAction();
        }
        ImGui::PopStyleColor(2);
        ImGui::SameLine();

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.50f, 0.72f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.60f, 0.85f, 1.0f));
        if (ImGui::Button((std::string(tr("Skip Existing")) + "##fabSkip").c_str(), ImVec2(130.0f * fs, 30.0f * fs))) {
            activeFabOutputDir_ = pendingFabTargetDir_;
            activeFabSkipExisting_ = true;
            ImGui::CloseCurrentPopup();
            startFabricateExportAction();
        }
        ImGui::PopStyleColor(2);
        ImGui::SameLine();

        if (ImGui::Button((std::string(tr("Cancel")) + "##fabCancel").c_str(), ImVec2(85.0f * fs, 30.0f * fs))) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    if (openImportOverwriteModal_) {
        ImGui::OpenPopup("Overwrite Existing Imported File(s)?##ImportOverwritePopup");
        openImportOverwriteModal_ = false;
    }
    ImVec2 impCenter = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(impCenter, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSizeConstraints(ImVec2(440.0f * fs, 0.0f), ImVec2(620.0f * fs, 460.0f * fs));
    if (ImGui::BeginPopupModal("Overwrite Existing Imported File(s)?##ImportOverwritePopup", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextColored(ImVec4(1.0f, 0.80f, 0.30f, 1.0f), "%s", tr("The following file(s) are already imported:"));
        ImGui::Spacing();
        for (const auto& dup : pendingImportDuplicateFiles_) {
            ImGui::BulletText("%s", pathToUtf8(dup.filename()).c_str());
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", pathToUtf8(dup).c_str());
            }
        }
        if (!pendingImportNewFiles_.empty()) {
            ImGui::Spacing();
            ImGui::TextDisabled("%zu additional new file(s) will also be imported.", pendingImportNewFiles_.size());
        }
        ImGui::Spacing();
        ImGui::TextDisabled("%s", tr("Overwrite reloads the listed file(s) from disk and replaces their bodies.\nOther imported files remain unchanged."));
        ImGui::Separator();

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.36f, 0.14f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.88f, 0.44f, 0.18f, 1.0f));
        if (ImGui::Button((std::string(tr("Overwrite")) + "##impOv").c_str(), ImVec2(120.0f * fs, 30.0f * fs))) {
            std::vector<std::filesystem::path> allToLoad = pendingImportDuplicateFiles_;
            allToLoad.insert(allToLoad.end(), pendingImportNewFiles_.begin(), pendingImportNewFiles_.end());
            std::vector<std::string> replaceList;
            replaceList.reserve(pendingImportDuplicateFiles_.size());
            for (const auto& d : pendingImportDuplicateFiles_) {
                replaceList.push_back(pathToUtf8(d));
            }
            pendingImportDuplicateFiles_.clear();
            pendingImportNewFiles_.clear();
            ImGui::CloseCurrentPopup();
            startImportFilesTask(allToLoad, true, replaceList, true);
        }
        ImGui::PopStyleColor(2);
        ImGui::SameLine();

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.50f, 0.72f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.60f, 0.85f, 1.0f));
        if (ImGui::Button((std::string(tr("Skip Duplicates")) + "##impSkip").c_str(), ImVec2(140.0f * fs, 30.0f * fs))) {
            auto newOnly = std::move(pendingImportNewFiles_);
            pendingImportDuplicateFiles_.clear();
            pendingImportNewFiles_.clear();
            ImGui::CloseCurrentPopup();
            if (!newOnly.empty()) {
                startImportFilesTask(newOnly, true, {}, false);
            } else {
                statusMsg_ = "Import cancelled: selected file(s) already imported.";
                lastStatusIsError_ = false;
            }
        }
        ImGui::PopStyleColor(2);
        ImGui::SameLine();

        if (ImGui::Button((std::string(tr("Cancel")) + "##impCancel").c_str(), ImVec2(85.0f * fs, 30.0f * fs))) {
            pendingImportDuplicateFiles_.clear();
            pendingImportNewFiles_.clear();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
}

void AppWindow::renderExportModal() {
    const std::string modalTitle = std::string(tr("Export")) + "###UnifiedExportModal";
    if (openExportModal_) {
        ImGui::OpenPopup(modalTitle.c_str());
        openExportModal_ = false;
    }

    const float fs = std::max(uiScale_, ImGui::GetFontSize() / 16.0f);
    ImVec2 center = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSizeConstraints(ImVec2(450.0f * fs, 0.0f), ImVec2(580.0f * fs, 520.0f * fs));

    if (!ImGui::BeginPopupModal(modalTitle.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        return;
    }

    if (!hasSession_) {
        ImGui::TextDisabled("Import a CAD file first.");
        if (ImGui::Button((std::string(tr("Close")) + "##expEmptyClose").c_str(), ImVec2(90.0f * fs, 0))) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
        return;
    }

    const bool busy = ioBusy_.load() || boardOptView_.isRunning();
    const int optCount = countOptimizedBoards();
    int n2D = 0, n25D = 0, n3D = 0, nTube = 0;
    for (const auto& b : session_.manifest.bodies) {
        if (!b.fabInclude || b.fabKind == FabricationKind::TubeSkip) continue;
        if (b.fabKind == FabricationKind::Board2D) n2D++;
        else if (b.fabKind == FabricationKind::Board25D) n25D++;
        else if (b.fabKind == FabricationKind::TubePdf) nTube++;
        else n3D++;
    }

    std::filesystem::path exportRoot = SessionManager::getExportRootForSource(utf8ToPath(session_.manifest.sourceFilePath));

    if (ImGui::BeginTabBar("##ExportModeTabs")) {
        ImGuiTabItemFlags fSld = (exportModalSelectTab_ == 0) ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
        ImGuiTabItemFlags fFab = (exportModalSelectTab_ == 1) ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;

        if (ImGui::BeginTabItem((std::string(tr("Optimized .SLDPRT")) + "###expTabSld").c_str(), nullptr, fSld)) {
            if (exportModalSelectTab_ == 0) exportModalSelectTab_ = -1;
            const bool isMultiFile = (session_.manifest.sourceFilePaths.size() > 1);
            std::filesystem::path srcPath = utf8ToPath(session_.manifest.sourceFilePath);
            std::string partStem = SessionManager::makeSafeFilename(pathToUtf8(srcPath.stem()));
            if (partStem.empty()) partStem = "part";

            ImGui::Text("Optimized Boards: %d", optCount);
            if (isMultiFile) {
                ImGui::TextDisabled("Folder: %s\\<part>\\<part>_optimized.SLDPRT", pathToUtf8(exportRoot).c_str());
            } else {
                ImGui::TextDisabled("Folder: %s\\%s\\%s_optimized.SLDPRT",
                                    pathToUtf8(exportRoot).c_str(), partStem.c_str(), partStem.c_str());
            }
            const char* verModes[] = {
                "Current SolidWorks",
                "1 Year Older (SW 2024+)",
                "2 Years Older (SW 2024+)"
            };
            ImGui::BeginDisabled(ioBusy_.load());
            ImGui::SetNextItemWidth(250.0f * fs);
            ImGui::Combo((std::string(tr("SW Version")) + "##expSwVer").c_str(), &exportSwVerMode_, verModes, 3);
            ImGui::EndDisabled();

            ImGui::Spacing();
            ImGui::BeginDisabled(optCount == 0 || busy);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.56f, 0.28f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.68f, 0.36f, 1.0f));
            if (ImGui::Button((std::string(tr("Export .SLDPRT")) + "###expSldBtn").c_str(), ImVec2(170.0f * fs, 32.0f * fs))) {
                hasLastExport_ = false;
                lastExportError_.clear();
                auto conflicts = CadExporter::findExistingSldprtExports(session_, exportRoot);
                if (!conflicts.empty()) {
                    pendingExportTargetDir_ = exportRoot;
                    pendingExportConflicts_ = std::move(conflicts);
                    openExportOverwriteModal_ = true;
                } else {
                    activeExportOutputDir_ = exportRoot;
                    activeExportCleanExisting_ = true;
                    activeExportSkipExisting_ = false;
                    startExportAction();
                }
            }
            ImGui::PopStyleColor(2);
            ImGui::EndDisabled();

            if (!lastExportError_.empty()) {
                ImGui::TextColored(ImVec4(1.0f, 0.42f, 0.38f, 1.0f), "Error: %s", lastExportError_.c_str());
            }
            if (hasLastExport_) {
                double savedG = lastExport_.totalOriginalMassGrams - lastExport_.totalOptimizedMassGrams;
                double savedPct = (lastExport_.totalOriginalMassGrams > 1e-6)
                                      ? (100.0 * savedG / lastExport_.totalOriginalMassGrams)
                                      : 0.0;
                ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f),
                                   "%s", lastExport_.sldprtNote.c_str());
                ImGui::TextDisabled("Mass: %.1fg -> %.1fg (-%.1f%%)",
                                    lastExport_.totalOriginalMassGrams, lastExport_.totalOptimizedMassGrams, savedPct);
                if (ImGui::SmallButton((std::string(tr("Open Folder")) + "##exp").c_str())) ui::openFolderInExplorer(lastExport_.outputRootDir);
                ImGui::SameLine();
                if (ImGui::SmallButton((std::string(tr("Report")) + "##exp").c_str())) ui::openFolderInExplorer(lastExport_.reportHtmlPath);
            }
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("MechKit_Export/ (STEP · DXF · STL · PDF)###expTabFab", nullptr, fFab)) {
            if (exportModalSelectTab_ == 1) exportModalSelectTab_ = -1;
            const bool isMultiFile = (session_.manifest.sourceFilePaths.size() > 1);
            std::string partStem = SessionManager::makeSafeFilename(
                pathToUtf8(utf8ToPath(session_.manifest.sourceFilePath).stem()));
            if (partStem.empty()) partStem = "part";

            ImGui::Text("2D: %d   |   2.5D: %d   |   3D: %d   |   %s: %d",
                        n2D, n25D, n3D, tr("Tube (PDF)"), nTube);
            if (isMultiFile) {
                ImGui::TextDisabled("Folder: %s\\<part_name>\\{2D, 2.5D, 3D, Tube}", pathToUtf8(exportRoot).c_str());
            } else {
                ImGui::TextDisabled("Folder: %s\\%s\\{2D, 2.5D, 3D, Tube}", pathToUtf8(exportRoot).c_str(), partStem.c_str());
            }

            ImGui::Spacing();
            ImGui::BeginDisabled((n2D + n25D + n3D + nTube) == 0 || busy);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.56f, 0.28f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.68f, 0.36f, 1.0f));
            if (ImGui::Button((std::string(tr("Export MechKit_Export/")) + "###expFabBtn").c_str(), ImVec2(185.0f * fs, 32.0f * fs))) {
                hasLastFabExport_ = false;
                lastFabError_.clear();
                auto conflicts = CadExporter::findExistingFabricationExports(session_, exportRoot);
                if (!conflicts.empty()) {
                    pendingFabTargetDir_ = exportRoot;
                    pendingFabConflicts_ = std::move(conflicts);
                    openFabOverwriteModal_ = true;
                } else {
                    activeFabOutputDir_ = exportRoot;
                    activeFabSkipExisting_ = false;
                    startFabricateExportAction();
                }
            }
            ImGui::PopStyleColor(2);
            ImGui::EndDisabled();

            ImGui::SameLine();
            ImGui::BeginDisabled(ioBusy_.load());
            if (ImGui::Button((std::string(tr("STL Settings...")) + "###expStlBtn").c_str(), ImVec2(130.0f * fs, 32.0f * fs))) {
                openStlSettingsModal_ = true;
            }
            ImGui::EndDisabled();

            if (!lastFabError_.empty()) {
                ImGui::TextColored(ImVec4(1.0f, 0.42f, 0.38f, 1.0f), "Error: %s", lastFabError_.c_str());
            }
            if (hasLastFabExport_) {
                if (lastFabExport_.exportedFiles.empty() && lastFabExport_.skippedExistingParts > 0) {
                    ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f),
                                       "Skipped %d existing part(s)",
                                       lastFabExport_.skippedExistingParts);
                } else {
                    ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.48f, 1.0f),
                                       "Saved %zu file(s) to %s",
                                       lastFabExport_.exportedFiles.size(),
                                       pathToUtf8(lastFabExport_.outputRootDir.filename()).c_str());
                }
                if (ImGui::SmallButton((std::string(tr("Open Folder")) + "##fabexp").c_str())) ui::openFolderInExplorer(lastFabExport_.outputRootDir);
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    if (ioBusy_.load()) {
        std::string curMsg;
        float curProg = 0.0f;
        {
            std::lock_guard<std::mutex> lk(ioMutex_);
            curMsg = ioStatus_;
            curProg = ioProgress_;
        }
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "%s", curMsg.c_str());
        ImGui::ProgressBar(curProg, ImVec2(-1.0f, 16.0f * fs));
    }

    ImGui::Separator();
    ImGui::BeginDisabled(ioBusy_.load());
    if (ImGui::Button((std::string(tr("Close")) + "##expModalClose").c_str(), ImVec2(90.0f * fs, 28.0f * fs))) {
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndDisabled();

    ImGui::EndPopup();
}

} // namespace bto
