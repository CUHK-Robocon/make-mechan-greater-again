#pragma once

#include <filesystem>
#include <vector>

namespace bto::ui {

std::filesystem::path browseOpenFile(const wchar_t* filter, const wchar_t* title);
std::vector<std::filesystem::path> browseOpenFiles(const wchar_t* filter, const wchar_t* title);
std::filesystem::path browseSaveFile(const wchar_t* filter,
                                     const wchar_t* title,
                                     const wchar_t* defaultExt,
                                     const std::filesystem::path& initialPath = {});
void openFolderInExplorer(const std::filesystem::path& dir);

} // namespace bto::ui
