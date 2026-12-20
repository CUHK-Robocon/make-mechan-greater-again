#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#include <shellapi.h>
#endif

#include "ui/PlatformDialogs.hpp"

#include <string>

namespace bto::ui {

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
#else
    (void)filter;
    (void)title;
#endif
    return {};
}

std::vector<std::filesystem::path> browseOpenFiles(const wchar_t* filter, const wchar_t* title) {
    std::vector<std::filesystem::path> out;
#ifdef _WIN32
    std::vector<wchar_t> buf(65536, L'\0');
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = buf.data();
    ofn.nMaxFile = static_cast<DWORD>(buf.size());
    ofn.lpstrTitle = title;
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR |
                OFN_ALLOWMULTISELECT | OFN_EXPLORER;
    if (GetOpenFileNameW(&ofn)) {
        const wchar_t* p = buf.data();
        std::wstring first(p);
        p += first.size() + 1;
        if (*p == L'\0') {
            if (!first.empty()) out.emplace_back(first);
        } else {
            std::filesystem::path dir(first);
            while (*p != L'\0') {
                std::wstring fname(p);
                out.push_back(dir / fname);
                p += fname.size() + 1;
            }
        }
    }
#else
    (void)filter;
    (void)title;
#endif
    return out;
}

void openFolderInExplorer(const std::filesystem::path& dir) {
#ifdef _WIN32
    ShellExecuteW(nullptr, L"open", dir.wstring().c_str(), nullptr, nullptr, SW_SHOWDEFAULT);
#else
    (void)dir;
#endif
}

std::filesystem::path browseSaveFile(const wchar_t* filter,
                                     const wchar_t* title,
                                     const wchar_t* defaultExt,
                                     const std::filesystem::path& initialPath) {
#ifdef _WIN32
    wchar_t buf[MAX_PATH * 4] = {};
    std::wstring initDir;
    if (!initialPath.empty()) {
        std::wstring fname = initialPath.filename().wstring();
        if (fname.size() < sizeof(buf) / sizeof(wchar_t)) {
            std::copy(fname.begin(), fname.end(), buf);
        }
        std::error_code ec;
        if (initialPath.has_parent_path() && std::filesystem::exists(initialPath.parent_path(), ec)) {
            initDir = initialPath.parent_path().wstring();
        }
    }
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = buf;
    ofn.nMaxFile = static_cast<DWORD>(sizeof(buf) / sizeof(wchar_t));
    ofn.lpstrInitialDir = initDir.empty() ? nullptr : initDir.c_str();
    ofn.lpstrTitle = title;
    ofn.lpstrDefExt = defaultExt;
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (GetSaveFileNameW(&ofn)) {
        return std::filesystem::path(buf);
    }
#else
    (void)filter;
    (void)title;
    (void)defaultExt;
    (void)initialPath;
#endif
    return {};
}

} // namespace bto::ui
