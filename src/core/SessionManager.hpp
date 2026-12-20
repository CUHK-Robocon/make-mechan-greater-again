#pragma once

#include "core/Types.hpp"
#include <filesystem>
#include <string>

namespace bto {

class SessionManager {
public:
    // Creates a new temp staging directory for a source CAD file
    static std::filesystem::path createTempSessionDir(const std::filesystem::path& sourceFile);

    // Saves manifest.json into manifest.sessionDir
    static bool saveManifest(const SessionManifest& manifest, std::string& errorOut);

    // Loads manifest.json from either a session directory or directly from a manifest.json path
    static bool loadManifest(const std::filesystem::path& path,
                             SessionManifest& manifestOut,
                             std::string& errorOut);

    // Exports category-grouped copies / symlinks inside sessionDir/by_category/ for quick inspection
    static bool syncCategoryFolders(const SessionManifest& manifest, std::string& errorOut);

    // Unified single root export folder next to the source CAD file(s): <source_dir>/MechKit_Export
    static std::filesystem::path getExportRootForSource(const std::filesystem::path& sourceFile);

    // Computes per-part subfolder inside MechKit_Export/<part_name>/
    static std::filesystem::path getOutputDirForSource(const std::filesystem::path& sourceFile);

    static std::string makeSafeFilename(const std::string& raw);
    static std::string currentIsoTimestamp();
};

} // namespace bto
