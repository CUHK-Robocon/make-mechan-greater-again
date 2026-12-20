#pragma once

#include "core/Types.hpp"
#include <TopoDS_Shape.hxx>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace bto {

struct LoadedSession {
    SessionManifest manifest;
    std::vector<TopoDS_Shape> shapes;
    std::vector<BodyMesh> meshes;
};

using ProgressCallback = std::function<void(const std::string& status, float progress01)>;

class CadImporter {
public:
    // Step 1 + Step 2 staging:
    // Imports a .SLDPRT (via SolidWorks COM) or .STEP file, splits all solid bodies into
    // temp sessionDir/bodies/*.step preserving exact 3D coordinates, classifies them,
    // detects board contacts, tessellates preview meshes, and saves manifest.json.
    static bool importSourceFile(const std::filesystem::path& sourceFile,
                                 LoadedSession& outSession,
                                 std::string& errorOut,
                                 const ProgressCallback& progress = nullptr);

    static bool importSourceFiles(const std::vector<std::filesystem::path>& sourceFiles,
                                  LoadedSession& outSession,
                                  std::string& errorOut,
                                  const ProgressCallback& progress = nullptr,
                                  bool bypassSwCache = false);

    // Merges newly imported session into an existing session without losing previous files/edits.
    // Any files listed in replaceSourcePaths have their old bodies/entries replaced cleanly.
    static void mergeImportedSession(LoadedSession& base,
                                     LoadedSession&& incoming,
                                     const std::vector<std::string>& replaceSourcePaths = {});

    // Removes one imported source file and all of its bodies/shapes/meshes from the session.
    static void removeSourceFileFromSession(LoadedSession& session,
                                            const std::string& sourceFilePath);

    // Reloads an existing Step 2 temp session (folder or manifest.json)
    static bool loadExistingSession(const std::filesystem::path& sessionOrManifestPath,
                                    LoadedSession& outSession,
                                    std::string& errorOut,
                                    const ProgressCallback& progress = nullptr);

    // Recomputes board geometry & contacts after user changes body categories in Step 2
    static void refreshAfterCategoryEdit(LoadedSession& session);

    // Lazily writes per-body STEP files into sessionDir/bodies/ if not already staged on disk
    static void ensurePerBodyStepsStaged(const LoadedSession& session);
};

} // namespace bto
