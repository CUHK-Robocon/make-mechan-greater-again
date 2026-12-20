cmake_minimum_required(VERSION 3.22)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/VERSION")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/VERSION")
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" MECHKIT_RAW_VERSION)
    string(STRIP "${MECHKIT_RAW_VERSION}" MECHKIT_VERSION)
else()
    set(MECHKIT_VERSION "0.0.3")
endif()

project(MechKit VERSION ${MECHKIT_VERSION} LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
add_compile_definitions(
    _USE_MATH_DEFINES
    MECHKIT_APP_NAME="MechKit"
    MECHKIT_VERSION_STR="${PROJECT_VERSION}"
)

# Dependencies (MSYS2 UCRT64)
find_package(OpenCASCADE REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(glfw3 REQUIRED)
find_package(GLEW REQUIRED)
find_package(glm REQUIRED)
find_package(OpenGL REQUIRED)

# Dear ImGui static library
set(IMGUI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui")
add_library(imgui STATIC
    "${IMGUI_DIR}/imgui.cpp"
    "${IMGUI_DIR}/imgui_draw.cpp"
    "${IMGUI_DIR}/imgui_tables.cpp"
    "${IMGUI_DIR}/imgui_widgets.cpp"
    "${IMGUI_DIR}/backends/imgui_impl_glfw.cpp"
    "${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp"
)
target_include_directories(imgui PUBLIC
    "${IMGUI_DIR}"
    "${IMGUI_DIR}/backends"
)
target_link_libraries(imgui PUBLIC glfw GLEW::GLEW OpenGL::GL)

# OpenCASCADE required libraries for B-Rep, XCAF STEP I/O, Meshing, Extrema, Booleans, 2D Offsets
set(OCCT_LIBS
    TKernel
    TKMath
    TKG2d
    TKG3d
    TKGeomBase
    TKGeomAlgo
    TKBRep
    TKTopAlgo
    TKShHealing
    TKMesh
    TKPrim
    TKBO
    TKBool
    TKOffset
    TKCDF
    TKLCAF
    TKCAF
    TKXCAF
    TKXSBase
    TKDE
    TKDESTEP
    TKHLR
)

# Core + SolidWorks COM + CAD Engine + Solver library
add_library(bto_core STATIC
    src/core/I18n.cpp
    src/core/SessionManager.cpp
    src/core/BoardSimilarity.cpp
    src/sw_bridge/ComDispatch.cpp
    src/sw_bridge/SolidWorksBridge.cpp
    src/cad/BodyClassifier.cpp
    src/cad/ContactDetector.cpp
    src/cad/CadImporter.cpp
    src/cad/CadExporter.cpp
    src/cad/DxfWriter.cpp
    src/cad/StlWriter.cpp
    src/cad/TubePdfWriter.cpp
    src/cad/PartDeduplicator.cpp
    src/solver/Mesh2D.cpp
    src/solver/FeaSolver.cpp
    src/solver/ContourExtractor.cpp
    src/solver/SimpOptimizer.cpp
    src/solver/TrussOptimizer.cpp
)
target_include_directories(bto_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    ${OpenCASCADE_INCLUDE_DIR}
)
target_link_directories(bto_core PUBLIC ${OpenCASCADE_LIBRARY_DIR})
target_link_libraries(bto_core PUBLIC
    ${OCCT_LIBS}
    Eigen3::Eigen
    nlohmann_json::nlohmann_json
)
if(WIN32)
    target_link_libraries(bto_core PUBLIC ole32 oleaut32 uuid)
endif()

# Optional Windows resource file (version metadata + application icon generated from VERSION)
set(MECHKIT_RES_SOURCES "")
set(MECHKIT_ICON_RC "${CMAKE_CURRENT_SOURCE_DIR}/resources/mechkit.ico")
if(WIN32 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/resources/mechkit.rc.in")
    configure_file(
        "${CMAKE_CURRENT_SOURCE_DIR}/resources/mechkit.rc.in"
        "${CMAKE_CURRENT_BINARY_DIR}/mechkit.rc"
        @ONLY
    )
    list(APPEND MECHKIT_RES_SOURCES "${CMAKE_CURRENT_BINARY_DIR}/mechkit.rc")
    if(EXISTS "${MECHKIT_ICON_RC}")
        set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/mechkit.rc" PROPERTIES
            OBJECT_DEPENDS "${MECHKIT_ICON_RC}"
        )
    endif()
elseif(WIN32 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/resources/mechkit.rc")
    list(APPEND MECHKIT_RES_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/resources/mechkit.rc")
    if(EXISTS "${MECHKIT_ICON_RC}")
        set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/resources/mechkit.rc" PROPERTIES
            OBJECT_DEPENDS "${MECHKIT_ICON_RC}"
        )
    endif()
endif()

# Main Desktop GUI executable: MechKit.exe (WIN32 subsystem hides console window)
add_executable(MechKit WIN32
    src/main.cpp
    src/ui/Viewport3D.cpp
    src/ui/UiIcons.cpp
    src/ui/BoardOptView.cpp
    src/ui/PlatformDialogs.cpp
    src/ui/ViewportPanel.cpp
    src/ui/PartsWorkspacePanel.cpp
    src/ui/FabricateWorkspacePanel.cpp
    src/ui/ExportModals.cpp
    src/ui/AppWindow.cpp
    ${MECHKIT_RES_SOURCES}
)
if(WIN32 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/resources/mechkit.ico")
    target_compile_definitions(MechKit PRIVATE HAS_MECHKIT_ICON=1)
endif()
target_link_libraries(MechKit PRIVATE
    bto_core
    imgui
    glfw
    GLEW::GLEW
    glm::glm
    OpenGL::GL
)
if(WIN32)
    target_link_libraries(MechKit PRIVATE comdlg32 shell32)
endif()

# Headless CLI & Self-Test executable: mechkit_cli.exe
add_executable(mechkit_cli
    src/cli_main.cpp
)
target_link_libraries(mechkit_cli PRIVATE bto_core)
