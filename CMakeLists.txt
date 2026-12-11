cmake_minimum_required(VERSION 3.22)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/VERSION")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/VERSION")
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" TUNPO_RAW_VERSION)
    string(STRIP "${TUNPO_RAW_VERSION}" TUNPO_VERSION)
else()
    set(TUNPO_VERSION "0.0.3")
endif()

project(Tunpo VERSION ${TUNPO_VERSION} LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
add_compile_definitions(
    _USE_MATH_DEFINES
    TUNPO_APP_NAME="Tunpo"
    TUNPO_VERSION_STR="${PROJECT_VERSION}"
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
)

# Core + SolidWorks COM + CAD Engine + Solver library
add_library(bto_core STATIC
    src/core/SessionManager.cpp
    src/core/BoardSimilarity.cpp
    src/sw_bridge/ComDispatch.cpp
    src/sw_bridge/SolidWorksBridge.cpp
    src/cad/BodyClassifier.cpp
    src/cad/ContactDetector.cpp
    src/cad/CadImporter.cpp
    src/cad/CadExporter.cpp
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
set(TUNPO_RES_SOURCES "")
set(TUNPO_ICON_RC "${CMAKE_CURRENT_SOURCE_DIR}/resources/tunpo.ico")
if(WIN32 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/resources/tunpo.rc.in")
    configure_file(
        "${CMAKE_CURRENT_SOURCE_DIR}/resources/tunpo.rc.in"
        "${CMAKE_CURRENT_BINARY_DIR}/tunpo.rc"
        @ONLY
    )
    list(APPEND TUNPO_RES_SOURCES "${CMAKE_CURRENT_BINARY_DIR}/tunpo.rc")
elseif(WIN32 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/resources/tunpo.rc")
    list(APPEND TUNPO_RES_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/resources/tunpo.rc")
endif()

# Main Desktop GUI executable: Tunpo.exe (WIN32 subsystem hides console window)
add_executable(Tunpo WIN32
    src/main.cpp
    src/ui/Viewport3D.cpp
    src/ui/UiIcons.cpp
    src/ui/BoardOptView.cpp
    src/ui/AppWindow.cpp
    ${TUNPO_RES_SOURCES}
)
if(WIN32 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/resources/tunpo.ico")
    target_compile_definitions(Tunpo PRIVATE HAS_TUNPO_ICON=1)
endif()
target_link_libraries(Tunpo PRIVATE
    bto_core
    imgui
    glfw
    GLEW::GLEW
    glm::glm
    OpenGL::GL
)
if(WIN32)
    target_link_libraries(Tunpo PRIVATE comdlg32 shell32)
endif()

# Headless CLI & Self-Test executable: tunpo_cli.exe
add_executable(tunpo_cli
    src/cli_main.cpp
)
target_link_libraries(tunpo_cli PRIVATE bto_core)
