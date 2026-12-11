#pragma once

#include "core/Types.hpp"
#include <atomic>
#include <functional>
#include <string>

namespace bto {

struct OptIterationSnapshot {
    int iteration = 0;
    int maxIterations = 0;
    double compliance = 0.0;
    double volumeFraction = 0.0;
    double maxChange = 0.0;
    double beta = 1.0;
    int nx = 0;
    int ny = 0;
    double originU = 0.0;
    double originV = 0.0;
    double cellSizeMm = 1.0;
    std::vector<uint8_t> cellState;
    std::vector<float> density; // size nx * ny
};

using OptProgressCallback = std::function<void(const OptIterationSnapshot& snap)>;

class SimpOptimizer {
public:
    // Automatically infers Fixed Anchors (Green) vs Loaded Interfaces (Red)
    // from Step 1/2 body contacts and hole geometry.
    static void detectAutoRoles(const BoardGeometryInfo& board, BoardOptSetup& setup);

    // Rebuilds SIMP supports, multi-load-case envelopes, and auto mesh/target
    // parameters from autoFixedHoleIds / autoLoadedHoleIds + autoSimpScenario.
    static void rebuildAutoBoundaryConditions(const BoardGeometryInfo& board, BoardOptSetup& setup);

    // Convenience helper: runs detectAutoRoles followed by rebuildAutoBoundaryConditions.
    static void initializeAutoSetup(const BoardGeometryInfo& board, BoardOptSetup& setup);

    // Runs complete Step 3 topology optimization on a single board:
    // 1) Rasterize board + keep-in rings into Q4 mesh
    // 2) Baseline full-solid verification FEA
    // 3) SIMP + conic density filter + Heaviside continuation + OC updates
    // 4) Crisp 0/1 verification FEA (stress, displacement, safety factor)
    // 5) Marching Squares + CNC-smoothed cutout extraction
    static bool optimizeBoard(const BoardGeometryInfo& board,
                              const BoardOptSetup& setup,
                              TopOptResult& resultOut,
                              std::string& errorOut,
                              const OptProgressCallback& onIteration = nullptr,
                              const std::atomic<bool>* cancelFlag = nullptr);
};

} // namespace bto
