#pragma once

#include "core/Types.hpp"
#include <vector>

namespace bto {

class ContourExtractor {
public:
    // Extracts smooth, closed CNC-millable cutout loops (in board local 2D UV mm)
    // from the optimized density field, strictly staying inside designable cells
    // and never encroaching into Keep-In rings or outside the board.
    static std::vector<std::vector<Vec2>> extractCutouts(int nx,
                                                         int ny,
                                                         double originU,
                                                         double originV,
                                                         double cellSizeMm,
                                                         const std::vector<uint8_t>& cellState,
                                                         const std::vector<float>& density,
                                                         double cncToolRadiusMm);
};

} // namespace bto
