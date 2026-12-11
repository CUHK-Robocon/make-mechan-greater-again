#pragma once

#include "core/Types.hpp"
#include <array>
#include <string>
#include <vector>

namespace bto {

struct ActiveElement2D {
    int gx = 0;
    int gy = 0;
    int gridIndex = 0; // gy * nx + gx
    uint8_t state = CellDesign;
    std::array<int, 4> nodes{0, 0, 0, 0}; // CCW: BL, BR, TR, TL
    Vec2 center{};
};

struct ActiveNode2D {
    int gx = 0;
    int gy = 0;
    Vec2 pos{};
};

struct Mesh2D {
    int nx = 0;
    int ny = 0;
    double originU = 0.0;
    double originV = 0.0;
    double cellSizeMm = 1.0;
    double thicknessMm = 3.0;

    std::vector<uint8_t> cellState;     // size nx * ny
    std::vector<int> gridToActiveElem;  // size nx * ny (-1 if outside)
    std::vector<ActiveElement2D> elems; // size nActiveElems
    std::vector<ActiveNode2D> nodes;    // size nActiveNodes

    int designElemCount = 0;
    int keepInElemCount = 0;

    // Builds the compacted Q4 finite element mesh from board geometry + optimization setup.
    static bool build(const BoardGeometryInfo& board,
                      const BoardOptSetup& setup,
                      Mesh2D& outMesh,
                      std::string& errorOut);

    // Finds active nodes belonging to a circular region (e.g. bolt hole rim or load pad).
    std::vector<int> findNodesNearCircle(const Vec2& center, double radiusMm) const;

    static bool pointInPolygon(const Vec2& pt, const std::vector<Vec2>& poly);
    static double distanceToPolygonBoundary(const Vec2& pt, const std::vector<Vec2>& poly);
};

} // namespace bto
