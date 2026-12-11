#pragma once

#include "core/Types.hpp"

#include <unordered_map>
#include <vector>

namespace bto {

enum class BoardRelation {
    None = 0,
    Identical = 1,
    MirrorSymmetric = 2
};

struct BoardTransform2D {
    BoardRelation relation = BoardRelation::None;
    Vec2 originA{};
    Vec2 originB{};
    double m00 = 1.0, m01 = 0.0;
    double m10 = 0.0, m11 = 1.0;
    double contourErrorMm = 0.0;
    double holeErrorMm = 0.0;
    std::unordered_map<int, int> holeIdMap; // holeIdA -> holeIdB

    bool valid() const { return relation != BoardRelation::None; }
    bool isMirror() const { return relation == BoardRelation::MirrorSymmetric; }

    Vec2 mapPoint(const Vec2& p) const {
        const double dx = p.x - originA.x;
        const double dy = p.y - originA.y;
        return {originB.x + m00 * dx + m01 * dy,
                originB.y + m10 * dx + m11 * dy};
    }

    Vec2 mapVector(const Vec2& v) const {
        return {m00 * v.x + m01 * v.y,
                m10 * v.x + m11 * v.y};
    }
};

struct BoardMatchEntry {
    int targetBodyId = -1;
    BoardTransform2D transform;
};

class BoardSimilarity {
public:
    // Compares two board 2D profiles + holes + thickness and finds the best
    // rigid-motion (Identical, det=+1) or mirror-reflection (MirrorSymmetric, det=-1) mapping.
    static BoardTransform2D matchBoards(const BoardGeometryInfo& boardA,
                                        const BoardGeometryInfo& boardB);

    // Finds all other verified Board bodies matching `srcRec`.
    static std::vector<BoardMatchEntry> findMatchingSiblings(const BodyRecord& srcRec,
                                                             const std::vector<BodyRecord>& bodies);

    // Maps optimization config, symmetry axis, hole role selections, custom ribs, supports & loads
    // from source board A into sibling board B.
    static BoardOptSetup mapSetup(const BoardOptSetup& srcSetup,
                                  const BoardTransform2D& xform,
                                  const BoardGeometryInfo& dstBoard);

    // Maps cutout contours, pocket cells, truss skeleton lines, and symmetry axis from board A
    // onto sibling board B (reversing winding when mirrored) and recomputes B's raster & FEA metrics.
    static TopOptResult mapResult(const TopOptResult& srcResult,
                                  const BoardTransform2D& xform,
                                  const BoardGeometryInfo& dstBoard,
                                  const BoardOptSetup& dstSetup);
};

} // namespace bto
