#pragma once

#include "core/Types.hpp"
#include <string>

namespace bto {

class TrussOptimizer {
public:
    // Automatically detects the best 2D reflection symmetry axis of a board (contour + holes).
    static SymmetryAxis2D detectSymmetryAxis(const BoardGeometryInfo& board);

    // Generates a clean, uniform (and optionally mirror-symmetric) hole-to-hole truss
    // respecting user-selected holes, custom hole-to-hole rib connections, exact boundary/hole
    // clearances, and guaranteed minimum cutout radius R_min.
    static bool optimizeBoard(const BoardGeometryInfo& board,
                              const BoardOptSetup& setup,
                              TopOptResult& resultOut,
                              std::string& errorOut);

    // Checks whether two pocket indices in result.pocketCells are adjacent and combinable.
    static bool arePocketsAdjacent(const TopOptResult& res, int idxA, int idxB, double tolMm = 3.0);

    // Combines two adjacent cutout contours (idxA and idxB) into a single unified CNC-filleted
    // pocket (supporting both convex and concave unions), optionally mirroring the merge across
    // the board's symmetry axis, and updates density & mass immediately.
    static bool combinePockets(const BoardGeometryInfo& board,
                               const BoardOptSetup& setup,
                               TopOptResult& resultInOut,
                               int idxA,
                               int idxB,
                               std::string& errorOut);

    // Recomputes density mask, exact mass, and (if supports/loads exist) Verification FEA
    // after the user cancels, restores, or combines individual cutout pockets.
    static void reverifyActiveCutouts(const BoardGeometryInfo& board,
                                      const BoardOptSetup& setup,
                                      TopOptResult& resultInOut);
};

} // namespace bto
