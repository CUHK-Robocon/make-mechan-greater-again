#pragma once

#include "core/Types.hpp"
#include <TopoDS_Shape.hxx>
#include <vector>

namespace bto {

class ContactDetector {
public:
    // Detects touching neighbors and coaxial mounting holes/shafts for all bodies classified as Board.
    static void detectBoardContacts(const std::vector<TopoDS_Shape>& shapes,
                                    std::vector<BodyRecord>& bodies,
                                    double proximityTolMm = 1.0);
};

} // namespace bto
