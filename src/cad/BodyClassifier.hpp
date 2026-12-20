#pragma once

#include "core/Types.hpp"
#include <TopoDS_Shape.hxx>

namespace bto {

class BodyClassifier {
public:
    // Analyzes a single solid shape in world coordinates (assumed mm),
    // populates geometric metrics, predicted category, confidence, reason,
    // and category-specific extracted geometry (BoardGeometryInfo / TubeGeometryInfo / ShaftGeometryInfo).
    static void classifyBody(const TopoDS_Shape& shape, BodyRecord& record);

    // Explicitly re-extracts BoardGeometryInfo if a user manually reclassifies an 'Other' body as 'Board' in Step 2.
    static bool extractBoardGeometry(const TopoDS_Shape& shape, BoardGeometryInfo& outInfo);

    // Detects whether a Board B-Rep has 2.5D stepped pockets, chamfers, blind holes, countersinks, or 3D sculpted faces.
    static bool detectBoardIs25D(const TopoDS_Shape& shape,
                                 const BoardGeometryInfo& board,
                                 std::string& reasonOut);

    // Populates BodyRecord::fabKind, fabInclude, and fabReason from geometry + verifiedCategory + optResult.
    static void classifyFabricationKind(const TopoDS_Shape& shape, BodyRecord& record);

    // Tessellates an OpenCASCADE shape into triangles + CAD edge polyline segments for OpenGL rendering & picking.
    static BodyMesh tessellateShape(const TopoDS_Shape& shape,
                                    int bodyId,
                                    double linearDeflectionMm = 0.45,
                                    double angularDeflectionRad = 0.40);
};

} // namespace bto
