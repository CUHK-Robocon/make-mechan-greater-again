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

    // Tessellates an OpenCASCADE shape into triangles + CAD edge polyline segments for OpenGL rendering & picking.
    static BodyMesh tessellateShape(const TopoDS_Shape& shape,
                                    int bodyId,
                                    double linearDeflectionMm = 0.35,
                                    double angularDeflectionRad = 0.35);
};

} // namespace bto
