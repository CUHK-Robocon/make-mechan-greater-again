#include "cad/ContactDetector.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>

namespace bto {

namespace {

bool aabbOverlap(const Vec3& minA, const Vec3& maxA,
                 const Vec3& minB, const Vec3& maxB,
                 double pad) {
    return (minA.x - pad <= maxB.x && maxA.x + pad >= minB.x) &&
           (minA.y - pad <= maxB.y && maxA.y + pad >= minB.y) &&
           (minA.z - pad <= maxB.z && maxA.z + pad >= minB.z);
}

struct BodyCylAxis {
    gp_Pnt loc;
    gp_Dir dir;
    double radius = 0.0;
    bool isInner = false;
};

std::vector<BodyCylAxis> extractCylinderAxes(const TopoDS_Shape& shape) {
    std::vector<BodyCylAxis> axes;
    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
        TopoDS_Face f = TopoDS::Face(exp.Current());
        BRepAdaptor_Surface surf(f, Standard_True);
        if (surf.GetType() == GeomAbs_Cylinder) {
            gp_Cylinder cyl = surf.Cylinder();
            BodyCylAxis ca;
            ca.loc = cyl.Axis().Location();
            ca.dir = cyl.Axis().Direction();
            ca.radius = cyl.Radius();
            ca.isInner = (f.Orientation() == TopAbs_REVERSED);
            axes.push_back(ca);
        }
    }
    return axes;
}

} // namespace

void ContactDetector::detectBoardContacts(const std::vector<TopoDS_Shape>& shapes,
                                          std::vector<BodyRecord>& bodies,
                                          double proximityTolMm) {
    const size_t n = std::min(shapes.size(), bodies.size());
    if (n <= 1) return;

    // Pre-extract cylindrical axes for all bodies once
    std::vector<std::vector<BodyCylAxis>> bodyCyls(n);
    for (size_t i = 0; i < n; ++i) {
        if (!shapes[i].IsNull()) {
            bodyCyls[i] = extractCylinderAxes(shapes[i]);
        }
    }

    for (size_t i = 0; i < n; ++i) {
        auto& boardRec = bodies[i];
        if (boardRec.verifiedCategory != BodyCategory::Board || !boardRec.boardInfo.has_value()) {
            continue;
        }
        if (shapes[i].IsNull()) continue;

        auto& binfo = *boardRec.boardInfo;
        binfo.contacts.clear();
        for (auto& h : binfo.holes) {
            h.touchingBodyId = -1;
            h.touchingBodyName.clear();
        }

        for (size_t j = 0; j < n; ++j) {
            if (i == j || shapes[j].IsNull()) continue;
            const auto& otherRec = bodies[j];

            // Fast bounding-box culling
            if (!aabbOverlap(boardRec.bboxMin, boardRec.bboxMax,
                             otherRec.bboxMin, otherRec.bboxMax,
                             proximityTolMm + 1.0)) {
                continue;
            }

            // Exact minimum distance via OpenCASCADE extrema
            double minDist = 1e9;
            try {
                BRepExtrema_DistShapeShape distCalc(shapes[i], shapes[j]);
                distCalc.Perform();
                if (distCalc.IsDone()) {
                    minDist = distCalc.Value();
                }
            } catch (...) {
                continue;
            }

            if (minDist > proximityTolMm) continue;

            ContactInterface ci;
            ci.otherBodyId = otherRec.id;
            ci.otherBodyName = otherRec.name;
            ci.otherCategory = otherRec.verifiedCategory;
            ci.minDistanceMm = minDist;
            ci.contactType = (minDist < 0.15) ? "planar_face" : "proximity";

            // Check coaxial alignment with board holes
            for (auto& h : binfo.holes) {
                gp_Pnt hCenter(h.center3d.x, h.center3d.y, h.center3d.z);
                gp_Dir hAxis(h.axis3d.x, h.axis3d.y, h.axis3d.z);
                gp_Lin hLine(hCenter, hAxis);

                for (const auto& oc : bodyCyls[j]) {
                    double dot = std::abs(oc.dir.Dot(hAxis));
                    if (dot < 0.985) continue;
                    double axisDist = hLine.Distance(oc.loc);
                    if (axisDist <= 0.85) {
                        // Coaxial match (either a bolted tube hole or a passing/mating shaft!)
                        if (h.touchingBodyId < 0) {
                            h.touchingBodyId = otherRec.id;
                            h.touchingBodyName = otherRec.name;
                            h.keepIn = true;
                        }
                        ci.alignedHoleIds.push_back(h.id);
                        ci.contactType = (otherRec.verifiedCategory == BodyCategory::Shaft)
                                             ? "shaft_bore"
                                             : "coaxial_hole";
                        break;
                    }
                }
            }

            binfo.contacts.push_back(std::move(ci));
        }
    }
}

} // namespace bto
