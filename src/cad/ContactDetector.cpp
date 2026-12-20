#include "cad/ContactDetector.hpp"

#include <Bnd_Box.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRep_Builder.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <thread>

namespace bto {

namespace {

bool aabbOverlap(const Vec3& minA, const Vec3& maxA,
                 const Vec3& minB, const Vec3& maxB,
                 double pad) {
    return (minA.x - pad <= maxB.x && maxA.x + pad >= minB.x) &&
           (minA.y - pad <= maxB.y && maxA.y + pad >= minB.y) &&
           (minA.z - pad <= maxB.z && maxA.z + pad >= minB.z);
}

void boardSlabRange(const BoardGeometryInfo& binfo,
                    const Vec3& boxMin,
                    const Vec3& boxMax,
                    double& minProjOut,
                    double& maxProjOut) {
    const double ox = binfo.planeOrigin.x, oy = binfo.planeOrigin.y, oz = binfo.planeOrigin.z;
    const double nx = binfo.planeNormal.x, ny = binfo.planeNormal.y, nz = binfo.planeNormal.z;
    const double xs[2] = {boxMin.x, boxMax.x};
    const double ys[2] = {boxMin.y, boxMax.y};
    const double zs[2] = {boxMin.z, boxMax.z};
    minProjOut = 1e18;
    maxProjOut = -1e18;
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                double p = (xs[ix] - ox) * nx + (ys[iy] - oy) * ny + (zs[iz] - oz) * nz;
                minProjOut = std::min(minProjOut, p);
                maxProjOut = std::max(maxProjOut, p);
            }
        }
    }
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

struct FaceBox {
    TopoDS_Face face;
    Vec3 bmin{};
    Vec3 bmax{};
};

std::vector<FaceBox> extractFaceBoxes(const TopoDS_Shape& shape) {
    std::vector<FaceBox> out;
    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
        TopoDS_Face f = TopoDS::Face(exp.Current());
        Bnd_Box fb;
        BRepBndLib::Add(f, fb, Standard_True);
        if (fb.IsVoid()) continue;
        double x0, y0, z0, x1, y1, z1;
        fb.Get(x0, y0, z0, x1, y1, z1);
        out.push_back({f, {x0, y0, z0}, {x1, y1, z1}});
    }
    return out;
}

TopoDS_Shape filterFacesInBox(const std::vector<FaceBox>& fboxes,
                              const Vec3& qmin,
                              const Vec3& qmax,
                              double pad,
                              int& countOut) {
    TopoDS_Compound comp;
    BRep_Builder bld;
    bld.MakeCompound(comp);
    countOut = 0;
    for (const auto& fb : fboxes) {
        if (aabbOverlap(fb.bmin, fb.bmax, qmin, qmax, pad)) {
            bld.Add(comp, fb.face);
            countOut++;
        }
    }
    return comp;
}

} // namespace

void ContactDetector::detectBoardContacts(const std::vector<TopoDS_Shape>& shapes,
                                          std::vector<BodyRecord>& bodies,
                                          double proximityTolMm) {
    const size_t n = std::min(shapes.size(), bodies.size());
    if (n <= 1) return;

    unsigned int hw = std::thread::hardware_concurrency();
    const size_t maxThreads = std::clamp<size_t>(hw > 0 ? hw : 4, 1, 16);

    // Pre-extract cylindrical axes for all bodies once (in parallel when beneficial)
    std::vector<std::vector<BodyCylAxis>> bodyCyls(n);
    if (n >= 6 && maxThreads > 1) {
        std::atomic<size_t> nextBody{0};
        size_t nt = std::min(maxThreads, n);
        std::vector<std::thread> pool;
        pool.reserve(nt);
        for (size_t t = 0; t < nt; ++t) {
            pool.emplace_back([&]() {
                while (true) {
                    size_t idx = nextBody.fetch_add(1);
                    if (idx >= n) break;
                    if (!shapes[idx].IsNull()) {
                        bodyCyls[idx] = extractCylinderAxes(shapes[idx]);
                    }
                }
            });
        }
        for (auto& th : pool) th.join();
    } else {
        for (size_t i = 0; i < n; ++i) {
            if (!shapes[i].IsNull()) {
                bodyCyls[i] = extractCylinderAxes(shapes[i]);
            }
        }
    }

    std::vector<size_t> boardIndices;
    boardIndices.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        if (bodies[i].verifiedCategory == BodyCategory::Board &&
            bodies[i].boardInfo.has_value() &&
            !shapes[i].IsNull()) {
            boardIndices.push_back(i);
        }
    }
    if (boardIndices.empty()) return;

    auto processBoard = [&](size_t i) {
        auto& boardRec = bodies[i];
        auto& binfo = *boardRec.boardInfo;
        binfo.contacts.clear();
        for (auto& h : binfo.holes) {
            h.touchingBodyId = -1;
            h.touchingBodyName.clear();
        }
        const double halfT = 0.5 * binfo.thicknessMm;

        // Cache face AABBs for this board so large castings only test faces inside the overlap box
        const std::vector<FaceBox> boardFaces = extractFaceBoxes(shapes[i]);

        for (size_t j = 0; j < n; ++j) {
            if (i == j || shapes[j].IsNull()) continue;
            const auto& otherRec = bodies[j];

            // 1. Fast world AABB culling
            if (!aabbOverlap(boardRec.bboxMin, boardRec.bboxMax,
                             otherRec.bboxMin, otherRec.bboxMax,
                             proximityTolMm + 1.0)) {
                continue;
            }

            // 2. Oriented board-plane slab culling (eliminates diagonal non-touching parts)
            double minSlab = 0.0, maxSlab = 0.0;
            boardSlabRange(binfo, otherRec.bboxMin, otherRec.bboxMax, minSlab, maxSlab);
            if (minSlab > halfT + proximityTolMm + 1.0 ||
                maxSlab < -(halfT + proximityTolMm + 1.0)) {
                continue;
            }

            // 3. Analytical coaxial hole/shaft alignment check before expensive B-Rep extrema
            std::vector<int> alignedIds;
            for (const auto& h : binfo.holes) {
                gp_Pnt hCenter(h.center3d.x, h.center3d.y, h.center3d.z);
                gp_Dir hAxis(h.axis3d.x, h.axis3d.y, h.axis3d.z);
                gp_Lin hLine(hCenter, hAxis);
                for (const auto& oc : bodyCyls[j]) {
                    if (std::abs(oc.dir.Dot(hAxis)) < 0.985) continue;
                    if (hLine.Distance(oc.loc) <= 0.85) {
                        alignedIds.push_back(h.id);
                        break;
                    }
                }
            }

            double minDist = 1e9;
            const bool closeSlabAndAabb =
                aabbOverlap(boardRec.bboxMin, boardRec.bboxMax,
                            otherRec.bboxMin, otherRec.bboxMax,
                            proximityTolMm + 0.25) &&
                (minSlab <= halfT + proximityTolMm + 0.5 &&
                 maxSlab >= -(halfT + proximityTolMm + 0.5));

            if (!alignedIds.empty() && closeSlabAndAabb) {
                minDist = 0.0;
            } else {
                const double pad = proximityTolMm + 0.5;
                Vec3 ovMin{std::max(boardRec.bboxMin.x, otherRec.bboxMin.x) - pad,
                           std::max(boardRec.bboxMin.y, otherRec.bboxMin.y) - pad,
                           std::max(boardRec.bboxMin.z, otherRec.bboxMin.z) - pad};
                Vec3 ovMax{std::min(boardRec.bboxMax.x, otherRec.bboxMax.x) + pad,
                           std::min(boardRec.bboxMax.y, otherRec.bboxMax.y) + pad,
                           std::min(boardRec.bboxMax.z, otherRec.bboxMax.z) + pad};
                if (ovMin.x > ovMax.x || ovMin.y > ovMax.y || ovMin.z > ovMax.z) {
                    continue;
                }
                int cntA = 0, cntB = 0;
                TopoDS_Shape subA = filterFacesInBox(boardFaces, ovMin, ovMax, 0.25, cntA);
                if (cntA == 0) continue;
                TopoDS_Shape subB = filterFacesInBox(extractFaceBoxes(shapes[j]), ovMin, ovMax, 0.25, cntB);
                if (cntB == 0) continue;
                try {
                    BRepExtrema_DistShapeShape distCalc;
                    distCalc.SetDeflection(0.10);
                    distCalc.LoadS1(subA);
                    distCalc.LoadS2(subB);
                    distCalc.Perform();
                    if (distCalc.IsDone()) {
                        minDist = distCalc.Value();
                    }
                } catch (...) {
                    continue;
                }
            }

            if (minDist > proximityTolMm) continue;

            ContactInterface ci;
            ci.otherBodyId = otherRec.id;
            ci.otherBodyName = otherRec.name;
            ci.otherCategory = otherRec.verifiedCategory;
            ci.minDistanceMm = minDist;
            ci.contactType = (minDist < 0.15) ? "planar_face" : "proximity";

            if (!alignedIds.empty()) {
                for (int hid : alignedIds) {
                    for (auto& h : binfo.holes) {
                        if (h.id == hid && h.touchingBodyId < 0) {
                            h.touchingBodyId = otherRec.id;
                            h.touchingBodyName = otherRec.name;
                            h.keepIn = true;
                        }
                    }
                }
                ci.alignedHoleIds = std::move(alignedIds);
                ci.contactType = (otherRec.verifiedCategory == BodyCategory::Shaft)
                                     ? "shaft_bore"
                                     : "coaxial_hole";
            }

            binfo.contacts.push_back(std::move(ci));
        }
    };

    const size_t numBoards = boardIndices.size();
    const size_t nt = std::min(maxThreads, numBoards);
    if (nt <= 1) {
        for (size_t idx : boardIndices) processBoard(idx);
    } else {
        std::atomic<size_t> nextPos{0};
        std::vector<std::thread> pool;
        pool.reserve(nt);
        for (size_t t = 0; t < nt; ++t) {
            pool.emplace_back([&]() {
                while (true) {
                    size_t pos = nextPos.fetch_add(1);
                    if (pos >= numBoards) break;
                    processBoard(boardIndices[pos]);
                }
            });
        }
        for (auto& th : pool) th.join();
    }
}

} // namespace bto
