#include "cad/BodyClassifier.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Bnd_OBB.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <vector>

namespace bto {

namespace {

struct PlaneCluster {
    gp_Dir normal;
    double offset = 0.0; // signed dot(point, normal)
    double totalArea = 0.0;
    gp_Pnt weightedCenter{0, 0, 0};
    std::vector<TopoDS_Face> faces;
};

struct CylinderSummary {
    gp_Dir axis;
    gp_Pnt axisPoint;
    double radius = 0.0;
    double area = 0.0;
    bool isInnerHole = false;
    double zMin = 0.0;
    double zMax = 0.0;
    double angularSpanRad = 0.0;
};

Vec3 toVec3(const gp_Pnt& p) { return {p.X(), p.Y(), p.Z()}; }
Vec3 toVec3(const gp_Dir& d) { return {d.X(), d.Y(), d.Z()}; }
Vec3 toVec3(const gp_Vec& v) { return {v.X(), v.Y(), v.Z()}; }

double dot3(const gp_Dir& a, const gp_Dir& b) {
    return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z();
}

// Samples a wire into 2D points in the board's (origin, U, V) plane
std::vector<Vec2> sampleWireTo2D(const TopoDS_Wire& wire,
                                 const TopoDS_Face& face,
                                 const gp_Pnt& origin,
                                 const gp_Dir& uDir,
                                 const gp_Dir& vDir) {
    std::vector<Vec2> pts;
    auto appendWorldPt = [&](const gp_Pnt& p) {
        gp_Vec rel(origin, p);
        double u = rel.Dot(uDir);
        double v = rel.Dot(vDir);
        if (!std::isfinite(u) || !std::isfinite(v)) return;
        if (!pts.empty()) {
            double dx = u - pts.back().x;
            double dy = v - pts.back().y;
            if (dx * dx + dy * dy < 1e-8) return;
        }
        pts.push_back({u, v});
    };

    BRepTools_WireExplorer exp = face.IsNull()
                                     ? BRepTools_WireExplorer(wire)
                                     : BRepTools_WireExplorer(wire, face);
    for (; exp.More(); exp.Next()) {
        TopoDS_Edge edge = exp.Current();
        if (BRep_Tool::Degenerated(edge)) continue;
        BRepAdaptor_Curve curve(edge);
        bool reversed = (edge.Orientation() == TopAbs_REVERSED);
        double f = curve.FirstParameter();
        double l = curve.LastParameter();
        GeomAbs_CurveType ctype = curve.GetType();

        if (ctype == GeomAbs_Line) {
            appendWorldPt(curve.Value(reversed ? l : f));
            continue;
        }

        GCPnts_QuasiUniformDeflection sampler(curve, 0.04);
        int nb = sampler.IsDone() ? sampler.NbPoints() : 0;
        if (nb >= 3 || (nb == 2 && !BRep_Tool::IsClosed(edge))) {
            for (int k = 1; k < nb; ++k) { // omit last point so consecutive edges don't duplicate
                int idx = reversed ? (nb - k + 1) : k;
                appendWorldPt(sampler.Value(idx));
            }
        } else {
            double span = std::abs(l - f);
            int samples = std::clamp(static_cast<int>(std::ceil(span / 0.1)), 12, 128);
            for (int k = 0; k < samples; ++k) {
                double frac = static_cast<double>(k) / static_cast<double>(samples);
                double t = reversed ? (l - frac * (l - f)) : (f + frac * (l - f));
                appendWorldPt(curve.Value(t));
            }
        }
    }

    while (pts.size() >= 2) {
        double dx = pts.front().x - pts.back().x;
        double dy = pts.front().y - pts.back().y;
        if (dx * dx + dy * dy < 1e-8) {
            pts.pop_back();
        } else {
            break;
        }
    }
    return pts;
}

void buildOrthonormalBasis(const gp_Dir& normal, gp_Dir& uOut, gp_Dir& vOut) {
    gp_Dir ref = (std::abs(normal.Z()) < 0.9) ? gp_Dir(0, 0, 1) : gp_Dir(1, 0, 0);
    gp_Vec uVec = gp_Vec(ref).Crossed(gp_Vec(normal));
    uOut = gp_Dir(uVec);
    gp_Vec vVec = gp_Vec(normal).Crossed(gp_Vec(uOut));
    vOut = gp_Dir(vVec);
}

struct ParallelPairResult {
    bool found = false;
    gp_Dir normal{0, 0, 1};
    double thickness = 0.0;
    double areaPos = 0.0;
    double areaNeg = 0.0;
    double offsetPos = 0.0;
    double offsetNeg = 0.0;
    double spanAlongNormal = 0.0;
    gp_Pnt midOrigin{0, 0, 0};
    std::vector<TopoDS_Face> posFaces;
    std::vector<TopoDS_Face> negFaces;
};

ParallelPairResult findBestBoardPlanePair(const TopoDS_Shape& shape,
                                          const std::vector<PlaneCluster>& clusters) {
    ParallelPairResult best;
    double bestScore = 0.0;

    // Collect vertices once to measure exact body span along candidate normals
    std::vector<gp_Pnt> verts;
    for (TopExp_Explorer exp(shape, TopAbs_VERTEX); exp.More(); exp.Next()) {
        verts.push_back(BRep_Tool::Pnt(TopoDS::Vertex(exp.Current())));
    }

    for (size_t i = 0; i < clusters.size(); ++i) {
        for (size_t j = i + 1; j < clusters.size(); ++j) {
            const auto& c1 = clusters[i];
            const auto& c2 = clusters[j];
            // Must have opposite outward normals
            if (dot3(c1.normal, c2.normal) > -0.995) continue;

            // Distance between the two parallel planes along c1.normal
            // c1 plane: p . n1 = offset1; c2 plane: p . (-n1) = offset2 => p . n1 = -offset2
            double d1 = c1.offset;
            double d2 = -c2.offset;
            double thick = std::abs(d1 - d2);
            if (thick < 0.3 || thick > 30.0) continue;

            double minArea = std::min(c1.totalArea, c2.totalArea);
            double maxArea = std::max(c1.totalArea, c2.totalArea);
            if (maxArea < 25.0) continue;
            if (minArea / maxArea < 0.35) continue;

            // Compute full span of vertices along c1.normal
            double minProj = std::numeric_limits<double>::max();
            double maxProj = std::numeric_limits<double>::lowest();
            for (const auto& v : verts) {
                double pr = v.X() * c1.normal.X() + v.Y() * c1.normal.Y() + v.Z() * c1.normal.Z();
                minProj = std::min(minProj, pr);
                maxProj = std::max(maxProj, pr);
            }
            double span = maxProj - minProj;
            // If geometry extends way beyond the two planes (e.g. a boss or bent flange), penalize
            double spanRatio = (span > 1e-6) ? (thick / span) : 0.0;
            if (spanRatio < 0.70) continue;

            double score = (c1.totalArea + c2.totalArea) * spanRatio;
            if (score > bestScore) {
                bestScore = score;
                best.found = true;
                best.normal = c1.normal;
                best.thickness = thick;
                best.areaPos = c1.totalArea;
                best.areaNeg = c2.totalArea;
                best.offsetPos = d1;
                best.offsetNeg = d2;
                best.spanAlongNormal = span;
                best.posFaces = c1.faces;
                best.negFaces = c2.faces;

                double midD = 0.5 * (d1 + d2);
                gp_Pnt avgCenter(
                    0.5 * (c1.weightedCenter.X() + c2.weightedCenter.X()),
                    0.5 * (c1.weightedCenter.Y() + c2.weightedCenter.Y()),
                    0.5 * (c1.weightedCenter.Z() + c2.weightedCenter.Z())
                );
                double curD = avgCenter.X() * c1.normal.X() +
                              avgCenter.Y() * c1.normal.Y() +
                              avgCenter.Z() * c1.normal.Z();
                best.midOrigin = gp_Pnt(
                    avgCenter.X() + (midD - curD) * c1.normal.X(),
                    avgCenter.Y() + (midD - curD) * c1.normal.Y(),
                    avgCenter.Z() + (midD - curD) * c1.normal.Z()
                );
            }
        }
    }
    return best;
}

void collectPlanesAndCylinders(const TopoDS_Shape& shape,
                               std::vector<PlaneCluster>& planeClusters,
                               std::vector<CylinderSummary>& cylinders,
                               double& totalSurfaceArea,
                               double& totalPlanarArea,
                               double& totalCylArea) {
    totalSurfaceArea = 0.0;
    totalPlanarArea = 0.0;
    totalCylArea = 0.0;

    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
        TopoDS_Face face = TopoDS::Face(exp.Current());
        GProp_GProps fProps;
        BRepGProp::SurfaceProperties(face, fProps, Standard_False, Standard_True);
        double area = std::abs(fProps.Mass());
        if (area < 1e-4) continue;
        totalSurfaceArea += area;
        gp_Pnt fCenter = fProps.CentreOfMass();

        BRepAdaptor_Surface surf(face, Standard_True);
        GeomAbs_SurfaceType stype = surf.GetType();

        if (stype == GeomAbs_Plane) {
            totalPlanarArea += area;
            gp_Pln pln = surf.Plane();
            gp_Dir n = pln.Axis().Direction();
            if (face.Orientation() == TopAbs_REVERSED) {
                n.Reverse();
            }
            gp_Pnt loc = pln.Location();
            double offset = loc.X() * n.X() + loc.Y() * n.Y() + loc.Z() * n.Z();

            bool merged = false;
            for (auto& cl : planeClusters) {
                if (dot3(cl.normal, n) > 0.998 && std::abs(cl.offset - offset) < 0.15) {
                    double newArea = cl.totalArea + area;
                    cl.weightedCenter.SetX((cl.weightedCenter.X() * cl.totalArea + fCenter.X() * area) / newArea);
                    cl.weightedCenter.SetY((cl.weightedCenter.Y() * cl.totalArea + fCenter.Y() * area) / newArea);
                    cl.weightedCenter.SetZ((cl.weightedCenter.Z() * cl.totalArea + fCenter.Z() * area) / newArea);
                    cl.totalArea = newArea;
                    cl.faces.push_back(face);
                    merged = true;
                    break;
                }
            }
            if (!merged) {
                PlaneCluster cl;
                cl.normal = n;
                cl.offset = offset;
                cl.totalArea = area;
                cl.weightedCenter = fCenter;
                cl.faces.push_back(face);
                planeClusters.push_back(std::move(cl));
            }
        } else if (stype == GeomAbs_Cylinder) {
            totalCylArea += area;
            gp_Cylinder cyl = surf.Cylinder();
            CylinderSummary cs;
            cs.axis = cyl.Axis().Direction();
            cs.axisPoint = cyl.Axis().Location();
            cs.radius = cyl.Radius();
            cs.area = area;
            // For a standard OCCT cylinder, outward normal points away from axis;
            // REVERSED orientation means the solid is outside the cylinder => internal hole!
            cs.isInnerHole = (face.Orientation() == TopAbs_REVERSED);

            double u1, u2, v1, v2;
            BRepTools::UVBounds(face, u1, u2, v1, v2);
            cs.zMin = v1;
            cs.zMax = v2;
            cs.angularSpanRad = std::abs(u2 - u1);
            cylinders.push_back(cs);
        }
    }
}

void populateBoardGeometryFromPair(const TopoDS_Shape& shape,
                                   const ParallelPairResult& pair,
                                   const std::vector<CylinderSummary>& cylinders,
                                   BoardGeometryInfo& info) {
    info = BoardGeometryInfo{};
    info.thicknessMm = pair.thickness;
    info.planeOrigin = toVec3(pair.midOrigin);
    info.planeNormal = toVec3(pair.normal);
    info.planarAreaMm2 = std::max(pair.areaPos, pair.areaNeg);

    gp_Dir uDir, vDir;
    buildOrthonormalBasis(pair.normal, uDir, vDir);
    info.axisU = toVec3(uDir);
    info.axisV = toVec3(vDir);

    // Choose the largest face among the dominant planar face cluster for outer/inner wires
    const auto& dominantFaces = (pair.areaPos >= pair.areaNeg) ? pair.posFaces : pair.negFaces;
    double bestFaceArea = -1.0;
    TopoDS_Face mainFace;
    for (const auto& f : dominantFaces) {
        GProp_GProps fp;
        BRepGProp::SurfaceProperties(f, fp);
        if (fp.Mass() > bestFaceArea) {
            bestFaceArea = fp.Mass();
            mainFace = f;
        }
    }

    if (!mainFace.IsNull()) {
        TopoDS_Wire outerWire = BRepTools::OuterWire(mainFace);
        info.outerContour2d = sampleWireTo2D(outerWire, mainFace, pair.midOrigin, uDir, vDir);

        double uMin = std::numeric_limits<double>::max();
        double uMax = std::numeric_limits<double>::lowest();
        double vMin = std::numeric_limits<double>::max();
        double vMax = std::numeric_limits<double>::lowest();
        for (const auto& p : info.outerContour2d) {
            uMin = std::min(uMin, p.x);
            uMax = std::max(uMax, p.x);
            vMin = std::min(vMin, p.y);
            vMax = std::max(vMax, p.y);
        }
        if (uMax > uMin && vMax > vMin) {
            info.widthMm = uMax - uMin;
            info.heightMm = vMax - vMin;
        }

        for (TopExp_Explorer wExp(mainFace, TopAbs_WIRE); wExp.More(); wExp.Next()) {
            TopoDS_Wire w = TopoDS::Wire(wExp.Current());
            if (w.IsSame(outerWire)) continue;
            auto loop = sampleWireTo2D(w, mainFace, pair.midOrigin, uDir, vDir);
            if (loop.size() >= 3) {
                info.innerLoops2d.push_back(std::move(loop));
            }
        }
    }

    // Group split cylindrical faces sharing (center2d, radius) and sum angular span
    // so partial concave fillets (< 315 deg) are NOT misclassified as full-circle holes.
    struct HoleCandidate {
        Vec3 center3d{};
        Vec2 center2d{};
        double radiusMm = 0.0;
        double maxCylLen = 0.0;
        double totalAngSpanRad = 0.0;
    };
    std::vector<HoleCandidate> holeCands;
    for (const auto& c : cylinders) {
        if (!c.isInnerHole) continue;
        if (std::abs(dot3(c.axis, pair.normal)) < 0.98) continue;

        gp_Vec rel(pair.midOrigin, c.axisPoint);
        double alongN = rel.Dot(pair.normal);
        gp_Pnt proj3d(
            c.axisPoint.X() - alongN * pair.normal.X(),
            c.axisPoint.Y() - alongN * pair.normal.Y(),
            c.axisPoint.Z() - alongN * pair.normal.Z()
        );
        gp_Vec relMid(pair.midOrigin, proj3d);
        Vec2 c2d{relMid.Dot(uDir), relMid.Dot(vDir)};
        double cylLen = std::abs(c.zMax - c.zMin);

        bool merged = false;
        for (auto& cand : holeCands) {
            double dx = cand.center2d.x - c2d.x;
            double dy = cand.center2d.y - c2d.y;
            if (std::hypot(dx, dy) < 0.25 && std::abs(cand.radiusMm - c.radius) < 0.25) {
                cand.totalAngSpanRad += c.angularSpanRad;
                cand.maxCylLen = std::max(cand.maxCylLen, cylLen);
                merged = true;
                break;
            }
        }
        if (!merged) {
            HoleCandidate hc;
            hc.center3d = toVec3(proj3d);
            hc.center2d = c2d;
            hc.radiusMm = c.radius;
            hc.maxCylLen = cylLen;
            hc.totalAngSpanRad = c.angularSpanRad;
            holeCands.push_back(hc);
        }
    }

    int nextHoleId = 1;
    for (const auto& hc : holeCands) {
        if (hc.totalAngSpanRad < 5.5) continue; // ~315 deg threshold filters 90-deg fillets & 180-deg slot ends
        HoleFeature h;
        h.id = nextHoleId++;
        h.center3d = hc.center3d;
        h.axis3d = toVec3(pair.normal);
        h.center2d = hc.center2d;
        h.radiusMm = hc.radiusMm;
        h.isThrough = (hc.maxCylLen >= 0.85 * pair.thickness);
        h.keepIn = (hc.radiusMm <= 12.0);
        h.keepInWallMm = std::clamp(hc.radiusMm * 0.85, 2.5, 6.0);
        info.holes.push_back(std::move(h));
    }
}

} // namespace

bool BodyClassifier::extractBoardGeometry(const TopoDS_Shape& shape, BoardGeometryInfo& outInfo) {
    std::vector<PlaneCluster> planes;
    std::vector<CylinderSummary> cylinders;
    double totalArea = 0.0, planarArea = 0.0, cylArea = 0.0;
    collectPlanesAndCylinders(shape, planes, cylinders, totalArea, planarArea, cylArea);

    auto pair = findBestBoardPlanePair(shape, planes);
    if (!pair.found) return false;

    populateBoardGeometryFromPair(shape, pair, cylinders, outInfo);
    return true;
}

void BodyClassifier::classifyBody(const TopoDS_Shape& shape, BodyRecord& record) {
    // 1. Volume, Centroid (reusing triangulation when present avoids slow NURBS Gauss quadrature)
    GProp_GProps volProps;
    BRepGProp::VolumeProperties(shape, volProps, Standard_False, Standard_False, Standard_True);
    record.volumeMm3 = std::abs(volProps.Mass());
    record.centroid = toVec3(volProps.CentreOfMass());

    // 2. Axis-aligned bounding box
    Bnd_Box aabb;
    BRepBndLib::Add(shape, aabb, Standard_True);
    if (!aabb.IsVoid()) {
        double xmin, ymin, zmin, xmax, ymax, zmax;
        aabb.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        record.bboxMin = {xmin, ymin, zmin};
        record.bboxMax = {xmax, ymax, zmax};
    }

    // 3. Oriented Bounding Box (crucial for angled Robot tubes & boards!)
    // Use existing triangulation when present for fast OBB without expensive NURBS surface optimization
    Bnd_OBB obb;
    BRepBndLib::AddOBB(shape, obb, Standard_True, Standard_False, Standard_False);
    std::array<std::pair<double, gp_Dir>, 3> axes = {{
        {2.0 * obb.XHSize(), gp_Dir(obb.XDirection())},
        {2.0 * obb.YHSize(), gp_Dir(obb.YDirection())},
        {2.0 * obb.ZHSize(), gp_Dir(obb.ZDirection())}
    }};
    std::sort(axes.begin(), axes.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });

    double L1 = std::max(axes[0].first, 1e-6);
    double L2 = std::max(axes[1].first, 1e-6);
    double L3 = std::max(axes[2].first, 1e-6);
    record.obbExtents = {L1, L2, L3};
    double obbVol = L1 * L2 * L3;
    double fillRatio = (obbVol > 1e-6) ? (record.volumeMm3 / obbVol) : 0.0;

    // 4. Analyze planar and cylindrical faces (computes total surfaceAreaMm2 in the same single pass!)
    std::vector<PlaneCluster> planes;
    std::vector<CylinderSummary> cylinders;
    double totalSurfArea = 0.0;
    double totalPlanarArea = 0.0;
    double totalCylArea = 0.0;
    collectPlanesAndCylinders(shape, planes, cylinders, totalSurfArea, totalPlanarArea, totalCylArea);
    record.surfaceAreaMm2 = totalSurfArea;

    auto boardPair = findBestBoardPlanePair(shape, planes);

    // Count coaxial cylinder dominance along primary axis axes[0].second
    gp_Dir mainAxis = axes[0].second;
    double mainAxisCylArea = 0.0;
    double mainAxisInnerCylArea = 0.0;
    double maxOuterCylR = 0.0;
    double maxInnerCylR = 0.0;
    for (const auto& c : cylinders) {
        if (std::abs(dot3(c.axis, mainAxis)) > 0.96) {
            mainAxisCylArea += c.area;
            if (c.isInnerHole) {
                mainAxisInnerCylArea += c.area;
                maxInnerCylR = std::max(maxInnerCylR, c.radius);
            } else {
                maxOuterCylR = std::max(maxOuterCylR, c.radius);
            }
        }
    }
    double cylFraction = (record.surfaceAreaMm2 > 1e-6) ? (mainAxisCylArea / record.surfaceAreaMm2) : 0.0;

    // Check for hollow square/rectangular tube walls parallel to mainAxis:
    // A hollow prismatic tube has >= 4 large planar walls perpendicular to mainAxis (outer walls)
    // AND >= 2-4 inner parallel planar walls facing inward (so there are pairs of planes with
    // SAME normal or opposite normals at small wall thickness inside L2/L3).
    int parallelWallClusters = 0;
    double longWallArea = 0.0;
    for (const auto& cl : planes) {
        if (std::abs(dot3(cl.normal, mainAxis)) < 0.08 && cl.totalArea > 0.15 * L1 * L3) {
            parallelWallClusters++;
            longWallArea += cl.totalArea;
        }
    }

    // --- Decision Tree ---
    std::ostringstream reason;
    reason << std::fixed << std::setprecision(2);

    // Candidate A: BOARD (flat plate)
    bool isBoard = false;
    double boardConf = 0.0;
    if (boardPair.found) {
        double t = boardPair.thickness;
        double avgFaceArea = 0.5 * (boardPair.areaPos + boardPair.areaNeg);
        double slabVolRatio = (avgFaceArea * t > 1e-6) ? (record.volumeMm3 / (avgFaceArea * t)) : 0.0;
        double faceAreaFrac = (record.surfaceAreaMm2 > 1e-6)
                                  ? ((boardPair.areaPos + boardPair.areaNeg) / record.surfaceAreaMm2)
                                  : 0.0;

        // Flat plate criteria:
        // - Thin along L3 (t <= 22 mm and L2/t >= 2.2)
        // - Solid slab volume matches top/bottom face area * thickness (rules out hollow square tubes!)
        // - Top/bottom planes represent a substantial share of surface area
        if (t <= 22.0 && (L2 / t) >= 2.1 && slabVolRatio >= 0.72 && slabVolRatio <= 1.25 && faceAreaFrac >= 0.42) {
            isBoard = true;
            boardConf = 0.75;
            if (L2 / t >= 4.0) boardConf += 0.10;
            if (std::abs(slabVolRatio - 1.0) < 0.12) boardConf += 0.08;
            if (faceAreaFrac >= 0.62) boardConf += 0.05;
            boardConf = std::min(boardConf, 0.99);

            reason << "Flat board: t=" << t << "mm, L2/t=" << (L2 / t)
                   << ", V/(A*t)=" << slabVolRatio << ", faceFrac=" << faceAreaFrac;
        }
    }

    // Candidate B: SQUARE / RECTANGULAR HOLLOW TUBE
    bool isRectTube = false;
    double rectTubeConf = 0.0;
    if (!isBoard && (L1 / L2) >= 2.3 && (L2 / L3) <= 2.5) {
        // Hollow rectangular tube has >= 6 long walls (4 outer + 4 inner, or at least 6 if cut/notched)
        // and low OBB volume fill ratio (< 0.68)
        bool hasInnerAndOuterWalls = (parallelWallClusters >= 6);
        double wallAreaRatio = (record.surfaceAreaMm2 > 1e-6) ? (longWallArea / record.surfaceAreaMm2) : 0.0;
        if (hasInnerAndOuterWalls && fillRatio < 0.68 && wallAreaRatio > 0.65) {
            isRectTube = true;
            rectTubeConf = 0.85;
            if (parallelWallClusters >= 8) rectTubeConf += 0.08;
            if (L1 / L2 >= 5.0) rectTubeConf += 0.05;
            rectTubeConf = std::min(rectTubeConf, 0.98);
        }
    }

    // Candidate C: ROUND TUBE vs SHAFT / STANDOFF
    bool isRoundTube = false;
    bool isShaft = false;
    double roundConf = 0.0;
    if (!isBoard && !isRectTube && cylFraction >= 0.48 && (L2 / L3) <= 1.35 && maxOuterCylR > 0.5) {
        bool hasInnerBore = (maxInnerCylR > 0.25 && mainAxisInnerCylArea > 0.15 * mainAxisCylArea);
        double boreRatio = hasInnerBore ? (maxInnerCylR / maxOuterCylR) : 0.0;
        double slenderness = L1 / (2.0 * maxOuterCylR);

        // Long thin-walled hollow cylinder => Round Tube; solid rod or short/thick standoff => Shaft
        if (hasInnerBore && boreRatio >= 0.62 && L1 >= 100.0 && slenderness >= 4.0) {
            isRoundTube = true;
            roundConf = 0.90;
        } else {
            isShaft = true;
            roundConf = (slenderness >= 1.5) ? 0.92 : 0.72;
        }
    }

    // Populate final decision
    if (isBoard) {
        record.predictedCategory = BodyCategory::Board;
        record.confidence = boardConf;
        record.classificationReason = reason.str();
        BoardGeometryInfo binfo;
        populateBoardGeometryFromPair(shape, boardPair, cylinders, binfo);
        record.boardInfo = std::move(binfo);
    } else if (isRectTube) {
        record.predictedCategory = BodyCategory::Tube;
        record.confidence = rectTubeConf;
        std::ostringstream rs;
        rs << std::fixed << std::setprecision(2)
           << "Hollow rect tube: " << L2 << "x" << L3 << "x" << L1 << "mm, walls=" << parallelWallClusters
           << ", fill=" << fillRatio;
        record.classificationReason = rs.str();

        TubeGeometryInfo tinfo;
        tinfo.axisDir = toVec3(mainAxis);
        tinfo.center = record.centroid;
        tinfo.lengthMm = L1;
        tinfo.widthMm = L2;
        tinfo.heightMm = L3;
        tinfo.isRound = false;
        // Estimate wall thickness from fillRatio: 1 - (1 - 2t/W)(1 - 2t/H) ~ fillRatio
        double crossArea = record.volumeMm3 / L1;
        double perim = 2.0 * (L2 + L3);
        tinfo.wallThicknessMm = (perim > 1e-6) ? std::clamp(crossArea / perim, 0.5, 0.4 * L3) : 1.5;
        record.tubeInfo = tinfo;
    } else if (isRoundTube) {
        record.predictedCategory = BodyCategory::Tube;
        record.confidence = roundConf;
        std::ostringstream rs;
        rs << std::fixed << std::setprecision(2)
           << "Hollow round tube: OD=" << (2.0 * maxOuterCylR) << "mm, ID=" << (2.0 * maxInnerCylR)
           << "mm, L=" << L1 << "mm";
        record.classificationReason = rs.str();

        TubeGeometryInfo tinfo;
        tinfo.axisDir = toVec3(mainAxis);
        tinfo.center = record.centroid;
        tinfo.lengthMm = L1;
        tinfo.widthMm = 2.0 * maxOuterCylR;
        tinfo.heightMm = 2.0 * maxOuterCylR;
        tinfo.wallThicknessMm = maxOuterCylR - maxInnerCylR;
        tinfo.isRound = true;
        record.tubeInfo = tinfo;
    } else if (isShaft) {
        record.predictedCategory = BodyCategory::Shaft;
        record.confidence = roundConf;
        std::ostringstream rs;
        rs << std::fixed << std::setprecision(2)
           << "Cylindrical shaft/standoff: OD=" << (2.0 * maxOuterCylR) << "mm, L=" << L1
           << "mm, cylFrac=" << cylFraction;
        record.classificationReason = rs.str();

        ShaftGeometryInfo sinfo;
        sinfo.axisDir = toVec3(mainAxis);
        sinfo.center = record.centroid;
        sinfo.lengthMm = L1;
        sinfo.outerDiameterMm = 2.0 * maxOuterCylR;
        sinfo.innerDiameterMm = 2.0 * maxInnerCylR;
        record.shaftInfo = sinfo;
    } else {
        record.predictedCategory = BodyCategory::Other;
        record.confidence = 0.70;
        std::ostringstream rs;
        rs << std::fixed << std::setprecision(2)
           << "Other/Block: OBB=" << L1 << "x" << L2 << "x" << L3 << "mm, fill=" << fillRatio
           << ", cylFrac=" << cylFraction;
        record.classificationReason = rs.str();
    }

    record.verifiedCategory = record.predictedCategory;
    record.userVerified = false;
    // Default optimizeTarget to true for reasonably sized boards (> 1500 mm^2 planar area)
    record.optimizeTarget = (record.predictedCategory == BodyCategory::Board &&
                             record.boardInfo.has_value() &&
                             record.boardInfo->planarAreaMm2 >= 1500.0);
    classifyFabricationKind(shape, record);
}

bool BodyClassifier::detectBoardIs25D(const TopoDS_Shape& shape,
                                      const BoardGeometryInfo& board,
                                      std::string& reasonOut) {
    if (shape.IsNull() || board.thicknessMm <= 1e-4) {
        reasonOut = "Pure 2D through-thickness profile";
        return false;
    }

    const gp_Pnt orig(board.planeOrigin.x, board.planeOrigin.y, board.planeOrigin.z);
    const gp_Dir bNorm(board.planeNormal.x, board.planeNormal.y, board.planeNormal.z);
    const double halfT = 0.5 * board.thicknessMm;

    auto faceNormalZSpan = [&](const TopoDS_Shape& subShape) -> double {
        double minP = std::numeric_limits<double>::max();
        double maxP = std::numeric_limits<double>::lowest();
        int vCnt = 0;
        for (TopExp_Explorer vExp(subShape, TopAbs_VERTEX); vExp.More(); vExp.Next()) {
            gp_Pnt vp = BRep_Tool::Pnt(TopoDS::Vertex(vExp.Current()));
            double p = (vp.X() - orig.X()) * bNorm.X() +
                       (vp.Y() - orig.Y()) * bNorm.Y() +
                       (vp.Z() - orig.Z()) * bNorm.Z();
            minP = std::min(minP, p);
            maxP = std::max(maxP, p);
            vCnt++;
        }
        return (vCnt >= 2) ? (maxP - minP) : board.thicknessMm;
    };

    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
        TopoDS_Face face = TopoDS::Face(exp.Current());
        GProp_GProps fProps;
        BRepGProp::SurfaceProperties(face, fProps);
        double area = std::abs(fProps.Mass());
        if (area < 0.2) continue;
        gp_Pnt fCenter = fProps.CentreOfMass();

        BRepAdaptor_Surface surf(face, Standard_True);
        GeomAbs_SurfaceType stype = surf.GetType();

        if (stype == GeomAbs_Plane) {
            gp_Dir n = surf.Plane().Axis().Direction();
            double absDot = std::abs(dot3(n, bNorm));
            if (absDot > 0.995) {
                double z = (fCenter.X() - orig.X()) * bNorm.X() +
                           (fCenter.Y() - orig.Y()) * bNorm.Y() +
                           (fCenter.Z() - orig.Z()) * bNorm.Z();
                if (area >= 1.0 && std::abs(std::abs(z) - halfT) > 0.25) {
                    reasonOut = "2.5D stepped / recessed pocket floor face";
                    return true;
                }
            } else if (absDot > 0.05 && area >= 0.5) {
                reasonOut = "2.5D chamfered / sloped planar face";
                return true;
            }
        } else if (stype == GeomAbs_Cylinder) {
            gp_Dir ax = surf.Cylinder().Axis().Direction();
            double absDot = std::abs(dot3(ax, bNorm));
            if (absDot <= 0.985 && area >= 1.0) {
                reasonOut = "2.5D cross-drilled / side cylindrical bore";
                return true;
            }
            if (absDot > 0.985 && area >= 1.5) {
                double zSpan = faceNormalZSpan(face);
                if (zSpan < board.thicknessMm - 0.35) {
                    reasonOut = "2.5D partial-depth blind bore / pocket wall";
                    return true;
                }
            }
        } else if (stype == GeomAbs_Cone || stype == GeomAbs_Sphere || stype == GeomAbs_Torus) {
            if (area >= 0.5) {
                reasonOut = "2.5D countersink / 3D fillet / contoured feature";
                return true;
            }
        } else if (area >= 1.0) {
            double uMid = 0.5 * (surf.FirstUParameter() + surf.LastUParameter());
            double vMid = 0.5 * (surf.FirstVParameter() + surf.LastVParameter());
            gp_Pnt p;
            gp_Vec du, dv;
            surf.D1(uMid, vMid, p, du, dv);
            gp_Vec nVec = du.Crossed(dv);
            double nMag = nVec.Magnitude();
            if (nMag > 1e-9) {
                double absDot = std::abs(dot3(gp_Dir(nVec), bNorm));
                if (absDot > 0.08) {
                    reasonOut = "2.5D sculpted / drafted surface";
                    return true;
                }
            }
            if (faceNormalZSpan(face) < board.thicknessMm - 0.35) {
                reasonOut = "2.5D partial-depth contoured wall";
                return true;
            }
        }
    }

    reasonOut = "Pure 2D through-thickness profile";
    return false;
}

void BodyClassifier::classifyFabricationKind(const TopoDS_Shape& shape, BodyRecord& record) {
    if (record.verifiedCategory == BodyCategory::Tube) {
        record.fabKind = FabricationKind::TubePdf;
        record.fabInclude = true;
        record.fabReason = "Tube Drawing (A4 PDF)";
        return;
    }

    if (record.verifiedCategory == BodyCategory::Board) {
        record.fabInclude = true;
        if (record.optResult.has_value() && record.optResult->valid &&
            record.optResult->mfgModeUsed == ManufacturingMode::Pocket25D) {
            record.fabKind = FabricationKind::Board25D;
            record.fabReason = "2.5D Pocketed Board (Optimized)";
            return;
        }
        if (record.boardInfo.has_value()) {
            std::string reason;
            if (detectBoardIs25D(shape, *record.boardInfo, reason)) {
                record.fabKind = FabricationKind::Board25D;
                record.fabReason = reason;
            } else {
                record.fabKind = FabricationKind::Board2D;
                record.fabReason = (record.optResult.has_value() && record.optResult->valid)
                                       ? "2D Through-Cut Board (Optimized)"
                                       : reason;
            }
            return;
        }
        record.fabKind = FabricationKind::Board25D;
        record.fabReason = "2.5D Board (fallback)";
        return;
    }

    record.fabKind = FabricationKind::Part3D;
    record.fabInclude = true;
    record.fabReason = (record.verifiedCategory == BodyCategory::Shaft)
                           ? "3D Shaft / Turned Part"
                           : "3D Solid Part";
}

BodyMesh BodyClassifier::tessellateShape(const TopoDS_Shape& shape,
                                         int bodyId,
                                         double linearDeflectionMm,
                                         double angularDeflectionRad) {
    BodyMesh mesh;
    mesh.bodyId = bodyId;

    BRepMesh_IncrementalMesh mesher(shape, linearDeflectionMm, Standard_False, angularDeflectionRad, Standard_True);
    mesher.Perform();

    uint32_t baseVertex = 0;
    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
        TopoDS_Face face = TopoDS::Face(exp.Current());
        TopLoc_Location loc;
        Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull()) continue;

        gp_Trsf trsf = loc.Transformation();
        bool reversed = (face.Orientation() == TopAbs_REVERSED) != trsf.IsNegative();
        int nbNodes = tri->NbNodes();
        int nbTris = tri->NbTriangles();

        // Compute flat or smooth vertex normals cleanly
        std::vector<gp_Pnt> worldPts(static_cast<size_t>(nbNodes));
        std::vector<gp_Vec> accNorm(static_cast<size_t>(nbNodes), gp_Vec(0, 0, 0));

        for (int i = 1; i <= nbNodes; ++i) {
            gp_Pnt p = tri->Node(i);
            p.Transform(trsf);
            worldPts[static_cast<size_t>(i - 1)] = p;
        }

        std::vector<std::array<int, 3>> faceTris;
        faceTris.reserve(static_cast<size_t>(nbTris));
        for (int t = 1; t <= nbTris; ++t) {
            int n1, n2, n3;
            tri->Triangle(t).Get(n1, n2, n3);
            if (reversed) std::swap(n2, n3);
            faceTris.push_back({n1 - 1, n2 - 1, n3 - 1});

            const gp_Pnt& p1 = worldPts[static_cast<size_t>(n1 - 1)];
            const gp_Pnt& p2 = worldPts[static_cast<size_t>(n2 - 1)];
            const gp_Pnt& p3 = worldPts[static_cast<size_t>(n3 - 1)];
            gp_Vec fn = gp_Vec(p1, p2).Crossed(gp_Vec(p1, p3));
            accNorm[static_cast<size_t>(n1 - 1)] += fn;
            accNorm[static_cast<size_t>(n2 - 1)] += fn;
            accNorm[static_cast<size_t>(n3 - 1)] += fn;
        }

        for (int i = 0; i < nbNodes; ++i) {
            gp_Vec n = accNorm[static_cast<size_t>(i)];
            double mag = n.Magnitude();
            if (mag > 1e-12) n /= mag;
            else n = gp_Vec(0, 0, 1);

            const gp_Pnt& p = worldPts[static_cast<size_t>(i)];
            mesh.vertices.push_back(static_cast<float>(p.X()));
            mesh.vertices.push_back(static_cast<float>(p.Y()));
            mesh.vertices.push_back(static_cast<float>(p.Z()));
            mesh.vertices.push_back(static_cast<float>(n.X()));
            mesh.vertices.push_back(static_cast<float>(n.Y()));
            mesh.vertices.push_back(static_cast<float>(n.Z()));
        }

        for (const auto& ft : faceTris) {
            mesh.indices.push_back(baseVertex + static_cast<uint32_t>(ft[0]));
            mesh.indices.push_back(baseVertex + static_cast<uint32_t>(ft[1]));
            mesh.indices.push_back(baseVertex + static_cast<uint32_t>(ft[2]));
        }
        baseVertex += static_cast<uint32_t>(nbNodes);
    }

    // Extract sharp CAD edge lines for clear visual inspection
    for (TopExp_Explorer eExp(shape, TopAbs_EDGE); eExp.More(); eExp.Next()) {
        TopoDS_Edge edge = TopoDS::Edge(eExp.Current());
        if (BRep_Tool::Degenerated(edge)) continue;
        BRepAdaptor_Curve curve(edge);
        if (curve.GetType() == GeomAbs_Line) {
            gp_Pnt a = curve.Value(curve.FirstParameter());
            gp_Pnt b = curve.Value(curve.LastParameter());
            mesh.edgeLines.push_back(static_cast<float>(a.X()));
            mesh.edgeLines.push_back(static_cast<float>(a.Y()));
            mesh.edgeLines.push_back(static_cast<float>(a.Z()));
            mesh.edgeLines.push_back(static_cast<float>(b.X()));
            mesh.edgeLines.push_back(static_cast<float>(b.Y()));
            mesh.edgeLines.push_back(static_cast<float>(b.Z()));
            continue;
        }
        GCPnts_QuasiUniformDeflection sampler(curve, 0.75);
        if (sampler.IsDone() && sampler.NbPoints() >= 2) {
            int n = sampler.NbPoints();
            for (int k = 1; k < n; ++k) {
                gp_Pnt a = sampler.Value(k);
                gp_Pnt b = sampler.Value(k + 1);
                mesh.edgeLines.push_back(static_cast<float>(a.X()));
                mesh.edgeLines.push_back(static_cast<float>(a.Y()));
                mesh.edgeLines.push_back(static_cast<float>(a.Z()));
                mesh.edgeLines.push_back(static_cast<float>(b.X()));
                mesh.edgeLines.push_back(static_cast<float>(b.Y()));
                mesh.edgeLines.push_back(static_cast<float>(b.Z()));
            }
        }
    }

    return mesh;
}

} // namespace bto
