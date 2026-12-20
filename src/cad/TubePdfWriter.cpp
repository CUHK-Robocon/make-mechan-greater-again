#include "cad/TubePdfWriter.hpp"

#include <Bnd_Box.hxx>
#include <Bnd_OBB.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <HLRBRep_PolyAlgo.hxx>
#include <HLRBRep_PolyHLRToShape.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

namespace bto {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMmToPt = 72.0 / 25.4;
constexpr double kPageWmm = 210.0;
constexpr double kPageHmm = 297.0;

struct Pt2 {
    double x = 0.0;
    double y = 0.0;
};

using Polyline2D = std::vector<Pt2>;

double mmToPt(double mm) { return mm * kMmToPt; }

double dotDir(const gp_Dir& a, const gp_Dir& b) {
    return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z();
}

gp_Vec normalizeSafe(const gp_Vec& v, const gp_Vec& fallback) {
    double m = v.Magnitude();
    if (m > 1e-12) return v / m;
    return fallback;
}

gp_Dir orthoRefFor(const gp_Dir& d) {
    gp_Dir ref = (std::abs(d.Z()) < 0.9) ? gp_Dir(0.0, 0.0, 1.0) : gp_Dir(1.0, 0.0, 0.0);
    gp_Vec c = gp_Vec(ref).Crossed(gp_Vec(d));
    if (c.Magnitude() < 1e-9) {
        c = gp_Vec(0.0, 1.0, 0.0).Crossed(gp_Vec(d));
    }
    return gp_Dir(c);
}

struct PlaneWallCluster {
    gp_Dir normal;
    double area = 0.0;
};

struct RawHoleCyl {
    gp_Dir axis;
    gp_Pnt axisPoint;
    gp_Pnt midPoint;
    double radius = 0.0;
    double angularSpan = 0.0;
};

struct TubeFrame {
    gp_Dir axisL{1.0, 0.0, 0.0};
    gp_Dir axisW{0.0, 1.0, 0.0};
    gp_Dir axisH{0.0, 0.0, 1.0};
    double L = 0.0;
    double W = 0.0;
    double H = 0.0;
    bool isRound = false;
    TopoDS_Shape localShape;
};

struct TubeHole2D {
    double x = 0.0;
    double yOrZ = 0.0;
    double radius = 0.0;
    bool onPosWall = false;
    bool onNegWall = false;
};

struct TubeHolesSummary {
    std::vector<TubeHole2D> wideHoles;   // (x, y) on Z-normal faces
    std::vector<TubeHole2D> narrowHoles; // (x, z) on Y-normal faces
    std::vector<double> wideStationsX;
    std::vector<double> wideColsY;
    std::vector<double> narrowStationsX;
    std::vector<double> narrowRowsZ;
    bool flipWideZ = false;
    bool usePosYForNarrow = false;
};

std::vector<double> clusterSortedValues(std::vector<double> vals, double tolMm = 0.05) {
    std::sort(vals.begin(), vals.end());
    std::vector<double> out;
    for (double v : vals) {
        if (out.empty() || std::abs(v - out.back()) > tolMm) {
            out.push_back(v);
        }
    }
    return out;
}

void measureShapeExtents(const std::vector<gp_Pnt>& verts,
                         const gp_Dir& dir,
                         double& minOut,
                         double& maxOut) {
    minOut = std::numeric_limits<double>::max();
    maxOut = std::numeric_limits<double>::lowest();
    for (const auto& p : verts) {
        double pr = p.X() * dir.X() + p.Y() * dir.Y() + p.Z() * dir.Z();
        minOut = std::min(minOut, pr);
        maxOut = std::max(maxOut, pr);
    }
    if (verts.empty()) {
        minOut = 0.0;
        maxOut = 0.0;
    }
}

TopoDS_Shape buildTransformedLocalShape(const TopoDS_Shape& shape,
                                        const gp_Dir& axisL,
                                        const gp_Dir& axisW,
                                        const gp_Dir& axisH,
                                        double& Lout,
                                        double& Wout,
                                        double& Hout) {
    gp_Ax3 srcCs(gp_Pnt(0.0, 0.0, 0.0), axisH, axisL);
    gp_Ax3 dstCs(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0), gp_Dir(1.0, 0.0, 0.0));
    gp_Trsf rotTrsf;
    rotTrsf.SetDisplacement(srcCs, dstCs);
    BRepBuilderAPI_Transform rotXformer(shape, rotTrsf, Standard_True);
    TopoDS_Shape rotShape = rotXformer.IsDone() ? rotXformer.Shape() : shape;

    Bnd_Box box;
    BRepBndLib::AddOptimal(rotShape, box, Standard_False, Standard_False);
    if (box.IsVoid()) {
        Lout = Wout = Hout = 0.0;
        return rotShape;
    }
    double xmin = 0.0, ymin = 0.0, zmin = 0.0;
    double xmax = 0.0, ymax = 0.0, zmax = 0.0;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    Lout = std::max(0.0, xmax - xmin);
    Wout = std::max(0.0, ymax - ymin);
    Hout = std::max(0.0, zmax - zmin);

    gp_Trsf shiftTrsf;
    shiftTrsf.SetTranslation(gp_Vec(-xmin, -ymin, -zmin));
    BRepBuilderAPI_Transform shiftXformer(rotShape, shiftTrsf, Standard_True);
    return shiftXformer.IsDone() ? shiftXformer.Shape() : rotShape;
}

TubeFrame extractTubeFrame(const TopoDS_Shape& shape, const BodyRecord& record) {
    TubeFrame tf;

    std::vector<gp_Pnt> verts;
    for (TopExp_Explorer exp(shape, TopAbs_VERTEX); exp.More(); exp.Next()) {
        verts.push_back(BRep_Tool::Pnt(TopoDS::Vertex(exp.Current())));
    }

    Bnd_OBB obb;
    BRepBndLib::AddOBB(shape, obb, Standard_False, Standard_True, Standard_False);
    std::array<std::pair<double, gp_Dir>, 3> obbAxes{{
        {2.0 * obb.XHSize(), gp_Dir(obb.XDirection())},
        {2.0 * obb.YHSize(), gp_Dir(obb.YDirection())},
        {2.0 * obb.ZHSize(), gp_Dir(obb.ZDirection())}
    }};
    std::sort(obbAxes.begin(), obbAxes.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });

    gp_Dir roughL = obbAxes[0].second;
    if (record.tubeInfo.has_value()) {
        gp_Vec tv(record.tubeInfo->axisDir.x, record.tubeInfo->axisDir.y, record.tubeInfo->axisDir.z);
        if (tv.Magnitude() > 1e-6) {
            roughL = gp_Dir(tv);
        }
    }

    std::vector<PlaneWallCluster> planeClusters;
    std::vector<RawHoleCyl> allCyls;
    double totalArea = 0.0;
    double axialCylArea = 0.0;
    double maxAxialCylR = 0.0;
    gp_Dir axialCylDir = roughL;

    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
        TopoDS_Face face = TopoDS::Face(exp.Current());
        GProp_GProps fp;
        BRepGProp::SurfaceProperties(face, fp);
        double area = std::abs(fp.Mass());
        if (area < 1e-4) continue;
        totalArea += area;

        BRepAdaptor_Surface surf(face, Standard_True);
        GeomAbs_SurfaceType stype = surf.GetType();
        if (stype == GeomAbs_Plane) {
            gp_Dir n = surf.Plane().Axis().Direction();
            bool merged = false;
            for (auto& cl : planeClusters) {
                if (std::abs(dotDir(cl.normal, n)) > 0.995) {
                    cl.area += area;
                    merged = true;
                    break;
                }
            }
            if (!merged) {
                planeClusters.push_back({n, area});
            }
        } else if (stype == GeomAbs_Cylinder) {
            gp_Cylinder cyl = surf.Cylinder();
            gp_Dir ax = cyl.Axis().Direction();
            double r = cyl.Radius();
            if (std::abs(dotDir(ax, roughL)) > 0.95) {
                axialCylArea += area;
                if (r > maxAxialCylR) {
                    maxAxialCylR = r;
                    axialCylDir = ax;
                }
            } else if (face.Orientation() == TopAbs_REVERSED) {
                double u1 = 0.0, u2 = 0.0, v1 = 0.0, v2 = 0.0;
                BRepTools::UVBounds(face, u1, u2, v1, v2);
                RawHoleCyl hc;
                hc.axis = ax;
                hc.axisPoint = cyl.Axis().Location();
                hc.midPoint = surf.Value(0.5 * (u1 + u2), 0.5 * (v1 + v2));
                hc.radius = r;
                hc.angularSpan = std::abs(u2 - u1);
                allCyls.push_back(hc);
            }
        }
    }

    // Check for orthogonal planar long-wall pair perpendicular to roughL
    std::vector<PlaneWallCluster> wallClusters;
    for (const auto& cl : planeClusters) {
        if (std::abs(dotDir(cl.normal, roughL)) < 0.15) {
            wallClusters.push_back(cl);
        }
    }
    int bestA = -1, bestB = -1;
    double bestWallPairArea = 0.0;
    for (size_t i = 0; i < wallClusters.size(); ++i) {
        for (size_t j = i + 1; j < wallClusters.size(); ++j) {
            if (std::abs(dotDir(wallClusters[i].normal, wallClusters[j].normal)) < 0.05) {
                double pairArea = wallClusters[i].area + wallClusters[j].area;
                if (pairArea > bestWallPairArea) {
                    bestWallPairArea = pairArea;
                    bestA = static_cast<int>(i);
                    bestB = static_cast<int>(j);
                }
            }
        }
    }

    bool looksRound = (record.tubeInfo.has_value() && record.tubeInfo->isRound);
    if (bestA < 0 || (totalArea > 1e-6 && axialCylArea / totalArea > 0.45 && bestWallPairArea < 0.25 * totalArea)) {
        looksRound = true;
    }

    gp_Dir dirL = roughL;
    gp_Dir dirW = obbAxes[1].second;
    gp_Dir dirH = obbAxes[2].second;

    if (!looksRound && bestA >= 0 && bestB >= 0) {
        gp_Dir nA = wallClusters[static_cast<size_t>(bestA)].normal;
        gp_Vec crossL = gp_Vec(nA).Crossed(gp_Vec(wallClusters[static_cast<size_t>(bestB)].normal));
        dirL = gp_Dir(normalizeSafe(crossL, gp_Vec(roughL)));
        if (dotDir(dirL, roughL) < 0.0) dirL.Reverse();

        gp_Vec nBOrtho = gp_Vec(dirL).Crossed(gp_Vec(nA));
        gp_Dir nB = gp_Dir(normalizeSafe(nBOrtho, gp_Vec(wallClusters[static_cast<size_t>(bestB)].normal)));

        double minA = 0.0, maxA = 0.0, minB = 0.0, maxB = 0.0;
        measureShapeExtents(verts, nA, minA, maxA);
        measureShapeExtents(verts, nB, minB, maxB);
        double spanA = maxA - minA;
        double spanB = maxB - minB;

        if (std::abs(spanA - spanB) > 0.5) {
            if (spanA >= spanB) {
                dirW = nA;
                dirH = nB;
            } else {
                dirW = nB;
                dirH = nA;
            }
        } else {
            // Square tube: put the face direction with more unique hole stations onto axisH (wide vertical view)
            std::vector<double> xAlongA, xAlongB;
            for (const auto& hc : allCyls) {
                if (std::abs(dotDir(hc.axis, nA)) > 0.92) {
                    double px = hc.axisPoint.X() * dirL.X() + hc.axisPoint.Y() * dirL.Y() + hc.axisPoint.Z() * dirL.Z();
                    xAlongA.push_back(px);
                } else if (std::abs(dotDir(hc.axis, nB)) > 0.92) {
                    double px = hc.axisPoint.X() * dirL.X() + hc.axisPoint.Y() * dirL.Y() + hc.axisPoint.Z() * dirL.Z();
                    xAlongB.push_back(px);
                }
            }
            size_t cntA = clusterSortedValues(std::move(xAlongA), 0.1).size();
            size_t cntB = clusterSortedValues(std::move(xAlongB), 0.1).size();
            if (cntB > cntA) {
                dirW = nA;
                dirH = nB;
            } else {
                dirW = nB;
                dirH = nA;
            }
        }
    } else {
        looksRound = true;
        if (axialCylArea > 1e-3) {
            dirL = axialCylDir;
            if (dotDir(dirL, roughL) < 0.0) dirL.Reverse();
        }
        // Align axisH with the dominant cross-hole axis if present
        double bestHoleScore = 0.0;
        gp_Dir bestHoleDir = orthoRefFor(dirL);
        for (size_t i = 0; i < allCyls.size(); ++i) {
            if (std::abs(dotDir(allCyls[i].axis, dirL)) > 0.25) continue;
            gp_Vec perp = gp_Vec(allCyls[i].axis) - gp_Vec(dirL) * dotDir(allCyls[i].axis, dirL);
            if (perp.Magnitude() < 0.5) continue;
            gp_Dir candDir(perp);
            double score = 0.0;
            for (const auto& hc : allCyls) {
                if (std::abs(dotDir(hc.axis, candDir)) > 0.95) {
                    score += hc.angularSpan;
                }
            }
            if (score > bestHoleScore) {
                bestHoleScore = score;
                bestHoleDir = candDir;
            }
        }
        dirH = bestHoleDir;
        dirW = gp_Dir(normalizeSafe(gp_Vec(dirH).Crossed(gp_Vec(dirL)), gp_Vec(orthoRefFor(dirL))));
    }

    // Ensure right-handed orthonormal basis: axisL x axisW = axisH
    gp_Vec hVec = gp_Vec(dirL).Crossed(gp_Vec(dirW));
    if (hVec.Magnitude() < 1e-6) {
        dirW = orthoRefFor(dirL);
        hVec = gp_Vec(dirL).Crossed(gp_Vec(dirW));
    }
    dirH = gp_Dir(hVec);

    tf.axisL = dirL;
    tf.axisW = dirW;
    tf.axisH = dirH;
    tf.isRound = looksRound;
    tf.localShape = buildTransformedLocalShape(shape, dirL, dirW, dirH, tf.L, tf.W, tf.H);
    return tf;
}

TubeHolesSummary extractTubeHoles(const TubeFrame& tf) {
    TubeHolesSummary hs;
    const double maxCross = std::max(tf.W, tf.H);

    struct Cand {
        double x = 0.0;
        double yz = 0.0;
        double r = 0.0;
        double posSpan = 0.0;
        double negSpan = 0.0;
    };
    std::vector<Cand> wideCands, narrowCands;

    auto addCand = [](std::vector<Cand>& list, double x, double yz, double r, double span, bool isPos) {
        for (auto& c : list) {
            if (std::hypot(c.x - x, c.yz - yz) < 0.25 && std::abs(c.r - r) < 0.25) {
                if (isPos) c.posSpan += span;
                else c.negSpan += span;
                return;
            }
        }
        Cand c;
        c.x = x;
        c.yz = yz;
        c.r = r;
        if (isPos) c.posSpan = span;
        else c.negSpan = span;
        list.push_back(c);
    };

    for (TopExp_Explorer exp(tf.localShape, TopAbs_FACE); exp.More(); exp.Next()) {
        TopoDS_Face face = TopoDS::Face(exp.Current());
        if (face.Orientation() != TopAbs_REVERSED) continue;
        BRepAdaptor_Surface surf(face, Standard_True);
        if (surf.GetType() != GeomAbs_Cylinder) continue;

        gp_Cylinder cyl = surf.Cylinder();
        double r = cyl.Radius();
        if (r <= 0.25 || r >= 0.48 * maxCross) continue;

        gp_Dir ax = cyl.Axis().Direction();
        if (std::abs(ax.X()) >= 0.20) continue; // exclude axial bore

        double u1 = 0.0, u2 = 0.0, v1 = 0.0, v2 = 0.0;
        BRepTools::UVBounds(face, u1, u2, v1, v2);
        double angSpan = std::abs(u2 - u1);
        gp_Pnt mid = surf.Value(0.5 * (u1 + u2), 0.5 * (v1 + v2));
        gp_Pnt ap = cyl.Axis().Location();

        if (std::abs(ax.Z()) > 0.96) {
            bool isPos = (mid.Z() >= 0.5 * tf.H);
            addCand(wideCands, ap.X(), ap.Y(), r, angSpan, isPos);
        } else if (std::abs(ax.Y()) > 0.96) {
            bool isPos = (mid.Y() >= 0.5 * tf.W);
            addCand(narrowCands, ap.X(), ap.Z(), r, angSpan, isPos);
        }
    }

    int widePosCnt = 0, wideNegCnt = 0;
    for (const auto& c : wideCands) {
        if (std::max(c.posSpan, c.negSpan) < 5.2) continue;
        TubeHole2D h;
        h.x = std::clamp(c.x, 0.0, tf.L);
        h.yOrZ = std::clamp(c.yz, 0.0, tf.W);
        h.radius = c.r;
        h.onPosWall = (c.posSpan >= 5.2);
        h.onNegWall = (c.negSpan >= 5.2);
        if (h.onPosWall) widePosCnt++;
        if (h.onNegWall) wideNegCnt++;
        hs.wideHoles.push_back(h);
    }

    int narrowPosCnt = 0, narrowNegCnt = 0;
    for (const auto& c : narrowCands) {
        if (std::max(c.posSpan, c.negSpan) < 5.2) continue;
        TubeHole2D h;
        h.x = std::clamp(c.x, 0.0, tf.L);
        h.yOrZ = std::clamp(c.yz, 0.0, tf.H);
        h.radius = c.r;
        h.onPosWall = (c.posSpan >= 5.2);
        h.onNegWall = (c.negSpan >= 5.2);
        if (h.onPosWall) narrowPosCnt++;
        if (h.onNegWall) narrowNegCnt++;
        hs.narrowHoles.push_back(h);
    }

    hs.flipWideZ = (wideNegCnt > widePosCnt);
    hs.usePosYForNarrow = (narrowPosCnt > narrowNegCnt);

    std::vector<double> wx, wy, nx, nz;
    for (const auto& h : hs.wideHoles) {
        wx.push_back(h.x);
        wy.push_back(h.yOrZ);
    }
    for (const auto& h : hs.narrowHoles) {
        nx.push_back(h.x);
        nz.push_back(hs.usePosYForNarrow ? (tf.H - h.yOrZ) : h.yOrZ);
    }
    hs.wideStationsX = clusterSortedValues(std::move(wx), 0.05);
    hs.wideColsY = clusterSortedValues(std::move(wy), 0.05);
    hs.narrowStationsX = clusterSortedValues(std::move(nx), 0.05);
    hs.narrowRowsZ = clusterSortedValues(std::move(nz), 0.05);
    return hs;
}

void sampleEdgesTo2D(const TopoDS_Shape& compoundShape,
                     std::vector<Polyline2D>& outLines,
                     bool projectOrthoFromShape3D,
                     const HLRAlgo_Projector* orthoProj) {
    if (compoundShape.IsNull()) return;
    for (TopExp_Explorer exp(compoundShape, TopAbs_EDGE); exp.More(); exp.Next()) {
        TopoDS_Edge edge = TopoDS::Edge(exp.Current());
        if (BRep_Tool::Degenerated(edge)) continue;
        if (!projectOrthoFromShape3D) {
            BRepLib::BuildCurve3d(edge);
        }
        BRepAdaptor_Curve curve(edge);
        GeomAbs_CurveType ctype = curve.GetType();
        double f = curve.FirstParameter();
        double l = curve.LastParameter();

        auto mapPt = [&](const gp_Pnt& p) -> Pt2 {
            if (projectOrthoFromShape3D && orthoProj != nullptr) {
                gp_Pnt2d p2;
                orthoProj->Project(p, p2);
                return {p2.X(), p2.Y()};
            }
            return {p.X(), p.Y()};
        };

        Polyline2D poly;
        if (ctype == GeomAbs_Line) {
            poly.push_back(mapPt(curve.Value(f)));
            poly.push_back(mapPt(curve.Value(l)));
        } else if (ctype == GeomAbs_Circle) {
            int segs = 48;
            poly.reserve(static_cast<size_t>(segs) + 1);
            for (int k = 0; k <= segs; ++k) {
                double t = f + (l - f) * (static_cast<double>(k) / static_cast<double>(segs));
                poly.push_back(mapPt(curve.Value(t)));
            }
        } else {
            GCPnts_QuasiUniformDeflection sampler(curve, 0.05);
            if (sampler.IsDone() && sampler.NbPoints() >= 2) {
                int nb = sampler.NbPoints();
                poly.reserve(static_cast<size_t>(nb));
                for (int k = 1; k <= nb; ++k) {
                    poly.push_back(mapPt(sampler.Value(k)));
                }
            } else {
                int segs = 32;
                poly.reserve(static_cast<size_t>(segs) + 1);
                for (int k = 0; k <= segs; ++k) {
                    double t = f + (l - f) * (static_cast<double>(k) / static_cast<double>(segs));
                    poly.push_back(mapPt(curve.Value(t)));
                }
            }
        }
        if (poly.size() >= 2) {
            outLines.push_back(std::move(poly));
        }
    }
}

std::vector<Polyline2D> projectShapeHlr(const TopoDS_Shape& shape, const gp_Ax2& cs) {
    std::vector<Polyline2D> lines;
    HLRAlgo_Projector proj(cs);

    try {
        Handle(HLRBRep_Algo) hlr = new HLRBRep_Algo();
        hlr->Add(shape, 0);
        hlr->Projector(proj);
        hlr->Update();
        hlr->Hide();

        HLRBRep_HLRToShape extract(hlr);
        sampleEdgesTo2D(extract.VCompound(), lines, false, nullptr);
        sampleEdgesTo2D(extract.OutLineVCompound(), lines, false, nullptr);
    } catch (...) {
        lines.clear();
    }

    if (lines.empty()) {
        try {
            BRepMesh_IncrementalMesh mesher(shape, 0.10, Standard_False, 0.25, Standard_True);
            mesher.Perform();
            Handle(HLRBRep_PolyAlgo) pAlgo = new HLRBRep_PolyAlgo();
            pAlgo->Load(shape);
            pAlgo->Projector(proj);
            pAlgo->Update();
            HLRBRep_PolyHLRToShape pExtract;
            pExtract.Update(pAlgo);
            sampleEdgesTo2D(pExtract.VCompound(), lines, false, nullptr);
            sampleEdgesTo2D(pExtract.OutLineVCompound(), lines, false, nullptr);
        } catch (...) {
            lines.clear();
        }
    }

    if (lines.empty()) {
        sampleEdgesTo2D(shape, lines, true, &proj);
    }
    return lines;
}

std::string formatDim2(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f", v);
    return std::string(buf);
}

std::string escapePdfText(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (unsigned char c : s) {
        if (c == '\\' || c == '(' || c == ')') {
            out.push_back('\\');
            out.push_back(static_cast<char>(c));
        } else if (c >= 32 && c < 127) {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('_');
        }
    }
    return out;
}

double approxHelveticaWidthMm(const std::string& text, double fontPt, bool bold = false) {
    double sum = 0.0;
    for (unsigned char c : text) {
        if (c == '.' || c == ',' || c == 'i' || c == 'l' || c == 'I') sum += 0.30;
        else if (c == '1') sum += 0.50;
        else if (c == 'W' || c == 'M' || c == 'm' || c == 'w') sum += 0.80;
        else if (c == '_' || c == '-') sum += 0.52;
        else if (c >= 'A' && c <= 'Z') sum += 0.66;
        else sum += 0.55;
    }
    double ptW = sum * fontPt * (bold ? 1.06 : 1.0);
    return ptW / kMmToPt;
}

class PdfPageBuilder {
public:
    PdfPageBuilder() {
        oss_.imbue(std::locale::classic());
        oss_ << std::fixed << std::setprecision(3);
    }

    void setGeometryStyle() {
        oss_ << "0 0 0 RG 0.50 w 1 J 1 j [] 0 d\n";
    }

    void setDimStyle(double lineW = 0.28) {
        oss_ << "0.42 0.42 0.42 RG 0.42 0.42 0.42 rg " << lineW << " w 1 J 1 j [] 0 d\n";
    }

    void setCenterlineStyle() {
        oss_ << "0.50 0.50 0.50 RG 0.22 w 0 J 0 j [4 2 1 2] 0 d\n";
    }

    void setBorderStyle() {
        oss_ << "0 0 0 RG 0 0 0 rg 0.55 w 0 J 0 j [] 0 d\n";
    }

    void lineMm(double x1, double y1, double x2, double y2) {
        oss_ << mmToPt(x1) << " " << mmToPt(y1) << " m "
             << mmToPt(x2) << " " << mmToPt(y2) << " l S\n";
    }

    void rectMm(double x, double y, double w, double h) {
        oss_ << mmToPt(x) << " " << mmToPt(y) << " "
             << mmToPt(w) << " " << mmToPt(h) << " re S\n";
    }

    void drawPolylines(const std::vector<Polyline2D>& polys,
                       double offsetXmm,
                       double offsetYmm,
                       double scale,
                       bool flipY = false,
                       double flipYOffset = 0.0) {
        setGeometryStyle();
        for (const auto& poly : polys) {
            if (poly.size() < 2) continue;
            for (size_t i = 0; i < poly.size(); ++i) {
                double py = flipY ? (flipYOffset - poly[i].y) : poly[i].y;
                double px = offsetXmm + poly[i].x * scale;
                double ppy = offsetYmm + py * scale;
                oss_ << mmToPt(px) << " " << mmToPt(ppy) << (i == 0 ? " m\n" : " l\n");
            }
            oss_ << "S\n";
        }
    }

    // Filled triangular arrowhead pointing from tail toward tip (ux, uy unit direction)
    void arrowMm(double tipX, double tipY, double ux, double uy) {
        const double len = 2.35;
        const double halfW = 0.46;
        double bx = tipX - ux * len;
        double by = tipY - uy * len;
        double px = -uy * halfW;
        double py = ux * halfW;
        oss_ << mmToPt(tipX) << " " << mmToPt(tipY) << " m "
             << mmToPt(bx + px) << " " << mmToPt(by + py) << " l "
             << mmToPt(bx - px) << " " << mmToPt(by - py) << " l h f\n";
    }

    void textHorizontalMm(const std::string& txt, double x, double y, double fontPt, bool bold = false) {
        oss_ << "BT /" << (bold ? "F2" : "F1") << " " << fontPt << " Tf "
             << mmToPt(x) << " " << mmToPt(y) << " Td (" << escapePdfText(txt) << ") Tj ET\n";
    }

    // Rotated 90 deg CCW (reading bottom-to-top)
    void textVertical90Mm(const std::string& txt, double x, double y, double fontPt) {
        oss_ << "BT /F1 " << fontPt << " Tf 0 1 -1 0 "
             << mmToPt(x) << " " << mmToPt(y) << " Tm (" << escapePdfText(txt) << ") Tj ET\n";
    }

    // Horizontal dimension between x1 and x2 at dimension line Y = yDim
    void dimHorizontalMm(double x1, double yRef1,
                         double x2, double yRef2,
                         double yDim,
                         const std::string& label,
                         double fontPt = 8.5,
                         bool drawExt1 = true,
                         bool drawExt2 = true,
                         bool placeTextLeft = false) {
        setDimStyle();
        double lo = std::min(x1, x2);
        double hi = std::max(x1, x2);
        double span = hi - lo;
        double gap = 1.2;
        double over = 1.8;

        auto drawExt = [&](double x, double yRef) {
            double sgn = (yDim >= yRef) ? 1.0 : -1.0;
            lineMm(x, yRef + sgn * gap, x, yDim + sgn * over);
        };
        if (drawExt1) drawExt(x1, yRef1);
        if (drawExt2) drawExt(x2, yRef2);

        double textW = approxHelveticaWidthMm(label, fontPt);
        double textH = fontPt / kMmToPt;
        bool inside = (span >= textW + 6.5);

        if (inside) {
            lineMm(lo, yDim, hi, yDim);
            arrowMm(lo, yDim, -1.0, 0.0);
            arrowMm(hi, yDim, 1.0, 0.0);
            double tx = 0.5 * (lo + hi) - 0.5 * textW;
            double ty = yDim + 1.1;
            textHorizontalMm(label, tx, ty, fontPt);
        } else {
            double stub = 4.2;
            lineMm(lo - stub, yDim, lo, yDim);
            lineMm(lo, yDim, hi, yDim);
            lineMm(hi, yDim, hi + stub, yDim);
            arrowMm(lo, yDim, 1.0, 0.0);
            arrowMm(hi, yDim, -1.0, 0.0);
            double tx = placeTextLeft ? std::max(2.0, lo - stub - textW - 0.6) : (hi + stub + 0.8);
            double ty = yDim - 0.35 * textH;
            textHorizontalMm(label, tx, ty, fontPt);
        }
    }

    // Vertical dimension between y1 and y2 at dimension line X = xDim
    // Rotated 90 deg CCW text placed slightly left of xDim (centered vertically or above datum if tight)
    void dimVerticalMm(double xRef1, double y1,
                       double xRef2, double y2,
                       double xDim,
                       const std::string& label,
                       double fontPt = 8.5,
                       bool drawExt1 = true,
                       bool drawExt2 = true,
                       bool placeTextAboveTop = false) {
        setDimStyle();
        double lo = std::min(y1, y2);
        double hi = std::max(y1, y2);
        double span = hi - lo;
        double gap = 1.2;
        double over = 1.8;

        auto drawExt = [&](double xRef, double y) {
            double sgn = (xDim >= xRef) ? 1.0 : -1.0;
            lineMm(xRef + sgn * gap, y, xDim + sgn * over, y);
        };
        if (drawExt1) drawExt(xRef1, y1);
        if (drawExt2) drawExt(xRef2, y2);

        double textW = approxHelveticaWidthMm(label, fontPt);
        bool inside = (!placeTextAboveTop && span >= textW + 5.8);

        if (inside) {
            lineMm(xDim, lo, xDim, hi);
            arrowMm(xDim, lo, 0.0, -1.0);
            arrowMm(xDim, hi, 0.0, 1.0);
            double ty = 0.5 * (lo + hi) - 0.5 * textW;
            double tx = xDim - 1.15;
            textVertical90Mm(label, tx, ty, fontPt);
        } else {
            double stubTop = placeTextAboveTop ? 3.8 : 3.5;
            double stubBot = 3.5;
            lineMm(xDim, lo - stubBot, xDim, hi + stubTop);
            arrowMm(xDim, hi, 0.0, -1.0); // pointing down into top feature
            arrowMm(xDim, lo, 0.0, 1.0);  // pointing up into bottom feature
            double ty = hi + stubTop + 0.9;
            double tx = xDim + 0.95; // aligns rotated baseline cleanly right above extension tick
            if (xDim > 0.0) tx = xDim - 0.25;
            textVertical90Mm(label, tx, ty, fontPt);
        }
    }

    bool writePdf(const std::filesystem::path& outPath, std::string& errorOut) const {
        std::string content = oss_.str();
        std::ostringstream pdf;
        pdf.imbue(std::locale::classic());
        pdf << "%PDF-1.4\n";

        std::vector<size_t> offsets(7, 0);
        auto writeObj = [&](int id, const std::string& body) {
            offsets[static_cast<size_t>(id)] = static_cast<size_t>(pdf.tellp());
            pdf << id << " 0 obj\n" << body << "\nendobj\n";
        };

        writeObj(1, "<< /Type /Catalog /Pages 2 0 R >>");
        writeObj(2, "<< /Type /Pages /Kids [3 0 R] /Count 1 >>");
        writeObj(3, "<< /Type /Page /Parent 2 0 R /MediaBox [0.0 0.0 595.276 841.890] "
                    "/Resources << /Font << /F1 4 0 R /F2 5 0 R >> >> /Contents 6 0 R >>");
        writeObj(4, "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>");
        writeObj(5, "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>");

        {
            std::ostringstream cObj;
            cObj.imbue(std::locale::classic());
            cObj << "<< /Length " << content.size() << " >>\nstream\n"
                 << content << "endstream";
            writeObj(6, cObj.str());
        }

        size_t xrefPos = static_cast<size_t>(pdf.tellp());
        pdf << "xref\n0 7\n0000000000 65535 f \n";
        for (int id = 1; id <= 6; ++id) {
            char line[32];
            std::snprintf(line, sizeof(line), "%010zu 00000 n \n", offsets[static_cast<size_t>(id)]);
            pdf << line;
        }
        pdf << "trailer\n<< /Size 7 /Root 1 0 R >>\nstartxref\n" << xrefPos << "\n%%EOF\n";

        std::error_code ec;
        if (outPath.has_parent_path()) {
            std::filesystem::create_directories(outPath.parent_path(), ec);
        }
        std::ofstream ofs(outPath, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            errorOut = "Cannot open PDF file for writing: " + outPath.string();
            return false;
        }
        std::string bytes = pdf.str();
        ofs.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        if (!ofs.good()) {
            errorOut = "Failed writing PDF bytes to: " + outPath.string();
            return false;
        }
        return true;
    }

private:
    std::ostringstream oss_;
};

} // namespace

bool TubePdfWriter::writeTubePdf(const TopoDS_Shape& shape,
                                 const BodyRecord& record,
                                 const std::filesystem::path& outPdfPath,
                                 const TubePdfOptions& opts,
                                 std::string& errorOut) {
    if (shape.IsNull()) {
        errorOut = "Tube shape is null.";
        return false;
    }

    // 1. Canonical local tube frame & hole extraction
    TubeFrame tf = extractTubeFrame(shape, record);
    if (tf.L < 1.0 || tf.W < 0.5 || tf.H < 0.5) {
        std::ostringstream eos;
        eos << "Degenerate tube bounding dimensions (L=" << tf.L
            << ", W=" << tf.W << ", H=" << tf.H
            << ", round=" << (tf.isRound ? 1 : 0)
            << ", body=" << record.name << ").";
        errorOut = eos.str();
        return false;
    }

    TubeHolesSummary holes = extractTubeHoles(tf);
    if (holes.flipWideZ) {
        // Rotate 180 deg around axisL so the active wide face moves to +Z while X stays identical
        tf.axisW.Reverse();
        tf.axisH.Reverse();
        tf.localShape = buildTransformedLocalShape(shape, tf.axisL, tf.axisW, tf.axisH, tf.L, tf.W, tf.H);
        holes = extractTubeHoles(tf);
    }

    // 2. Project the 4 HLR views in local tube space
    // View 1: End view looking along -X -> u in [-W, 0], v in [0, H]
    gp_Ax2 csEnd(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(-1.0, 0.0, 0.0), gp_Dir(0.0, -1.0, 0.0));
    auto endLines = projectShapeHlr(tf.localShape, csEnd);
    for (auto& poly : endLines) {
        for (auto& p : poly) p.x += tf.W;
    }

    // View 2: Horizontal narrow view -> u = X in [0, L], v in [0, H]
    gp_Ax2 csHoriz = holes.usePosYForNarrow
                         ? gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0), gp_Dir(1.0, 0.0, 0.0))
                         : gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
    auto horizLines = projectShapeHlr(tf.localShape, csHoriz);
    if (holes.usePosYForNarrow) {
        for (auto& poly : horizLines) {
            for (auto& p : poly) p.y += tf.H;
        }
    }

    // View 3: Vertical wide view -> u = Y in [0, W], v = -X in [-L, 0]
    gp_Ax2 csVert(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0), gp_Dir(0.0, 1.0, 0.0));
    auto vertLines = projectShapeHlr(tf.localShape, csVert);

    // View 4: Isometric 3D view (X=0 hollow end at upper-left, +X sloping down-right at ~ -30 deg)
    gp_Dir isoN = gp_Dir(normalizeSafe(gp_Vec(-0.58, holes.usePosYForNarrow ? 0.52 : -0.52, 0.63),
                                       gp_Vec(-0.58, -0.52, 0.63)));
    gp_Vec xVec(1.0, 0.0, 0.0);
    gp_Vec eAxis = normalizeSafe(xVec - gp_Vec(isoN) * xVec.Dot(gp_Vec(isoN)), gp_Vec(0.0, 1.0, 0.0));
    gp_Vec ePerp = gp_Vec(isoN).Crossed(eAxis);
    double angRad = 30.0 * kPi / 180.0;
    gp_Vec vxVec = eAxis * std::cos(angRad) + ePerp * std::sin(angRad);
    gp_Vec vyVec = gp_Vec(isoN).Crossed(vxVec);
    if (xVec.Dot(vyVec) > 0.0) {
        vxVec = eAxis * std::cos(angRad) - ePerp * std::sin(angRad);
    }
    gp_Ax2 csIso(gp_Pnt(0.5 * tf.L, 0.5 * tf.W, 0.5 * tf.H), isoN, gp_Dir(vxVec));
    auto isoLines = projectShapeHlr(tf.localShape, csIso);

    // 3. Compute A4 Portrait layout matching 12X25_AL_part1.pdf
    const double xEndLeft = 14.0;
    const double gapEndToSide = 14.0;
    const double rightMargin = 8.0;
    const double topReserve = 20.0;
    const double vertTopTextPad = 18.0;
    const double bottomReserve = 18.0;
    const size_t nNarrowDims = holes.narrowStationsX.size();
    const double narrowDimsReserve = (nNarrowDims == 0) ? 10.0 : (8.0 + static_cast<double>(nNarrowDims) * 5.8);

    double sW = (kPageWmm - xEndLeft - gapEndToSide - rightMargin) / std::max(1.0, tf.L + tf.W);
    double sH = (kPageHmm - topReserve - narrowDimsReserve - vertTopTextPad - bottomReserve) / std::max(1.0, tf.L + tf.H);
    double S = std::clamp(std::min(sW, sH), 0.02, 1.0);

    const double wEnd = tf.W * S;
    const double hEnd = tf.H * S;
    const double wHoriz = tf.L * S;
    const double hVert = tf.L * S;

    const double yHorizBot = kPageHmm - topReserve - hEnd;
    const double xHorizLeft = xEndLeft + wEnd + gapEndToSide;
    const double yVertTop = yHorizBot - narrowDimsReserve - vertTopTextPad;
    const double yVertBot = yVertTop - hVert;

    PdfPageBuilder pdf;

    // Draw the 3 orthographic views
    pdf.drawPolylines(endLines, xEndLeft, yHorizBot, S);
    pdf.drawPolylines(horizLines, xHorizLeft, yHorizBot, S);
    pdf.drawPolylines(vertLines, xEndLeft, yVertTop, S);

    // --- End View Dimensions ---
    pdf.dimVerticalMm(xEndLeft, yHorizBot, xEndLeft, yHorizBot + hEnd,
                      xEndLeft - 4.8, formatDim2(tf.H), 8.2, true, true, false);
    pdf.dimHorizontalMm(xEndLeft, yHorizBot, xEndLeft + wEnd, yHorizBot,
                        yHorizBot - 5.2, formatDim2(tf.W), 8.2, true, true, true);

    // --- Horizontal Narrow-Face View Dimensions ---
    pdf.dimHorizontalMm(xHorizLeft, yHorizBot + hEnd, xHorizLeft + wHoriz, yHorizBot + hEnd,
                        yHorizBot + hEnd + 5.6, formatDim2(tf.L), 8.5, true, true);

    // Left cross-position dimension for narrow face
    if (!holes.narrowRowsZ.empty()) {
        double xLeftExt = xHorizLeft;
        double xZDim = xHorizLeft - 3.8;
        if (holes.narrowRowsZ.size() == 1) {
            double z0 = holes.narrowRowsZ[0];
            pdf.dimVerticalMm(xLeftExt, yHorizBot, xLeftExt, yHorizBot + z0 * S,
                              xZDim, formatDim2(z0), 8.0, true, true, false);
        } else if (holes.narrowRowsZ.size() == 2) {
            double z0 = holes.narrowRowsZ[0];
            double z1 = holes.narrowRowsZ[1];
            double centerAvg = 0.5 * (z0 + z1);
            if (std::abs(centerAvg - 0.5 * tf.H) < 0.35) {
                pdf.dimVerticalMm(xLeftExt, yHorizBot + z0 * S, xLeftExt, yHorizBot + z1 * S,
                                  xZDim, formatDim2(z1 - z0), 8.0, true, true, false);
            } else {
                pdf.dimVerticalMm(xLeftExt, yHorizBot, xLeftExt, yHorizBot + z0 * S,
                                  xZDim, formatDim2(z0), 7.8, true, true, false);
                pdf.dimVerticalMm(xLeftExt, yHorizBot, xLeftExt, yHorizBot + z1 * S,
                                  xZDim - 4.5, formatDim2(z1), 7.8, false, true, false);
            }
        } else {
            for (size_t k = 0; k < holes.narrowRowsZ.size(); ++k) {
                double zk = holes.narrowRowsZ[k];
                pdf.dimVerticalMm(xLeftExt, yHorizBot, xLeftExt, yHorizBot + zk * S,
                                  xZDim - static_cast<double>(k) * 4.5, formatDim2(zk), 7.5, k == 0, true, false);
            }
        }
    }

    // Bottom cumulative baseline X dimensions for narrow face
    if (!holes.narrowStationsX.empty()) {
        double stepY = 5.4;
        double y0 = yHorizBot - 5.8;
        for (size_t k = 0; k < holes.narrowStationsX.size(); ++k) {
            double xVal = holes.narrowStationsX[k];
            if (xVal < 0.05) continue;
            double yDim = y0 - static_cast<double>(k) * stepY;
            pdf.dimHorizontalMm(xHorizLeft, yHorizBot,
                                xHorizLeft + xVal * S, yHorizBot,
                                yDim, formatDim2(xVal), 8.2, k == 0, true);
        }
    }

    // --- Vertical Wide-Face View Centerlines & Dimensions ---
    if (!holes.wideColsY.empty()) {
        pdf.setCenterlineStyle();
        for (double yc : holes.wideColsY) {
            double xc = xEndLeft + yc * S;
            pdf.lineMm(xc, yVertBot - 2.0, xc, yVertTop + 2.0);
        }
    }

    // Vertical baseline X dimensions stacked to the right of Vertical Wide View
    double lastDimX = xEndLeft + wEnd;
    if (!holes.wideStationsX.empty()) {
        std::vector<double> stations;
        for (double xv : holes.wideStationsX) {
            if (xv >= 0.05) stations.push_back(xv);
        }
        size_t m = stations.size();
        double maxSpanRight = std::max(28.0, 112.0 - (xEndLeft + wEnd + 5.0));
        double stepX = (m > 1) ? std::min(5.6, maxSpanRight / static_cast<double>(m)) : 5.6;
        stepX = std::max(3.6, stepX);
        double fontPt = (stepX < 4.5) ? 7.0 : ((stepX < 5.1) ? 7.6 : 8.2);
        double x0 = xEndLeft + wEnd + 5.2;

        double prevAboveYEnd = -1e9;
        for (size_t k = 0; k < m; ++k) {
            double xVal = stations[k];
            double xDim = x0 + static_cast<double>(k) * stepX;
            double yFeat = yVertTop - xVal * S;
            double spanMm = yVertTop - yFeat;
            std::string lbl = formatDim2(xVal);
            double txtW = approxHelveticaWidthMm(lbl, fontPt);

            // Short upper spans match 12X25_AL_part1.pdf by placing rotated text cleanly above yVertTop
            bool shortUpper = (spanMm < txtW + 6.0) && (k < 4 || spanMm < 12.0);
            if (shortUpper && yVertTop + 4.0 + txtW < yHorizBot - narrowDimsReserve + 12.0) {
                if (xDim - lastDimX >= 0.0 || prevAboveYEnd < 0) {
                    pdf.dimVerticalMm(xEndLeft + wEnd, yVertTop,
                                      xEndLeft + wEnd, yFeat,
                                      xDim, lbl, fontPt, k == 0, true, true);
                    prevAboveYEnd = yVertTop + 4.0 + txtW;
                } else {
                    pdf.dimVerticalMm(xEndLeft + wEnd, yVertTop,
                                      xEndLeft + wEnd, yFeat,
                                      xDim, lbl, fontPt, k == 0, true, true);
                }
            } else {
                pdf.dimVerticalMm(xEndLeft + wEnd, yVertTop,
                                  xEndLeft + wEnd, yFeat,
                                  xDim, lbl, fontPt, k == 0, true, false);
            }
            lastDimX = xDim;
        }
    }

    // Bottom horizontal cross-dimension across wide-face hole columns
    if (!holes.wideColsY.empty()) {
        double yCrossDim = yVertBot - 5.2;
        if (holes.wideColsY.size() == 1) {
            double yc = holes.wideColsY[0];
            pdf.dimHorizontalMm(xEndLeft, yVertBot, xEndLeft + yc * S, yVertBot,
                                yCrossDim, formatDim2(yc), 8.2, true, true);
        } else if (holes.wideColsY.size() == 2) {
            double y0 = holes.wideColsY[0];
            double y1 = holes.wideColsY[1];
            double avg = 0.5 * (y0 + y1);
            if (std::abs(avg - 0.5 * tf.W) < 0.35) {
                pdf.dimHorizontalMm(xEndLeft + y0 * S, yVertBot, xEndLeft + y1 * S, yVertBot,
                                    yCrossDim, formatDim2(y1 - y0), 8.2, true, true);
            } else {
                pdf.dimHorizontalMm(xEndLeft, yVertBot, xEndLeft + y0 * S, yVertBot,
                                    yCrossDim, formatDim2(y0), 7.8, true, true);
                pdf.dimHorizontalMm(xEndLeft, yVertBot, xEndLeft + y1 * S, yVertBot,
                                    yCrossDim - 5.2, formatDim2(y1), 7.8, false, true);
            }
        } else {
            for (size_t k = 0; k < holes.wideColsY.size(); ++k) {
                double yk = holes.wideColsY[k];
                pdf.dimHorizontalMm(xEndLeft, yVertBot, xEndLeft + yk * S, yVertBot,
                                    yCrossDim - static_cast<double>(k) * 5.0,
                                    formatDim2(yk), 7.5, k == 0, true);
            }
        }
    }

    // --- Bottom-Right Corner Title Box ---
    const double boxX = 118.0;
    const double boxY = 10.0;
    const double boxW = 84.0;
    const double boxH = 22.0;
    pdf.setBorderStyle();
    pdf.rectMm(boxX, boxY, boxW, boxH);

    std::string titleText = opts.partTitle;
    if (titleText.empty()) {
        std::string nm = record.name.empty() ? "Tube" : record.name;
        int qty = std::max(1, opts.quantity);
        titleText = "X" + std::to_string(qty) + "_" + nm;
    }

    double titleFontPt = 13.0;
    const double maxTitleW = boxW - 6.0;
    while (titleFontPt > 7.2 && approxHelveticaWidthMm(titleText, titleFontPt, true) > maxTitleW) {
        titleFontPt -= 0.4;
    }
    double tw = approxHelveticaWidthMm(titleText, titleFontPt, true);
    if (tw <= maxTitleW) {
        double tx = boxX + 0.5 * (boxW - tw);
        double ty = boxY + 0.5 * boxH - 0.35 * (titleFontPt / kMmToPt);
        pdf.textHorizontalMm(titleText, tx, ty, titleFontPt, true);
    } else {
        // Two-line wrap if extremely long part name
        size_t splitAt = titleText.size() / 2;
        size_t us = titleText.find('_', std::min<size_t>(4, titleText.size() / 3));
        if (us != std::string::npos && us + 1 < titleText.size()) {
            splitAt = us + 1;
        }
        std::string line1 = titleText.substr(0, splitAt);
        std::string line2 = titleText.substr(splitAt);
        double f2 = 8.5;
        while (f2 > 6.2 && (approxHelveticaWidthMm(line1, f2, true) > maxTitleW ||
                            approxHelveticaWidthMm(line2, f2, true) > maxTitleW)) {
            f2 -= 0.4;
        }
        double w1 = approxHelveticaWidthMm(line1, f2, true);
        double w2 = approxHelveticaWidthMm(line2, f2, true);
        pdf.textHorizontalMm(line1, boxX + 0.5 * (boxW - w1), boxY + 0.5 * boxH + 1.5, f2, true);
        pdf.textHorizontalMm(line2, boxX + 0.5 * (boxW - w2), boxY + 0.5 * boxH - 3.6, f2, true);
    }

    // --- Isometric 3D HLR View ---
    if (!isoLines.empty()) {
        double minX = std::numeric_limits<double>::max();
        double maxX = std::numeric_limits<double>::lowest();
        double minY = std::numeric_limits<double>::max();
        double maxY = std::numeric_limits<double>::lowest();
        for (const auto& poly : isoLines) {
            for (const auto& p : poly) {
                minX = std::min(minX, p.x);
                maxX = std::max(maxX, p.x);
                minY = std::min(minY, p.y);
                maxY = std::max(maxY, p.y);
            }
        }
        double isoW = std::max(1e-3, maxX - minX);
        double isoH = std::max(1e-3, maxY - minY);

        double isoLeft = std::min(std::max(xEndLeft + wEnd + 18.0, lastDimX + 6.0), 124.0);
        double isoRight = 202.0;
        double isoBot = boxY + boxH + 10.0;
        double isoTop = std::max(isoBot + 35.0, yHorizBot - narrowDimsReserve - 4.0);
        double availW = std::max(25.0, isoRight - isoLeft);
        double availH = std::max(25.0, isoTop - isoBot);
        double isoScale = std::min(availW / isoW, availH / isoH) * 0.92;

        double drawW = isoW * isoScale;
        double drawH = isoH * isoScale;
        double ox = isoLeft + 0.5 * (availW - drawW) - minX * isoScale;
        double oy = isoBot + 0.5 * (availH - drawH) - minY * isoScale;
        pdf.drawPolylines(isoLines, ox, oy, isoScale);
    }

    return pdf.writePdf(outPdfPath, errorOut);
}

} // namespace bto
