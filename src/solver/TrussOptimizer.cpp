#include "solver/TrussOptimizer.hpp"

#include "solver/FeaSolver.hpp"
#include "solver/Mesh2D.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepGProp.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_JoinType.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <utility>
#include <vector>

namespace bto {

namespace {

constexpr double kPi = 3.14159265358979323846;

double cross2(const Vec2& a, const Vec2& b, const Vec2& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

double dist2(const Vec2& a, const Vec2& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

double polygonSignedArea(const std::vector<Vec2>& poly) {
    const size_t n = poly.size();
    if (n < 3) return 0.0;
    double s = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        s += a.x * b.y - b.x * a.y;
    }
    return 0.5 * s;
}

Vec2 polygonCentroid(const std::vector<Vec2>& poly) {
    Vec2 c{0.0, 0.0};
    if (poly.empty()) return c;
    for (const auto& p : poly) { c.x += p.x; c.y += p.y; }
    c.x /= static_cast<double>(poly.size());
    c.y /= static_cast<double>(poly.size());
    return c;
}

// Signed perpendicular distance from symmetry line (origin, unit dir)
// Positive side is to the left of dir: normal = (-dir.y, dir.x)
double signedDistToAxis(const Vec2& p, const SymmetryAxis2D& ax) {
    double nx = -ax.dir.y;
    double ny =  ax.dir.x;
    return (p.x - ax.origin.x) * nx + (p.y - ax.origin.y) * ny;
}

Vec2 reflectPointAcrossAxis(const Vec2& p, const SymmetryAxis2D& ax) {
    double nx = -ax.dir.y;
    double ny =  ax.dir.x;
    double sd = (p.x - ax.origin.x) * nx + (p.y - ax.origin.y) * ny;
    return {p.x - 2.0 * sd * nx, p.y - 2.0 * sd * ny};
}

Vec2 projectPointOntoAxis(const Vec2& p, const SymmetryAxis2D& ax) {
    double nx = -ax.dir.y;
    double ny =  ax.dir.x;
    double sd = (p.x - ax.origin.x) * nx + (p.y - ax.origin.y) * ny;
    return {p.x - sd * nx, p.y - sd * ny};
}

Vec2 rotatePointAround(const Vec2& p, const Vec2& center, double cosA, double sinA) {
    double dx = p.x - center.x;
    double dy = p.y - center.y;
    return {center.x + dx * cosA - dy * sinA,
            center.y + dx * sinA + dy * cosA};
}

std::vector<Vec2> rotatePolygonAround(const std::vector<Vec2>& poly, const Vec2& center, double angleRad) {
    double c = std::cos(angleRad);
    double s = std::sin(angleRad);
    std::vector<Vec2> out;
    out.reserve(poly.size());
    for (const auto& p : poly) {
        out.push_back(rotatePointAround(p, center, c, s));
    }
    return out;
}

std::vector<Vec2> reflectPolygonAcrossAxis(const std::vector<Vec2>& poly, const SymmetryAxis2D& ax) {
    std::vector<Vec2> out;
    out.reserve(poly.size());
    for (const auto& p : poly) out.push_back(reflectPointAcrossAxis(p, ax));
    std::reverse(out.begin(), out.end()); // reflection reverses winding; restore CCW
    return out;
}

std::vector<Vec2> simplifyBoundary(const std::vector<Vec2>& poly, double minEdgeLen, double colinearCos) {
    if (poly.size() <= 4) return poly;
    std::vector<Vec2> tmp;
    for (const auto& p : poly) {
        if (tmp.empty() || dist2(tmp.back(), p) >= minEdgeLen) {
            tmp.push_back(p);
        }
    }
    if (tmp.size() >= 2 && dist2(tmp.front(), tmp.back()) < minEdgeLen) {
        tmp.pop_back();
    }
    if (tmp.size() <= 3) return tmp;

    std::vector<Vec2> out;
    const size_t n = tmp.size();
    for (size_t i = 0; i < n; ++i) {
        const Vec2& prev = tmp[(i + n - 1) % n];
        const Vec2& cur  = tmp[i];
        const Vec2& next = tmp[(i + 1) % n];
        Vec2 d1{cur.x - prev.x, cur.y - prev.y};
        Vec2 d2{next.x - cur.x, next.y - cur.y};
        double l1 = std::hypot(d1.x, d1.y);
        double l2 = std::hypot(d2.x, d2.y);
        if (l1 < 1e-6 || l2 < 1e-6) continue;
        double c = (d1.x * d2.x + d1.y * d2.y) / (l1 * l2);
        if (c < colinearCos) {
            out.push_back(cur);
        }
    }
    return (out.size() >= 3) ? out : tmp;
}

std::vector<Vec2> clipPolygonHalfPlane(const std::vector<Vec2>& poly,
                                       const Vec2& origin,
                                       const Vec2& normal) {
    std::vector<Vec2> out;
    const size_t n = poly.size();
    if (n < 3) return out;

    auto eval = [&](const Vec2& p) {
        return (p.x - origin.x) * normal.x + (p.y - origin.y) * normal.y;
    };

    for (size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        double da = eval(a);
        double db = eval(b);
        bool inA = (da >= 0.0);
        bool inB = (db >= 0.0);

        if (inA && inB) {
            out.push_back(b);
        } else if (inA && !inB) {
            double t = da / (da - db + 1e-18);
            out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
        } else if (!inA && inB) {
            double t = da / (da - db + 1e-18);
            out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
            out.push_back(b);
        }
    }
    return out;
}

std::vector<Vec2> cleanPolygon(const std::vector<Vec2>& poly, double eps = 0.25) {
    std::vector<Vec2> out;
    for (const auto& p : poly) {
        if (out.empty() || dist2(out.back(), p) > eps) {
            out.push_back(p);
        }
    }
    if (out.size() >= 2 && dist2(out.front(), out.back()) <= eps) {
        out.pop_back();
    }
    if (out.size() >= 3 && polygonSignedArea(out) < 0.0) {
        std::reverse(out.begin(), out.end());
    }
    return out;
}

bool isStrictlyConvexCCW(const std::vector<Vec2>& poly) {
    const size_t n = poly.size();
    if (n < 3) return false;
    for (size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        const Vec2& c = poly[(i + 2) % n];
        if (cross2(a, b, c) <= 1e-4) return false;
    }
    return true;
}

double minTriangleAngleDeg(const Vec2& a, const Vec2& b, const Vec2& c) {
    double l1 = dist2(a, b);
    double l2 = dist2(b, c);
    double l3 = dist2(c, a);
    if (l1 < 1e-6 || l2 < 1e-6 || l3 < 1e-6) return 0.0;
    auto ang = [](double x, double y, double opp) {
        double cosV = std::clamp((x * x + y * y - opp * opp) / (2.0 * x * y), -1.0, 1.0);
        return std::acos(cosV) * (180.0 / kPi);
    };
    return std::min({ang(l1, l3, l2), ang(l1, l2, l3), ang(l2, l3, l1)});
}

double minInradius(const std::vector<Vec2>& poly) {
    if (poly.size() < 3) return 0.0;
    Vec2 c = polygonCentroid(poly);
    double rMin = 1e9;
    const size_t n = poly.size();
    for (size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        double l = dist2(a, b);
        if (l < 1e-6) continue;
        double d = cross2(a, b, c) / l;
        rMin = std::min(rMin, d);
    }
    return rMin;
}

// Exact Minkowski Opening for convex polygons (erode R_min -> dilate R_min with exact arcs)
std::vector<Vec2> applyMinRadiusOpeningConvex(const std::vector<Vec2>& poly,
                                              double minRadiusMm,
                                              double minCoreAreaMm2 = 0.5) {
    if (poly.size() < 3) return {};
    if (minRadiusMm <= 0.05) return poly;

    std::vector<Vec2> core = poly;
    const size_t n = poly.size();
    for (size_t i = 0; i < n && core.size() >= 3; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        double len = dist2(a, b);
        if (len < 1e-6) continue;
        Vec2 nIn{-(b.y - a.y) / len, (b.x - a.x) / len};
        Vec2 orig{a.x + minRadiusMm * nIn.x, a.y + minRadiusMm * nIn.y};
        core = clipPolygonHalfPlane(core, orig, nIn);
    }

    core = cleanPolygon(core, 0.08);
    if (core.size() < 3) return {};
    if (std::abs(polygonSignedArea(core)) < minCoreAreaMm2) return {};

    const size_t m = core.size();
    std::vector<Vec2> out;
    out.reserve(m * 10);

    std::vector<Vec2> edgeNormals(m);
    for (size_t i = 0; i < m; ++i) {
        const Vec2& a = core[i];
        const Vec2& b = core[(i + 1) % m];
        double len = dist2(a, b);
        if (len < 1e-9) edgeNormals[i] = {1.0, 0.0};
        else edgeNormals[i] = {(b.y - a.y) / len, -(b.x - a.x) / len};
    }

    for (size_t i = 0; i < m; ++i) {
        const Vec2& v = core[i];
        const Vec2& nPrev = edgeNormals[(i + m - 1) % m];
        const Vec2& nNext = edgeNormals[i];

        double a1 = std::atan2(nPrev.y, nPrev.x);
        double a2 = std::atan2(nNext.y, nNext.x);
        double da = a2 - a1;
        while (da < 0.0) da += 2.0 * kPi;
        while (da >= 2.0 * kPi) da -= 2.0 * kPi;

        int segs = std::max(4, static_cast<int>(std::ceil(da / (kPi / 30.0))));
        for (int s = 0; s <= segs; ++s) {
            double ang = a1 + da * (static_cast<double>(s) / static_cast<double>(segs));
            Vec2 pt{v.x + minRadiusMm * std::cos(ang), v.y + minRadiusMm * std::sin(ang)};
            if (out.empty() || dist2(out.back(), pt) > 1e-3) {
                out.push_back(pt);
            }
        }
    }
    if (out.size() >= 2 && dist2(out.front(), out.back()) <= 1e-3) {
        out.pop_back();
    }
    return out;
}

// --- OpenCASCADE 2D Helpers (for arbitrary concave/convex combined pocket building!) ---
TopoDS_Wire makeOcctWire2D(const std::vector<Vec2>& poly) {
    BRepBuilderAPI_MakePolygon mp;
    Vec2 prev{1e30, 1e30};
    int cnt = 0;
    for (const auto& p : poly) {
        if (cnt == 0 || dist2(prev, p) > 1e-3) {
            mp.Add(gp_Pnt(p.x, p.y, 0.0));
            prev = p;
            cnt++;
        }
    }
    if (cnt < 3) return TopoDS_Wire();
    mp.Close();
    return mp.IsDone() ? mp.Wire() : TopoDS_Wire();
}

TopoDS_Face makeOcctFace2D(const std::vector<Vec2>& poly) {
    auto ccw = cleanPolygon(poly, 0.05);
    if (ccw.size() < 3) return TopoDS_Face();
    TopoDS_Wire w = makeOcctWire2D(ccw);
    if (w.IsNull()) return TopoDS_Face();
    BRepBuilderAPI_MakeFace mf(w, Standard_True);
    return mf.IsDone() ? mf.Face() : TopoDS_Face();
}

TopoDS_Face makeOcctDisk2D(const Vec2& center, double radius) {
    gp_Circ circ(gp_Ax2(gp_Pnt(center.x, center.y, 0.0), gp_Dir(0, 0, 1)), radius);
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(circ).Edge();
    TopoDS_Wire w = BRepBuilderAPI_MakeWire(e).Wire();
    return BRepBuilderAPI_MakeFace(w, Standard_True).Face();
}

std::vector<Vec2> sampleOcctWire2D(const TopoDS_Wire& wire) {
    std::vector<Vec2> pts;
    BRepTools_WireExplorer exp(wire);
    for (; exp.More(); exp.Next()) {
        TopoDS_Edge edge = exp.Current();
        if (BRep_Tool::Degenerated(edge)) continue;
        BRepAdaptor_Curve curve(edge);
        GCPnts_QuasiUniformDeflection sampler(curve, 0.025);
        bool reversed = (edge.Orientation() == TopAbs_REVERSED);
        bool isCurved = (curve.GetType() != GeomAbs_Line);
        if (isCurved && (!sampler.IsDone() || sampler.NbPoints() < 10)) {
            int n = 10;
            double u0 = curve.FirstParameter();
            double u1 = curve.LastParameter();
            for (int k = 0; k < n; ++k) {
                double t = static_cast<double>(k) / static_cast<double>(n);
                double u = reversed ? (u1 - t * (u1 - u0)) : (u0 + t * (u1 - u0));
                gp_Pnt p = curve.Value(u);
                if (pts.empty() || std::hypot(pts.back().x - p.X(), pts.back().y - p.Y()) > 1e-3) {
                    pts.push_back({p.X(), p.Y()});
                }
            }
        } else if (sampler.IsDone() && sampler.NbPoints() >= 2) {
            int n = sampler.NbPoints();
            for (int k = 1; k < n; ++k) {
                int idx = reversed ? (n - k + 1) : k;
                gp_Pnt p = sampler.Value(idx);
                if (pts.empty() || std::hypot(pts.back().x - p.X(), pts.back().y - p.Y()) > 1e-3) {
                    pts.push_back({p.X(), p.Y()});
                }
            }
        }
    }
    // Gentle collinear deduplication along straight segments without flattening curves
    if (pts.size() >= 6) {
        std::vector<Vec2> filtered;
        filtered.reserve(pts.size());
        const size_t n = pts.size();
        for (size_t i = 0; i < n; ++i) {
            if (filtered.empty()) {
                filtered.push_back(pts[i]);
                continue;
            }
            const Vec2& a = filtered.back();
            const Vec2& b = pts[i];
            const Vec2& c = pts[(i + 1) % n];
            double vx = c.x - a.x, vy = c.y - a.y;
            double l = std::hypot(vx, vy);
            if (l > 1e-6) {
                double err = std::abs((b.x - a.x) * vy - (b.y - a.y) * vx) / l;
                if (err < 0.015) continue;
            }
            filtered.push_back(b);
        }
        if (filtered.size() >= 3) pts = std::move(filtered);
    }
    if (pts.size() >= 3 && polygonSignedArea(pts) < 0.0) {
        std::reverse(pts.begin(), pts.end());
    }
    return pts;
}

// Exact OpenCASCADE 2D Boolean + Minkowski Opening pocket builder (works for ANY convex or concave
// raw polygon, wraps smoothly around circular bolt bosses & large cutouts, strictly obeys
// Outer Boundary Dist, Hole Boundary Dist, Rib Width, and guaranteed Min Cutout Radius R_min!).
std::vector<Vec2> buildCncPocketOcct2D(const std::vector<Vec2>& poly,
                                       const BoardGeometryInfo& board,
                                       const BoardOptSetup& setup) {
    const double rimKeep    = std::max(0.5, setup.config.edgeKeepInMm);
    const double holeMargin = std::max(0.5, setup.config.holeMarginMm);
    const double ribWidth   = std::max(1.5, setup.config.minRibWidthMm);
    const double toolR      = std::max(0.2, setup.config.cncToolRadiusMm);
    const double minPocketArea = std::max(10.0, 1.15 * kPi * toolR * toolR);

    auto pickLargestWire = [](const TopoDS_Shape& shape, double& areaOut) -> TopoDS_Wire {
        TopoDS_Wire bestW;
        areaOut = 0.0;
        for (TopExp_Explorer exp(shape, TopAbs_WIRE); exp.More(); exp.Next()) {
            TopoDS_Wire w = TopoDS::Wire(exp.Current());
            BRepBuilderAPI_MakeFace mf(w, Standard_True);
            if (!mf.IsDone()) continue;
            GProp_GProps gp;
            BRepGProp::SurfaceProperties(mf.Face(), gp);
            double a = std::abs(gp.Mass());
            if (a > areaOut) { areaOut = a; bestW = w; }
        }
        return bestW;
    };

    auto pickLargestFace = [](const TopoDS_Shape& shape, double& areaOut) -> TopoDS_Face {
        TopoDS_Face bestF;
        areaOut = 0.0;
        for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
            TopoDS_Face f = TopoDS::Face(exp.Current());
            GProp_GProps gp;
            BRepGProp::SurfaceProperties(f, gp);
            double a = std::abs(gp.Mass());
            if (a > areaOut) { areaOut = a; bestF = f; }
        }
        return bestF;
    };

    try {
        TopoDS_Wire rawW = makeOcctWire2D(poly);
        if (rawW.IsNull()) return {};

        // 1. Inset raw polygon by -0.5 * ribWidth (creates exact half-rib clearance to neighbor pockets)
        BRepOffsetAPI_MakeOffset insetOp(rawW, GeomAbs_JoinType::GeomAbs_Intersection);
        insetOp.Perform(-0.5 * ribWidth);
        if (!insetOp.IsDone() || insetOp.Shape().IsNull()) return {};

        double a1 = 0.0;
        TopoDS_Wire insetW = pickLargestWire(insetOp.Shape(), a1);
        if (insetW.IsNull() || a1 < minPocketArea) return {};

        BRepBuilderAPI_MakeFace mfInit(insetW, Standard_True);
        if (!mfInit.IsDone()) return {};
        TopoDS_Shape curShape = mfInit.Face();

        // 2. Enforce exact Outer Boundary Dist by subtracting the outer-rim band
        //    (equivalently, intersecting with outerContour2d inset by -rimKeep)
        if (rimKeep > 0.5 * ribWidth && board.outerContour2d.size() >= 3) {
            TopoDS_Wire outerBoardW = makeOcctWire2D(cleanPolygon(board.outerContour2d, 0.2));
            if (!outerBoardW.IsNull()) {
                BRepOffsetAPI_MakeOffset rimOp(outerBoardW, GeomAbs_Arc);
                rimOp.Perform(-rimKeep);
                if (rimOp.IsDone() && !rimOp.Shape().IsNull()) {
                    double ra = 0.0;
                    TopoDS_Wire rimW = pickLargestWire(rimOp.Shape(), ra);
                    if (!rimW.IsNull() && ra > minPocketArea) {
                        BRepBuilderAPI_MakeFace rimFace(rimW, Standard_True);
                        if (rimFace.IsDone()) {
                            // Keep only the part inside the inset outer boundary:
                            // curShape - (outerBoard - rimFace) OR direct BRepAlgoAPI_Cut with hole disks below.
                            // Using BRepAlgoAPI_Cut(curShape, outerBand) or checking bbox:
                            BRepBuilderAPI_MakeFace fullBoardFace(outerBoardW, Standard_True);
                            if (fullBoardFace.IsDone()) {
                                BRepAlgoAPI_Cut bandOp(fullBoardFace.Face(), rimFace.Face());
                                bandOp.Build();
                                if (bandOp.IsDone() && !bandOp.Shape().IsNull()) {
                                    BRepAlgoAPI_Cut trimRim(curShape, bandOp.Shape());
                                    trimRim.Build();
                                    if (trimRim.IsDone() && !trimRim.Shape().IsNull()) {
                                        curShape = trimRim.Shape();
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // 3. Subtract exact circular keep-in bosses around EVERY hole (1.5x-2.0x D or fixed margin)
        for (const auto& h : board.holes) {
            double rKeep = effectiveHoleKeepInRadius(h, setup.config);
            TopoDS_Face disk = makeOcctDisk2D(h.center2d, rKeep);
            BRepAlgoAPI_Cut cut(curShape, disk);
            cut.Build();
            if (cut.IsDone() && !cut.Shape().IsNull()) curShape = cut.Shape();
        }
        for (const auto& reg : setup.customRegions) {
            if (reg.isVoid) continue;
            TopoDS_Face disk = makeOcctDisk2D(reg.center2d, reg.radiusMm);
            BRepAlgoAPI_Cut cut(curShape, disk);
            cut.Build();
            if (cut.IsDone() && !cut.Shape().IsNull()) curShape = cut.Shape();
        }

        double aCut = 0.0;
        TopoDS_Face cutFace = pickLargestFace(curShape, aCut);
        if (cutFace.IsNull() || aCut < minPocketArea) return {};

        // 4. Exact CNC Morphological Opening: Erode(-toolR) -> Dilate(+toolR, GeomAbs_Arc)
        //    Guarantees every corner has R >= toolR and eliminates unmachinable narrow tips!
        TopoDS_Wire outerW = BRepTools::OuterWire(cutFace);
        BRepOffsetAPI_MakeOffset erodeOp(outerW, GeomAbs_Arc);
        erodeOp.Perform(-toolR);
        if (!erodeOp.IsDone() || erodeOp.Shape().IsNull()) return {};

        double aCore = 0.0;
        TopoDS_Wire coreW = pickLargestWire(erodeOp.Shape(), aCore);
        if (coreW.IsNull() || aCore < 0.35) return {};

        BRepOffsetAPI_MakeOffset dilateOp(coreW, GeomAbs_Arc);
        dilateOp.Perform(+toolR);
        if (!dilateOp.IsDone() || dilateOp.Shape().IsNull()) return {};

        double aFinal = 0.0;
        TopoDS_Wire finalW = pickLargestWire(dilateOp.Shape(), aFinal);
        if (finalW.IsNull() || aFinal < minPocketArea) return {};

        return sampleOcctWire2D(finalW);
    } catch (...) {
        return {};
    }
}

// Builds a CNC-safe filleted pocket contour from ANY raw (convex or concave) cell polygon!
std::vector<Vec2> buildCncPocketFromRawCell(const std::vector<Vec2>& rawPoly,
                                            const BoardGeometryInfo& board,
                                            const BoardOptSetup& setup,
                                            const std::vector<Vec2>& simpleOuter,
                                            const std::vector<bool>& edgeIsOuterFlags,
                                            bool forceOcct2D = false) {
    const double rimKeep    = std::max(0.5, setup.config.edgeKeepInMm);
    const double holeMargin = std::max(0.5, setup.config.holeMarginMm);
    const double ribWidth   = std::max(1.5, setup.config.minRibWidthMm);
    const double toolR      = std::max(0.2, setup.config.cncToolRadiusMm);
    const double minPocketArea = std::max(10.0, 1.15 * kPi * toolR * toolR);

    auto poly = cleanPolygon(rawPoly, 0.15);
    if (poly.size() < 3) return {};

    // When forceOcct2D is set (e.g. combining adjacent contours) or polygon is concave,
    // use exact OCCT 2D Boolean + Offset so circular hole wraps and concave merges are exact!
    if (forceOcct2D || !isStrictlyConvexCCW(poly)) {
        auto occtCut = buildCncPocketOcct2D(poly, board, setup);
        if (occtCut.size() >= 3) return occtCut;
        if (!isStrictlyConvexCCW(poly)) return {};
    }

    // Fast exact path for convex polygons (triangles & convex quads)
    if (isStrictlyConvexCCW(poly)) {
        std::vector<Vec2> clipped = poly;
        for (size_t k = 0; k < poly.size() && clipped.size() >= 3; ++k) {
            const Vec2& a = poly[k];
            const Vec2& b = poly[(k + 1) % poly.size()];
            double len = dist2(a, b);
            if (len < 1e-6) continue;

            bool isOuter = (k < edgeIsOuterFlags.size() && edgeIsOuterFlags[k]);
            Vec2 mid{0.5 * (a.x + b.x), 0.5 * (a.y + b.y)};
            if (Mesh2D::distanceToPolygonBoundary(mid, board.outerContour2d) <= rimKeep + 1.5) {
                isOuter = true;
            }

            double inset = isOuter ? std::max(rimKeep, 0.5 * ribWidth) : (0.5 * ribWidth);
            Vec2 nIn{-(b.y - a.y) / len, (b.x - a.x) / len};
            Vec2 orig{a.x + inset * nIn.x, a.y + inset * nIn.y};
            clipped = clipPolygonHalfPlane(clipped, orig, nIn);
        }
        if (clipped.size() < 3) return {};

        // Clip against nearby outer boundary edges
        Vec2 cellCenter = polygonCentroid(clipped);
        if (rimKeep > 0.0 && simpleOuter.size() >= 3) {
            bool outerIsCCW = (polygonSignedArea(simpleOuter) > 0.0);
            for (size_t i = 0; i < simpleOuter.size() && clipped.size() >= 3; ++i) {
                const Vec2& a = simpleOuter[i];
                const Vec2& b = simpleOuter[(i + 1) % simpleOuter.size()];
                double len = dist2(a, b);
                if (len < 1e-6) continue;
                bool nearSeg = false;
                for (const auto& v : clipped) {
                    double vx = b.x - a.x, vy = b.y - a.y;
                    double t = std::clamp(((v.x - a.x) * vx + (v.y - a.y) * vy) / (len * len), 0.0, 1.0);
                    if (std::hypot(v.x - (a.x + t * vx), v.y - (a.y + t * vy)) < rimKeep + 0.5) {
                        nearSeg = true; break;
                    }
                }
                if (!nearSeg) continue;
                Vec2 nIn = outerIsCCW ? Vec2{-(b.y - a.y) / len, (b.x - a.x) / len}
                                      : Vec2{(b.y - a.y) / len, -(b.x - a.x) / len};
                if ((cellCenter.x - a.x) * nIn.x + (cellCenter.y - a.y) * nIn.y > 0.0) {
                    clipped = clipPolygonHalfPlane(clipped, {a.x + rimKeep * nIn.x, a.y + rimKeep * nIn.y}, nIn);
                }
            }
        }
        if (clipped.size() < 3) return {};

        // Clip against every hole keep-in circle
        cellCenter = polygonCentroid(clipped);
        for (const auto& h : board.holes) {
            double rKeep = effectiveHoleKeepInRadius(h, setup.config);
            double d = dist2(cellCenter, h.center2d);
            if (d < 1e-4) return {};
            bool needsClip = false;
            for (const auto& v : clipped) {
                if (dist2(v, h.center2d) < rKeep + 0.5) { needsClip = true; break; }
            }
            if (!needsClip) continue;

            double baseAng = std::atan2(cellCenter.y - h.center2d.y, cellCenter.x - h.center2d.x);
            std::vector<double> offsets = (h.radiusMm > 10.0)
                                              ? std::vector<double>{-0.42, -0.21, 0.0, 0.21, 0.42}
                                              : std::vector<double>{0.0};
            for (double da : offsets) {
                double ang = baseAng + da;
                Vec2 nOut{std::cos(ang), std::sin(ang)};
                clipped = clipPolygonHalfPlane(clipped, {h.center2d.x + rKeep * nOut.x, h.center2d.y + rKeep * nOut.y}, nOut);
                if (clipped.size() < 3) return {};
            }
            cellCenter = polygonCentroid(clipped);
        }

        // Clip against custom user Keep-In regions
        for (const auto& reg : setup.customRegions) {
            if (reg.isVoid) continue;
            bool needsClip = false;
            for (const auto& v : clipped) {
                if (dist2(v, reg.center2d) < reg.radiusMm + 0.5) { needsClip = true; break; }
            }
            if (!needsClip) continue;
            double d = dist2(cellCenter, reg.center2d);
            if (d < 1e-4) return {};
            Vec2 nOut{(cellCenter.x - reg.center2d.x) / d, (cellCenter.y - reg.center2d.y) / d};
            clipped = clipPolygonHalfPlane(clipped, {reg.center2d.x + reg.radiusMm * nOut.x, reg.center2d.y + reg.radiusMm * nOut.y}, nOut);
            if (clipped.size() < 3) return {};
            cellCenter = polygonCentroid(clipped);
        }

        clipped = cleanPolygon(clipped, 0.30);
        if (clipped.size() < 3) return {};
        if (std::abs(polygonSignedArea(clipped)) < minPocketArea) return {};
        if (minInradius(clipped) < std::max(0.75 * toolR, 1.0)) return {};

        Vec2 fc = polygonCentroid(clipped);
        if (!Mesh2D::pointInPolygon(fc, board.outerContour2d)) return {};
        if (Mesh2D::distanceToPolygonBoundary(fc, board.outerContour2d) < rimKeep * 0.9) return {};

        auto opened = applyMinRadiusOpeningConvex(clipped, toolR, 0.5);
        if (opened.size() >= 3 && std::abs(polygonSignedArea(opened)) >= minPocketArea) {
            return opened;
        }
        return {};
    }
    return buildCncPocketOcct2D(poly, board, setup);
}

// --- Bowyer-Watson 2D Delaunay Triangulation ---
struct Tri {
    int a, b, c;
};

bool inCircumcircle(const Vec2& p, const Vec2& a, const Vec2& b, const Vec2& c) {
    Vec2 bb = b, cc = c;
    if (cross2(a, bb, cc) < 0.0) std::swap(bb, cc);

    double ax = a.x - p.x, ay = a.y - p.y;
    double bx = bb.x - p.x, by = bb.y - p.y;
    double cx = cc.x - p.x, cy = cc.y - p.y;

    double det = (ax * ax + ay * ay) * (bx * cy - cx * by)
               - (bx * bx + by * by) * (ax * cy - cx * ay)
               + (cx * cx + cy * cy) * (ax * by - bx * ay);
    return det > 1e-9;
}

std::vector<Tri> delaunayTriangulate(const std::vector<Vec2>& inputPts) {
    const int n = static_cast<int>(inputPts.size());
    if (n < 3) return {};

    double minX = 1e18, maxX = -1e18, minY = 1e18, maxY = -1e18;
    for (const auto& p : inputPts) {
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
    }
    double dmax = std::max(maxX - minX, maxY - minY);
    if (dmax < 1e-6) return {};
    double midX = 0.5 * (minX + maxX);
    double midY = 0.5 * (minY + maxY);

    std::vector<Vec2> pts = inputPts;
    pts.push_back({midX - 20.0 * dmax, midY - dmax});
    pts.push_back({midX,               midY + 20.0 * dmax});
    pts.push_back({midX + 20.0 * dmax, midY - dmax});

    std::vector<Tri> tris;
    tris.push_back({n, n + 1, n + 2});

    for (int i = 0; i < n; ++i) {
        std::vector<Tri> bad;
        std::vector<Tri> good;
        bad.reserve(tris.size());
        good.reserve(tris.size());

        for (const auto& t : tris) {
            if (inCircumcircle(pts[static_cast<size_t>(i)],
                               pts[static_cast<size_t>(t.a)],
                               pts[static_cast<size_t>(t.b)],
                               pts[static_cast<size_t>(t.c)])) {
                bad.push_back(t);
            } else {
                good.push_back(t);
            }
        }

        std::map<std::pair<int, int>, int> edgeCount;
        auto addEdge = [&](int u, int v) {
            if (u > v) std::swap(u, v);
            edgeCount[{u, v}]++;
        };
        for (const auto& t : bad) {
            addEdge(t.a, t.b);
            addEdge(t.b, t.c);
            addEdge(t.c, t.a);
        }

        for (const auto& [e, cnt] : edgeCount) {
            if (cnt == 1) {
                int u = e.first, v = e.second;
                if (cross2(pts[static_cast<size_t>(u)], pts[static_cast<size_t>(v)], pts[static_cast<size_t>(i)]) < 0.0) {
                    std::swap(u, v);
                }
                good.push_back({u, v, i});
            }
        }
        tris = std::move(good);
    }

    std::vector<Tri> result;
    result.reserve(tris.size());
    for (const auto& t : tris) {
        if (t.a < n && t.b < n && t.c < n) {
            if (cross2(pts[static_cast<size_t>(t.a)], pts[static_cast<size_t>(t.b)], pts[static_cast<size_t>(t.c)]) > 1e-6) {
                result.push_back(t);
            }
        }
    }
    return result;
}

// Proper segment intersection (excluding shared endpoints)
bool segmentsProperlyCross(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    double c1 = cross2(a, b, c);
    double c2 = cross2(a, b, d);
    double c3 = cross2(c, d, a);
    double c4 = cross2(c, d, b);
    return ((c1 > 1e-6 && c2 < -1e-6) || (c1 < -1e-6 && c2 > 1e-6)) &&
           ((c3 > 1e-6 && c4 < -1e-6) || (c3 < -1e-6 && c4 > 1e-6));
}

// Simple ear-clipping triangulator for a small polygon cavity produced during constrained edge insertion
void earClipCavity(const std::vector<int>& ring, const std::vector<Vec2>& pts, std::vector<Tri>& out) {
    std::vector<int> poly = ring;
    if (poly.size() < 3) return;
    // Ensure CCW
    std::vector<Vec2> p2;
    for (int id : poly) p2.push_back(pts[static_cast<size_t>(id)]);
    if (polygonSignedArea(p2) < 0.0) std::reverse(poly.begin(), poly.end());

    int guard = 0;
    while (poly.size() > 3 && guard++ < 500) {
        bool clipped = false;
        const size_t n = poly.size();
        for (size_t i = 0; i < n; ++i) {
            int ia = poly[(i + n - 1) % n];
            int ib = poly[i];
            int ic = poly[(i + 1) % n];
            const Vec2& A = pts[static_cast<size_t>(ia)];
            const Vec2& B = pts[static_cast<size_t>(ib)];
            const Vec2& C = pts[static_cast<size_t>(ic)];
            if (cross2(A, B, C) <= 1e-6) continue;

            bool hasInside = false;
            for (size_t j = 0; j < n; ++j) {
                int id = poly[j];
                if (id == ia || id == ib || id == ic) continue;
                const Vec2& P = pts[static_cast<size_t>(id)];
                if (cross2(A, B, P) >= -1e-6 && cross2(B, C, P) >= -1e-6 && cross2(C, A, P) >= -1e-6) {
                    hasInside = true;
                    break;
                }
            }
            if (!hasInside) {
                out.push_back({ia, ib, ic});
                poly.erase(poly.begin() + static_cast<ptrdiff_t>(i));
                clipped = true;
                break;
            }
        }
        if (!clipped) break;
    }
    if (poly.size() == 3) {
        out.push_back({poly[0], poly[1], poly[2]});
    }
}

// Enforces a user-requested hole-to-hole edge (u, v) in a Delaunay triangulation
void enforceConstrainedEdge(std::vector<Tri>& tris, const std::vector<Vec2>& pts, int u, int v) {
    if (u == v || u < 0 || v < 0) return;
    // Already present?
    for (const auto& t : tris) {
        auto has = [&](int x) { return t.a == x || t.b == x || t.c == x; };
        if (has(u) && has(v)) return;
    }

    const Vec2& pu = pts[static_cast<size_t>(u)];
    const Vec2& pv = pts[static_cast<size_t>(v)];

    // Find all triangles that have an edge crossing (u, v)
    std::vector<Tri> kept;
    std::vector<Tri> crossed;
    kept.reserve(tris.size());

    for (const auto& t : tris) {
        const int vs[3] = {t.a, t.b, t.c};
        bool hits = false;
        for (int k = 0; k < 3; ++k) {
            int e1 = vs[k], e2 = vs[(k + 1) % 3];
            if (e1 == u || e1 == v || e2 == u || e2 == v) continue;
            if (segmentsProperlyCross(pu, pv, pts[static_cast<size_t>(e1)], pts[static_cast<size_t>(e2)])) {
                hits = true;
                break;
            }
        }
        if (hits) crossed.push_back(t);
        else kept.push_back(t);
    }
    if (crossed.empty()) return;

    // Collect cavity boundary edges (edges appearing once among crossed triangles)
    std::map<std::pair<int, int>, int> ec;
    auto addE = [&](int a, int b) { if (a > b) std::swap(a, b); ec[{a, b}]++; };
    for (const auto& t : crossed) { addE(t.a, t.b); addE(t.b, t.c); addE(t.c, t.a); }

    std::map<int, std::vector<int>> adj;
    for (const auto& [e, cnt] : ec) {
        if (cnt == 1) {
            adj[e.first].push_back(e.second);
            adj[e.second].push_back(e.first);
        }
    }

    // Walk the closed cavity boundary ring starting at u
    if (adj.find(u) == adj.end() || adj.find(v) == adj.end()) return;
    std::vector<int> ring;
    ring.push_back(u);
    int prev = -1;
    int cur = u;
    for (size_t step = 0; step < adj.size() + 2; ++step) {
        int next = -1;
        for (int nb : adj[cur]) {
            if (nb != prev) { next = nb; break; }
        }
        if (next < 0 || next == u) break;
        ring.push_back(next);
        prev = cur;
        cur = next;
    }

    auto itV = std::find(ring.begin(), ring.end(), v);
    if (itV == ring.end() || ring.size() < 4) return;
    size_t posV = static_cast<size_t>(itV - ring.begin());

    // Split ring into left cavity [0..posV] and right cavity [posV..end, 0]
    std::vector<int> leftPoly(ring.begin(), ring.begin() + static_cast<ptrdiff_t>(posV + 1));
    std::vector<int> rightPoly(ring.begin() + static_cast<ptrdiff_t>(posV), ring.end());
    rightPoly.push_back(ring.front());

    earClipCavity(leftPoly, pts, kept);
    earClipCavity(rightPoly, pts, kept);
    tris = std::move(kept);
}

bool pointInsideBoardSolid(const Vec2& pt, const BoardGeometryInfo& board, double holeMargin = 0.0) {
    if (!Mesh2D::pointInPolygon(pt, board.outerContour2d)) return false;
    for (const auto& h : board.holes) {
        if (h.radiusMm > 10.0) {
            if (dist2(pt, h.center2d) < h.radiusMm - holeMargin) return false;
        }
    }
    for (const auto& loop : board.innerLoops2d) {
        if (std::abs(polygonSignedArea(loop)) > 250.0 && Mesh2D::pointInPolygon(pt, loop)) {
            return false;
        }
    }
    return true;
}

bool segmentInsideBoard(const Vec2& a, const Vec2& b, const BoardGeometryInfo& board) {
    for (double t : {0.25, 0.50, 0.75}) {
        Vec2 p{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
        bool nearOuter = (Mesh2D::distanceToPolygonBoundary(p, board.outerContour2d) <= 0.8);
        if (!nearOuter && !Mesh2D::pointInPolygon(p, board.outerContour2d)) return false;
        for (const auto& h : board.holes) {
            if (h.radiusMm > 10.0 && dist2(p, h.center2d) < h.radiusMm - 0.5) {
                return false;
            }
        }
    }
    return true;
}

} // namespace

// --- Automatic 2D Reflection Symmetry Axis Detection ---
SymmetryAxis2D TrussOptimizer::detectSymmetryAxis(const BoardGeometryInfo& board) {
    SymmetryAxis2D best;
    if (board.outerContour2d.size() < 3) return best;

    // Resample outer contour evenly for accurate reflection Chamfer error
    std::vector<Vec2> samples;
    const auto& outer = board.outerContour2d;
    double perim = 0.0;
    for (size_t i = 0; i < outer.size(); ++i) {
        perim += dist2(outer[i], outer[(i + 1) % outer.size()]);
    }
    double step = std::max(1.5, perim / 140.0);
    for (size_t i = 0; i < outer.size(); ++i) {
        const Vec2& a = outer[i];
        const Vec2& b = outer[(i + 1) % outer.size()];
        double l = dist2(a, b);
        int n = std::max(1, static_cast<int>(std::ceil(l / step)));
        for (int k = 0; k < n; ++k) {
            double t = static_cast<double>(k) / static_cast<double>(n);
            samples.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
        }
    }

    // Candidate pivot centers: board contour centroid + any large central cutout center
    std::vector<Vec2> pivots;
    pivots.push_back(polygonCentroid(samples));
    for (const auto& h : board.holes) {
        if (h.radiusMm > 10.0) pivots.push_back(h.center2d);
    }

    auto evalAxis = [&](const Vec2& origin, double angleRad) -> double {
        SymmetryAxis2D ax;
        ax.valid = true;
        ax.origin = origin;
        ax.dir = {std::cos(angleRad), std::sin(angleRad)};

        double outerSum = 0.0;
        for (const auto& p : samples) {
            Vec2 r = reflectPointAcrossAxis(p, ax);
            outerSum += Mesh2D::distanceToPolygonBoundary(r, outer);
        }
        double outerErr = outerSum / static_cast<double>(std::max<size_t>(1, samples.size()));

        double holeErr = 0.0;
        if (!board.holes.empty()) {
            double hSum = 0.0;
            for (const auto& h : board.holes) {
                Vec2 rh = reflectPointAcrossAxis(h.center2d, ax);
                double bestD = 1e9;
                for (const auto& h2 : board.holes) {
                    if (std::abs(h.radiusMm - h2.radiusMm) <= std::max(1.5, 0.25 * h.radiusMm)) {
                        bestD = std::min(bestD, dist2(rh, h2.center2d));
                    }
                }
                hSum += std::min(bestD, 25.0);
            }
            holeErr = hSum / static_cast<double>(board.holes.size());
        }
        return 0.65 * outerErr + 0.35 * holeErr;
    };

    double bestScore = 1e9;
    Vec2 bestOrig = pivots.front();
    double bestAng = 0.0;

    for (const auto& piv : pivots) {
        for (int deg = 0; deg < 180; deg += 2) {
            double rad = deg * (kPi / 180.0);
            double sc = evalAxis(piv, rad);
            if (sc < bestScore) {
                bestScore = sc;
                bestOrig = piv;
                bestAng = rad;
            }
        }
    }

    // Local fine refinement around best angle & perpendicular offset
    Vec2 curOrig = bestOrig;
    double curAng = bestAng;
    for (int dDeg = -8; dDeg <= 8; ++dDeg) {
        double rad = curAng + dDeg * (0.25 * kPi / 180.0);
        double nx = -std::sin(rad), ny = std::cos(rad);
        for (int dOff = -8; dOff <= 8; ++dOff) {
            double off = dOff * 0.35;
            Vec2 o{curOrig.x + off * nx, curOrig.y + off * ny};
            double sc = evalAxis(o, rad);
            if (sc < bestScore) {
                bestScore = sc;
                bestOrig = o;
                bestAng = rad;
            }
        }
    }

    double maxDim = std::max(board.widthMm, board.heightMm);
    double acceptTol = std::max(2.5, 0.038 * maxDim);

    // Check circularity & N-fold rotational symmetry around contour center (or concentric large bore)
    Vec2 rotCenter = pivots.front();
    for (const auto& h : board.holes) {
        if (h.radiusMm > 10.0 && dist2(h.center2d, rotCenter) <= std::max(2.0, 0.03 * maxDim)) {
            rotCenter = h.center2d;
            break;
        }
    }

    double rMean = 0.0;
    for (const auto& p : samples) rMean += dist2(p, rotCenter);
    rMean /= static_cast<double>(std::max<size_t>(1, samples.size()));
    double maxRadDev = 0.0;
    for (const auto& p : samples) {
        maxRadDev = std::max(maxRadDev, std::abs(dist2(p, rotCenter) - rMean));
    }
    bool isCircularOuter = (rMean > 3.0 && maxRadDev <= std::max(0.8, 0.035 * rMean));

    std::vector<const HoleFeature*> offCenterHoles;
    for (const auto& h : board.holes) {
        if (dist2(h.center2d, rotCenter) > std::max(1.5, 0.25 * h.radiusMm)) {
            offCenterHoles.push_back(&h);
        }
    }

    auto evalRotOrder = [&](int orderN, double& errOut) -> bool {
        if (orderN < 2) return false;
        double ang = (2.0 * kPi) / static_cast<double>(orderN);
        double c = std::cos(ang), s = std::sin(ang);

        double outerSum = 0.0;
        for (const auto& p : samples) {
            Vec2 rp = rotatePointAround(p, rotCenter, c, s);
            outerSum += Mesh2D::distanceToPolygonBoundary(rp, outer);
        }
        double outerErr = outerSum / static_cast<double>(std::max<size_t>(1, samples.size()));

        double holeErr = 0.0;
        double holeMax = 0.0;
        if (!offCenterHoles.empty()) {
            for (const auto* h : offCenterHoles) {
                Vec2 rh = rotatePointAround(h->center2d, rotCenter, c, s);
                double bestD = 1e9;
                for (const auto* h2 : offCenterHoles) {
                    if (std::abs(h->radiusMm - h2->radiusMm) <= std::max(1.5, 0.25 * h->radiusMm)) {
                        bestD = std::min(bestD, dist2(rh, h2->center2d));
                    }
                }
                holeErr += bestD;
                holeMax = std::max(holeMax, bestD);
            }
            holeErr /= static_cast<double>(offCenterHoles.size());
        }

        errOut = offCenterHoles.empty() ? outerErr : (0.65 * outerErr + 0.35 * holeErr);
        return (outerErr <= acceptTol && holeMax <= acceptTol);
    };

    int detectedRot = 1;
    double detectedRotErr = maxRadDev;
    if (isCircularOuter && offCenterHoles.empty()) {
        detectedRot = 0; // infinite symmetry lines (pure circle / concentric ring)
        detectedRotErr = maxRadDev;
    } else {
        const int candidateOrders[] = {12, 8, 6, 5, 4, 3, 2};
        for (int ord : candidateOrders) {
            double err = 0.0;
            if (evalRotOrder(ord, err)) {
                detectedRot = ord;
                detectedRotErr = err;
                break;
            }
        }
    }

    best.isCircular = isCircularOuter;
    best.detectedRotOrder = detectedRot;

    if (bestScore <= acceptTol) {
        best.valid = true;
        best.origin = (isCircularOuter || detectedRot != 1) ? rotCenter : bestOrig;
        if (detectedRot >= 2 && !offCenterHoles.empty()) {
            const HoleFeature* firstH = offCenterHoles.front();
            double aH = std::atan2(firstH->center2d.y - rotCenter.y, firstH->center2d.x - rotCenter.x);
            best.dir = {std::cos(aH), std::sin(aH)};
        } else {
            best.dir = {std::cos(bestAng), std::sin(bestAng)};
        }
        best.errorMm = bestScore;
    } else if (isCircularOuter || detectedRot != 1) {
        best.valid = true;
        best.origin = rotCenter;
        if (!offCenterHoles.empty()) {
            const HoleFeature* firstH = offCenterHoles.front();
            double aH = std::atan2(firstH->center2d.y - rotCenter.y, firstH->center2d.x - rotCenter.x);
            best.dir = {std::cos(aH), std::sin(aH)};
        } else {
            best.dir = {0.0, 1.0};
        }
        best.errorMm = detectedRotErr;
    } else {
        best.valid = false;
        best.origin = bestOrig;
        best.dir = {std::cos(bestAng), std::sin(bestAng)};
        best.errorMm = bestScore;
    }
    return best;
}

bool TrussOptimizer::optimizeBoard(const BoardGeometryInfo& board,
                                   const BoardOptSetup& setup,
                                   TopOptResult& resultOut,
                                   std::string& errorOut) {
    auto tStart = std::chrono::steady_clock::now();

    if (board.outerContour2d.size() < 3) {
        errorOut = "Board has no valid 2D outer contour.";
        return false;
    }

    Mesh2D mesh;
    if (!Mesh2D::build(board, setup, mesh, errorOut)) {
        return false;
    }

    // Determine symmetry axis (custom user line OR auto-detected!)
    SymmetryAxis2D sym;
    if (setup.config.useCustomSymmetry && setup.config.customSymmetryAxis.valid) {
        sym = setup.config.customSymmetryAxis;
    } else {
        sym = detectSymmetryAxis(board);
    }
    const bool useSym = (setup.config.enforceSymmetry && sym.valid);
    const bool useRotSym = (useSym && setup.config.useRotationalSymmetry && setup.config.rotationalSymmetryLines >= 2);
    const int rotN = useRotSym ? std::clamp(setup.config.rotationalSymmetryLines, 2, 12) : 1;

    const double rimKeep    = std::max(0.5, setup.config.edgeKeepInMm);
    const double holeMargin = std::max(0.5, setup.config.holeMarginMm);
    const double ribWidth   = std::max(1.5, setup.config.minRibWidthMm);
    const double minNodeDist = std::max(6.0, ribWidth * 1.5);
    const auto simpleOuter = simplifyBoundary(board.outerContour2d, 2.0, 0.96);

    std::vector<TrussPocketCell> finalCells;
    std::vector<std::vector<Vec2>> finalCutouts;
    std::vector<std::pair<Vec2, Vec2>> trussLines;

    if (useRotSym) {
        // --- N-FOLD ROTATIONAL & DIHEDRAL SYMMETRY (Circular Disks, Hubs, Flanges, Wedges) ---
        Vec2 rotCenter = sym.origin;
        double theta0 = std::atan2(sym.dir.y, sym.dir.x) + setup.config.rotationalAngleDeg * (kPi / 180.0);
        sym.dir = {std::cos(theta0), std::sin(theta0)};
        sym.detectedRotOrder = rotN;

        const double toolR = std::max(0.2, setup.config.cncToolRadiusMm);
        const double minPocketArea = std::max(10.0, 1.15 * kPi * toolR * toolR);
        const double dPhi = (2.0 * kPi) / static_cast<double>(rotN);

        double maxR = 20.0;
        for (const auto& p : board.outerContour2d) {
            maxR = std::max(maxR, dist2(p, rotCenter));
        }
        double rOuterBound = maxR + 12.0;

        // Build primary radial sector polygon [theta0, theta0 + dPhi] inset by 0.5*ribWidth on both spoke edges
        std::vector<Vec2> sectorPoly;
        {
            int arcSegs = std::max(10, 48 / rotN);
            sectorPoly.push_back(rotCenter);
            for (int s = 0; s <= arcSegs; ++s) {
                double a = theta0 + dPhi * (static_cast<double>(s) / static_cast<double>(arcSegs));
                sectorPoly.push_back({rotCenter.x + rOuterBound * std::cos(a),
                                      rotCenter.y + rOuterBound * std::sin(a)});
            }
            // Inset inward by 0.5*ribWidth along both spoke boundaries (works for all N >= 2!)
            Vec2 n0{-std::sin(theta0), std::cos(theta0)};
            Vec2 n1{ std::sin(theta0 + dPhi), -std::cos(theta0 + dPhi)};
            sectorPoly = clipPolygonHalfPlane(sectorPoly,
                                              {rotCenter.x + 0.5 * ribWidth * n0.x, rotCenter.y + 0.5 * ribWidth * n0.y},
                                              n0);
            sectorPoly = clipPolygonHalfPlane(sectorPoly,
                                              {rotCenter.x + 0.5 * ribWidth * n1.x, rotCenter.y + 0.5 * ribWidth * n1.y},
                                              n1);
        }

        // Helper: intersect sector face with board design domain + rotated keep-ins, and apply CNC R_min opening
        auto buildAndReplicateSectorCell = [&](const std::vector<Vec2>& rawSectorCell, int groupId) {
            if (rawSectorCell.size() < 3) return;
            try {
                TopoDS_Wire secW = makeOcctWire2D(rawSectorCell);
                if (secW.IsNull()) return;
                BRepBuilderAPI_MakeFace mfSec(secW, Standard_True);
                if (!mfSec.IsDone()) return;
                TopoDS_Shape curShape = mfSec.Face();

                // Intersect with outer board contour inset by edgeKeepInMm
                if (board.outerContour2d.size() >= 3) {
                    TopoDS_Wire outerBoardW = makeOcctWire2D(cleanPolygon(board.outerContour2d, 0.15));
                    if (!outerBoardW.IsNull()) {
                        BRepBuilderAPI_MakeFace fullBoardFace(outerBoardW, Standard_True);
                        TopoDS_Shape validRimShape;
                        if (rimKeep > 0.25) {
                            BRepOffsetAPI_MakeOffset rimOp(outerBoardW, GeomAbs_Arc);
                            rimOp.Perform(-rimKeep);
                            if (rimOp.IsDone() && !rimOp.Shape().IsNull()) {
                                double bestA = 0.0;
                                TopoDS_Wire bestW;
                                for (TopExp_Explorer exp(rimOp.Shape(), TopAbs_WIRE); exp.More(); exp.Next()) {
                                    TopoDS_Wire w = TopoDS::Wire(exp.Current());
                                    BRepBuilderAPI_MakeFace mf(w, Standard_True);
                                    if (!mf.IsDone()) continue;
                                    GProp_GProps gp;
                                    BRepGProp::SurfaceProperties(mf.Face(), gp);
                                    if (std::abs(gp.Mass()) > bestA) { bestA = std::abs(gp.Mass()); bestW = w; }
                                }
                                if (!bestW.IsNull()) {
                                    BRepBuilderAPI_MakeFace rimFace(bestW, Standard_True);
                                    if (rimFace.IsDone()) validRimShape = rimFace.Face();
                                }
                            }
                        } else if (fullBoardFace.IsDone()) {
                            validRimShape = fullBoardFace.Face();
                        }

                        if (!validRimShape.IsNull()) {
                            BRepAlgoAPI_Cut trimOuter(mfSec.Face(), validRimShape);
                            trimOuter.Build();
                            if (trimOuter.IsDone() && !trimOuter.Shape().IsNull()) {
                                BRepAlgoAPI_Cut keepInside(curShape, trimOuter.Shape());
                                keepInside.Build();
                                if (keepInside.IsDone() && !keepInside.Shape().IsNull()) curShape = keepInside.Shape();
                            }
                        }
                    }
                }

                // Subtract keep-in disks for ALL holes across all N rotational pre-images
                // so every rotated pocket copy stays cleanly clear of every bolt/bearing hole!
                for (const auto& h : board.holes) {
                    double rKeep = effectiveHoleKeepInRadius(h, setup.config);
                    for (int k = 0; k < rotN; ++k) {
                        double ang = -static_cast<double>(k) * dPhi;
                        Vec2 rotH = rotatePointAround(h.center2d, rotCenter, std::cos(ang), std::sin(ang));
                        TopoDS_Face disk = makeOcctDisk2D(rotH, rKeep);
                        BRepAlgoAPI_Cut cut(curShape, disk);
                        cut.Build();
                        if (cut.IsDone() && !cut.Shape().IsNull()) curShape = cut.Shape();
                    }
                }
                for (const auto& reg : setup.customRegions) {
                    if (reg.isVoid) continue;
                    for (int k = 0; k < rotN; ++k) {
                        double ang = -static_cast<double>(k) * dPhi;
                        Vec2 rotReg = rotatePointAround(reg.center2d, rotCenter, std::cos(ang), std::sin(ang));
                        TopoDS_Face disk = makeOcctDisk2D(rotReg, reg.radiusMm);
                        BRepAlgoAPI_Cut cut(curShape, disk);
                        cut.Build();
                        if (cut.IsDone() && !cut.Shape().IsNull()) curShape = cut.Shape();
                    }
                }

                // Extract each valid face inside this sector (e.g. if a ring or rib split it)
                std::vector<std::vector<Vec2>> sectorCutLoops;
                for (TopExp_Explorer fExp(curShape, TopAbs_FACE); fExp.More(); fExp.Next()) {
                    TopoDS_Face f = TopoDS::Face(fExp.Current());
                    GProp_GProps gp;
                    BRepGProp::SurfaceProperties(f, gp);
                    if (std::abs(gp.Mass()) < minPocketArea) continue;

                    TopoDS_Wire outerW = BRepTools::OuterWire(f);
                    BRepOffsetAPI_MakeOffset erodeOp(outerW, GeomAbs_Arc);
                    erodeOp.Perform(-toolR);
                    if (!erodeOp.IsDone() || erodeOp.Shape().IsNull()) continue;

                    for (TopExp_Explorer wExp(erodeOp.Shape(), TopAbs_WIRE); wExp.More(); wExp.Next()) {
                        TopoDS_Wire coreW = TopoDS::Wire(wExp.Current());
                        BRepBuilderAPI_MakeFace mfCore(coreW, Standard_True);
                        if (!mfCore.IsDone()) continue;
                        GProp_GProps gpCore;
                        BRepGProp::SurfaceProperties(mfCore.Face(), gpCore);
                        if (std::abs(gpCore.Mass()) < 0.35) continue;

                        BRepOffsetAPI_MakeOffset dilateOp(coreW, GeomAbs_Arc);
                        dilateOp.Perform(+toolR);
                        if (!dilateOp.IsDone() || dilateOp.Shape().IsNull()) continue;

                        for (TopExp_Explorer w2Exp(dilateOp.Shape(), TopAbs_WIRE); w2Exp.More(); w2Exp.Next()) {
                            TopoDS_Wire finW = TopoDS::Wire(w2Exp.Current());
                            BRepBuilderAPI_MakeFace mfFin(finW, Standard_True);
                            if (!mfFin.IsDone()) continue;
                            GProp_GProps gpFin;
                            BRepGProp::SurfaceProperties(mfFin.Face(), gpFin);
                            if (std::abs(gpFin.Mass()) < minPocketArea) continue;

                            auto loop = sampleOcctWire2D(finW);
                            if (loop.size() >= 3) {
                                sectorCutLoops.push_back(std::move(loop));
                            }
                        }
                    }
                }

                // Replicate each extracted CNC pocket across all N rotational sectors
                for (size_t sIdx = 0; sIdx < sectorCutLoops.size(); ++sIdx) {
                    const auto& baseLoop = sectorCutLoops[sIdx];
                    int curSymGroup = groupId * 100 + static_cast<int>(sIdx);
                    for (int k = 0; k < rotN; ++k) {
                        double rotAng = static_cast<double>(k) * dPhi;
                        auto rotCut = (k == 0) ? baseLoop : rotatePolygonAround(baseLoop, rotCenter, rotAng);
                        if (polygonSignedArea(rotCut) < 0.0) std::reverse(rotCut.begin(), rotCut.end());
                        Vec2 cen = polygonCentroid(rotCut);
                        if (!Mesh2D::pointInPolygon(cen, board.outerContour2d)) continue;

                        TrussPocketCell tc;
                        tc.rawPoly = (k == 0) ? rawSectorCell : rotatePolygonAround(rawSectorCell, rotCenter, rotAng);
                        if (polygonSignedArea(tc.rawPoly) < 0.0) std::reverse(tc.rawPoly.begin(), tc.rawPoly.end());
                        tc.mirrorTwinIdx = -1;
                        tc.symGroupId = curSymGroup;
                        tc.enabled = true;
                        finalCells.push_back(std::move(tc));
                        finalCutouts.push_back(std::move(rotCut));
                    }
                }
            } catch (...) {
            }
        };

        if (setup.config.method == OptMethod::Isogrid) {
            const double pitch = std::clamp(setup.config.isogridPitchMm, 10.0, 120.0);
            Vec2 e1{pitch * std::cos(theta0), pitch * std::sin(theta0)};
            Vec2 e2{pitch * std::cos(theta0 + kPi / 3.0), pitch * std::sin(theta0 + kPi / 3.0)};
            int nGrid = std::clamp(static_cast<int>(std::ceil(2.2 * rOuterBound / (pitch * 0.866))) + 2, 4, 42);

            auto gridPt = [&](int i, int j) -> Vec2 {
                return {rotCenter.x + i * e1.x + j * e2.x,
                        rotCenter.y + i * e1.y + j * e2.y};
            };
            int grpId = 1;
            auto tryIsoInSector = [&](const Vec2& A, const Vec2& B, const Vec2& C) {
                std::vector<Vec2> tri = {A, B, C};
                if (polygonSignedArea(tri) < 0.0) std::reverse(tri.begin(), tri.end());
                Vec2 n0{-std::sin(theta0), std::cos(theta0)};
                Vec2 n1{ std::sin(theta0 + dPhi), -std::cos(theta0 + dPhi)};
                auto clipped = clipPolygonHalfPlane(tri, rotCenter, n0);
                clipped = clipPolygonHalfPlane(clipped, rotCenter, n1);
                if (clipped.size() < 3 || std::abs(polygonSignedArea(clipped)) < minPocketArea) return;
                clipped = clipPolygonHalfPlane(clipped, {rotCenter.x + 0.5 * ribWidth * n0.x, rotCenter.y + 0.5 * ribWidth * n0.y}, n0);
                clipped = clipPolygonHalfPlane(clipped, {rotCenter.x + 0.5 * ribWidth * n1.x, rotCenter.y + 0.5 * ribWidth * n1.y}, n1);
                if (clipped.size() < 3 || std::abs(polygonSignedArea(clipped)) < minPocketArea) return;

                buildAndReplicateSectorCell(clipped, grpId++);
                for (int k = 0; k < rotN; ++k) {
                    double rotAng = static_cast<double>(k) * dPhi;
                    double c = std::cos(rotAng), s = std::sin(rotAng);
                    trussLines.emplace_back(rotatePointAround(A, rotCenter, c, s), rotatePointAround(B, rotCenter, c, s));
                    trussLines.emplace_back(rotatePointAround(B, rotCenter, c, s), rotatePointAround(C, rotCenter, c, s));
                    trussLines.emplace_back(rotatePointAround(C, rotCenter, c, s), rotatePointAround(A, rotCenter, c, s));
                }
            };
            for (int i = -nGrid; i < nGrid; ++i) {
                for (int j = -nGrid; j < nGrid; ++j) {
                    Vec2 p00 = gridPt(i, j);
                    Vec2 p10 = gridPt(i + 1, j);
                    Vec2 p01 = gridPt(i, j + 1);
                    Vec2 p11 = gridPt(i + 1, j + 1);
                    tryIsoInSector(p00, p10, p01);
                    tryIsoInSector(p10, p11, p01);
                }
            }
        } else {
            // Spoked wheel / sector cutout layout in HoleTruss rotational mode
            double innerHoleR = 0.0;
            for (const auto& h : board.holes) {
                if (dist2(h.center2d, rotCenter) < 0.2 * std::max(board.widthMm, board.heightMm)) {
                    innerHoleR = std::max(innerHoleR, effectiveHoleKeepInRadius(h, setup.config));
                }
            }
            double outerMinR = maxR;
            for (const auto& p : board.outerContour2d) {
                outerMinR = std::min(outerMinR, dist2(p, rotCenter));
            }
            double radialSpan = (outerMinR - rimKeep) - innerHoleR;
            double bStep = std::max(20.0, setup.config.trussBoundaryStepMm);

            if (radialSpan > 1.45 * bStep && radialSpan > 2.5 * (ribWidth + 2.0 * toolR)) {
                double rSplit = innerHoleR + 0.5 * radialSpan;
                double rInLim = rSplit - 0.5 * ribWidth;
                double rOutLim = rSplit + 0.5 * ribWidth;

                // Inner ring sector & outer ring sector
                int arcSegs = std::max(10, 48 / rotN);
                Vec2 n0{-std::sin(theta0), std::cos(theta0)};
                Vec2 n1{ std::sin(theta0 + dPhi), -std::cos(theta0 + dPhi)};

                std::vector<Vec2> innerSec;
                innerSec.push_back(rotCenter);
                for (int s = 0; s <= arcSegs; ++s) {
                    double a = theta0 + dPhi * (static_cast<double>(s) / static_cast<double>(arcSegs));
                    innerSec.push_back({rotCenter.x + rInLim * std::cos(a), rotCenter.y + rInLim * std::sin(a)});
                }
                innerSec = clipPolygonHalfPlane(innerSec, {rotCenter.x + 0.5 * ribWidth * n0.x, rotCenter.y + 0.5 * ribWidth * n0.y}, n0);
                innerSec = clipPolygonHalfPlane(innerSec, {rotCenter.x + 0.5 * ribWidth * n1.x, rotCenter.y + 0.5 * ribWidth * n1.y}, n1);
                buildAndReplicateSectorCell(innerSec, 1);

                std::vector<Vec2> outerSec;
                for (int s = 0; s <= arcSegs; ++s) {
                    double a = theta0 + dPhi * (static_cast<double>(s) / static_cast<double>(arcSegs));
                    outerSec.push_back({rotCenter.x + rOuterBound * std::cos(a), rotCenter.y + rOuterBound * std::sin(a)});
                }
                for (int s = arcSegs; s >= 0; --s) {
                    double a = theta0 + dPhi * (static_cast<double>(s) / static_cast<double>(arcSegs));
                    outerSec.push_back({rotCenter.x + rOutLim * std::cos(a), rotCenter.y + rOutLim * std::sin(a)});
                }
                outerSec = clipPolygonHalfPlane(outerSec, {rotCenter.x + 0.5 * ribWidth * n0.x, rotCenter.y + 0.5 * ribWidth * n0.y}, n0);
                outerSec = clipPolygonHalfPlane(outerSec, {rotCenter.x + 0.5 * ribWidth * n1.x, rotCenter.y + 0.5 * ribWidth * n1.y}, n1);
                buildAndReplicateSectorCell(outerSec, 2);
            } else {
                buildAndReplicateSectorCell(sectorPoly, 1);
            }

            // Record the N radial spoke lines for canvas visualization
            for (int k = 0; k < rotN; ++k) {
                double a = theta0 + static_cast<double>(k) * dPhi;
                trussLines.emplace_back(rotCenter, Vec2{rotCenter.x + maxR * std::cos(a), rotCenter.y + maxR * std::sin(a)});
            }
        }
    } else if (setup.config.method == OptMethod::Isogrid) {
        // --- UNIFORM 60-DEGREE ISOGRID LATTICE ---
        const double pitch = std::clamp(setup.config.isogridPitchMm, 10.0, 120.0);
        const double angRad = useSym
                                  ? std::atan2(sym.dir.y, sym.dir.x)
                                  : (setup.config.isogridAngleDeg * (kPi / 180.0));

        // Center lattice origin on symmetry axis if symmetric, otherwise on outer contour bbox center
        double uMin = 1e18, uMax = -1e18, vMin = 1e18, vMax = -1e18;
        for (const auto& p : board.outerContour2d) {
            uMin = std::min(uMin, p.x); uMax = std::max(uMax, p.x);
            vMin = std::min(vMin, p.y); vMax = std::max(vMax, p.y);
        }
        Vec2 latticeOrigin = useSym ? sym.origin : Vec2{0.5 * (uMin + uMax), 0.5 * (vMin + vMax)};

        // Basis vectors (60-degree equilateral grid):
        // Note: e1 along angRad, e2 at angRad + 60 deg
        Vec2 e1{pitch * std::cos(angRad), pitch * std::sin(angRad)};
        Vec2 e2{pitch * std::cos(angRad + kPi / 3.0), pitch * std::sin(angRad + kPi / 3.0)};

        double diag = std::hypot(uMax - uMin, vMax - vMin) + 2.0 * pitch;
        int nGrid = std::clamp(static_cast<int>(std::ceil(diag / (pitch * 0.866))) + 2, 4, 48);

        auto gridPt = [&](int i, int j) -> Vec2 {
            return {latticeOrigin.x + i * e1.x + j * e2.x,
                    latticeOrigin.y + i * e1.y + j * e2.y};
        };

        auto tryAddIsoTri = [&](const Vec2& A, const Vec2& B, const Vec2& C) {
            // Quick bbox / interior overlap check before OCCT clipping
            Vec2 cen{(A.x + B.x + C.x) / 3.0, (A.y + B.y + C.y) / 3.0};
            bool anyIn = Mesh2D::pointInPolygon(cen, board.outerContour2d) ||
                         Mesh2D::pointInPolygon(A, board.outerContour2d) ||
                         Mesh2D::pointInPolygon(B, board.outerContour2d) ||
                         Mesh2D::pointInPolygon(C, board.outerContour2d);
            if (!anyIn) return;

            std::vector<Vec2> rawPoly = {A, B, C};
            if (polygonSignedArea(rawPoly) < 0.0) std::reverse(rawPoly.begin(), rawPoly.end());

            std::vector<bool> noFlags;
            auto cut = buildCncPocketFromRawCell(rawPoly, board, setup, simpleOuter, noFlags, true);
            if (cut.size() >= 3) {
                TrussPocketCell tc;
                tc.rawPoly = std::move(rawPoly);
                tc.enabled = true;
                finalCells.push_back(std::move(tc));
                finalCutouts.push_back(std::move(cut));

                trussLines.emplace_back(A, B);
                trussLines.emplace_back(B, C);
                trussLines.emplace_back(C, A);
            }
        };

        for (int i = -nGrid; i < nGrid; ++i) {
            for (int j = -nGrid; j < nGrid; ++j) {
                Vec2 p00 = gridPt(i, j);
                Vec2 p10 = gridPt(i + 1, j);
                Vec2 p01 = gridPt(i, j + 1);
                Vec2 p11 = gridPt(i + 1, j + 1);
                tryAddIsoTri(p00, p10, p01);
                tryAddIsoTri(p10, p11, p01);
            }
        }

        // Pair symmetric twin pockets if symmetry is active
        if (useSym && finalCutouts.size() >= 2) {
            std::vector<Vec2> centroids(finalCutouts.size());
            for (size_t k = 0; k < finalCutouts.size(); ++k) {
                centroids[k] = polygonCentroid(finalCutouts[k]);
            }
            for (size_t a = 0; a < finalCutouts.size(); ++a) {
                if (finalCells[a].mirrorTwinIdx >= 0) continue;
                Vec2 ref = reflectPointAcrossAxis(centroids[a], sym);
                if (dist2(ref, centroids[a]) < 3.0) continue;
                int bestB = -1;
                double bestD = 5.0;
                for (size_t b = a + 1; b < finalCutouts.size(); ++b) {
                    if (finalCells[b].mirrorTwinIdx >= 0) continue;
                    double d = dist2(ref, centroids[b]);
                    if (d < bestD) { bestD = d; bestB = static_cast<int>(b); }
                }
                if (bestB >= 0) {
                    finalCells[a].mirrorTwinIdx = bestB;
                    finalCells[static_cast<size_t>(bestB)].mirrorTwinIdx = static_cast<int>(a);
                }
            }
        }
    } else {
    // --- HOLE-TO-HOLE DELAUNAY TRUSS ---
    // 1. Collect Structural Nodes (respecting selected holes, custom ribs, and symmetry!)
    std::vector<Vec2> nodes;
    std::map<int, int> holeIdToNodeIdx;

    auto findOrAddNode = [&](const Vec2& p, double snapDist, bool forceAdd = false) -> int {
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (dist2(nodes[i], p) < snapDist) return static_cast<int>(i);
        }
        if (!forceAdd) {
            for (const auto& existing : nodes) {
                if (dist2(existing, p) < minNodeDist) return -1;
            }
        }
        int id = static_cast<int>(nodes.size());
        nodes.push_back(p);
        return id;
    };

    std::set<int> selectedHoleSet(setup.selectedTrussHoleIds.begin(), setup.selectedTrussHoleIds.end());

    // 1a. Mounting holes
    for (const auto& h : board.holes) {
        if (h.radiusMm > 12.0) continue;
        if (setup.config.useOnlySelectedHoles && !selectedHoleSet.empty() &&
            selectedHoleSet.find(h.id) == selectedHoleSet.end()) {
            continue;
        }
        Vec2 p = h.center2d;
        if (useSym && std::abs(signedDistToAxis(p, sym)) <= 1.2) {
            p = projectPointOntoAxis(p, sym);
        }
        int nid = findOrAddNode(p, 1.5, true);
        holeIdToNodeIdx[h.id] = nid;
    }

    // 1b. User-drawn Custom Hole-to-Hole Rib endpoints (forced into node set!)
    std::vector<std::pair<int, int>> requiredRibEdges;
    for (const auto& cr : setup.customRibs) {
        int ia = (cr.holeIdA >= 0 && holeIdToNodeIdx.count(cr.holeIdA))
                     ? holeIdToNodeIdx[cr.holeIdA]
                     : findOrAddNode(cr.ptA, 2.5, true);
        int ib = (cr.holeIdB >= 0 && holeIdToNodeIdx.count(cr.holeIdB))
                     ? holeIdToNodeIdx[cr.holeIdB]
                     : findOrAddNode(cr.ptB, 2.5, true);
        if (ia >= 0 && ib >= 0 && ia != ib) {
            requiredRibEdges.emplace_back(ia, ib);
            if (useSym) {
                int ma = findOrAddNode(reflectPointAcrossAxis(nodes[static_cast<size_t>(ia)], sym), 2.5, true);
                int mb = findOrAddNode(reflectPointAcrossAxis(nodes[static_cast<size_t>(ib)], sym), 2.5, true);
                if (ma >= 0 && mb >= 0 && ma != mb) {
                    requiredRibEdges.emplace_back(ma, mb);
                }
            }
        }
    }

    // 1c. Uniform & Symmetry-Aligned Collar Nodes around large clearance cutouts
    double symAngle = useSym ? std::atan2(sym.dir.y, sym.dir.x) : 0.0;
    for (const auto& h : board.holes) {
        if (h.radiusMm <= 12.0) continue;
        double rCollar = std::max(effectiveHoleKeepInRadius(h, setup.config), h.radiusMm + ribWidth * 0.5);
        // Pick an even count so collar points align symmetrically with symAngle!
        int kPts = std::clamp(static_cast<int>(std::round(2.0 * kPi * rCollar / 30.0)), 6, 12);
        if (kPts % 2 != 0) kPts++;

        for (int k = 0; k < kPts; ++k) {
            double ang = symAngle + (2.0 * kPi * k) / static_cast<double>(kPts);
            Vec2 pt{h.center2d.x + rCollar * std::cos(ang),
                    h.center2d.y + rCollar * std::sin(ang)};
            if (!Mesh2D::pointInPolygon(pt, board.outerContour2d)) continue;
            // Skip collar points where a mounting hole already sits close to that angular spot
            bool nearHole = false;
            for (const auto& mh : board.holes) {
                if (mh.radiusMm <= 12.0 && dist2(pt, mh.center2d) < std::max(minNodeDist * 1.15, 11.0)) {
                    nearHole = true; break;
                }
            }
            if (!nearHole) {
                if (useSym && std::abs(signedDistToAxis(pt, sym)) <= 1.2) {
                    pt = projectPointOntoAxis(pt, sym);
                }
                findOrAddNode(pt, minNodeDist, false);
            }
        }
    }

    // 1d. Outer boundary corners + uniform long-edge subdivisions
    const double bStep = std::max(20.0, setup.config.trussBoundaryStepMm);
    for (size_t i = 0; i < simpleOuter.size(); ++i) {
        const Vec2& a = simpleOuter[i];
        const Vec2& b = simpleOuter[(i + 1) % simpleOuter.size()];
        Vec2 pa = a;
        if (useSym && std::abs(signedDistToAxis(pa, sym)) <= 1.2) pa = projectPointOntoAxis(pa, sym);
        findOrAddNode(pa, minNodeDist, false);

        double segLen = dist2(a, b);
        if (segLen > bStep) {
            int divs = static_cast<int>(std::ceil(segLen / bStep));
            for (int d = 1; d < divs; ++d) {
                double t = static_cast<double>(d) / static_cast<double>(divs);
                Vec2 p{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
                if (useSym && std::abs(signedDistToAxis(p, sym)) <= 1.2) p = projectPointOntoAxis(p, sym);
                findOrAddNode(p, minNodeDist, false);
            }
        }
    }

    // 1e. If symmetry is enabled, add exact symmetry-axis intersection points with outer contour
    // so the primary half-plane closes cleanly along the symmetry line!
    if (useSym) {
        for (size_t i = 0; i < simpleOuter.size(); ++i) {
            const Vec2& a = simpleOuter[i];
            const Vec2& b = simpleOuter[(i + 1) % simpleOuter.size()];
            double sa = signedDistToAxis(a, sym);
            double sb = signedDistToAxis(b, sym);
            if ((sa > 0.5 && sb < -0.5) || (sa < -0.5 && sb > 0.5)) {
                double t = sa / (sa - sb);
                Vec2 inter{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
                findOrAddNode(inter, 4.0, true);
            }
        }
    }

    if (nodes.size() < 3) {
        errorOut = "Too few structural nodes to form a hole-to-hole truss.";
        return false;
    }

    // Helper: Build valid triangle cells on a given node subset + merge skinny slivers cleanly
    auto buildCellsOnNodes = [&](const std::vector<Vec2>& pts,
                                 const std::vector<std::pair<int, int>>& reqEdges) {
        auto allTris = delaunayTriangulate(pts);
        for (const auto& [u, v] : reqEdges) {
            enforceConstrainedEdge(allTris, pts, u, v);
        }

        struct LocalCell {
            std::vector<int> vIdx;
            bool active = true;
        };
        std::vector<LocalCell> lcells;
        for (const auto& t : allTris) {
            const Vec2& A = pts[static_cast<size_t>(t.a)];
            const Vec2& B = pts[static_cast<size_t>(t.b)];
            const Vec2& C = pts[static_cast<size_t>(t.c)];
            Vec2 G{(A.x + B.x + C.x) / 3.0, (A.y + B.y + C.y) / 3.0};
            if (!pointInsideBoardSolid(G, board, 0.0)) continue;
            if (!segmentInsideBoard(A, B, board)) continue;
            if (!segmentInsideBoard(B, C, board)) continue;
            if (!segmentInsideBoard(C, A, board)) continue;
            lcells.push_back({{t.a, t.b, t.c}, true});
        }

        // Uniformity pass: automatically merge skinny sliver triangles (min angle < 23 deg)
        // with their neighbor across the longest shared non-required edge!
        if (setup.config.trussUniformSliverMerge && lcells.size() >= 2) {
            std::set<std::pair<int, int>> lockedEdges;
            for (const auto& [u, v] : reqEdges) {
                lockedEdges.insert({std::min(u, v), std::max(u, v)});
            }

            std::map<std::pair<int, int>, std::vector<int>> e2c;
            for (int ci = 0; ci < static_cast<int>(lcells.size()); ++ci) {
                const auto& v = lcells[static_cast<size_t>(ci)].vIdx;
                for (size_t k = 0; k < v.size(); ++k) {
                    int a = v[k], b = v[(k + 1) % v.size()];
                    if (a > b) std::swap(a, b);
                    e2c[{a, b}].push_back(ci);
                }
            }

            std::vector<bool> used(lcells.size(), false);
            for (int ci = 0; ci < static_cast<int>(lcells.size()); ++ci) {
                if (used[static_cast<size_t>(ci)] || !lcells[static_cast<size_t>(ci)].active) continue;
                const auto& v = lcells[static_cast<size_t>(ci)].vIdx;
                if (v.size() != 3) continue;
                double minAng = minTriangleAngleDeg(pts[static_cast<size_t>(v[0])],
                                                    pts[static_cast<size_t>(v[1])],
                                                    pts[static_cast<size_t>(v[2])]);
                if (minAng >= 23.0) continue;

                // Try merging across longest shared interior edge
                double bestLen = -1.0;
                int bestNb = -1;
                int bestU = -1, bestV = -1;
                for (int k = 0; k < 3; ++k) {
                    int u = v[static_cast<size_t>(k)], w = v[static_cast<size_t>((k + 1) % 3)];
                    int lo = std::min(u, w), hi = std::max(u, w);
                    if (lockedEdges.count({lo, hi})) continue;
                    const auto& adj = e2c[{lo, hi}];
                    if (adj.size() != 2) continue;
                    int nb = (adj[0] == ci) ? adj[1] : adj[0];
                    if (used[static_cast<size_t>(nb)] || !lcells[static_cast<size_t>(nb)].active) continue;
                    double l = dist2(pts[static_cast<size_t>(u)], pts[static_cast<size_t>(w)]);
                    if (l > bestLen) {
                        bestLen = l; bestNb = nb; bestU = u; bestV = w;
                    }
                }
                if (bestNb < 0) continue;

                auto findOpp = [&](int idx, int u, int w) {
                    for (int x : lcells[static_cast<size_t>(idx)].vIdx) if (x != u && x != w) return x;
                    return -1;
                };
                int o1 = findOpp(ci, bestU, bestV);
                int o2 = findOpp(bestNb, bestU, bestV);
                if (o1 < 0 || o2 < 0) continue;

                std::vector<int> qIdx = {bestU, o1, bestV, o2};
                std::vector<Vec2> qPts = {
                    pts[static_cast<size_t>(qIdx[0])], pts[static_cast<size_t>(qIdx[1])],
                    pts[static_cast<size_t>(qIdx[2])], pts[static_cast<size_t>(qIdx[3])]
                };
                if (polygonSignedArea(qPts) < 0.0) {
                    std::reverse(qIdx.begin(), qIdx.end());
                    std::reverse(qPts.begin(), qPts.end());
                }
                if (!isStrictlyConvexCCW(qPts)) continue;

                bool swallowsHole = false;
                for (const auto& h : board.holes) {
                    if (Mesh2D::pointInPolygon(h.center2d, qPts)) { swallowsHole = true; break; }
                }
                if (swallowsHole) continue;

                lcells[static_cast<size_t>(ci)].vIdx = qIdx;
                lcells[static_cast<size_t>(bestNb)].active = false;
                used[static_cast<size_t>(ci)] = true;
                used[static_cast<size_t>(bestNb)] = true;
            }
        }

        std::vector<std::vector<int>> outPolys;
        for (const auto& c : lcells) {
            if (c.active && c.vIdx.size() >= 3) outPolys.push_back(c.vIdx);
        }
        return outPolys;
    };

    if (useSym) {
        // --- SYMMETRIC HALF-PLANE TRIANGULATION + EXACT MIRRORING (Guarantees C1 == C2!) ---
        std::vector<Vec2> halfNodes;
        std::vector<int> origToHalf(nodes.size(), -1);
        for (size_t i = 0; i < nodes.size(); ++i) {
            double sd = signedDistToAxis(nodes[i], sym);
            if (sd >= -0.8) {
                Vec2 p = (std::abs(sd) <= 1.2) ? projectPointOntoAxis(nodes[i], sym) : nodes[i];
                // Avoid duplicate half nodes
                int found = -1;
                for (size_t j = 0; j < halfNodes.size(); ++j) {
                    if (dist2(halfNodes[j], p) < 1.2) { found = static_cast<int>(j); break; }
                }
                if (found < 0) {
                    found = static_cast<int>(halfNodes.size());
                    halfNodes.push_back(p);
                }
                origToHalf[i] = found;
            }
        }

        std::vector<std::pair<int, int>> halfReqEdges;
        for (const auto& [u, v] : requiredRibEdges) {
            int hu = origToHalf[static_cast<size_t>(u)];
            int hv = origToHalf[static_cast<size_t>(v)];
            if (hu >= 0 && hv >= 0 && hu != hv) halfReqEdges.emplace_back(hu, hv);
        }

        auto halfPolys = buildCellsOnNodes(halfNodes, halfReqEdges);

        // Count edge sharing on primary half (axis edges count as shared with mirror twin!)
        std::map<std::pair<int, int>, int> edgeShare;
        for (const auto& vp : halfPolys) {
            for (size_t k = 0; k < vp.size(); ++k) {
                int u = vp[k], v = vp[(k + 1) % vp.size()];
                if (u > v) std::swap(u, v);
                edgeShare[{u, v}]++;
            }
        }

        for (const auto& vp : halfPolys) {
            std::vector<Vec2> rawPoly;
            std::vector<bool> outerFlags;
            for (size_t k = 0; k < vp.size(); ++k) {
                const Vec2& a = halfNodes[static_cast<size_t>(vp[k])];
                const Vec2& b = halfNodes[static_cast<size_t>(vp[(k + 1) % vp.size()])];
                rawPoly.push_back(a);

                int u = vp[k], v = vp[(k + 1) % vp.size()];
                if (u > v) std::swap(u, v);
                bool onAxis = (std::abs(signedDistToAxis(a, sym)) < 1.5 &&
                               std::abs(signedDistToAxis(b, sym)) < 1.5);
                bool isOuter = (!onAxis && edgeShare[{u, v}] <= 1);
                outerFlags.push_back(isOuter);

                // Add primary & mirrored truss lines
                trussLines.emplace_back(a, b);
                if (!onAxis) {
                    trussLines.emplace_back(reflectPointAcrossAxis(a, sym), reflectPointAcrossAxis(b, sym));
                }
            }

            // Build primary pocket
            auto cutPrimary = buildCncPocketFromRawCell(rawPoly, board, setup, simpleOuter, outerFlags);
            if (cutPrimary.size() < 3) continue;

            // Mirror raw cell & pocket across symmetry axis -> exact twin C1 == C2!
            auto rawMirror = reflectPolygonAcrossAxis(rawPoly, sym);
            auto cutMirror = reflectPolygonAcrossAxis(cutPrimary, sym);

            // Verify mirrored pocket stays strictly inside board & clear of all holes on opposite side
            bool mirrorValid = true;
            Vec2 mCen = polygonCentroid(cutMirror);
            if (!Mesh2D::pointInPolygon(mCen, board.outerContour2d)) mirrorValid = false;
            if (mirrorValid) {
                for (const auto& p : cutMirror) {
                    if (!Mesh2D::pointInPolygon(p, board.outerContour2d)) { mirrorValid = false; break; }
                    for (const auto& h : board.holes) {
                        double rKeepMin = effectiveHoleKeepInRadius(h, setup.config);
                        if (dist2(p, h.center2d) < h.radiusMm + (rKeepMin - h.radiusMm) * 0.75) {
                            mirrorValid = false; break;
                        }
                    }
                    if (!mirrorValid) break;
                }
            }

            int idx1 = static_cast<int>(finalCutouts.size());
            TrussPocketCell tc1;
            tc1.rawPoly = rawPoly;
            tc1.enabled = true;
            finalCells.push_back(std::move(tc1));
            finalCutouts.push_back(std::move(cutPrimary));

            if (mirrorValid && dist2(polygonCentroid(finalCutouts[static_cast<size_t>(idx1)]), mCen) > 2.0) {
                int idx2 = static_cast<int>(finalCutouts.size());
                TrussPocketCell tc2;
                tc2.rawPoly = rawMirror;
                tc2.mirrorTwinIdx = idx1;
                tc2.enabled = true;
                finalCells[static_cast<size_t>(idx1)].mirrorTwinIdx = idx2;
                finalCells.push_back(std::move(tc2));
                finalCutouts.push_back(std::move(cutMirror));
            }
        }
    } else {
        // --- STANDARD FULL-BOARD UNIFORM TRIANGULATION ---
        auto polys = buildCellsOnNodes(nodes, requiredRibEdges);
        std::map<std::pair<int, int>, int> edgeShare;
        for (const auto& vp : polys) {
            for (size_t k = 0; k < vp.size(); ++k) {
                int u = vp[k], v = vp[(k + 1) % vp.size()];
                if (u > v) std::swap(u, v);
                edgeShare[{u, v}]++;
            }
        }

        std::set<std::pair<int, int>> addedSegs;
        for (const auto& vp : polys) {
            std::vector<Vec2> rawPoly;
            std::vector<bool> outerFlags;
            for (size_t k = 0; k < vp.size(); ++k) {
                const Vec2& a = nodes[static_cast<size_t>(vp[k])];
                const Vec2& b = nodes[static_cast<size_t>(vp[(k + 1) % vp.size()])];
                rawPoly.push_back(a);

                int u = vp[k], v = vp[(k + 1) % vp.size()];
                if (u > v) std::swap(u, v);
                outerFlags.push_back(edgeShare[{u, v}] <= 1);
                if (addedSegs.insert({u, v}).second) {
                    trussLines.emplace_back(a, b);
                }
            }

            auto cut = buildCncPocketFromRawCell(rawPoly, board, setup, simpleOuter, outerFlags);
            if (cut.size() >= 3) {
                TrussPocketCell tc;
                tc.rawPoly = std::move(rawPoly);
                tc.enabled = true;
                finalCells.push_back(std::move(tc));
                finalCutouts.push_back(std::move(cut));
            }
        }
    }
    } // end else (HoleTruss vs Isogrid)

    // 2. Pack result & run exact mass + optional FEA verification via reverifyActiveCutouts
    TopOptResult res;
    res.valid = true;
    res.methodUsed = setup.config.method;
    res.detectedSymmetry = sym;
    res.smoothedCutouts2d = std::move(finalCutouts);
    res.cutoutEnabled.assign(res.smoothedCutouts2d.size(), 1);
    res.pocketCells = std::move(finalCells);
    res.trussLines2d = std::move(trussLines);
    res.iterationsRun = 1;
    res.converged = true;

    reverifyActiveCutouts(board, setup, res);

    auto tEnd = std::chrono::steady_clock::now();
    res.solveSeconds = std::chrono::duration<double>(tEnd - tStart).count();

    resultOut = std::move(res);
    return true;
}

bool TrussOptimizer::arePocketsAdjacent(const TopOptResult& res, int idxA, int idxB, double tolMm) {
    if (idxA == idxB || idxA < 0 || idxB < 0) return false;
    if (static_cast<size_t>(idxA) >= res.pocketCells.size() ||
        static_cast<size_t>(idxB) >= res.pocketCells.size()) {
        return false;
    }
    const auto& pA = res.pocketCells[static_cast<size_t>(idxA)].rawPoly;
    const auto& pB = res.pocketCells[static_cast<size_t>(idxB)].rawPoly;
    if (pA.size() < 3 || pB.size() < 3) return false;

    // Two raw cells are adjacent if they share at least 2 close vertices (a shared edge!)
    int sharedVerts = 0;
    for (const auto& va : pA) {
        for (const auto& vb : pB) {
            if (dist2(va, vb) <= tolMm) {
                sharedVerts++;
                break;
            }
        }
    }
    return sharedVerts >= 2;
}

bool TrussOptimizer::combinePockets(const BoardGeometryInfo& board,
                                    const BoardOptSetup& setup,
                                    TopOptResult& res,
                                    int idxA,
                                    int idxB,
                                    std::string& errorOut) {
    if (!res.valid) {
        errorOut = "No valid optimization result.";
        return false;
    }
    if (!arePocketsAdjacent(res, idxA, idxB, 3.5)) {
        errorOut = "Selected pockets are not adjacent (they must share a dividing rib).";
        return false;
    }

    auto simpleOuter = simplifyBoundary(board.outerContour2d, 2.0, 0.96);

    auto fusePair = [&](int i1, int i2) -> bool {
        if (i1 < 0 || i2 < 0 || i1 == i2) return false;
        if (static_cast<size_t>(i1) >= res.pocketCells.size() ||
            static_cast<size_t>(i2) >= res.pocketCells.size()) return false;

        const auto& poly1 = res.pocketCells[static_cast<size_t>(i1)].rawPoly;
        const auto& poly2 = res.pocketCells[static_cast<size_t>(i2)].rawPoly;

        // First try direct shared-edge boundary cancellation (exact, zero internal seam!)
        std::vector<Vec2> mergedRaw;
        {
            auto p1 = cleanPolygon(poly1, 0.15);
            auto p2 = cleanPolygon(poly2, 0.15);
            const size_t n1 = p1.size(), n2 = p2.size();
            int matchE1 = -1, matchE2 = -1;
            for (size_t a = 0; a < n1 && matchE1 < 0; ++a) {
                const Vec2& a0 = p1[a];
                const Vec2& a1 = p1[(a + 1) % n1];
                for (size_t b = 0; b < n2; ++b) {
                    const Vec2& b0 = p2[b];
                    const Vec2& b1 = p2[(b + 1) % n2];
                    // Adjacent CCW polygons traverse their shared edge in opposite directions:
                    // a0 == b1 and a1 == b0
                    if (dist2(a0, b1) <= 1.5 && dist2(a1, b0) <= 1.5) {
                        matchE1 = static_cast<int>(a);
                        matchE2 = static_cast<int>(b);
                        break;
                    }
                }
            }
            if (matchE1 >= 0 && matchE2 >= 0) {
                // Splice: walk p1 from (matchE1+1) around to matchE1, then p2 from (matchE2+1) around to matchE2
                for (size_t k = 1; k < n1; ++k) {
                    mergedRaw.push_back(p1[(static_cast<size_t>(matchE1) + k) % n1]);
                }
                for (size_t k = 1; k < n2; ++k) {
                    mergedRaw.push_back(p2[(static_cast<size_t>(matchE2) + k) % n2]);
                }
                mergedRaw = cleanPolygon(mergedRaw, 0.25);
            }
        }

        // Fallback for partial-edge or multi-edge adjacency: OCCT Fuse + ShapeUpgrade_UnifySameDomain!
        if (mergedRaw.size() < 3) {
            TopoDS_Face f1 = makeOcctFace2D(poly1);
            TopoDS_Face f2 = makeOcctFace2D(poly2);
            if (f1.IsNull() || f2.IsNull()) return false;

            BRepAlgoAPI_Fuse fuser(f1, f2);
            fuser.SetFuzzyValue(0.35);
            fuser.Build();
            if (!fuser.IsDone() || fuser.Shape().IsNull()) return false;

            // Unify coplanar fused faces so the shared dividing edge is ACTUALLY removed!
            ShapeUpgrade_UnifySameDomain unifier(fuser.Shape(), Standard_True, Standard_True, Standard_False);
            unifier.Build();
            TopoDS_Shape unified = unifier.Shape();

            TopoDS_Face mergedFace;
            double bestA = 0.0;
            for (TopExp_Explorer exp(unified, TopAbs_FACE); exp.More(); exp.Next()) {
                TopoDS_Face f = TopoDS::Face(exp.Current());
                GProp_GProps gp;
                BRepGProp::SurfaceProperties(f, gp);
                double a = std::abs(gp.Mass());
                if (a > bestA) { bestA = a; mergedFace = f; }
            }
            if (mergedFace.IsNull()) return false;

            mergedRaw = sampleOcctWire2D(BRepTools::OuterWire(mergedFace));
            mergedRaw = cleanPolygon(mergedRaw, 0.25);
        }
        if (mergedRaw.size() < 3) return false;

        // Build clean CNC-filleted cutout contour from the combined raw polygon using exact OCCT 2D
        // (wraps smoothly around circular hole keep-in bosses like H10 and enforces R_min!)
        std::vector<bool> noFlags;
        auto combinedCut = buildCncPocketFromRawCell(mergedRaw, board, setup, simpleOuter, noFlags, true);
        if (combinedCut.size() < 3) return false;

        // Store combined result into i1, and erase i2
        int keepIdx = std::min(i1, i2);
        int dropIdx = std::max(i1, i2);

        res.pocketCells[static_cast<size_t>(keepIdx)].rawPoly = std::move(mergedRaw);
        res.pocketCells[static_cast<size_t>(keepIdx)].enabled = true;
        res.pocketCells[static_cast<size_t>(keepIdx)].mirrorTwinIdx = -1;
        res.smoothedCutouts2d[static_cast<size_t>(keepIdx)] = std::move(combinedCut);
        res.cutoutEnabled[static_cast<size_t>(keepIdx)] = 1;

        res.pocketCells.erase(res.pocketCells.begin() + dropIdx);
        res.smoothedCutouts2d.erase(res.smoothedCutouts2d.begin() + dropIdx);
        res.cutoutEnabled.erase(res.cutoutEnabled.begin() + dropIdx);

        // Fix mirrorTwinIdx indices after erasing dropIdx
        for (auto& c : res.pocketCells) {
            if (c.mirrorTwinIdx == dropIdx || c.mirrorTwinIdx == keepIdx) c.mirrorTwinIdx = -1;
            else if (c.mirrorTwinIdx > dropIdx) c.mirrorTwinIdx--;
        }
        return true;
    };

    // Remember mirror twins BEFORE mutating indices
    int twinA = res.pocketCells[static_cast<size_t>(idxA)].mirrorTwinIdx;
    int twinB = res.pocketCells[static_cast<size_t>(idxB)].mirrorTwinIdx;
    bool shouldMirror = setup.config.enforceSymmetry && setup.config.mirrorPocketEdits &&
                        twinA >= 0 && twinB >= 0 &&
                        twinA != idxA && twinA != idxB && twinB != idxA && twinB != idxB &&
                        arePocketsAdjacent(res, twinA, twinB, 3.5);

    int dropFirst = std::max(idxA, idxB);
    if (!fusePair(idxA, idxB)) {
        errorOut = "Failed to fuse the two pockets cleanly (check clearance or minimum radius).";
        return false;
    }

    if (shouldMirror) {
        if (twinA > dropFirst) twinA--;
        if (twinB > dropFirst) twinB--;
        int keepMain = std::min(idxA, idxB);
        int keepTwin = std::min(twinA, twinB);
        int dropTwin = std::max(twinA, twinB);
        if (fusePair(twinA, twinB)) {
            if (keepMain > dropTwin) keepMain--;
            if (keepMain >= 0 && keepTwin >= 0 &&
                static_cast<size_t>(keepMain) < res.pocketCells.size() &&
                static_cast<size_t>(keepTwin) < res.pocketCells.size()) {
                res.pocketCells[static_cast<size_t>(keepMain)].mirrorTwinIdx = keepTwin;
                res.pocketCells[static_cast<size_t>(keepTwin)].mirrorTwinIdx = keepMain;
            }
        }
    }

    reverifyActiveCutouts(board, setup, res);
    return true;
}

void TrussOptimizer::reverifyActiveCutouts(const BoardGeometryInfo& board,
                                           const BoardOptSetup& setup,
                                           TopOptResult& res) {
    if (!res.valid) return;
    if (res.cutoutEnabled.size() != res.smoothedCutouts2d.size()) {
        res.cutoutEnabled.assign(res.smoothedCutouts2d.size(), 1);
    }

    Mesh2D mesh;
    std::string err;
    if (!Mesh2D::build(board, setup, mesh, err)) return;

    const bool is25D = (setup.config.mfgMode == ManufacturingMode::Pocket25D &&
                        mesh.thicknessMm > setup.config.pocketFloorMm + 0.35);
    const double floorRatio = is25D
                                  ? std::clamp(setup.config.pocketFloorMm / mesh.thicknessMm, 0.05, 0.85)
                                  : 0.0;
    const double floorRatio3 = floorRatio * floorRatio * floorRatio;

    const size_t nElem = mesh.elems.size();
    const size_t gridSize = static_cast<size_t>(mesh.nx * mesh.ny);
    const double elemVolMm3 = mesh.cellSizeMm * mesh.cellSizeMm * mesh.thicknessMm;
    const double massPerElemGrams = elemVolMm3 * setup.config.material.densityKgM3 * 1e-6;

    res.nx = mesh.nx;
    res.ny = mesh.ny;
    res.originU = mesh.originU;
    res.originV = mesh.originV;
    res.cellSizeMm = mesh.cellSizeMm;
    res.cellState = mesh.cellState;
    res.density.assign(gridSize, 0.0f);
    res.vonMisesMPa.assign(gridSize, 0.0f);
    res.dispMagMm.assign(gridSize, 0.0f);

    res.mfgModeUsed = is25D ? ManufacturingMode::Pocket25D : ManufacturingMode::Cutout2D;
    res.pocketSidesUsed = setup.config.pocketSides;
    res.pocketFloorMmUsed = is25D ? setup.config.pocketFloorMm : 0.0;
    if (!is25D) {
        res.pocketDepthPerSideMm = mesh.thicknessMm;
    } else if (setup.config.pocketSides == PocketSideMode::DoubleSided) {
        res.pocketDepthPerSideMm = 0.5 * (mesh.thicknessMm - setup.config.pocketFloorMm);
    } else {
        res.pocketDepthPerSideMm = mesh.thicknessMm - setup.config.pocketFloorMm;
    }

    std::vector<double> memScale(nElem, 1.0);
    std::vector<double> bendScale(nElem, 1.0);
    double totalMassFrac = 0.0;

    for (size_t e = 0; e < nElem; ++e) {
        const auto& el = mesh.elems[e];
        bool cutOut = false;
        if (el.state == CellDesign) {
            for (size_t p = 0; p < res.smoothedCutouts2d.size(); ++p) {
                if (!res.cutoutEnabled[p]) continue;
                if (Mesh2D::pointInPolygon(el.center, res.smoothedCutouts2d[p])) {
                    cutOut = true;
                    break;
                }
            }
        }
        if (cutOut) {
            res.density[static_cast<size_t>(el.gridIndex)] = is25D ? static_cast<float>(floorRatio) : 0.0f;
            memScale[e]  = is25D ? floorRatio  : 1e-6;
            bendScale[e] = is25D ? floorRatio3 : 1e-6;
            totalMassFrac += is25D ? floorRatio : 0.0;
        } else {
            res.density[static_cast<size_t>(el.gridIndex)] = 1.0f;
            memScale[e] = 1.0;
            bendScale[e] = 1.0;
            totalMassFrac += 1.0;
        }
    }

    res.originalMassGrams = static_cast<double>(nElem) * massPerElemGrams;
    res.optimizedMassGrams = totalMassFrac * massPerElemGrams;
    res.massReductionPct = (res.originalMassGrams > 1e-9)
                               ? (100.0 * (res.originalMassGrams - res.optimizedMassGrams) / res.originalMassGrams)
                               : 0.0;

    if (!setup.supports.empty() && !setup.loads.empty()) {
        FeaSolver fea;
        if (fea.prepare(mesh, setup, err)) {
            std::vector<double> ones(nElem, 1.0);
            FeaSolveOutput baseOut, verifyOut;
            if (fea.solve(ones, ones, true, baseOut, err) &&
                fea.solve(memScale, bendScale, true, verifyOut, err)) {
                res.hasFeaVerification = true;
                res.usedBendingMode = fea.usesBending();
                res.originalMaxDispMm = baseOut.maxDispMm;
                res.optimizedMaxDispMm = verifyOut.maxDispMm;
                res.originalMaxStressMPa = baseOut.maxVonMisesMPa;
                res.optimizedMaxStressMPa = verifyOut.maxVonMisesMPa;
                res.safetyFactor = (verifyOut.maxVonMisesMPa > 1e-6)
                                       ? (setup.config.material.yieldStressMPa / verifyOut.maxVonMisesMPa)
                                       : 999.0;
                for (size_t e = 0; e < nElem; ++e) {
                    size_t gIdx = static_cast<size_t>(mesh.elems[e].gridIndex);
                    res.vonMisesMPa[gIdx] = verifyOut.elemVonMises[e];
                    res.dispMagMm[gIdx]   = verifyOut.elemDispMag[e];
                }
            }
        }
    }
}

} // namespace bto
