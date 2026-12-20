#include "cad/PartDeduplicator.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <vector>

namespace bto::cad_detail {

namespace {

std::vector<Vec2> activeCutoutCentroids(const TopOptResult& res) {
    std::vector<Vec2> out;
    for (size_t k = 0; k < res.smoothedCutouts2d.size(); ++k) {
        if (k < res.cutoutEnabled.size() && res.cutoutEnabled[k] == 0) continue;
        const auto& loop = res.smoothedCutouts2d[k];
        if (loop.size() < 3) continue;
        double sx = 0.0, sy = 0.0;
        for (const auto& p : loop) {
            sx += p.x;
            sy += p.y;
        }
        double inv = 1.0 / static_cast<double>(loop.size());
        out.push_back({sx * inv, sy * inv});
    }
    return out;
}

} // namespace

std::string stripSwInstanceSuffix(std::string s) {
    auto trimRight = [](std::string& str) {
        while (!str.empty() && std::isspace(static_cast<unsigned char>(str.back()))) {
            str.pop_back();
        }
    };
    trimRight(s);
    while (!s.empty() && (s.back() == ']' || s.back() == '>' || s.back() == ')')) {
        char openCh = (s.back() == ']') ? '[' : ((s.back() == '>') ? '<' : '(');
        size_t pos = s.find_last_of(openCh);
        if (pos == std::string::npos || pos == 0 || pos + 2 > s.size()) break;
        bool allDigits = true;
        for (size_t k = pos + 1; k + 1 < s.size(); ++k) {
            if (!std::isdigit(static_cast<unsigned char>(s[k]))) {
                allDigits = false;
                break;
            }
        }
        if (!allDigits) break;
        s = s.substr(0, pos);
        trimRight(s);
    }
    return s;
}

std::string stripTrailingIndexSuffix(std::string s) {
    auto trimRight = [](std::string& str) {
        while (!str.empty() && std::isspace(static_cast<unsigned char>(str.back()))) {
            str.pop_back();
        }
    };
    trimRight(s);
    if (s.empty()) return s;
    size_t pos = s.size();
    while (pos > 0 && std::isdigit(static_cast<unsigned char>(s[pos - 1]))) {
        pos--;
    }
    if (pos < s.size() && pos >= 2) {
        char sep = s[pos - 1];
        if (sep == '_' || sep == '-' || sep == ' ') {
            s = s.substr(0, pos - 1);
            trimRight(s);
        }
    }
    return s;
}

std::string deriveGroupRawName(const std::vector<size_t>& memberBodyIdx,
                               const std::vector<BodyRecord>& bodies) {
    if (memberBodyIdx.empty()) return "body";
    if (memberBodyIdx.size() == 1) return bodies[memberBodyIdx[0]].name;

    std::vector<std::string> cleaned;
    cleaned.reserve(memberBodyIdx.size());
    for (size_t idx : memberBodyIdx) {
        cleaned.push_back(stripSwInstanceSuffix(bodies[idx].name));
    }
    bool allSameCleaned = !cleaned[0].empty();
    for (size_t k = 1; k < cleaned.size() && allSameCleaned; ++k) {
        if (cleaned[k] != cleaned[0]) allSameCleaned = false;
    }
    if (allSameCleaned) return cleaned[0];

    std::vector<std::string> idxCleaned;
    idxCleaned.reserve(cleaned.size());
    for (const auto& c : cleaned) {
        idxCleaned.push_back(stripTrailingIndexSuffix(c));
    }
    bool allSameIdx = !idxCleaned[0].empty();
    for (size_t k = 1; k < idxCleaned.size() && allSameIdx; ++k) {
        if (idxCleaned[k] != idxCleaned[0]) allSameIdx = false;
    }
    if (allSameIdx) return idxCleaned[0];

    return !idxCleaned[0].empty() ? idxCleaned[0] : cleaned[0];
}

Shape3DSignature computeShape3DSignature(const TopoDS_Shape& shape) {
    Shape3DSignature sig;
    if (shape.IsNull()) return sig;

    try {
        GProp_GProps vprops;
        BRepGProp::VolumeProperties(shape, vprops);
        if (vprops.Mass() <= 1e-9) return sig;

        GProp_PrincipalProps pp = vprops.PrincipalProperties();
        double i1 = 0.0, i2 = 0.0, i3 = 0.0;
        pp.Moments(i1, i2, i3);
        gp_Pnt com = vprops.CentreOfMass();

        struct MomAxis {
            double I = 0.0;
            gp_Vec axis;
        };
        std::array<MomAxis, 3> axes{{
            {i1, pp.FirstAxisOfInertia()},
            {i2, pp.SecondAxisOfInertia()},
            {i3, pp.ThirdAxisOfInertia()}
        }};
        std::sort(axes.begin(), axes.end(), [](const MomAxis& a, const MomAxis& b) {
            return a.I > b.I;
        });
        for (int k = 0; k < 3; ++k) {
            sig.principalMoments[static_cast<size_t>(k)] = axes[static_cast<size_t>(k)].I;
        }

        gp_Vec e1 = axes[0].axis;
        gp_Vec e2 = axes[1].axis;
        if (e1.Magnitude() > 1e-12) e1.Normalize();
        else e1 = gp_Vec(1.0, 0.0, 0.0);
        e2 = e2 - e1 * e2.Dot(e1);
        if (e2.Magnitude() > 1e-12) {
            e2.Normalize();
        } else {
            gp_Vec ref = (std::abs(e1.Z()) < 0.9) ? gp_Vec(0.0, 0.0, 1.0) : gp_Vec(1.0, 0.0, 0.0);
            e2 = ref.Crossed(e1);
            if (e2.Magnitude() > 1e-12) e2.Normalize();
            else e2 = gp_Vec(0.0, 1.0, 0.0);
        }
        gp_Vec e3 = e1.Crossed(e2);
        if (e3.Magnitude() > 1e-12) e3.Normalize();

        std::vector<double> rawRadii;
        double s1 = 0.0, s2 = 0.0, s3 = 0.0;
        for (TopExp_Explorer fexp(shape, TopAbs_FACE); fexp.More(); fexp.Next()) {
            const TopoDS_Face& face = TopoDS::Face(fexp.Current());
            GProp_GProps fprops;
            BRepGProp::SurfaceProperties(face, fprops);
            double fArea = fprops.Mass();
            if (!std::isfinite(fArea) || fArea <= 1e-9) continue;

            sig.totalArea += fArea;
            BRepAdaptor_Surface surf(face, Standard_True);
            int typeIdx = 5;
            switch (surf.GetType()) {
                case GeomAbs_Plane:    typeIdx = 0; break;
                case GeomAbs_Cylinder: {
                    typeIdx = 1;
                    double r = surf.Cylinder().Radius();
                    if (std::isfinite(r) && r > 1e-4 && r < 1e5) {
                        rawRadii.push_back(r);
                    }
                    break;
                }
                case GeomAbs_Cone:     typeIdx = 2; break;
                case GeomAbs_Torus:    typeIdx = 3; break;
                case GeomAbs_Sphere:   typeIdx = 4; break;
                default:               typeIdx = 5; break;
            }
            sig.typeAreas[static_cast<size_t>(typeIdx)] += fArea;

            gp_Pnt fc = fprops.CentreOfMass();
            gp_Vec d(com, fc);
            double d1 = d.Dot(e1);
            double d2 = d.Dot(e2);
            double d3 = d.Dot(e3);
            s1 += fArea * d1 * d1 * d1;
            s2 += fArea * d2 * d2 * d2;
            s3 += fArea * d3 * d3 * d3;
        }

        std::sort(rawRadii.begin(), rawRadii.end());
        for (double r : rawRadii) {
            if (sig.uniqueCylRadii.empty() || std::abs(r - sig.uniqueCylRadii.back()) > 0.05) {
                sig.uniqueCylRadii.push_back(r);
            }
        }

        if (sig.totalArea > 1e-6 &&
            sig.principalMoments[0] > 1.08 * sig.principalMoments[1] &&
            sig.principalMoments[1] > 1.08 * sig.principalMoments[2] &&
            sig.principalMoments[2] > 1e-6) {
            double L = std::max(1.0, std::sqrt(sig.totalArea));
            double norm = sig.totalArea * L * L * L;
            double n1 = s1 / norm;
            double n2 = s2 / norm;
            double n3 = s3 / norm;
            if (std::abs(n1) > 1e-3 && std::abs(n2) > 1e-3 && std::abs(n3) > 1e-3) {
                sig.isChiral = true;
                sig.chiralitySign = ((n1 * n2 * n3) >= 0.0) ? 1 : -1;
            }
        }

        sig.valid = true;
    } catch (...) {
        sig.valid = false;
    }
    return sig;
}

bool areShapes3DGeometricallySame(const BodyRecord& a,
                                  const Shape3DSignature& sigA,
                                  const BodyRecord& b,
                                  const Shape3DSignature& sigB) {
    double maxV = std::max(1.0, std::max(a.volumeMm3, b.volumeMm3));
    if (std::abs(a.volumeMm3 - b.volumeMm3) > std::max(1.0, 0.015 * maxV)) return false;

    double maxA = std::max(1.0, std::max(a.surfaceAreaMm2, b.surfaceAreaMm2));
    if (std::abs(a.surfaceAreaMm2 - b.surfaceAreaMm2) > std::max(1.0, 0.02 * maxA)) return false;

    for (int k = 0; k < 3; ++k) {
        double la = a.obbExtents[static_cast<size_t>(k)];
        double lb = b.obbExtents[static_cast<size_t>(k)];
        double maxL = std::max(1.0, std::max(la, lb));
        if (std::abs(la - lb) > std::max(0.35, 0.02 * maxL)) return false;
    }

    if (a.shaftInfo.has_value() && b.shaftInfo.has_value()) {
        double maxLen = std::max(1.0, std::max(a.shaftInfo->lengthMm, b.shaftInfo->lengthMm));
        if (std::abs(a.shaftInfo->lengthMm - b.shaftInfo->lengthMm) > std::max(0.3, 0.02 * maxLen)) return false;
        if (std::abs(a.shaftInfo->outerDiameterMm - b.shaftInfo->outerDiameterMm) > 0.2) return false;
        if (std::abs(a.shaftInfo->innerDiameterMm - b.shaftInfo->innerDiameterMm) > 0.2) return false;
    }

    if (sigA.valid && sigB.valid) {
        for (int k = 0; k < 3; ++k) {
            double ia = sigA.principalMoments[static_cast<size_t>(k)];
            double ib = sigB.principalMoments[static_cast<size_t>(k)];
            double maxI = std::max(1.0, std::max(ia, ib));
            if (std::abs(ia - ib) > std::max(1e-2, 0.03 * maxI)) return false;
        }
        double maxTotArea = std::max(1.0, std::max(sigA.totalArea, sigB.totalArea));
        double areaTol = std::max(1.5, 0.035 * maxTotArea);
        for (size_t k = 0; k < sigA.typeAreas.size(); ++k) {
            if (std::abs(sigA.typeAreas[k] - sigB.typeAreas[k]) > areaTol) return false;
        }
        if (sigA.uniqueCylRadii.size() != sigB.uniqueCylRadii.size()) return false;
        for (size_t k = 0; k < sigA.uniqueCylRadii.size(); ++k) {
            if (std::abs(sigA.uniqueCylRadii[k] - sigB.uniqueCylRadii[k]) > 0.15) return false;
        }
        if (sigA.isChiral && sigB.isChiral && sigA.chiralitySign != sigB.chiralitySign) {
            return false;
        }
    }
    return true;
}

bool areOptResultsEquivalent(const BoardGeometryInfo& boardA,
                             const TopOptResult& resA,
                             const TopOptResult& resB,
                             const BoardTransform2D& xform) {
    if (!resA.valid || !resB.valid) return false;
    if (resA.mfgModeUsed != resB.mfgModeUsed) return false;
    if (resA.mfgModeUsed == ManufacturingMode::Pocket25D) {
        if (resA.pocketSidesUsed != resB.pocketSidesUsed) return false;
        if (std::abs(resA.pocketFloorMmUsed - resB.pocketFloorMmUsed) > 0.08) return false;
    }
    if (std::abs(resA.massReductionPct - resB.massReductionPct) > 0.75) return false;

    auto cA = activeCutoutCentroids(resA);
    auto cB = activeCutoutCentroids(resB);
    if (cA.size() != cB.size()) return false;
    if (cA.empty()) return true;

    double maxDiag = std::max(10.0, std::hypot(boardA.widthMm, boardA.heightMm));
    double cenTol = std::max(1.8, 0.025 * maxDiag);
    std::vector<uint8_t> usedB(cB.size(), 0);
    for (const auto& pa : cA) {
        Vec2 mapped = xform.mapPoint(pa);
        int bestIdx = -1;
        double bestD = cenTol;
        for (size_t j = 0; j < cB.size(); ++j) {
            if (usedB[j]) continue;
            double d = std::hypot(mapped.x - cB[j].x, mapped.y - cB[j].y);
            if (d <= bestD) {
                bestD = d;
                bestIdx = static_cast<int>(j);
            }
        }
        if (bestIdx < 0) return false;
        usedB[static_cast<size_t>(bestIdx)] = 1;
    }
    return true;
}

} // namespace bto::cad_detail
