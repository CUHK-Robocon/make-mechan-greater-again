#include "core/BoardSimilarity.hpp"

#include "solver/TrussOptimizer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace bto {

namespace {

struct CandidateMat {
    double m00, m01, m10, m11;
    bool mirror;
};

std::vector<Vec2> resampleClosedContour(const std::vector<Vec2>& poly, int targetCount) {
    std::vector<Vec2> out;
    if (poly.size() < 3 || targetCount < 3) return out;

    const size_t n = poly.size();
    std::vector<double> cumLen(n + 1, 0.0);
    for (size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        cumLen[i + 1] = cumLen[i] + std::hypot(b.x - a.x, b.y - a.y);
    }
    const double totalLen = cumLen.back();
    if (totalLen < 1e-6) return out;

    out.reserve(static_cast<size_t>(targetCount));
    size_t seg = 0;
    for (int k = 0; k < targetCount; ++k) {
        double target = (static_cast<double>(k) / static_cast<double>(targetCount)) * totalLen;
        while (seg + 1 < n && cumLen[seg + 1] < target) {
            seg++;
        }
        double segLen = cumLen[seg + 1] - cumLen[seg];
        double t = (segLen > 1e-9) ? std::clamp((target - cumLen[seg]) / segLen, 0.0, 1.0) : 0.0;
        const Vec2& a = poly[seg];
        const Vec2& b = poly[(seg + 1) % n];
        out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
    }
    return out;
}

Vec2 meanPoint(const std::vector<Vec2>& pts) {
    if (pts.empty()) return {};
    double sx = 0.0, sy = 0.0;
    for (const auto& p : pts) {
        sx += p.x;
        sy += p.y;
    }
    double inv = 1.0 / static_cast<double>(pts.size());
    return {sx * inv, sy * inv};
}

void pushUniqueCandidate(std::vector<CandidateMat>& cands, const CandidateMat& c) {
    for (const auto& ex : cands) {
        if (ex.mirror == c.mirror &&
            std::abs(ex.m00 - c.m00) < 1e-3 &&
            std::abs(ex.m01 - c.m01) < 1e-3 &&
            std::abs(ex.m10 - c.m10) < 1e-3 &&
            std::abs(ex.m11 - c.m11) < 1e-3) {
            return;
        }
    }
    cands.push_back(c);
}

int remapHoleId(const std::unordered_map<int, int>& map, int srcHoleId) {
    if (srcHoleId < 0) return -1;
    auto it = map.find(srcHoleId);
    return (it != map.end()) ? it->second : -1;
}

} // namespace

BoardTransform2D BoardSimilarity::matchBoards(const BoardGeometryInfo& boardA,
                                              const BoardGeometryInfo& boardB) {
    BoardTransform2D none;
    if (boardA.outerContour2d.size() < 3 || boardB.outerContour2d.size() < 3) return none;

    // 1. Fast scalar invariant filters
    const double maxT = std::max(boardA.thicknessMm, boardB.thicknessMm);
    if (std::abs(boardA.thicknessMm - boardB.thicknessMm) > std::max(0.25, 0.03 * maxT)) {
        return none;
    }
    const double maxArea = std::max(boardA.planarAreaMm2, boardB.planarAreaMm2);
    if (std::abs(boardA.planarAreaMm2 - boardB.planarAreaMm2) > std::max(15.0, 0.04 * maxArea)) {
        return none;
    }
    if (boardA.holes.size() != boardB.holes.size()) {
        return none;
    }

    const double diagA = std::hypot(boardA.widthMm, boardA.heightMm);
    const double diagB = std::hypot(boardB.widthMm, boardB.heightMm);
    const double maxDiag = std::max(10.0, std::max(diagA, diagB));

    const double majorA = std::max(boardA.widthMm, boardA.heightMm);
    const double minorA = std::min(boardA.widthMm, boardA.heightMm);
    const double majorB = std::max(boardB.widthMm, boardB.heightMm);
    const double minorB = std::min(boardB.widthMm, boardB.heightMm);
    const double dimTol = std::max(1.5, 0.05 * maxDiag);
    if (std::abs(majorA - majorB) > dimTol || std::abs(minorA - minorB) > dimTol) {
        return none;
    }

    // Sorted hole radii check
    std::vector<double> rA, rB;
    rA.reserve(boardA.holes.size());
    rB.reserve(boardB.holes.size());
    for (const auto& h : boardA.holes) rA.push_back(h.radiusMm);
    for (const auto& h : boardB.holes) rB.push_back(h.radiusMm);
    std::sort(rA.begin(), rA.end());
    std::sort(rB.begin(), rB.end());
    for (size_t i = 0; i < rA.size(); ++i) {
        double rMax = std::max(rA[i], rB[i]);
        if (std::abs(rA[i] - rB[i]) > std::max(0.30, 0.05 * rMax)) {
            return none;
        }
    }

    // 2. Resample outer contours uniformly (centroid of uniform arc-length samples is rigid-invariant)
    constexpr int kSampleN = 96;
    auto ptsA = resampleClosedContour(boardA.outerContour2d, kSampleN);
    auto ptsB = resampleClosedContour(boardB.outerContour2d, kSampleN);
    if (ptsA.size() != kSampleN || ptsB.size() != kSampleN) return none;

    const Vec2 cA = meanPoint(ptsA);
    const Vec2 cB = meanPoint(ptsB);

    // 3. Build candidate orthonormal 2x2 transforms (rotations + mirror reflections)
    std::vector<CandidateMat> cands;
    cands.reserve(48);

    // Standard 8 dihedral axis-aligned transforms
    pushUniqueCandidate(cands, { 1,  0,  0,  1, false});
    pushUniqueCandidate(cands, {-1,  0,  0, -1, false});
    pushUniqueCandidate(cands, { 0, -1,  1,  0, false});
    pushUniqueCandidate(cands, { 0,  1, -1,  0, false});
    pushUniqueCandidate(cands, {-1,  0,  0,  1, true});
    pushUniqueCandidate(cands, { 1,  0,  0, -1, true});
    pushUniqueCandidate(cands, { 0,  1,  1,  0, true});
    pushUniqueCandidate(cands, { 0, -1, -1,  0, true});

    // Exact rotational/reflective alignment from distinctive off-center hole
    int bestAnchorIdx = -1;
    int bestMultiplicity = 1000000;
    double bestAnchorDist = -1.0;
    for (size_t i = 0; i < boardA.holes.size(); ++i) {
        double d = std::hypot(boardA.holes[i].center2d.x - cA.x, boardA.holes[i].center2d.y - cA.y);
        if (d < 2.0) continue;
        int mult = 0;
        for (size_t j = 0; j < boardA.holes.size(); ++j) {
            if (std::abs(boardA.holes[i].radiusMm - boardA.holes[j].radiusMm) <=
                std::max(0.35, 0.06 * std::max(boardA.holes[i].radiusMm, boardA.holes[j].radiusMm))) {
                mult++;
            }
        }
        if (mult < bestMultiplicity || (mult == bestMultiplicity && d > bestAnchorDist)) {
            bestMultiplicity = mult;
            bestAnchorDist = d;
            bestAnchorIdx = static_cast<int>(i);
        }
    }

    if (bestAnchorIdx >= 0) {
        const auto& hA = boardA.holes[static_cast<size_t>(bestAnchorIdx)];
        double dxA = hA.center2d.x - cA.x;
        double dyA = hA.center2d.y - cA.y;
        double ax = dxA / bestAnchorDist;
        double ay = dyA / bestAnchorDist;
        for (const auto& hB : boardB.holes) {
            if (std::abs(hA.radiusMm - hB.radiusMm) >
                std::max(0.35, 0.06 * std::max(hA.radiusMm, hB.radiusMm))) {
                continue;
            }
            double dxB = hB.center2d.x - cB.x;
            double dyB = hB.center2d.y - cB.y;
            double dB = std::hypot(dxB, dyB);
            if (dB < 2.0 || std::abs(bestAnchorDist - dB) > std::max(1.5, 0.05 * maxDiag)) {
                continue;
            }
            double bx = dxB / dB;
            double by = dyB / dB;
            // Rotation det = +1 taking (ax, ay) -> (bx, by)
            double cRot = ax * bx + ay * by;
            double sRot = ax * by - ay * bx;
            pushUniqueCandidate(cands, {cRot, -sRot, sRot, cRot, false});
            // Reflection det = -1 taking (ax, ay) -> (bx, by)
            double cRef = ax * bx - ay * by;
            double sRef = ax * by + ay * bx;
            pushUniqueCandidate(cands, {cRef, sRef, sRef, -cRef, true});
        }
    } else {
        // Fallback for holeless symmetric boards: align furthest contour sample in A to top-8 in B
        size_t idxMaxA = 0;
        double maxDistA = -1.0;
        for (size_t i = 0; i < ptsA.size(); ++i) {
            double d = std::hypot(ptsA[i].x - cA.x, ptsA[i].y - cA.y);
            if (d > maxDistA) {
                maxDistA = d;
                idxMaxA = i;
            }
        }
        if (maxDistA > 2.0) {
            double ax = (ptsA[idxMaxA].x - cA.x) / maxDistA;
            double ay = (ptsA[idxMaxA].y - cA.y) / maxDistA;
            std::vector<std::pair<double, size_t>> distB;
            distB.reserve(ptsB.size());
            for (size_t i = 0; i < ptsB.size(); ++i) {
                double d = std::hypot(ptsB[i].x - cB.x, ptsB[i].y - cB.y);
                if (std::abs(d - maxDistA) <= std::max(1.5, 0.05 * maxDiag)) {
                    distB.push_back({std::abs(d - maxDistA), i});
                }
            }
            std::sort(distB.begin(), distB.end());
            size_t lim = std::min<size_t>(distB.size(), 12);
            for (size_t k = 0; k < lim; ++k) {
                const Vec2& pb = ptsB[distB[k].second];
                double dxB = pb.x - cB.x;
                double dyB = pb.y - cB.y;
                double dB = std::hypot(dxB, dyB);
                if (dB < 2.0) continue;
                double bx = dxB / dB;
                double by = dyB / dB;
                double cRot = ax * bx + ay * by;
                double sRot = ax * by - ay * bx;
                pushUniqueCandidate(cands, {cRot, -sRot, sRot, cRot, false});
                double cRef = ax * bx - ay * by;
                double sRef = ax * by + ay * bx;
                pushUniqueCandidate(cands, {cRef, sRef, sRef, -cRef, true});
            }
        }
    }

    const double contourTol = std::max(1.2, 0.022 * maxDiag);
    const double holeTol = std::max(0.8, 0.015 * maxDiag);

    bool hasBestIdentical = false;
    bool hasBestMirror = false;
    BoardTransform2D bestIdentical;
    BoardTransform2D bestMirror;
    double bestScoreIdentical = std::numeric_limits<double>::infinity();
    double bestScoreMirror = std::numeric_limits<double>::infinity();

    std::vector<Vec2> mappedA(kSampleN);
    for (const auto& cand : cands) {
        for (int i = 0; i < kSampleN; ++i) {
            double dx = ptsA[static_cast<size_t>(i)].x - cA.x;
            double dy = ptsA[static_cast<size_t>(i)].y - cA.y;
            mappedA[static_cast<size_t>(i)] = {
                cB.x + cand.m00 * dx + cand.m01 * dy,
                cB.y + cand.m10 * dx + cand.m11 * dy
            };
        }

        // Bidirectional nearest-neighbor max error on outer contour
        double maxErrAB = 0.0;
        for (int i = 0; i < kSampleN; ++i) {
            const Vec2& p = mappedA[static_cast<size_t>(i)];
            double minD2 = 1e18;
            for (int j = 0; j < kSampleN; ++j) {
                const Vec2& q = ptsB[static_cast<size_t>(j)];
                double d2 = (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y);
                if (d2 < minD2) minD2 = d2;
            }
            maxErrAB = std::max(maxErrAB, std::sqrt(minD2));
            if (maxErrAB > contourTol) break;
        }
        if (maxErrAB > contourTol) continue;

        double maxErrBA = 0.0;
        for (int j = 0; j < kSampleN; ++j) {
            const Vec2& q = ptsB[static_cast<size_t>(j)];
            double minD2 = 1e18;
            for (int i = 0; i < kSampleN; ++i) {
                const Vec2& p = mappedA[static_cast<size_t>(i)];
                double d2 = (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y);
                if (d2 < minD2) minD2 = d2;
            }
            maxErrBA = std::max(maxErrBA, std::sqrt(minD2));
            if (maxErrBA > contourTol) break;
        }
        const double contourErr = std::max(maxErrAB, maxErrBA);
        if (contourErr > contourTol) continue;

        // 1-to-1 greedy hole verification & ID mapping
        std::vector<uint8_t> usedB(boardB.holes.size(), 0);
        std::unordered_map<int, int> hMap;
        hMap.reserve(boardA.holes.size());
        double maxHoleErr = 0.0;
        bool holesOk = true;
        for (const auto& hA : boardA.holes) {
            double dx = hA.center2d.x - cA.x;
            double dy = hA.center2d.y - cA.y;
            Vec2 mPos{cB.x + cand.m00 * dx + cand.m01 * dy,
                      cB.y + cand.m10 * dx + cand.m11 * dy};
            int bestJ = -1;
            double bestD = holeTol + 1.0;
            for (size_t j = 0; j < boardB.holes.size(); ++j) {
                if (usedB[j]) continue;
                const auto& hB = boardB.holes[j];
                if (std::abs(hA.radiusMm - hB.radiusMm) >
                    std::max(0.35, 0.06 * std::max(hA.radiusMm, hB.radiusMm))) {
                    continue;
                }
                double d = std::hypot(mPos.x - hB.center2d.x, mPos.y - hB.center2d.y);
                if (d < bestD) {
                    bestD = d;
                    bestJ = static_cast<int>(j);
                }
            }
            if (bestJ < 0 || bestD > holeTol) {
                holesOk = false;
                break;
            }
            usedB[static_cast<size_t>(bestJ)] = 1;
            hMap[hA.id] = boardB.holes[static_cast<size_t>(bestJ)].id;
            maxHoleErr = std::max(maxHoleErr, bestD);
        }
        if (!holesOk) continue;

        const double score = contourErr + maxHoleErr;
        BoardTransform2D candidateXform;
        candidateXform.relation = cand.mirror ? BoardRelation::MirrorSymmetric : BoardRelation::Identical;
        candidateXform.originA = cA;
        candidateXform.originB = cB;
        candidateXform.m00 = cand.m00;
        candidateXform.m01 = cand.m01;
        candidateXform.m10 = cand.m10;
        candidateXform.m11 = cand.m11;
        candidateXform.contourErrorMm = contourErr;
        candidateXform.holeErrorMm = maxHoleErr;
        candidateXform.holeIdMap = std::move(hMap);

        if (!cand.mirror) {
            if (score < bestScoreIdentical) {
                bestScoreIdentical = score;
                bestIdentical = std::move(candidateXform);
                hasBestIdentical = true;
            }
        } else {
            if (score < bestScoreMirror) {
                bestScoreMirror = score;
                bestMirror = std::move(candidateXform);
                hasBestMirror = true;
            }
        }
    }

    // Prefer Identical when an equally good rigid motion exists (prevents labeling
    // symmetric square plates as Mirrored when they are physically identical).
    if (hasBestIdentical && (!hasBestMirror || bestScoreIdentical <= bestScoreMirror + 0.25)) {
        return bestIdentical;
    }
    if (hasBestMirror) {
        return bestMirror;
    }
    return none;
}

std::vector<BoardMatchEntry> BoardSimilarity::findMatchingSiblings(const BodyRecord& srcRec,
                                                                   const std::vector<BodyRecord>& bodies) {
    std::vector<BoardMatchEntry> matches;
    if (srcRec.verifiedCategory != BodyCategory::Board || !srcRec.boardInfo.has_value()) {
        return matches;
    }

    for (const auto& other : bodies) {
        if (other.id == srcRec.id) continue;
        if (other.verifiedCategory != BodyCategory::Board || !other.boardInfo.has_value()) continue;
        BoardTransform2D xform = matchBoards(*srcRec.boardInfo, *other.boardInfo);
        if (xform.valid()) {
            BoardMatchEntry entry;
            entry.targetBodyId = other.id;
            entry.transform = std::move(xform);
            matches.push_back(std::move(entry));
        }
    }
    return matches;
}

BoardOptSetup BoardSimilarity::mapSetup(const BoardOptSetup& srcSetup,
                                        const BoardTransform2D& xform,
                                        const BoardGeometryInfo& dstBoard) {
    BoardOptSetup dst;
    dst.config = srcSetup.config;

    // Transform custom symmetry axis if valid
    if (srcSetup.config.customSymmetryAxis.valid) {
        dst.config.customSymmetryAxis.valid = true;
        dst.config.customSymmetryAxis.origin = xform.mapPoint(srcSetup.config.customSymmetryAxis.origin);
        Vec2 d = xform.mapVector(srcSetup.config.customSymmetryAxis.dir);
        double len = std::hypot(d.x, d.y);
        dst.config.customSymmetryAxis.dir = (len > 1e-9) ? Vec2{d.x / len, d.y / len} : Vec2{0.0, 1.0};
        dst.config.customSymmetryAxis.errorMm = srcSetup.config.customSymmetryAxis.errorMm;
        dst.config.customSymmetryAxis.isCircular = srcSetup.config.customSymmetryAxis.isCircular;
        dst.config.customSymmetryAxis.detectedRotOrder = srcSetup.config.customSymmetryAxis.detectedRotOrder;
    } else {
        dst.config.customSymmetryAxis = TrussOptimizer::detectSymmetryAxis(dstBoard);
        dst.config.useCustomSymmetry = false;
    }

    // Remap selected truss hole IDs
    for (int hid : srcSetup.selectedTrussHoleIds) {
        int mapped = remapHoleId(xform.holeIdMap, hid);
        if (mapped >= 0) dst.selectedTrussHoleIds.push_back(mapped);
    }

    // Remap custom ribs
    for (const auto& r : srcSetup.customRibs) {
        CustomRibEdge nr;
        nr.holeIdA = remapHoleId(xform.holeIdMap, r.holeIdA);
        nr.holeIdB = remapHoleId(xform.holeIdMap, r.holeIdB);
        nr.ptA = xform.mapPoint(r.ptA);
        nr.ptB = xform.mapPoint(r.ptB);
        dst.customRibs.push_back(std::move(nr));
    }

    // Remap auto hole roles
    dst.autoRolesInitialized = srcSetup.autoRolesInitialized;
    for (int hid : srcSetup.autoFixedHoleIds) {
        int mapped = remapHoleId(xform.holeIdMap, hid);
        if (mapped >= 0) dst.autoFixedHoleIds.push_back(mapped);
    }
    for (int hid : srcSetup.autoLoadedHoleIds) {
        int mapped = remapHoleId(xform.holeIdMap, hid);
        if (mapped >= 0) dst.autoLoadedHoleIds.push_back(mapped);
    }

    // Remap supports
    for (const auto& s : srcSetup.supports) {
        BoardSupport ns = s;
        ns.holeId = remapHoleId(xform.holeIdMap, s.holeId);
        ns.center2d = xform.mapPoint(s.center2d);
        if (ns.holeId >= 0) ns.label = "H" + std::to_string(ns.holeId) + " Support";
        dst.supports.push_back(std::move(ns));
    }

    // Remap loads (rotate/mirror in-plane vector Fx/Fy; preserve Fz)
    for (const auto& l : srcSetup.loads) {
        BoardLoad nl = l;
        nl.holeId = remapHoleId(xform.holeIdMap, l.holeId);
        nl.center2d = xform.mapPoint(l.center2d);
        Vec2 f2 = xform.mapVector({l.fxN, l.fyN});
        nl.fxN = f2.x;
        nl.fyN = f2.y;
        if (nl.holeId >= 0) nl.label = "H" + std::to_string(nl.holeId) + " Load";
        dst.loads.push_back(std::move(nl));
    }

    // Remap custom Keep-In / Void regions
    for (const auto& reg : srcSetup.customRegions) {
        BoardCustomRegion nreg = reg;
        nreg.center2d = xform.mapPoint(reg.center2d);
        dst.customRegions.push_back(std::move(nreg));
    }

    return dst;
}

TopOptResult BoardSimilarity::mapResult(const TopOptResult& srcResult,
                                        const BoardTransform2D& xform,
                                        const BoardGeometryInfo& dstBoard,
                                        const BoardOptSetup& dstSetup) {
    TopOptResult dstRes;
    if (!srcResult.valid) return dstRes;

    dstRes.valid = true;
    dstRes.mfgModeUsed = srcResult.mfgModeUsed;
    dstRes.pocketSidesUsed = srcResult.pocketSidesUsed;
    dstRes.pocketFloorMmUsed = srcResult.pocketFloorMmUsed;
    dstRes.pocketDepthPerSideMm = srcResult.pocketDepthPerSideMm;
    dstRes.methodUsed = srcResult.methodUsed;
    dstRes.iterationsRun = srcResult.iterationsRun;
    dstRes.converged = srcResult.converged;
    dstRes.solveSeconds = srcResult.solveSeconds;
    dstRes.complianceHistory = srcResult.complianceHistory;

    const bool reverseWinding = xform.isMirror();

    dstRes.smoothedCutouts2d.reserve(srcResult.smoothedCutouts2d.size());
    for (const auto& loop : srcResult.smoothedCutouts2d) {
        std::vector<Vec2> mapped;
        mapped.reserve(loop.size());
        for (const auto& pt : loop) {
            mapped.push_back(xform.mapPoint(pt));
        }
        if (reverseWinding) {
            std::reverse(mapped.begin(), mapped.end());
        }
        dstRes.smoothedCutouts2d.push_back(std::move(mapped));
    }

    dstRes.cutoutEnabled = srcResult.cutoutEnabled;
    if (dstRes.cutoutEnabled.size() != dstRes.smoothedCutouts2d.size()) {
        dstRes.cutoutEnabled.assign(dstRes.smoothedCutouts2d.size(), 1);
    }

    dstRes.pocketCells.reserve(srcResult.pocketCells.size());
    for (const auto& cell : srcResult.pocketCells) {
        TrussPocketCell nc;
        nc.rawPoly.reserve(cell.rawPoly.size());
        for (const auto& pt : cell.rawPoly) {
            nc.rawPoly.push_back(xform.mapPoint(pt));
        }
        if (reverseWinding) {
            std::reverse(nc.rawPoly.begin(), nc.rawPoly.end());
        }
        nc.mirrorTwinIdx = cell.mirrorTwinIdx;
        nc.symGroupId = cell.symGroupId;
        nc.enabled = cell.enabled;
        dstRes.pocketCells.push_back(std::move(nc));
    }

    dstRes.trussLines2d.reserve(srcResult.trussLines2d.size());
    for (const auto& seg : srcResult.trussLines2d) {
        dstRes.trussLines2d.emplace_back(xform.mapPoint(seg.first), xform.mapPoint(seg.second));
    }

    if (srcResult.detectedSymmetry.valid) {
        dstRes.detectedSymmetry.valid = true;
        dstRes.detectedSymmetry.origin = xform.mapPoint(srcResult.detectedSymmetry.origin);
        Vec2 d = xform.mapVector(srcResult.detectedSymmetry.dir);
        double len = std::hypot(d.x, d.y);
        dstRes.detectedSymmetry.dir = (len > 1e-9) ? Vec2{d.x / len, d.y / len} : Vec2{0.0, 1.0};
        dstRes.detectedSymmetry.errorMm = srcResult.detectedSymmetry.errorMm;
        dstRes.detectedSymmetry.isCircular = srcResult.detectedSymmetry.isCircular;
        dstRes.detectedSymmetry.detectedRotOrder = srcResult.detectedSymmetry.detectedRotOrder;
    }

    // Recompute exact target board raster grid, density, mass, and FEA verification
    TrussOptimizer::reverifyActiveCutouts(dstBoard, dstSetup, dstRes);
    return dstRes;
}

} // namespace bto
