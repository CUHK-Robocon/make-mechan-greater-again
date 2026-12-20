#include "solver/SimpOptimizer.hpp"

#include "solver/ContourExtractor.hpp"
#include "solver/FeaSolver.hpp"
#include "solver/Mesh2D.hpp"
#include "solver/TrussOptimizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <numeric>
#include <set>
#include <vector>

namespace bto {

namespace {

void applyAutoTuning(const BoardGeometryInfo& board, TopOptConfig& cfg) {
    switch (cfg.autoSimpGoal) {
        case AutoSimpWeightGoal::HeavyDuty:  cfg.volumeFraction = 0.60; break;
        case AutoSimpWeightGoal::Balanced:   cfg.volumeFraction = 0.45; break;
        case AutoSimpWeightGoal::UltraLight: cfg.volumeFraction = 0.30; break;
    }

    double area = std::max(100.0, board.planarAreaMm2);
    double hArea = std::sqrt(area / 5500.0);
    double hRib = std::max(1.0, cfg.minRibWidthMm / 3.0);
    double hMinSpeed = std::sqrt(area / 8500.0);
    double h = std::clamp(std::max(hMinSpeed, std::min(hArea, hRib)), 0.9, 2.6);
    cfg.elementSizeMm = std::round(h * 10.0) / 10.0;
    cfg.maxIterations = 65;
    cfg.useHeavisideProjection = true;
    cfg.penalization = 3.0;
}

struct FilterGraph {
    std::vector<int> rowOffsets;
    std::vector<int> colIndices;
    std::vector<double> weights; // row-normalized weights

    static FilterGraph build(const Mesh2D& mesh, double radiusMm) {
        FilterGraph fg;
        const int nElem = static_cast<int>(mesh.elems.size());
        fg.rowOffsets.reserve(static_cast<size_t>(nElem + 1));

        const int rCells = std::max(1, static_cast<int>(std::ceil(radiusMm / mesh.cellSizeMm)));
        const double rSq = radiusMm * radiusMm;

        for (int e = 0; e < nElem; ++e) {
            fg.rowOffsets.push_back(static_cast<int>(fg.colIndices.size()));
            const auto& el = mesh.elems[static_cast<size_t>(e)];
            double wSum = 0.0;
            size_t startIdx = fg.colIndices.size();

            int yMin = std::max(0, el.gy - rCells);
            int yMax = std::min(mesh.ny - 1, el.gy + rCells);
            int xMin = std::max(0, el.gx - rCells);
            int xMax = std::min(mesh.nx - 1, el.gx + rCells);

            for (int ny = yMin; ny <= yMax; ++ny) {
                for (int nx = xMin; nx <= xMax; ++nx) {
                    int nb = mesh.gridToActiveElem[static_cast<size_t>(ny * mesh.nx + nx)];
                    if (nb < 0) continue;
                    double dx = (nx - el.gx) * mesh.cellSizeMm;
                    double dy = (ny - el.gy) * mesh.cellSizeMm;
                    double d2 = dx * dx + dy * dy;
                    if (d2 >= rSq) continue;
                    double w = radiusMm - std::sqrt(d2);
                    fg.colIndices.push_back(nb);
                    fg.weights.push_back(w);
                    wSum += w;
                }
            }
            if (wSum > 1e-12) {
                double inv = 1.0 / wSum;
                for (size_t k = startIdx; k < fg.weights.size(); ++k) {
                    fg.weights[k] *= inv;
                }
            }
        }
        fg.rowOffsets.push_back(static_cast<int>(fg.colIndices.size()));
        return fg;
    }

    // y = H * x
    void applyForward(const std::vector<double>& x, std::vector<double>& y) const {
        const size_t n = x.size();
        y.assign(n, 0.0);
        for (size_t i = 0; i < n; ++i) {
            double s = 0.0;
            int a = rowOffsets[i];
            int b = rowOffsets[i + 1];
            for (int k = a; k < b; ++k) {
                s += weights[static_cast<size_t>(k)] * x[static_cast<size_t>(colIndices[static_cast<size_t>(k)])];
            }
            y[i] = s;
        }
    }

    // y = H^T * x
    void applyTranspose(const std::vector<double>& x, std::vector<double>& y) const {
        const size_t n = x.size();
        y.assign(n, 0.0);
        for (size_t i = 0; i < n; ++i) {
            double xi = x[i];
            int a = rowOffsets[i];
            int b = rowOffsets[i + 1];
            for (int k = a; k < b; ++k) {
                y[static_cast<size_t>(colIndices[static_cast<size_t>(k)])] +=
                    weights[static_cast<size_t>(k)] * xi;
            }
        }
    }
};

void applyHeaviside(const std::vector<double>& rhoTilde,
                    const Mesh2D& mesh,
                    double beta,
                    bool enableProj,
                    std::vector<double>& rhoPhys,
                    std::vector<double>& dPhysdTilde) {
    const size_t n = rhoTilde.size();
    rhoPhys.resize(n);
    dPhysdTilde.resize(n);

    constexpr double eta = 0.5;
    const double tEta = std::tanh(beta * eta);
    const double denom = tEta + std::tanh(beta * (1.0 - eta));

    for (size_t i = 0; i < n; ++i) {
        if (mesh.elems[i].state == CellKeepIn) {
            rhoPhys[i] = 1.0;
            dPhysdTilde[i] = 0.0;
            continue;
        }
        if (!enableProj || beta <= 1e-6) {
            rhoPhys[i] = rhoTilde[i];
            dPhysdTilde[i] = 1.0;
        } else {
            double arg = beta * (rhoTilde[i] - eta);
            double th = std::tanh(arg);
            rhoPhys[i] = (tEta + th) / denom;
            double sech2 = 1.0 - th * th;
            dPhysdTilde[i] = (beta * sech2) / denom;
        }
    }
}

} // namespace

void SimpOptimizer::detectAutoRoles(const BoardGeometryInfo& board, BoardOptSetup& setup) {
    setup.autoFixedHoleIds.clear();
    setup.autoLoadedHoleIds.clear();
    setup.autoRolesInitialized = true;

    if (board.holes.empty()) return;

    std::map<int, BodyCategory> bodyCat;
    for (const auto& c : board.contacts) {
        bodyCat[c.otherBodyId] = c.otherCategory;
    }

    struct ContactGroup {
        int bodyId = -1;
        BodyCategory cat = BodyCategory::Other;
        std::vector<const HoleFeature*> holes;
        double avgRadius = 0.0;
        double score = -1e9;
    };

    std::map<int, ContactGroup> groupMap;
    for (const auto& h : board.holes) {
        if (h.touchingBodyId < 0) continue;
        auto& g = groupMap[h.touchingBodyId];
        g.bodyId = h.touchingBodyId;
        auto itCat = bodyCat.find(h.touchingBodyId);
        g.cat = (itCat != bodyCat.end()) ? itCat->second : BodyCategory::Other;
        g.holes.push_back(&h);
    }

    if (!groupMap.empty()) {
        std::vector<ContactGroup> groups;
        groups.reserve(groupMap.size());
        for (auto& [bid, g] : groupMap) {
            double rSum = 0.0;
            for (const auto* hp : g.holes) rSum += hp->radiusMm;
            g.avgRadius = rSum / static_cast<double>(std::max<size_t>(1, g.holes.size()));
            double catBase = 20.0;
            double perHole = 5.0;
            if (g.cat == BodyCategory::Tube) {
                catBase = 100.0; perHole = 10.0;
            } else if (g.cat == BodyCategory::Board) {
                catBase = 40.0; perHole = 8.0;
            } else if (g.cat == BodyCategory::Shaft) {
                catBase = -50.0; perHole = 2.0;
            }
            g.score = catBase + perHole * static_cast<double>(g.holes.size());
            if (g.avgRadius > 10.0) g.score -= 40.0;
            groups.push_back(std::move(g));
        }

        std::sort(groups.begin(), groups.end(), [](const ContactGroup& a, const ContactGroup& b) {
            return a.score > b.score;
        });

        std::set<int> fixedSet;
        for (const auto* hp : groups.front().holes) {
            setup.autoFixedHoleIds.push_back(hp->id);
            fixedSet.insert(hp->id);
        }

        std::set<int> loadedSet;
        for (size_t gi = 1; gi < groups.size(); ++gi) {
            for (const auto* hp : groups[gi].holes) {
                if (!fixedSet.count(hp->id) && loadedSet.insert(hp->id).second) {
                    setup.autoLoadedHoleIds.push_back(hp->id);
                }
            }
        }
        for (const auto& h : board.holes) {
            if (h.radiusMm > 10.0 && !fixedSet.count(h.id) && loadedSet.insert(h.id).second) {
                setup.autoLoadedHoleIds.push_back(h.id);
            }
        }
        if (setup.autoLoadedHoleIds.empty()) {
            for (const auto& h : board.holes) {
                if (!fixedSet.count(h.id) && loadedSet.insert(h.id).second) {
                    setup.autoLoadedHoleIds.push_back(h.id);
                }
            }
        }
        return;
    }

    // Fallback when no contacts exist (standalone STEP board):
    if (board.holes.size() == 1) {
        setup.autoFixedHoleIds.push_back(board.holes.front().id);
        return;
    }

    // Find principal spread axis of hole centers
    Vec2 axis{1.0, 0.0};
    double maxDistSq = -1.0;
    Vec2 avgAll{0.0, 0.0};
    for (size_t i = 0; i < board.holes.size(); ++i) {
        avgAll.x += board.holes[i].center2d.x;
        avgAll.y += board.holes[i].center2d.y;
        for (size_t j = i + 1; j < board.holes.size(); ++j) {
            double dx = board.holes[j].center2d.x - board.holes[i].center2d.x;
            double dy = board.holes[j].center2d.y - board.holes[i].center2d.y;
            double d2 = dx * dx + dy * dy;
            if (d2 > maxDistSq) {
                maxDistSq = d2;
                double d = std::sqrt(d2);
                if (d > 1e-6) axis = {dx / d, dy / d};
            }
        }
    }
    avgAll.x /= static_cast<double>(board.holes.size());
    avgAll.y /= static_cast<double>(board.holes.size());

    std::vector<const HoleFeature*> smallHoles;
    std::vector<const HoleFeature*> largeBores;
    for (const auto& h : board.holes) {
        if (h.radiusMm > 10.0) largeBores.push_back(&h);
        else smallHoles.push_back(&h);
    }

    if (!largeBores.empty() && !smallHoles.empty()) {
        Vec2 largeCen{0.0, 0.0};
        for (const auto* lp : largeBores) {
            largeCen.x += lp->center2d.x;
            largeCen.y += lp->center2d.y;
        }
        largeCen.x /= static_cast<double>(largeBores.size());
        largeCen.y /= static_cast<double>(largeBores.size());

        // Pick anchor direction opposite to large bore centroid along principal axis
        double dProj = (largeCen.x - avgAll.x) * axis.x + (largeCen.y - avgAll.y) * axis.y;
        Vec2 anchorDir = (dProj >= 0.0) ? Vec2{-axis.x, -axis.y} : axis;

        std::vector<std::pair<double, const HoleFeature*>> ranked;
        ranked.reserve(smallHoles.size());
        for (const auto* sp : smallHoles) {
            double distToLarge = std::hypot(sp->center2d.x - largeCen.x, sp->center2d.y - largeCen.y);
            double dirProj = (sp->center2d.x - avgAll.x) * anchorDir.x + (sp->center2d.y - avgAll.y) * anchorDir.y;
            ranked.emplace_back(distToLarge + 0.5 * dirProj, sp);
        }
        std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
            return a.first > b.first;
        });

        size_t nFix = std::max<size_t>(1, smallHoles.size() / 2);
        std::set<int> fixedSet;
        for (size_t i = 0; i < nFix && i < ranked.size(); ++i) {
            setup.autoFixedHoleIds.push_back(ranked[i].second->id);
            fixedSet.insert(ranked[i].second->id);
        }
        for (const auto* lp : largeBores) {
            setup.autoLoadedHoleIds.push_back(lp->id);
        }
        for (size_t i = nFix; i < ranked.size(); ++i) {
            if (!fixedSet.count(ranked[i].second->id)) {
                setup.autoLoadedHoleIds.push_back(ranked[i].second->id);
            }
        }
        return;
    }

    // All holes similar size: sort along principal axis, fix first ~40%, load remainder
    std::vector<std::pair<double, const HoleFeature*>> sortedHoles;
    sortedHoles.reserve(board.holes.size());
    for (const auto& h : board.holes) {
        double p = h.center2d.x * axis.x + h.center2d.y * axis.y;
        sortedHoles.emplace_back(p, &h);
    }
    std::sort(sortedHoles.begin(), sortedHoles.end(), [](const auto& a, const auto& b) {
        return a.first < b.first;
    });
    size_t nFix = std::clamp<size_t>((sortedHoles.size() * 2) / 5, 1, sortedHoles.size() - 1);
    for (size_t i = 0; i < sortedHoles.size(); ++i) {
        if (i < nFix) setup.autoFixedHoleIds.push_back(sortedHoles[i].second->id);
        else setup.autoLoadedHoleIds.push_back(sortedHoles[i].second->id);
    }
}

void SimpOptimizer::rebuildAutoBoundaryConditions(const BoardGeometryInfo& board, BoardOptSetup& setup) {
    if (setup.config.autoSimpEnabled) {
        applyAutoTuning(board, setup.config);
    }

    setup.supports.clear();
    setup.loads.clear();

    const double padExtra = std::max(2.0, 1.6 * setup.config.elementSizeMm);

    std::set<int> fixedSet(setup.autoFixedHoleIds.begin(), setup.autoFixedHoleIds.end());
    std::set<int> loadedSet(setup.autoLoadedHoleIds.begin(), setup.autoLoadedHoleIds.end());

    std::vector<const HoleFeature*> fixedHoles;
    std::vector<const HoleFeature*> loadedHoles;
    for (const auto& h : board.holes) {
        if (fixedSet.count(h.id)) fixedHoles.push_back(&h);
        else if (loadedSet.count(h.id)) loadedHoles.push_back(&h);
    }

    // Build Supports
    if (!fixedHoles.empty()) {
        int sid = 1;
        for (const auto* h : fixedHoles) {
            BoardSupport s;
            s.id = sid++;
            s.holeId = h->id;
            s.center2d = h->center2d;
            s.radiusMm = h->radiusMm + padExtra;
            s.label = "Auto Fixed H" + std::to_string(h->id);
            setup.supports.push_back(std::move(s));
        }
    } else if (!board.outerContour2d.empty()) {
        // Synthetic fallback supports along left edge of board
        double minU = 1e18, maxU = -1e18, minV = 1e18, maxV = -1e18;
        for (const auto& p : board.outerContour2d) {
            minU = std::min(minU, p.x); maxU = std::max(maxU, p.x);
            minV = std::min(minV, p.y); maxV = std::max(maxV, p.y);
        }
        double cutU = minU + 0.20 * std::max(1.0, maxU - minU);
        std::vector<Vec2> edgePts;
        for (const auto& p : board.outerContour2d) {
            if (p.x <= cutU) edgePts.push_back(p);
        }
        if (edgePts.empty()) edgePts = board.outerContour2d;
        auto mmIt = std::minmax_element(edgePts.begin(), edgePts.end(), [](const Vec2& a, const Vec2& b) {
            return a.y < b.y;
        });
        double synR = std::max(4.5, 2.5 * setup.config.elementSizeMm);
        BoardSupport s1, s2;
        s1.id = 1; s1.center2d = *mmIt.first;  s1.radiusMm = synR; s1.label = "Auto Edge Anchor 1";
        s2.id = 2; s2.center2d = *mmIt.second; s2.radiusMm = synR; s2.label = "Auto Edge Anchor 2";
        setup.supports.push_back(std::move(s1));
        if (std::hypot(s2.center2d.x - setup.supports.front().center2d.x,
                       s2.center2d.y - setup.supports.front().center2d.y) > 2.0) {
            setup.supports.push_back(std::move(s2));
        }
    }

    struct LoadPt {
        int holeId = -1;
        Vec2 center2d{};
        double radiusMm = 5.0;
        double holeRadiusMm = 3.0;
        std::string label;
    };

    std::vector<LoadPt> loadPts;
    if (!loadedHoles.empty()) {
        for (const auto* h : loadedHoles) {
            loadPts.push_back({h->id, h->center2d, h->radiusMm + padExtra, h->radiusMm,
                               "Auto Load H" + std::to_string(h->id)});
        }
    } else if (!board.outerContour2d.empty()) {
        Vec2 fixC{0.0, 0.0};
        if (!setup.supports.empty()) {
            for (const auto& s : setup.supports) { fixC.x += s.center2d.x; fixC.y += s.center2d.y; }
            fixC.x /= static_cast<double>(setup.supports.size());
            fixC.y /= static_cast<double>(setup.supports.size());
        }
        if (setup.config.enforceSymmetry && setup.config.useRotationalSymmetry &&
            setup.config.rotationalSymmetryLines >= 2) {
            SymmetryAxis2D sym = (setup.config.useCustomSymmetry && setup.config.customSymmetryAxis.valid)
                                     ? setup.config.customSymmetryAxis
                                     : TrussOptimizer::detectSymmetryAxis(board);
            Vec2 rotCen = sym.valid ? sym.origin : fixC;
            int rotN = std::clamp(setup.config.rotationalSymmetryLines, 2, 12);
            double theta0 = (sym.valid ? std::atan2(sym.dir.y, sym.dir.x) : 0.0) +
                            setup.config.rotationalAngleDeg * (3.14159265358979323846 / 180.0);
            double maxR = 0.0;
            for (const auto& p : board.outerContour2d) {
                maxR = std::max(maxR, std::hypot(p.x - rotCen.x, p.y - rotCen.y));
            }
            double inset = std::max(4.0, setup.config.edgeKeepInMm + 2.5);
            double rLoad = std::max(4.0, maxR - inset);
            double rad = std::max(4.0, 2.2 * setup.config.elementSizeMm);
            for (int k = 0; k < rotN; ++k) {
                double a = theta0 + (2.0 * 3.14159265358979323846 * (static_cast<double>(k) + 0.5)) / static_cast<double>(rotN);
                Vec2 lp{rotCen.x + rLoad * std::cos(a), rotCen.y + rLoad * std::sin(a)};
                loadPts.push_back({-1, lp, rad, 2.5, "Auto Sym Rim " + std::to_string(k + 1)});
            }
        } else {
            Vec2 farPt = board.outerContour2d.front();
            double maxD = -1.0;
            for (const auto& p : board.outerContour2d) {
                double d = std::hypot(p.x - fixC.x, p.y - fixC.y);
                if (d > maxD) { maxD = d; farPt = p; }
            }
            double dirX = farPt.x - fixC.x;
            double dirY = farPt.y - fixC.y;
            double len = std::hypot(dirX, dirY);
            double inset = std::max(4.0, setup.config.edgeKeepInMm + 2.0);
            if (len > inset * 2.0) {
                farPt.x -= (dirX / len) * inset;
                farPt.y -= (dirY / len) * inset;
            }
            loadPts.push_back({-1, farPt, std::max(4.5, 2.5 * setup.config.elementSizeMm), 2.5, "Auto Far Edge Load"});
        }
    }

    if (loadPts.empty()) return;

    Vec2 cFix{0.0, 0.0};
    if (!setup.supports.empty()) {
        for (const auto& s : setup.supports) { cFix.x += s.center2d.x; cFix.y += s.center2d.y; }
        cFix.x /= static_cast<double>(setup.supports.size());
        cFix.y /= static_cast<double>(setup.supports.size());
    }
    Vec2 cLoad{0.0, 0.0};
    for (const auto& lp : loadPts) { cLoad.x += lp.center2d.x; cLoad.y += lp.center2d.y; }
    cLoad.x /= static_cast<double>(loadPts.size());
    cLoad.y /= static_cast<double>(loadPts.size());

    Vec2 uAx{1.0, 0.0};
    double axLen = std::hypot(cLoad.x - cFix.x, cLoad.y - cFix.y);
    if (axLen > 1e-4) {
        uAx = {(cLoad.x - cFix.x) / axLen, (cLoad.y - cFix.y) / axLen};
    }
    Vec2 vAx{-uAx.y, uAx.x};

    const double F = std::max(10.0, setup.config.autoSimpLoadMagN);
    const double fH = F / static_cast<double>(loadPts.size());
    int nextLdId = 1;
    auto addLoad = [&](int lc, Vec2 pos, double rad, int holeId, const std::string& lbl,
                       double fx, double fy, double fz) {
        BoardLoad l;
        l.id = nextLdId++;
        l.loadCaseIndex = lc;
        l.holeId = holeId;
        l.center2d = pos;
        l.radiusMm = rad;
        l.fxN = fx;
        l.fyN = fy;
        l.fzN = fz;
        l.label = lbl;
        setup.loads.push_back(std::move(l));
    };

    switch (setup.config.autoSimpScenario) {
        case AutoSimpScenario::Omnidirectional: {
            constexpr double c45 = 0.70710678;
            for (const auto& lp : loadPts) {
                addLoad(0, lp.center2d, lp.radiusMm, lp.holeId, lp.label, fH, 0.0, 0.0);
                addLoad(1, lp.center2d, lp.radiusMm, lp.holeId, lp.label, 0.0, fH, 0.0);
                addLoad(2, lp.center2d, lp.radiusMm, lp.holeId, lp.label, c45 * fH, c45 * fH, 0.0);
                addLoad(3, lp.center2d, lp.radiusMm, lp.holeId, lp.label, c45 * fH, -c45 * fH, 0.0);
                if (setup.config.mfgMode == ManufacturingMode::Pocket25D) {
                    addLoad(4, lp.center2d, lp.radiusMm, lp.holeId, lp.label, 0.0, 0.0, -0.35 * fH);
                }
            }
            break;
        }
        case AutoSimpScenario::AxialPull: {
            for (const auto& lp : loadPts) {
                addLoad(0, lp.center2d, lp.radiusMm, lp.holeId, lp.label, fH * uAx.x, fH * uAx.y, 0.0);
                addLoad(1, lp.center2d, lp.radiusMm, lp.holeId, lp.label, 0.15 * fH * vAx.x, 0.15 * fH * vAx.y, 0.0);
            }
            break;
        }
        case AutoSimpScenario::TransverseShear: {
            for (const auto& lp : loadPts) {
                addLoad(0, lp.center2d, lp.radiusMm, lp.holeId, lp.label, fH * vAx.x, fH * vAx.y, 0.0);
                addLoad(1, lp.center2d, lp.radiusMm, lp.holeId, lp.label, 0.15 * fH * uAx.x, 0.15 * fH * uAx.y, 0.0);
            }
            break;
        }
        case AutoSimpScenario::Torque: {
            if (loadPts.size() >= 2) {
                bool addedTan = false;
                for (const auto& lp : loadPts) {
                    double rx = lp.center2d.x - cLoad.x;
                    double ry = lp.center2d.y - cLoad.y;
                    double r = std::hypot(rx, ry);
                    if (r > 1e-3) {
                        addLoad(0, lp.center2d, lp.radiusMm, lp.holeId, lp.label,
                                fH * (-ry / r), fH * (rx / r), 0.0);
                        addedTan = true;
                    }
                    addLoad(1, lp.center2d, lp.radiusMm, lp.holeId, lp.label,
                            0.20 * fH * vAx.x, 0.20 * fH * vAx.y, 0.0);
                }
                if (!addedTan) {
                    for (const auto& lp : loadPts) {
                        addLoad(0, lp.center2d, lp.radiusMm, lp.holeId, lp.label, fH * vAx.x, fH * vAx.y, 0.0);
                    }
                }
            } else {
                const auto& lp = loadPts.front();
                double rRim = std::max(4.0, lp.holeRadiusMm + 0.5 * padExtra);
                double srch = std::max(3.5, 1.8 * setup.config.elementSizeMm);
                const double angles[4] = {0.0, 1.5707963, 3.1415926, 4.7123890};
                for (double a : angles) {
                    Vec2 p{lp.center2d.x + rRim * std::cos(a), lp.center2d.y + rRim * std::sin(a)};
                    addLoad(0, p, srch, lp.holeId, lp.label + " Rim",
                            0.25 * F * (-std::sin(a)), 0.25 * F * std::cos(a), 0.0);
                }
                addLoad(1, lp.center2d, lp.radiusMm, lp.holeId, lp.label,
                        0.20 * F * vAx.x, 0.20 * F * vAx.y, 0.0);
            }
            break;
        }
        case AutoSimpScenario::OutOfPlaneBend: {
            for (const auto& lp : loadPts) {
                addLoad(0, lp.center2d, lp.radiusMm, lp.holeId, lp.label, 0.0, 0.0, -fH);
            }
            break;
        }
    }
}

void SimpOptimizer::initializeAutoSetup(const BoardGeometryInfo& board, BoardOptSetup& setup) {
    detectAutoRoles(board, setup);
    rebuildAutoBoundaryConditions(board, setup);
}

bool SimpOptimizer::optimizeBoard(const BoardGeometryInfo& board,
                                  const BoardOptSetup& setup,
                                  TopOptResult& resultOut,
                                  std::string& errorOut,
                                  const OptProgressCallback& onIteration,
                                  const std::atomic<bool>* cancelFlag) {
    auto tStart = std::chrono::steady_clock::now();

    BoardOptSetup workSetup = setup;
    if (workSetup.config.autoSimpEnabled && (workSetup.supports.empty() || workSetup.loads.empty())) {
        if (!workSetup.autoRolesInitialized) {
            detectAutoRoles(board, workSetup);
        }
        rebuildAutoBoundaryConditions(board, workSetup);
    }

    Mesh2D mesh;
    if (!Mesh2D::build(board, workSetup, mesh, errorOut)) {
        return false;
    }

    FeaSolver fea;
    if (!fea.prepare(mesh, workSetup, errorOut)) {
        return false;
    }

    const size_t nElem = mesh.elems.size();
    const size_t gridSize = static_cast<size_t>(mesh.nx * mesh.ny);
    const double elemVolMm3 = mesh.cellSizeMm * mesh.cellSizeMm * mesh.thicknessMm;
    // densityKgM3 * 1e-6 converts kg/m^3 * mm^3 -> grams!
    // (1 kg/m^3 = 1e3 g / 1e9 mm^3 = 1e-6 g/mm^3)
    const double massPerElemGrams = elemVolMm3 * workSetup.config.material.densityKgM3 * 1e-6;

    // Resolve symmetry axis & build element-mirror / D_N rotational orbit groups
    SymmetryAxis2D sym = (workSetup.config.useCustomSymmetry && workSetup.config.customSymmetryAxis.valid)
                             ? workSetup.config.customSymmetryAxis
                             : TrussOptimizer::detectSymmetryAxis(board);
    const bool useSym = (workSetup.config.enforceSymmetry && sym.valid);
    const bool useRotSym = (useSym && workSetup.config.useRotationalSymmetry &&
                            workSetup.config.rotationalSymmetryLines >= 2);
    const int rotN = useRotSym ? std::clamp(workSetup.config.rotationalSymmetryLines, 2, 12) : 1;

    std::vector<int> mirrorElem(nElem, -1);
    std::vector<std::vector<int>> symOrbits;

    auto findElemNearWorld = [&](double wx, double wy) -> int {
        int gxM = static_cast<int>(std::floor((wx - mesh.originU) / mesh.cellSizeMm));
        int gyM = static_cast<int>(std::floor((wy - mesh.originV) / mesh.cellSizeMm));
        int bestM = -1;
        double bestD = 1.25 * mesh.cellSizeMm;
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                int gxN = gxM + dx;
                int gyN = gyM + dy;
                if (gxN < 0 || gxN >= mesh.nx || gyN < 0 || gyN >= mesh.ny) continue;
                int cand = mesh.gridToActiveElem[static_cast<size_t>(gyN * mesh.nx + gxN)];
                if (cand < 0) continue;
                double ccx = mesh.originU + (gxN + 0.5) * mesh.cellSizeMm;
                double ccy = mesh.originV + (gyN + 0.5) * mesh.cellSizeMm;
                double d = std::hypot(ccx - wx, ccy - wy);
                if (d < bestD) {
                    bestD = d;
                    bestM = cand;
                }
            }
        }
        return bestM;
    };

    if (useRotSym) {
        constexpr double kPi = 3.14159265358979323846;
        double theta0 = std::atan2(sym.dir.y, sym.dir.x) + workSetup.config.rotationalAngleDeg * (kPi / 180.0);
        sym.dir = {std::cos(theta0), std::sin(theta0)};
        sym.detectedRotOrder = rotN;

        std::vector<int> parent(nElem);
        std::iota(parent.begin(), parent.end(), 0);
        auto findRoot = [&](int x) {
            while (parent[static_cast<size_t>(x)] != x) {
                parent[static_cast<size_t>(x)] = parent[static_cast<size_t>(parent[static_cast<size_t>(x)])];
                x = parent[static_cast<size_t>(x)];
            }
            return x;
        };
        auto unite = [&](int a, int b) {
            if (a < 0 || b < 0) return;
            if (mesh.elems[static_cast<size_t>(a)].state != CellDesign ||
                mesh.elems[static_cast<size_t>(b)].state != CellDesign) return;
            int ra = findRoot(a), rb = findRoot(b);
            if (ra != rb) parent[static_cast<size_t>(rb)] = ra;
        };

        for (size_t e = 0; e < nElem; ++e) {
            if (mesh.elems[e].state != CellDesign) continue;
            const auto& el = mesh.elems[e];
            double cx = mesh.originU + (el.gx + 0.5) * mesh.cellSizeMm;
            double cy = mesh.originV + (el.gy + 0.5) * mesh.cellSizeMm;
            double rx = cx - sym.origin.x;
            double ry = cy - sym.origin.y;

            // Dihedral D_N orbits: N rotations and N reflections
            for (int k = 0; k < rotN; ++k) {
                double ang = (2.0 * kPi * static_cast<double>(k)) / static_cast<double>(rotN);
                double ca = std::cos(ang), sa = std::sin(ang);
                if (k > 0) {
                    int mRot = findElemNearWorld(sym.origin.x + rx * ca - ry * sa,
                                                 sym.origin.y + rx * sa + ry * ca);
                    unite(static_cast<int>(e), mRot);
                }
                double refAngle = theta0 + 0.5 * ang;
                double dxA = std::cos(refAngle), dyA = std::sin(refAngle);
                double nxA = -dyA, nyA = dxA;
                double sd = rx * nxA + ry * nyA;
                int mRef = findElemNearWorld(cx - 2.0 * sd * nxA, cy - 2.0 * sd * nyA);
                unite(static_cast<int>(e), mRef);
            }
        }

        std::map<int, std::vector<int>> compMap;
        for (size_t e = 0; e < nElem; ++e) {
            if (mesh.elems[e].state == CellDesign) {
                compMap[findRoot(static_cast<int>(e))].push_back(static_cast<int>(e));
            }
        }
        for (auto& [root, members] : compMap) {
            (void)root;
            if (members.size() >= 2) symOrbits.push_back(std::move(members));
        }
    } else if (useSym) {
        for (size_t e = 0; e < nElem; ++e) {
            const auto& el = mesh.elems[e];
            double cx = mesh.originU + (el.gx + 0.5) * mesh.cellSizeMm;
            double cy = mesh.originV + (el.gy + 0.5) * mesh.cellSizeMm;
            double relX = cx - sym.origin.x;
            double relY = cy - sym.origin.y;
            double dot = relX * sym.dir.x + relY * sym.dir.y;
            double mxWorld = 2.0 * (sym.origin.x + dot * sym.dir.x) - cx;
            double myWorld = 2.0 * (sym.origin.y + dot * sym.dir.y) - cy;
            mirrorElem[e] = findElemNearWorld(mxWorld, myWorld);
        }
    }

    auto symmetrizeDesign = [&](std::vector<double>& v) {
        if (!useSym) return;
        if (useRotSym) {
            for (const auto& orbit : symOrbits) {
                double sum = 0.0;
                for (int idx : orbit) sum += v[static_cast<size_t>(idx)];
                double avg = sum / static_cast<double>(orbit.size());
                for (int idx : orbit) v[static_cast<size_t>(idx)] = avg;
            }
            return;
        }
        for (size_t i = 0; i < nElem; ++i) {
            int m = mirrorElem[i];
            if (m > static_cast<int>(i) &&
                mirrorElem[static_cast<size_t>(m)] == static_cast<int>(i) &&
                mesh.elems[i].state == CellDesign &&
                mesh.elems[static_cast<size_t>(m)].state == CellDesign) {
                double avg = 0.5 * (v[i] + v[static_cast<size_t>(m)]);
                v[i] = avg;
                v[static_cast<size_t>(m)] = avg;
            }
        }
    };

    // 1. Baseline FEA on original 100% solid board
    std::vector<double> ones(nElem, 1.0);
    FeaSolveOutput baseOut;
    if (!fea.solve(ones, true, baseOut, errorOut)) {
        return false;
    }

    // 2. Build conic density filter (radius = max(1.5*h, 0.5*minRibWidth))
    double filterRadius = std::max(1.5 * mesh.cellSizeMm, 0.55 * workSetup.config.minRibWidthMm);
    FilterGraph filter = FilterGraph::build(mesh, filterRadius);

    // 3. SIMP Optimization variables (with optional 2.5D Pocket Floor physics)
    const bool is25D = (workSetup.config.mfgMode == ManufacturingMode::Pocket25D &&
                        mesh.thicknessMm > workSetup.config.pocketFloorMm + 0.35);
    const double floorRatio = is25D
                                  ? std::clamp(workSetup.config.pocketFloorMm / mesh.thicknessMm, 0.05, 0.85)
                                  : 0.0;
    const double floorRatio3 = floorRatio * floorRatio * floorRatio;

    const double volFracTarget = std::clamp(workSetup.config.volumeFraction, 0.12, 0.92);
    const double penal = std::clamp(workSetup.config.penalization, 1.5, 5.0);
    const double eminRatio = 1e-6;
    const int maxIter = std::clamp(workSetup.config.maxIterations, 10, 300);

    std::vector<double> rho(nElem, volFracTarget);
    for (size_t i = 0; i < nElem; ++i) {
        if (mesh.elems[i].state == CellKeepIn) rho[i] = 1.0;
    }

    std::vector<double> rhoTilde(nElem, 0.0);
    std::vector<double> rhoPhys(nElem, 0.0);
    std::vector<double> dPhysdTilde(nElem, 1.0);
    std::vector<double> memScale(nElem, 1.0);
    std::vector<double> bendScale(nElem, 1.0);
    std::vector<double> dcPhys(nElem, 0.0);
    std::vector<double> dvPhys(nElem, 0.0);
    std::vector<double> dc(nElem, 0.0);
    std::vector<double> dv(nElem, 0.0);

    std::vector<double> compHist;
    compHist.reserve(static_cast<size_t>(maxIter));

    double beta = 1.0;
    bool converged = false;
    int iterDone = 0;

    for (int iter = 1; iter <= maxIter; ++iter) {
        if (cancelFlag && cancelFlag->load()) {
            errorOut = "Optimization canceled by user.";
            return false;
        }

        // Smooth beta continuation for crisp 0/1 Heaviside projection
        if (workSetup.config.useHeavisideProjection) {
            if (iter == 1) beta = 1.0;
            else if (iter == 18) beta = 2.0;
            else if (iter == 34) beta = 4.0;
            else if (iter == 48) beta = 8.0;
            else if (iter == 60) beta = 12.0;
        }

        filter.applyForward(rho, rhoTilde);
        applyHeaviside(rhoTilde, mesh, beta, workSetup.config.useHeavisideProjection, rhoPhys, dPhysdTilde);

        double designVolSum = 0.0;
        for (size_t i = 0; i < nElem; ++i) {
            double rp = rhoPhys[i];
            double powRp = std::pow(rp, penal);
            if (is25D) {
                memScale[i]  = floorRatio  + (1.0 - floorRatio)  * powRp;
                bendScale[i] = floorRatio3 + (1.0 - floorRatio3) * powRp;
            } else {
                double sc = eminRatio + (1.0 - eminRatio) * powRp;
                memScale[i] = sc;
                bendScale[i] = sc;
            }
            if (mesh.elems[i].state == CellDesign) {
                designVolSum += rp;
            }
        }
        double curVolFrac = designVolSum / static_cast<double>(std::max(1, mesh.designElemCount));

        FeaSolveOutput feaOut;
        if (!fea.solve(memScale, bendScale, false, feaOut, errorOut)) {
            return false;
        }
        compHist.push_back(feaOut.totalCompliance);

        // Sensitivities dc/d(rhoPhys) * d(rhoPhys)/d(rhoTilde)
        for (size_t i = 0; i < nElem; ++i) {
            if (mesh.elems[i].state == CellKeepIn) {
                dcPhys[i] = 0.0;
                dvPhys[i] = 0.0;
            } else {
                double rp = rhoPhys[i];
                double dPow = penal * std::pow(rp, penal - 1.0);
                double dMem  = is25D ? (1.0 - floorRatio)  * dPow : (1.0 - eminRatio) * dPow;
                double dBend = is25D ? (1.0 - floorRatio3) * dPow : (1.0 - eminRatio) * dPow;
                dcPhys[i] = -(dMem * feaOut.elemEnergyMem[i] + dBend * feaOut.elemEnergyBend[i]) * dPhysdTilde[i];
                dvPhys[i] = 1.0 * dPhysdTilde[i];
            }
        }
        filter.applyTranspose(dcPhys, dc);
        filter.applyTranspose(dvPhys, dv);
        symmetrizeDesign(dc);
        symmetrizeDesign(dv);

        // Normalize sensitivities so OC bisection is scale-invariant across any force/modulus magnitude
        double maxAbsDc = 0.0;
        for (size_t i = 0; i < nElem; ++i) {
            if (mesh.elems[i].state == CellDesign) {
                maxAbsDc = std::max(maxAbsDc, std::abs(dc[i]));
            }
        }
        if (maxAbsDc > 1e-30) {
            double invScale = 1.0 / maxAbsDc;
            for (size_t i = 0; i < nElem; ++i) dc[i] *= invScale;
        }

        // Optimality Criteria (OC) bisection on Lagrange multiplier lmid
        double l1 = 0.0;
        double l2 = 1e4;
        constexpr double move = 0.2;
        std::vector<double> rhoNew = rho;
        std::vector<double> rhoTildeTry(nElem);
        std::vector<double> rhoPhysTry(nElem);
        std::vector<double> dummyDeriv(nElem);

        const double targetDesignSum = volFracTarget * static_cast<double>(mesh.designElemCount);

        auto evalVolumeForLambda = [&](double lmid) -> double {
            for (size_t i = 0; i < nElem; ++i) {
                if (mesh.elems[i].state == CellKeepIn) {
                    rhoNew[i] = 1.0;
                    continue;
                }
                double denom = std::max(1e-30, lmid * std::max(1e-12, dv[i]));
                double Be = std::max(0.0, -dc[i] / denom);
                double cand = rho[i] * std::sqrt(Be);
                double lo = std::max(0.001, rho[i] - move);
                double hi = std::min(1.0, rho[i] + move);
                rhoNew[i] = std::clamp(cand, lo, hi);
            }
            filter.applyForward(rhoNew, rhoTildeTry);
            applyHeaviside(rhoTildeTry, mesh, beta, workSetup.config.useHeavisideProjection, rhoPhysTry, dummyDeriv);

            double volSum = 0.0;
            for (size_t i = 0; i < nElem; ++i) {
                if (mesh.elems[i].state == CellDesign) volSum += rhoPhysTry[i];
            }
            return volSum;
        };

        // Expand upper bracket if needed
        while (evalVolumeForLambda(l2) > targetDesignSum && l2 < 1e14) {
            l2 *= 10.0;
        }

        for (int bis = 0; bis < 60 && (l2 - l1) > 1e-12 * (1.0 + l1 + l2); ++bis) {
            double lmid = 0.5 * (l1 + l2);
            double volSum = evalVolumeForLambda(lmid);
            if (volSum > targetDesignSum) l1 = lmid;
            else l2 = lmid;
        }
        evalVolumeForLambda(0.5 * (l1 + l2));

        double maxChange = 0.0;
        for (size_t i = 0; i < nElem; ++i) {
            if (mesh.elems[i].state == CellDesign) {
                maxChange = std::max(maxChange, std::abs(rhoNew[i] - rho[i]));
            }
        }
        rho = std::move(rhoNew);
        symmetrizeDesign(rho);
        iterDone = iter;

        if (onIteration) {
            OptIterationSnapshot snap;
            snap.iteration = iter;
            snap.maxIterations = maxIter;
            snap.compliance = feaOut.totalCompliance;
            snap.volumeFraction = curVolFrac;
            snap.maxChange = maxChange;
            snap.beta = beta;
            snap.nx = mesh.nx;
            snap.ny = mesh.ny;
            snap.originU = mesh.originU;
            snap.originV = mesh.originV;
            snap.cellSizeMm = mesh.cellSizeMm;
            snap.cellState = mesh.cellState;
            snap.density.assign(gridSize, 0.0f);
            for (size_t i = 0; i < nElem; ++i) {
                snap.density[static_cast<size_t>(mesh.elems[i].gridIndex)] = static_cast<float>(rhoPhys[i]);
            }
            onIteration(snap);
        }

        bool betaFinal = (!workSetup.config.useHeavisideProjection || iter >= 62);
        if (betaFinal && maxChange < 0.006) {
            converged = true;
            break;
        }
    }

    // Final physical density evaluation
    filter.applyForward(rho, rhoTilde);
    applyHeaviside(rhoTilde, mesh, beta, workSetup.config.useHeavisideProjection, rhoPhys, dPhysdTilde);
    symmetrizeDesign(rhoPhys);

    // 4. Final Crisp 0/1 Verification FEA
    std::vector<double> binMem(nElem, 1.0);
    std::vector<double> binBend(nElem, 1.0);
    double totalMassFrac = 0.0;
    for (size_t i = 0; i < nElem; ++i) {
        bool isSolid = (mesh.elems[i].state == CellKeepIn) || (rhoPhys[i] >= 0.5);
        if (isSolid) {
            binMem[i] = 1.0;
            binBend[i] = 1.0;
            totalMassFrac += 1.0;
        } else if (is25D) {
            binMem[i] = floorRatio;
            binBend[i] = floorRatio3;
            totalMassFrac += floorRatio;
        } else {
            binMem[i] = eminRatio;
            binBend[i] = eminRatio;
        }
    }

    FeaSolveOutput verifyOut;
    if (!fea.solve(binMem, binBend, true, verifyOut, errorOut)) {
        // Fallback: if binary threshold disconnected a thin strut, evaluate using continuous rhoPhys
        for (size_t i = 0; i < nElem; ++i) {
            double powRp = std::pow(rhoPhys[i], penal);
            if (is25D) {
                binMem[i]  = floorRatio  + (1.0 - floorRatio)  * powRp;
                binBend[i] = floorRatio3 + (1.0 - floorRatio3) * powRp;
            } else {
                double sc = eminRatio + (1.0 - eminRatio) * powRp;
                binMem[i] = sc;
                binBend[i] = sc;
            }
        }
        if (!fea.solve(binMem, binBend, true, verifyOut, errorOut)) {
            return false;
        }
    }

    // 5. Pack TopOptResult
    TopOptResult res;
    res.valid = true;
    res.nx = mesh.nx;
    res.ny = mesh.ny;
    res.originU = mesh.originU;
    res.originV = mesh.originV;
    res.cellSizeMm = mesh.cellSizeMm;
    res.cellState = mesh.cellState;
    res.density.assign(gridSize, 0.0f);
    res.vonMisesMPa.assign(gridSize, 0.0f);
    res.dispMagMm.assign(gridSize, 0.0f);

    for (size_t i = 0; i < nElem; ++i) {
        size_t gIdx = static_cast<size_t>(mesh.elems[i].gridIndex);
        res.density[gIdx] = static_cast<float>(rhoPhys[i]);
        if (i < verifyOut.elemVonMises.size()) res.vonMisesMPa[gIdx] = verifyOut.elemVonMises[i];
        if (i < verifyOut.elemDispMag.size())  res.dispMagMm[gIdx]   = verifyOut.elemDispMag[i];
    }

    // 6. Extract smoothed CNC cutout contours
    res.smoothedCutouts2d = ContourExtractor::extractCutouts(
        res.nx, res.ny, res.originU, res.originV, res.cellSizeMm,
        res.cellState, res.density, workSetup.config.cncToolRadiusMm);
    res.cutoutEnabled.assign(res.smoothedCutouts2d.size(), 1);
    res.detectedSymmetry = sym;

    res.complianceHistory = std::move(compHist);
    res.originalMassGrams = static_cast<double>(nElem) * massPerElemGrams;
    res.optimizedMassGrams = totalMassFrac * massPerElemGrams;
    res.massReductionPct = (res.originalMassGrams > 1e-9)
                               ? (100.0 * (res.originalMassGrams - res.optimizedMassGrams) / res.originalMassGrams)
                               : 0.0;
    res.originalMaxDispMm = baseOut.maxDispMm;
    res.optimizedMaxDispMm = verifyOut.maxDispMm;
    res.originalMaxStressMPa = baseOut.maxVonMisesMPa;
    res.optimizedMaxStressMPa = verifyOut.maxVonMisesMPa;
    res.safetyFactor = (verifyOut.maxVonMisesMPa > 1e-6)
                           ? (workSetup.config.material.yieldStressMPa / verifyOut.maxVonMisesMPa)
                           : 999.0;
    res.usedBendingMode = fea.usesBending();
    res.hasFeaVerification = true;
    res.mfgModeUsed = is25D ? ManufacturingMode::Pocket25D : ManufacturingMode::Cutout2D;
    res.pocketSidesUsed = workSetup.config.pocketSides;
    res.pocketFloorMmUsed = is25D ? workSetup.config.pocketFloorMm : 0.0;
    if (!is25D) {
        res.pocketDepthPerSideMm = mesh.thicknessMm;
    } else if (workSetup.config.pocketSides == PocketSideMode::DoubleSided) {
        res.pocketDepthPerSideMm = 0.5 * (mesh.thicknessMm - workSetup.config.pocketFloorMm);
    } else {
        res.pocketDepthPerSideMm = mesh.thicknessMm - workSetup.config.pocketFloorMm;
    }
    res.methodUsed = OptMethod::Simp;
    res.iterationsRun = iterDone;
    res.converged = converged;

    auto tEnd = std::chrono::steady_clock::now();
    res.solveSeconds = std::chrono::duration<double>(tEnd - tStart).count();

    resultOut = std::move(res);
    return true;
}

} // namespace bto
