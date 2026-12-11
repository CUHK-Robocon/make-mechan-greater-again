#include "solver/Mesh2D.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace bto {

namespace {

double distPointToSegmentSq(const Vec2& p, const Vec2& a, const Vec2& b) {
    double vx = b.x - a.x;
    double vy = b.y - a.y;
    double wx = p.x - a.x;
    double wy = p.y - a.y;
    double lenSq = vx * vx + vy * vy;
    if (lenSq < 1e-12) return wx * wx + wy * wy;
    double t = std::clamp((wx * vx + wy * vy) / lenSq, 0.0, 1.0);
    double dx = p.x - (a.x + t * vx);
    double dy = p.y - (a.y + t * vy);
    return dx * dx + dy * dy;
}

} // namespace

bool Mesh2D::pointInPolygon(const Vec2& pt, const std::vector<Vec2>& poly) {
    const size_t n = poly.size();
    if (n < 3) return false;
    bool inside = false;
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[j];
        bool intersect = ((a.y > pt.y) != (b.y > pt.y)) &&
                         (pt.x < (b.x - a.x) * (pt.y - a.y) / ((b.y - a.y) + 1e-18) + a.x);
        if (intersect) inside = !inside;
    }
    return inside;
}

double Mesh2D::distanceToPolygonBoundary(const Vec2& pt, const std::vector<Vec2>& poly) {
    const size_t n = poly.size();
    if (n < 2) return 1e9;
    double minSq = std::numeric_limits<double>::max();
    for (size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        minSq = std::min(minSq, distPointToSegmentSq(pt, a, b));
    }
    return std::sqrt(minSq);
}

bool Mesh2D::build(const BoardGeometryInfo& board,
                   const BoardOptSetup& setup,
                   Mesh2D& outMesh,
                   std::string& errorOut) {
    if (board.outerContour2d.size() < 3) {
        errorOut = "Board has no valid 2D outer contour.";
        return false;
    }
    if (board.thicknessMm <= 1e-4) {
        errorOut = "Board thickness must be positive.";
        return false;
    }

    double uMin = std::numeric_limits<double>::max();
    double uMax = std::numeric_limits<double>::lowest();
    double vMin = std::numeric_limits<double>::max();
    double vMax = std::numeric_limits<double>::lowest();
    for (const auto& p : board.outerContour2d) {
        uMin = std::min(uMin, p.x);
        uMax = std::max(uMax, p.x);
        vMin = std::min(vMin, p.y);
        vMax = std::max(vMax, p.y);
    }

    double spanU = uMax - uMin;
    double spanV = vMax - vMin;
    if (spanU < 1.0 || spanV < 1.0) {
        errorOut = "Board 2D bounding box is degenerate.";
        return false;
    }

    double h = setup.config.elementSizeMm;
    if (h <= 0.05) {
        double areaEst = (board.planarAreaMm2 > 10.0) ? board.planarAreaMm2 : (spanU * spanV * 0.75);
        h = std::clamp(std::sqrt(areaEst / 7500.0), 0.75, 3.0);
    }
    // Guard against excessive grid sizes on huge boards
    while ((spanU / h) * (spanV / h) > 65000.0) {
        h *= 1.15;
    }

    Mesh2D m;
    m.cellSizeMm = h;
    m.thicknessMm = board.thicknessMm;
    // Pad by 1 cell on each side so marching squares contours close cleanly
    m.originU = uMin - h;
    m.originV = vMin - h;
    m.nx = static_cast<int>(std::ceil((spanU + 2.0 * h) / h));
    m.ny = static_cast<int>(std::ceil((spanV + 2.0 * h) / h));
    m.cellState.assign(static_cast<size_t>(m.nx * m.ny), CellOutside);
    m.gridToActiveElem.assign(static_cast<size_t>(m.nx * m.ny), -1);

    const double edgeKeepIn = std::max(0.0, setup.config.edgeKeepInMm);

    // 1. Classify every grid cell: Outside vs Design vs KeepIn
    for (int gy = 0; gy < m.ny; ++gy) {
        double cy = m.originV + (gy + 0.5) * h;
        for (int gx = 0; gx < m.nx; ++gx) {
            double cx = m.originU + (gx + 0.5) * h;
            Vec2 c{cx, cy};

            if (!pointInPolygon(c, board.outerContour2d)) continue;

            // Exclude existing inner cutouts
            bool inVoid = false;
            for (const auto& loop : board.innerLoops2d) {
                if (pointInPolygon(c, loop)) {
                    inVoid = true;
                    break;
                }
            }
            if (inVoid) continue;

            // Also enforce exact circular holes
            for (const auto& hole : board.holes) {
                double d = std::hypot(cx - hole.center2d.x, cy - hole.center2d.y);
                if (d < std::max(0.0, hole.radiusMm - 0.15 * h)) {
                    inVoid = true;
                    break;
                }
            }
            if (inVoid) continue;

            // Custom user void zones
            for (const auto& reg : setup.customRegions) {
                if (reg.isVoid) {
                    double d = std::hypot(cx - reg.center2d.x, cy - reg.center2d.y);
                    if (d <= reg.radiusMm) {
                        inVoid = true;
                        break;
                    }
                }
            }
            if (inVoid) continue;

            uint8_t state = CellDesign;

            // Keep-in outer rim if requested
            if (edgeKeepIn > 0.0 && distanceToPolygonBoundary(c, board.outerContour2d) <= edgeKeepIn) {
                state = CellKeepIn;
            }

            // Keep-in annular rings around mounting holes & large inner cutout collars
            if (state != CellKeepIn) {
                for (const auto& hole : board.holes) {
                    if (!hole.keepIn && hole.radiusMm <= 10.0) continue;
                    double rKeep = effectiveHoleKeepInRadius(hole, setup.config);
                    double d = std::hypot(cx - hole.center2d.x, cy - hole.center2d.y);
                    if (d <= rKeep) {
                        state = CellKeepIn;
                        break;
                    }
                }
            }
            // Also preserve clearance around any non-circular inner cutout loops
            if (state != CellKeepIn && setup.config.holeMarginMm > 0.0) {
                for (const auto& loop : board.innerLoops2d) {
                    if (distanceToPolygonBoundary(c, loop) <= setup.config.holeMarginMm) {
                        state = CellKeepIn;
                        break;
                    }
                }
            }

            // Keep-in pads around supports and loads so boundary conditions never detach
            if (state != CellKeepIn) {
                for (const auto& sup : setup.supports) {
                    double d = std::hypot(cx - sup.center2d.x, cy - sup.center2d.y);
                    if (d <= sup.radiusMm + std::max(2.0, 1.5 * h)) {
                        state = CellKeepIn;
                        break;
                    }
                }
            }
            if (state != CellKeepIn) {
                for (const auto& ld : setup.loads) {
                    double d = std::hypot(cx - ld.center2d.x, cy - ld.center2d.y);
                    if (d <= ld.radiusMm + std::max(2.0, 1.5 * h)) {
                        state = CellKeepIn;
                        break;
                    }
                }
            }

            // Custom user Keep-In regions
            if (state != CellKeepIn) {
                for (const auto& reg : setup.customRegions) {
                    if (!reg.isVoid) {
                        double d = std::hypot(cx - reg.center2d.x, cy - reg.center2d.y);
                        if (d <= reg.radiusMm) {
                            state = CellKeepIn;
                            break;
                        }
                    }
                }
            }

            m.cellState[static_cast<size_t>(gy * m.nx + gx)] = state;
        }
    }

    // Keep only the largest 4-connected component of inside cells so isolated pixels
    // near thin edges/holes can never cause a singular FEA stiffness matrix.
    {
        std::vector<int> compId(static_cast<size_t>(m.nx * m.ny), -1);
        int bestComp = -1;
        int bestCount = 0;
        int curComp = 0;
        std::vector<int> queue;
        queue.reserve(static_cast<size_t>(m.nx * m.ny));

        for (int gy = 0; gy < m.ny; ++gy) {
            for (int gx = 0; gx < m.nx; ++gx) {
                int start = gy * m.nx + gx;
                if (m.cellState[static_cast<size_t>(start)] == CellOutside || compId[static_cast<size_t>(start)] >= 0) {
                    continue;
                }
                queue.clear();
                queue.push_back(start);
                compId[static_cast<size_t>(start)] = curComp;
                size_t head = 0;
                while (head < queue.size()) {
                    int idx = queue[head++];
                    int x = idx % m.nx;
                    int y = idx / m.nx;
                    const int dx[4] = {1, -1, 0, 0};
                    const int dy[4] = {0, 0, 1, -1};
                    for (int k = 0; k < 4; ++k) {
                        int nx2 = x + dx[k];
                        int ny2 = y + dy[k];
                        if (nx2 < 0 || nx2 >= m.nx || ny2 < 0 || ny2 >= m.ny) continue;
                        int nb = ny2 * m.nx + nx2;
                        if (m.cellState[static_cast<size_t>(nb)] != CellOutside && compId[static_cast<size_t>(nb)] < 0) {
                            compId[static_cast<size_t>(nb)] = curComp;
                            queue.push_back(nb);
                        }
                    }
                }
                if (static_cast<int>(queue.size()) > bestCount) {
                    bestCount = static_cast<int>(queue.size());
                    bestComp = curComp;
                }
                curComp++;
            }
        }
        if (bestComp >= 0 && curComp > 1) {
            for (size_t i = 0; i < m.cellState.size(); ++i) {
                if (compId[i] != bestComp) m.cellState[i] = CellOutside;
            }
        }
    }

    // 2. Compact active elements and active corner nodes
    const int nodeGridW = m.nx + 1;
    std::vector<int> gridNodeToActive(static_cast<size_t>((m.nx + 1) * (m.ny + 1)), -1);

    auto getOrCreateNode = [&](int ngx, int ngy) -> int {
        size_t idx = static_cast<size_t>(ngy * nodeGridW + ngx);
        int& id = gridNodeToActive[idx];
        if (id < 0) {
            id = static_cast<int>(m.nodes.size());
            ActiveNode2D an;
            an.gx = ngx;
            an.gy = ngy;
            an.pos = {m.originU + ngx * h, m.originV + ngy * h};
            m.nodes.push_back(an);
        }
        return id;
    };

    for (int gy = 0; gy < m.ny; ++gy) {
        for (int gx = 0; gx < m.nx; ++gx) {
            int gIdx = gy * m.nx + gx;
            uint8_t st = m.cellState[static_cast<size_t>(gIdx)];
            if (st == CellOutside) continue;

            ActiveElement2D elem;
            elem.gx = gx;
            elem.gy = gy;
            elem.gridIndex = gIdx;
            elem.state = st;
            elem.center = {m.originU + (gx + 0.5) * h, m.originV + (gy + 0.5) * h};
            // CCW: BL(gx,gy), BR(gx+1,gy), TR(gx+1,gy+1), TL(gx,gy+1)
            elem.nodes[0] = getOrCreateNode(gx,     gy);
            elem.nodes[1] = getOrCreateNode(gx + 1, gy);
            elem.nodes[2] = getOrCreateNode(gx + 1, gy + 1);
            elem.nodes[3] = getOrCreateNode(gx,     gy + 1);

            int activeId = static_cast<int>(m.elems.size());
            m.gridToActiveElem[static_cast<size_t>(gIdx)] = activeId;
            m.elems.push_back(elem);

            if (st == CellDesign) m.designElemCount++;
            else if (st == CellKeepIn) m.keepInElemCount++;
        }
    }

    if (m.elems.size() < 20) {
        errorOut = "Rasterized board mesh has too few active elements (" + std::to_string(m.elems.size()) +
                   "). Try reducing Element Size (mm).";
        return false;
    }
    if (m.designElemCount < 10) {
        errorOut = "Almost all elements are locked as Keep-In; reduce keep-in wall/rim width to allow optimization.";
        return false;
    }

    outMesh = std::move(m);
    return true;
}

std::vector<int> Mesh2D::findNodesNearCircle(const Vec2& center, double radiusMm) const {
    std::vector<int> result;
    double searchR = radiusMm + 0.95 * cellSizeMm;
    for (size_t i = 0; i < nodes.size(); ++i) {
        double d = std::hypot(nodes[i].pos.x - center.x, nodes[i].pos.y - center.y);
        if (d <= searchR) {
            result.push_back(static_cast<int>(i));
        }
    }
    // If circle was inside a larger hole and no node fell inside searchR, grab the closest rim nodes
    if (result.empty() && !nodes.empty()) {
        double bestDist = std::numeric_limits<double>::max();
        for (const auto& n : nodes) {
            double d = std::hypot(n.pos.x - center.x, n.pos.y - center.y);
            bestDist = std::min(bestDist, d);
        }
        for (size_t i = 0; i < nodes.size(); ++i) {
            double d = std::hypot(nodes[i].pos.x - center.x, nodes[i].pos.y - center.y);
            if (d <= bestDist + 1.25 * cellSizeMm) {
                result.push_back(static_cast<int>(i));
            }
        }
    }
    return result;
}

} // namespace bto
