#include "solver/ContourExtractor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <unordered_map>

namespace bto {

namespace {

struct Seg2 {
    Vec2 a;
    Vec2 b;
};

double polygonSignedArea(const std::vector<Vec2>& poly) {
    const size_t n = poly.size();
    if (n < 3) return 0.0;
    double a = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const Vec2& p = poly[i];
        const Vec2& q = poly[(i + 1) % n];
        a += p.x * q.y - q.x * p.y;
    }
    return 0.5 * a;
}

double pointToSegDist(const Vec2& p, const Vec2& a, const Vec2& b) {
    double vx = b.x - a.x;
    double vy = b.y - a.y;
    double lenSq = vx * vx + vy * vy;
    if (lenSq < 1e-12) return std::hypot(p.x - a.x, p.y - a.y);
    double t = std::clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / lenSq, 0.0, 1.0);
    return std::hypot(p.x - (a.x + t * vx), p.y - (a.y + t * vy));
}

void rdpRecursive(const std::vector<Vec2>& pts, size_t start, size_t end,
                  double eps, std::vector<uint8_t>& keep) {
    if (end <= start + 1) return;
    double maxDist = -1.0;
    size_t maxIdx = start;
    for (size_t i = start + 1; i < end; ++i) {
        double d = pointToSegDist(pts[i], pts[start], pts[end]);
        if (d > maxDist) {
            maxDist = d;
            maxIdx = i;
        }
    }
    if (maxDist > eps) {
        keep[maxIdx] = 1;
        rdpRecursive(pts, start, maxIdx, eps, keep);
        rdpRecursive(pts, maxIdx, end, eps, keep);
    }
}

std::vector<Vec2> simplifyClosedPolygon(const std::vector<Vec2>& poly, double eps) {
    if (poly.size() <= 4) return poly;
    std::vector<Vec2> open = poly;
    open.push_back(poly.front());
    std::vector<uint8_t> keep(open.size(), 0);
    keep.front() = 1;
    keep.back() = 1;
    // Also force the farthest point from front so closed loops don't collapse
    size_t farIdx = 1;
    double farDist = -1.0;
    for (size_t i = 1; i + 1 < open.size(); ++i) {
        double d = std::hypot(open[i].x - open[0].x, open[i].y - open[0].y);
        if (d > farDist) {
            farDist = d;
            farIdx = i;
        }
    }
    keep[farIdx] = 1;
    rdpRecursive(open, 0, farIdx, eps, keep);
    rdpRecursive(open, farIdx, open.size() - 1, eps, keep);

    std::vector<Vec2> out;
    for (size_t i = 0; i + 1 < open.size(); ++i) {
        if (keep[i]) out.push_back(open[i]);
    }
    return out;
}

// Chaikin corner-cutting subdivision for smooth CNC-millable closed loops
std::vector<Vec2> chaikinSmoothClosed(const std::vector<Vec2>& poly, int passes) {
    std::vector<Vec2> cur = poly;
    for (int p = 0; p < passes; ++p) {
        const size_t n = cur.size();
        if (n < 3) break;
        std::vector<Vec2> next;
        next.reserve(n * 2);
        for (size_t i = 0; i < n; ++i) {
            const Vec2& a = cur[i];
            const Vec2& b = cur[(i + 1) % n];
            next.push_back({0.75 * a.x + 0.25 * b.x, 0.75 * a.y + 0.25 * b.y});
            next.push_back({0.25 * a.x + 0.75 * b.x, 0.25 * a.y + 0.75 * b.y});
        }
        cur = std::move(next);
    }
    return cur;
}

// Uniform arc-length resampling on closed 2D loop so Taubin/Chaikin smoothing
// distributes curvature cleanly across staircased pixels
std::vector<Vec2> resampleClosedUniform(const std::vector<Vec2>& poly, double stepMm) {
    const size_t n = poly.size();
    if (n < 3 || stepMm <= 1e-6) return poly;

    double totalLen = 0.0;
    std::vector<double> cum(n + 1, 0.0);
    for (size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        totalLen += std::hypot(b.x - a.x, b.y - a.y);
        cum[i + 1] = totalLen;
    }
    if (totalLen < 1e-6) return poly;

    size_t targetCount = std::clamp(static_cast<size_t>(std::lround(totalLen / stepMm)),
                                    size_t(12), size_t(480));
    std::vector<Vec2> out;
    out.reserve(targetCount);
    size_t seg = 0;
    for (size_t k = 0; k < targetCount; ++k) {
        double target = (static_cast<double>(k) / static_cast<double>(targetCount)) * totalLen;
        while (seg + 1 < n && cum[seg + 1] < target) {
            seg++;
        }
        double segLen = cum[seg + 1] - cum[seg];
        double t = (segLen > 1e-9) ? std::clamp((target - cum[seg]) / segLen, 0.0, 1.0) : 0.0;
        const Vec2& a = poly[seg];
        const Vec2& b = poly[(seg + 1) % n];
        out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
    }
    return out;
}

// Laplacian shrinkage-compensated (Taubin) smoothing on closed 2D loop
std::vector<Vec2> taubinSmoothClosed(const std::vector<Vec2>& poly, int iters, double lambda = 0.36, double mu = -0.375) {
    std::vector<Vec2> cur = poly;
    const size_t n = cur.size();
    if (n < 4) return cur;
    std::vector<Vec2> tmp(n);
    for (int it = 0; it < iters; ++it) {
        for (size_t i = 0; i < n; ++i) {
            const Vec2& prev = cur[(i + n - 1) % n];
            const Vec2& next = cur[(i + 1) % n];
            tmp[i].x = cur[i].x + lambda * (0.5 * (prev.x + next.x) - cur[i].x);
            tmp[i].y = cur[i].y + lambda * (0.5 * (prev.y + next.y) - cur[i].y);
        }
        for (size_t i = 0; i < n; ++i) {
            const Vec2& prev = tmp[(i + n - 1) % n];
            const Vec2& next = tmp[(i + 1) % n];
            cur[i].x = tmp[i].x + mu * (0.5 * (prev.x + next.x) - tmp[i].x);
            cur[i].y = tmp[i].y + mu * (0.5 * (prev.y + next.y) - tmp[i].y);
        }
    }
    return cur;
}

Vec2 interpEdge(const Vec2& p1, const Vec2& p2, double v1, double v2, double iso) {
    double denom = v2 - v1;
    double t = (std::abs(denom) > 1e-9) ? std::clamp((iso - v1) / denom, 0.0, 1.0) : 0.5;
    return {p1.x + t * (p2.x - p1.x), p1.y + t * (p2.y - p1.y)};
}

struct QuantKey {
    int64_t x;
    int64_t y;
    bool operator<(const QuantKey& o) const {
        return (x != o.x) ? (x < o.x) : (y < o.y);
    }
};

QuantKey quantize(const Vec2& p) {
    return {static_cast<int64_t>(std::llround(p.x * 1000.0)),
            static_cast<int64_t>(std::llround(p.y * 1000.0))};
}

} // namespace

std::vector<std::vector<Vec2>> ContourExtractor::extractCutouts(int nx,
                                                                int ny,
                                                                double originU,
                                                                double originV,
                                                                double cellSizeMm,
                                                                const std::vector<uint8_t>& cellState,
                                                                const std::vector<float>& density,
                                                                double cncToolRadiusMm) {
    std::vector<std::vector<Vec2>> loopsOut;
    if (nx < 3 || ny < 3) return loopsOut;

    const size_t total = static_cast<size_t>(nx * ny);
    // Discrete 2D Morphological Opening (Erode by cncToolRadiusMm -> Dilate by cncToolRadiusMm)
    // Guarantees no cutout channel is narrower than 2*R_min and no sharp corner has radius < R_min!
    std::vector<uint8_t> voidBin(total, 0);
    for (size_t i = 0; i < total; ++i) {
        if (cellState[i] == CellDesign && density[i] < 0.5f) {
            voidBin[i] = 1;
        }
    }

    if (cncToolRadiusMm > 0.5 * cellSizeMm) {
        int rCells = std::max(1, static_cast<int>(std::floor(cncToolRadiusMm / cellSizeMm + 0.25)));
        double rSqMm = cncToolRadiusMm * cncToolRadiusMm;
        std::vector<std::pair<int, int>> disk;
        for (int dy = -rCells; dy <= rCells; ++dy) {
            for (int dx = -rCells; dx <= rCells; ++dx) {
                double d2 = (dx * cellSizeMm) * (dx * cellSizeMm) + (dy * cellSizeMm) * (dy * cellSizeMm);
                if (d2 <= rSqMm + 1e-6) disk.emplace_back(dx, dy);
            }
        }

        // Erode: keep only valid cutter-center positions where full endmill fits inside cutout
        std::vector<uint8_t> eroded(total, 0);
        for (int y = rCells; y < ny - rCells; ++y) {
            for (int x = rCells; x < nx - rCells; ++x) {
                if (!voidBin[static_cast<size_t>(y * nx + x)]) continue;
                bool fits = true;
                for (const auto& [dx, dy] : disk) {
                    if (!voidBin[static_cast<size_t>((y + dy) * nx + (x + dx))]) {
                        fits = false;
                        break;
                    }
                }
                if (fits) eroded[static_cast<size_t>(y * nx + x)] = 1;
            }
        }

        // Dilate back by the same endmill disk (clamped strictly to CellDesign)
        std::vector<uint8_t> opened(total, 0);
        for (int y = rCells; y < ny - rCells; ++y) {
            for (int x = rCells; x < nx - rCells; ++x) {
                if (!eroded[static_cast<size_t>(y * nx + x)]) continue;
                for (const auto& [dx, dy] : disk) {
                    size_t idx = static_cast<size_t>((y + dy) * nx + (x + dx));
                    if (cellState[idx] == CellDesign) opened[idx] = 1;
                }
            }
        }
        voidBin = std::move(opened);
    }

    // voidField in [0, 1]: 1.0 = CNC-valid cutout material; 0.0 = solid / keep-in / outside
    std::vector<double> field(total, 0.0);
    for (size_t i = 0; i < total; ++i) {
        if (cellState[i] == CellDesign) {
            field[i] = voidBin[i] ? 1.0 : 0.0;
        }
    }

    // Gaussian 3x3 smoothing passes while clamping non-design cells strictly to 0.0
    // so cutouts never invade Keep-In rings or outside boundaries
    std::vector<double> smoothed = field;
    for (int pass = 0; pass < 4; ++pass) {
        for (int y = 1; y + 1 < ny; ++y) {
            for (int x = 1; x + 1 < nx; ++x) {
                size_t idx = static_cast<size_t>(y * nx + x);
                if (cellState[idx] != CellDesign) {
                    smoothed[idx] = 0.0;
                    continue;
                }
                double s = 4.0 * field[idx]
                         + 2.0 * (field[idx - 1] + field[idx + 1] + field[idx - nx] + field[idx + nx])
                         + 1.0 * (field[idx - nx - 1] + field[idx - nx + 1] + field[idx + nx - 1] + field[idx + nx + 1]);
                smoothed[idx] = s / 16.0;
            }
        }
        field = smoothed;
    }

    // Marching Squares across cell-center dual cells
    constexpr double iso = 0.5;
    std::vector<Seg2> segs;

    auto cellPos = [&](int x, int y) -> Vec2 {
        return {originU + (x + 0.5) * cellSizeMm, originV + (y + 0.5) * cellSizeMm};
    };

    for (int y = 0; y + 1 < ny; ++y) {
        for (int x = 0; x + 1 < nx; ++x) {
            double v0 = field[static_cast<size_t>(y * nx + x)];             // BL
            double v1 = field[static_cast<size_t>(y * nx + (x + 1))];       // BR
            double v2 = field[static_cast<size_t>((y + 1) * nx + (x + 1))]; // TR
            double v3 = field[static_cast<size_t>((y + 1) * nx + x)];       // TL

            int mask = (v0 >= iso ? 1 : 0) |
                       (v1 >= iso ? 2 : 0) |
                       (v2 >= iso ? 4 : 0) |
                       (v3 >= iso ? 8 : 0);
            if (mask == 0 || mask == 15) continue;

            Vec2 p0 = cellPos(x, y);
            Vec2 p1 = cellPos(x + 1, y);
            Vec2 p2 = cellPos(x + 1, y + 1);
            Vec2 p3 = cellPos(x, y + 1);

            Vec2 eB = interpEdge(p0, p1, v0, v1, iso);
            Vec2 eR = interpEdge(p1, p2, v1, v2, iso);
            Vec2 eT = interpEdge(p3, p2, v3, v2, iso);
            Vec2 eL = interpEdge(p0, p3, v0, v3, iso);

            double avg = 0.25 * (v0 + v1 + v2 + v3);
            switch (mask) {
                case 1:  segs.push_back({eL, eB}); break;
                case 2:  segs.push_back({eB, eR}); break;
                case 3:  segs.push_back({eL, eR}); break;
                case 4:  segs.push_back({eR, eT}); break;
                case 5:
                    if (avg >= iso) { segs.push_back({eL, eT}); segs.push_back({eB, eR}); }
                    else            { segs.push_back({eL, eB}); segs.push_back({eR, eT}); }
                    break;
                case 6:  segs.push_back({eB, eT}); break;
                case 7:  segs.push_back({eL, eT}); break;
                case 8:  segs.push_back({eT, eL}); break;
                case 9:  segs.push_back({eT, eB}); break;
                case 10:
                    if (avg >= iso) { segs.push_back({eB, eL}); segs.push_back({eT, eR}); }
                    else            { segs.push_back({eB, eR}); segs.push_back({eT, eL}); }
                    break;
                case 11: segs.push_back({eT, eR}); break;
                case 12: segs.push_back({eR, eL}); break;
                case 13: segs.push_back({eR, eB}); break;
                case 14: segs.push_back({eB, eL}); break;
                default: break;
            }
        }
    }

    if (segs.empty()) return loopsOut;

    // Chain undirected segments into closed loops
    std::map<QuantKey, std::vector<size_t>> adj;
    for (size_t i = 0; i < segs.size(); ++i) {
        adj[quantize(segs[i].a)].push_back(i);
        adj[quantize(segs[i].b)].push_back(i);
    }

    std::vector<uint8_t> visited(segs.size(), 0);
    const double minAreaMm2 = std::max(8.0, 3.14159 * cncToolRadiusMm * cncToolRadiusMm * 1.2);
    const double resampleStepMm = std::clamp(0.45 * cellSizeMm, 0.45, 1.0);

    for (size_t i = 0; i < segs.size(); ++i) {
        if (visited[i]) continue;
        visited[i] = 1;

        std::vector<Vec2> loop;
        loop.push_back(segs[i].a);
        Vec2 cur = segs[i].b;
        QuantKey startKey = quantize(segs[i].a);

        while (true) {
            loop.push_back(cur);
            QuantKey ck = quantize(cur);
            if (ck.x == startKey.x && ck.y == startKey.y && loop.size() >= 3) {
                loop.pop_back(); // closed
                break;
            }
            auto it = adj.find(ck);
            if (it == adj.end()) break;
            size_t nextSeg = static_cast<size_t>(-1);
            for (size_t sIdx : it->second) {
                if (!visited[sIdx]) {
                    nextSeg = sIdx;
                    break;
                }
            }
            if (nextSeg == static_cast<size_t>(-1)) break;
            visited[nextSeg] = 1;
            QuantKey ka = quantize(segs[nextSeg].a);
            cur = (ka.x == ck.x && ka.y == ck.y) ? segs[nextSeg].b : segs[nextSeg].a;
        }

        if (loop.size() < 4) continue;
        double area = std::abs(polygonSignedArea(loop));
        if (area < minAreaMm2) continue;

        // Smooth pixel staircase into CNC-friendly closed spline polyline
        auto uniform = resampleClosedUniform(loop, resampleStepMm);
        auto smooth1 = taubinSmoothClosed(uniform, 10, 0.36, -0.375);
        int cPasses = (smooth1.size() >= 8) ? 3 : 2;
        auto smooth2 = chaikinSmoothClosed(smooth1, cPasses);
        auto finalLoop = simplifyClosedPolygon(smooth2, 0.035);
        if (finalLoop.size() < 3) continue;
        // Ensure CCW orientation
        if (polygonSignedArea(finalLoop) < 0.0) {
            std::reverse(finalLoop.begin(), finalLoop.end());
        }
        loopsOut.push_back(std::move(finalLoop));
    }

    return loopsOut;
}

} // namespace bto
