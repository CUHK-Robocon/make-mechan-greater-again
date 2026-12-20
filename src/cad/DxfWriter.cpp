#include "cad/CadExporter.hpp"

#include <algorithm>
#include <cmath>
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

std::string sanitizeDxfLayerName(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (unsigned char c : raw) {
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
            (c >= '0' && c <= '9') || c == '_' || c == '-') {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('_');
        }
    }
    if (out.empty()) out = "LAYER_1";
    if (out.size() > 31) out.resize(31);
    return out;
}

std::vector<Vec2> sanitizeDxfLoop(const std::vector<Vec2>& raw) {
    std::vector<Vec2> clean;
    clean.reserve(raw.size());
    for (const auto& p : raw) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
        if (!clean.empty()) {
            double dx = p.x - clean.back().x;
            double dy = p.y - clean.back().y;
            if (dx * dx + dy * dy < 1e-8) continue;
        }
        clean.push_back(p);
    }
    while (clean.size() >= 2) {
        double dx = clean.front().x - clean.back().x;
        double dy = clean.front().y - clean.back().y;
        if (dx * dx + dy * dy < 1e-8) {
            clean.pop_back();
        } else {
            break;
        }
    }
    if (clean.size() < 3) return {};

    // Reject degenerate zero-area loops that cause CAD viewers to fail
    double area2 = 0.0;
    for (size_t i = 0; i < clean.size(); ++i) {
        const Vec2& a = clean[i];
        const Vec2& b = clean[(i + 1) % clean.size()];
        area2 += a.x * b.y - b.x * a.y;
    }
    if (std::abs(area2) * 0.5 < 1e-4) return {};
    return clean;
}

std::string toHexHandle(unsigned long long h) {
    std::ostringstream oss;
    oss << std::uppercase << std::hex << h;
    return oss.str();
}

void writeDxfPolyline(std::ostream& os,
                      unsigned long long& nextHandle,
                      const std::string& layer,
                      int colorIndex,
                      const std::vector<Vec2>& pts,
                      double shiftX,
                      double shiftY) {
    if (pts.size() < 3) return;
    os << "0\r\nLWPOLYLINE\r\n"
       << "5\r\n" << toHexHandle(nextHandle++) << "\r\n"
       << "330\r\n1F\r\n"
       << "100\r\nAcDbEntity\r\n"
       << "8\r\n" << layer << "\r\n"
       << "62\r\n" << colorIndex << "\r\n"
       << "100\r\nAcDbPolyline\r\n"
       << "90\r\n" << pts.size() << "\r\n"
       << "70\r\n1\r\n"
       << "43\r\n0.0\r\n"; // 1 = closed polyline
    for (const auto& p : pts) {
        os << "10\r\n" << (p.x - shiftX) << "\r\n"
           << "20\r\n" << (p.y - shiftY) << "\r\n";
    }
}

void writeDxfCircle(std::ostream& os,
                    unsigned long long& nextHandle,
                    const std::string& layer,
                    int colorIndex,
                    const Vec2& center,
                    double radius,
                    double shiftX,
                    double shiftY) {
    if (!std::isfinite(center.x) || !std::isfinite(center.y) ||
        !std::isfinite(radius) || radius <= 1e-4) {
        return;
    }
    os << "0\r\nCIRCLE\r\n"
       << "5\r\n" << toHexHandle(nextHandle++) << "\r\n"
       << "330\r\n1F\r\n"
       << "100\r\nAcDbEntity\r\n"
       << "8\r\n" << layer << "\r\n"
       << "62\r\n" << colorIndex << "\r\n"
       << "100\r\nAcDbCircle\r\n"
       << "10\r\n" << (center.x - shiftX) << "\r\n"
       << "20\r\n" << (center.y - shiftY) << "\r\n"
       << "30\r\n0.0\r\n"
       << "40\r\n" << radius << "\r\n";
}

bool writeBoardDxfImpl(const BoardGeometryInfo& board,
                       const TopOptResult* resultOpt,
                       const std::filesystem::path& outDxfPath,
                       std::string& errorOut) {
    // 1. Sanitize outer contour, holes, original slots, and active cutouts up front
    std::vector<Vec2> cleanOuter = sanitizeDxfLoop(board.outerContour2d);
    if (cleanOuter.size() < 3) {
        errorOut = "Board outer contour is empty or degenerate after cleanup.";
        return false;
    }

    std::vector<HoleFeature> cleanHoles;
    cleanHoles.reserve(board.holes.size());
    for (const auto& h : board.holes) {
        if (std::isfinite(h.center2d.x) && std::isfinite(h.center2d.y) &&
            std::isfinite(h.radiusMm) && h.radiusMm > 1e-3) {
            cleanHoles.push_back(h);
        }
    }

    std::vector<std::vector<Vec2>> cleanInnerLoops;
    for (const auto& loop : board.innerLoops2d) {
        std::vector<Vec2> cl = sanitizeDxfLoop(loop);
        if (cl.size() < 3) continue;
        Vec2 cen{0.0, 0.0};
        for (const auto& p : cl) { cen.x += p.x; cen.y += p.y; }
        cen.x /= static_cast<double>(cl.size());
        cen.y /= static_cast<double>(cl.size());
        bool matchesCircle = false;
        for (const auto& h : cleanHoles) {
            if (std::hypot(cen.x - h.center2d.x, cen.y - h.center2d.y) < 0.8) {
                matchesCircle = true;
                break;
            }
        }
        if (!matchesCircle) {
            cleanInnerLoops.push_back(std::move(cl));
        }
    }

    std::vector<std::vector<Vec2>> cleanCutouts;
    if (resultOpt) {
        for (size_t k = 0; k < resultOpt->smoothedCutouts2d.size(); ++k) {
            if (k < resultOpt->cutoutEnabled.size() && resultOpt->cutoutEnabled[k] == 0) continue;
            std::vector<Vec2> cl = sanitizeDxfLoop(resultOpt->smoothedCutouts2d[k]);
            if (cl.size() >= 3) {
                cleanCutouts.push_back(std::move(cl));
            }
        }
    }

    // 2. Compute shifted origin and exact drawing extents across all entities
    double minU = std::numeric_limits<double>::max();
    double minV = std::numeric_limits<double>::max();
    double maxU = std::numeric_limits<double>::lowest();
    double maxV = std::numeric_limits<double>::lowest();
    auto expandPt = [&](double x, double y) {
        minU = std::min(minU, x);
        minV = std::min(minV, y);
        maxU = std::max(maxU, x);
        maxV = std::max(maxV, y);
    };
    for (const auto& p : cleanOuter) expandPt(p.x, p.y);
    for (const auto& h : cleanHoles) {
        expandPt(h.center2d.x - h.radiusMm, h.center2d.y - h.radiusMm);
        expandPt(h.center2d.x + h.radiusMm, h.center2d.y + h.radiusMm);
    }
    for (const auto& cl : cleanInnerLoops) {
        for (const auto& p : cl) expandPt(p.x, p.y);
    }
    for (const auto& cl : cleanCutouts) {
        for (const auto& p : cl) expandPt(p.x, p.y);
    }

    const double extMaxX = std::max(1.0, maxU - minU);
    const double extMaxY = std::max(1.0, maxV - minV);

    std::error_code ec;
    std::filesystem::create_directories(outDxfPath.parent_path(), ec);
    std::ofstream ofs(outDxfPath, std::ios::binary | std::ios::trunc);
    if (!ofs) {
        errorOut = "Failed to open DXF file for writing: " + outDxfPath.string();
        return false;
    }

    ofs.imbue(std::locale::classic());
    ofs << std::fixed << std::setprecision(4);

    unsigned long long nextHandle = 0x100ULL;
    const unsigned long long handSeed =
        nextHandle + 1ULL + cleanHoles.size() + cleanInnerLoops.size() + cleanCutouts.size() + 16ULL;

    // 3. AutoCAD 2000 (AC1015) HEADER with $INSUNITS = 4 (Millimeters) & $MEASUREMENT = 1 (Metric) for strict 1:1 scale
    ofs << "0\r\nSECTION\r\n2\r\nHEADER\r\n"
        << "9\r\n$ACADVER\r\n1\r\nAC1015\r\n"
        << "9\r\n$DWGCODEPAGE\r\n3\r\nANSI_1252\r\n"
        << "9\r\n$INSBASE\r\n10\r\n0.0\r\n20\r\n0.0\r\n30\r\n0.0\r\n"
        << "9\r\n$EXTMIN\r\n10\r\n0.0\r\n20\r\n0.0\r\n30\r\n0.0\r\n"
        << "9\r\n$EXTMAX\r\n10\r\n" << extMaxX << "\r\n20\r\n" << extMaxY << "\r\n30\r\n0.0\r\n"
        << "9\r\n$LIMMIN\r\n10\r\n0.0\r\n20\r\n0.0\r\n"
        << "9\r\n$LIMMAX\r\n10\r\n" << extMaxX << "\r\n20\r\n" << extMaxY << "\r\n"
        << "9\r\n$LUNITS\r\n70\r\n2\r\n"
        << "9\r\n$LUPREC\r\n70\r\n4\r\n"
        << "9\r\n$MEASUREMENT\r\n70\r\n1\r\n"
        << "9\r\n$INSUNITS\r\n70\r\n4\r\n"
        << "9\r\n$HANDSEED\r\n5\r\n" << toHexHandle(handSeed) << "\r\n"
        << "0\r\nENDSEC\r\n";

    std::string cutLayer = "OPTIMIZED_CUTOUTS";
    int cutColor = 6;
    if (resultOpt) {
        bool is25D = (resultOpt->mfgModeUsed == ManufacturingMode::Pocket25D &&
                      resultOpt->pocketDepthPerSideMm > 0.05 &&
                      resultOpt->pocketDepthPerSideMm < board.thicknessMm - 0.1);
        if (is25D) {
            std::ostringstream ls;
            ls << std::fixed << std::setprecision(2)
               << ((resultOpt->pocketSidesUsed == PocketSideMode::DoubleSided) ? "POCKET_DOUBLE_" : "POCKET_SINGLE_")
               << resultOpt->pocketDepthPerSideMm << "MM";
            cutLayer = sanitizeDxfLayerName(ls.str());
            cutColor = 30;
        }
    }

    // 4. Required CLASSES section for AC1015
    ofs << "0\r\nSECTION\r\n2\r\nCLASSES\r\n"
        << "0\r\nENDSEC\r\n";

    // 5. Complete AC1015 TABLES section (VPORT, LTYPE, LAYER, STYLE, APPID, BLOCK_RECORD)
    ofs << "0\r\nSECTION\r\n2\r\nTABLES\r\n"
        << "0\r\nTABLE\r\n2\r\nVPORT\r\n5\r\n8\r\n330\r\n0\r\n100\r\nAcDbSymbolTable\r\n70\r\n1\r\n"
        << "0\r\nVPORT\r\n5\r\n29\r\n330\r\n8\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbViewportTableRecord\r\n"
        << "2\r\n*Active\r\n70\r\n0\r\n"
        << "10\r\n0.0\r\n20\r\n0.0\r\n11\r\n1.0\r\n21\r\n1.0\r\n"
        << "12\r\n" << (extMaxX * 0.5) << "\r\n22\r\n" << (extMaxY * 0.5) << "\r\n"
        << "40\r\n" << std::max(extMaxX, extMaxY) << "\r\n41\r\n1.5\r\n"
        << "0\r\nENDTAB\r\n"
        << "0\r\nTABLE\r\n2\r\nLTYPE\r\n5\r\n5\r\n330\r\n0\r\n100\r\nAcDbSymbolTable\r\n70\r\n3\r\n"
        << "0\r\nLTYPE\r\n5\r\n14\r\n330\r\n5\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbLinetypeTableRecord\r\n"
        << "2\r\nByBlock\r\n70\r\n0\r\n3\r\n\r\n72\r\n65\r\n73\r\n0\r\n40\r\n0.0\r\n"
        << "0\r\nLTYPE\r\n5\r\n15\r\n330\r\n5\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbLinetypeTableRecord\r\n"
        << "2\r\nByLayer\r\n70\r\n0\r\n3\r\n\r\n72\r\n65\r\n73\r\n0\r\n40\r\n0.0\r\n"
        << "0\r\nLTYPE\r\n5\r\n16\r\n330\r\n5\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbLinetypeTableRecord\r\n"
        << "2\r\nContinuous\r\n70\r\n0\r\n3\r\nSolid line\r\n72\r\n65\r\n73\r\n0\r\n40\r\n0.0\r\n"
        << "0\r\nENDTAB\r\n"
        << "0\r\nTABLE\r\n2\r\nLAYER\r\n5\r\n2\r\n330\r\n0\r\n100\r\nAcDbSymbolTable\r\n70\r\n" << (resultOpt ? 4 : 3) << "\r\n"
        << "0\r\nLAYER\r\n5\r\n10\r\n330\r\n2\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbLayerTableRecord\r\n"
        << "2\r\n0\r\n70\r\n0\r\n62\r\n7\r\n6\r\nContinuous\r\n290\r\n1\r\n370\r\n-3\r\n390\r\nF\r\n"
        << "0\r\nLAYER\r\n5\r\n30\r\n330\r\n2\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbLayerTableRecord\r\n"
        << "2\r\nOUTER_CONTOUR\r\n70\r\n0\r\n62\r\n7\r\n6\r\nContinuous\r\n290\r\n1\r\n370\r\n-3\r\n390\r\nF\r\n"
        << "0\r\nLAYER\r\n5\r\n31\r\n330\r\n2\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbLayerTableRecord\r\n"
        << "2\r\nORIGINAL_HOLES\r\n70\r\n0\r\n62\r\n3\r\n6\r\nContinuous\r\n290\r\n1\r\n370\r\n-3\r\n390\r\nF\r\n";
    if (resultOpt) {
        ofs << "0\r\nLAYER\r\n5\r\n32\r\n330\r\n2\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbLayerTableRecord\r\n"
            << "2\r\n" << cutLayer << "\r\n70\r\n0\r\n62\r\n" << cutColor << "\r\n6\r\nContinuous\r\n290\r\n1\r\n370\r\n-3\r\n390\r\nF\r\n";
    }
    ofs << "0\r\nENDTAB\r\n"
        << "0\r\nTABLE\r\n2\r\nSTYLE\r\n5\r\n3\r\n330\r\n0\r\n100\r\nAcDbSymbolTable\r\n70\r\n1\r\n"
        << "0\r\nSTYLE\r\n5\r\n11\r\n330\r\n3\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbTextStyleTableRecord\r\n"
        << "2\r\nStandard\r\n70\r\n0\r\n40\r\n0.0\r\n41\r\n1.0\r\n50\r\n0.0\r\n71\r\n0\r\n42\r\n2.5\r\n3\r\ntxt\r\n4\r\n\r\n"
        << "0\r\nENDTAB\r\n"
        << "0\r\nTABLE\r\n2\r\nAPPID\r\n5\r\n9\r\n330\r\n0\r\n100\r\nAcDbSymbolTable\r\n70\r\n1\r\n"
        << "0\r\nAPPID\r\n5\r\n12\r\n330\r\n9\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbRegAppTableRecord\r\n"
        << "2\r\nACAD\r\n70\r\n0\r\n"
        << "0\r\nENDTAB\r\n"
        << "0\r\nTABLE\r\n2\r\nBLOCK_RECORD\r\n5\r\n1\r\n330\r\n0\r\n100\r\nAcDbSymbolTable\r\n70\r\n2\r\n"
        << "0\r\nBLOCK_RECORD\r\n5\r\n1F\r\n330\r\n1\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbBlockTableRecord\r\n"
        << "2\r\n*Model_Space\r\n"
        << "0\r\nBLOCK_RECORD\r\n5\r\n1B\r\n330\r\n1\r\n100\r\nAcDbSymbolTableRecord\r\n100\r\nAcDbBlockTableRecord\r\n"
        << "2\r\n*Paper_Space\r\n"
        << "0\r\nENDTAB\r\n"
        << "0\r\nENDSEC\r\n";

    // 6. Required BLOCKS section (*Model_Space and *Paper_Space)
    ofs << "0\r\nSECTION\r\n2\r\nBLOCKS\r\n"
        << "0\r\nBLOCK\r\n5\r\n20\r\n330\r\n1F\r\n100\r\nAcDbEntity\r\n8\r\n0\r\n100\r\nAcDbBlockBegin\r\n"
        << "2\r\n*Model_Space\r\n70\r\n0\r\n10\r\n0.0\r\n20\r\n0.0\r\n30\r\n0.0\r\n3\r\n*Model_Space\r\n1\r\n\r\n"
        << "0\r\nENDBLK\r\n5\r\n21\r\n330\r\n1F\r\n100\r\nAcDbEntity\r\n8\r\n0\r\n100\r\nAcDbBlockEnd\r\n"
        << "0\r\nBLOCK\r\n5\r\n1C\r\n330\r\n1B\r\n100\r\nAcDbEntity\r\n8\r\n0\r\n100\r\nAcDbBlockBegin\r\n"
        << "2\r\n*Paper_Space\r\n70\r\n0\r\n10\r\n0.0\r\n20\r\n0.0\r\n30\r\n0.0\r\n3\r\n*Paper_Space\r\n1\r\n\r\n"
        << "0\r\nENDBLK\r\n5\r\n1D\r\n330\r\n1B\r\n100\r\nAcDbEntity\r\n8\r\n0\r\n100\r\nAcDbBlockEnd\r\n"
        << "0\r\nENDSEC\r\n";

    // 7. ENTITIES section (all entities assigned 1:1 mm coordinates in *Model_Space)
    ofs << "0\r\nSECTION\r\n2\r\nENTITIES\r\n";
    writeDxfPolyline(ofs, nextHandle, "OUTER_CONTOUR", 7, cleanOuter, minU, minV);
    for (const auto& h : cleanHoles) {
        writeDxfCircle(ofs, nextHandle, "ORIGINAL_HOLES", 3, h.center2d, h.radiusMm, minU, minV);
    }
    for (const auto& cl : cleanInnerLoops) {
        writeDxfPolyline(ofs, nextHandle, "ORIGINAL_HOLES", 3, cl, minU, minV);
    }
    for (const auto& cl : cleanCutouts) {
        writeDxfPolyline(ofs, nextHandle, cutLayer, cutColor, cl, minU, minV);
    }
    ofs << "0\r\nENDSEC\r\n";

    // 8. Required AC1015 OBJECTS section (root dictionary + default plot style)
    ofs << "0\r\nSECTION\r\n2\r\nOBJECTS\r\n"
        << "0\r\nDICTIONARY\r\n5\r\nC\r\n330\r\n0\r\n100\r\nAcDbDictionary\r\n281\r\n1\r\n"
        << "3\r\nACAD_GROUP\r\n350\r\nD\r\n"
        << "3\r\nACAD_PLOTSTYLENAME\r\n350\r\nE\r\n"
        << "0\r\nDICTIONARY\r\n5\r\nD\r\n330\r\nC\r\n100\r\nAcDbDictionary\r\n281\r\n1\r\n"
        << "0\r\nACDBDICTIONARYWDFLT\r\n5\r\nE\r\n330\r\nC\r\n100\r\nAcDbDictionary\r\n281\r\n1\r\n"
        << "3\r\nNormal\r\n350\r\nF\r\n100\r\nAcDbDictionaryWithDefault\r\n340\r\nF\r\n"
        << "0\r\nPLACEHOLDER\r\n5\r\nF\r\n330\r\nE\r\n"
        << "0\r\nENDSEC\r\n0\r\nEOF\r\n";
    ofs.flush();
    if (!ofs.good()) {
        errorOut = "I/O error writing DXF file: " + outDxfPath.string();
        return false;
    }
    return true;
}

} // namespace

bool CadExporter::writeBoardDxf(const BoardGeometryInfo& board,
                                const TopOptResult& result,
                                const std::filesystem::path& outDxfPath,
                                std::string& errorOut) {
    return writeBoardDxfImpl(board, &result, outDxfPath, errorOut);
}

bool CadExporter::writeRawBoardDxf(const BoardGeometryInfo& board,
                                   const std::filesystem::path& outDxfPath,
                                   std::string& errorOut) {
    return writeBoardDxfImpl(board, nullptr, outDxfPath, errorOut);
}

} // namespace bto
