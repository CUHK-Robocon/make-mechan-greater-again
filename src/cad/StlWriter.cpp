#include "cad/CadExporter.hpp"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <vector>

namespace bto {

bool CadExporter::writeShapeStl(const TopoDS_Shape& shape,
                                const std::filesystem::path& outPath,
                                const StlExportOptions& stlOpts,
                                uint64_t* triangleCountOut,
                                std::string* errorOut) {
    if (shape.IsNull()) {
        if (errorOut) *errorOut = "Input 3D shape is null.";
        return false;
    }

    constexpr double kPi = 3.14159265358979323846;
    double devMm = 0.025;
    double angDeg = 10.0;
    if (stlOpts.preset == StlResolutionPreset::Coarse) {
        devMm = 0.15;
        angDeg = 30.0;
    } else if (stlOpts.preset == StlResolutionPreset::Fine) {
        devMm = 0.025;
        angDeg = 10.0;
    } else {
        devMm = std::clamp(stlOpts.deviationMm, 0.001, 2.0);
        angDeg = std::clamp(stlOpts.angleDeg, 0.5, 45.0);
    }

    double unitScale = 1.0;
    switch (stlOpts.unit) {
        case StlUnit::Millimeters: unitScale = 1.0; break;
        case StlUnit::Centimeters: unitScale = 0.1; break;
        case StlUnit::Meters:      unitScale = 0.001; break;
        case StlUnit::Inches:      unitScale = 1.0 / 25.4; break;
    }

    try {
        // Clear any existing coarser triangulation so Deviation/Angle tolerances apply accurately
        BRepTools::Clean(shape);
        BRepMesh_IncrementalMesh mesher(shape, devMm, Standard_False, angDeg * (kPi / 180.0), Standard_True);
        mesher.Perform();

        struct TriRec {
            double v[3][3];
        };
        std::vector<TriRec> tris;
        double minX = std::numeric_limits<double>::max();
        double minY = std::numeric_limits<double>::max();
        double minZ = std::numeric_limits<double>::max();

        for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
            TopoDS_Face face = TopoDS::Face(exp.Current());
            TopLoc_Location loc;
            Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
            if (tri.IsNull()) continue;

            gp_Trsf trsf = loc.Transformation();
            bool reversed = (face.Orientation() == TopAbs_REVERSED);
            int nbTris = tri->NbTriangles();
            for (int t = 1; t <= nbTris; ++t) {
                int n1 = 0, n2 = 0, n3 = 0;
                tri->Triangle(t).Get(n1, n2, n3);
                if (reversed) std::swap(n2, n3);

                gp_Pnt p1 = tri->Node(n1); p1.Transform(trsf);
                gp_Pnt p2 = tri->Node(n2); p2.Transform(trsf);
                gp_Pnt p3 = tri->Node(n3); p3.Transform(trsf);

                TriRec r{};
                r.v[0][0] = p1.X(); r.v[0][1] = p1.Y(); r.v[0][2] = p1.Z();
                r.v[1][0] = p2.X(); r.v[1][1] = p2.Y(); r.v[1][2] = p2.Z();
                r.v[2][0] = p3.X(); r.v[2][1] = p3.Y(); r.v[2][2] = p3.Z();

                double ux = r.v[1][0] - r.v[0][0], uy = r.v[1][1] - r.v[0][1], uz = r.v[1][2] - r.v[0][2];
                double vx = r.v[2][0] - r.v[0][0], vy = r.v[2][1] - r.v[0][1], vz = r.v[2][2] - r.v[0][2];
                double nx = uy * vz - uz * vy;
                double ny = uz * vx - ux * vz;
                double nz = ux * vy - uy * vx;
                if (nx * nx + ny * ny + nz * nz < 1e-18) continue;

                for (int k = 0; k < 3; ++k) {
                    minX = std::min(minX, r.v[k][0]);
                    minY = std::min(minY, r.v[k][1]);
                    minZ = std::min(minZ, r.v[k][2]);
                }
                tris.push_back(r);
            }
        }

        if (tris.empty()) {
            if (errorOut) *errorOut = "No triangles produced while meshing STL.";
            return false;
        }

        double shiftX = stlOpts.keepOriginalCoordinates ? 0.0 : minX;
        double shiftY = stlOpts.keepOriginalCoordinates ? 0.0 : minY;
        double shiftZ = stlOpts.keepOriginalCoordinates ? 0.0 : minZ;

        std::error_code ec;
        std::filesystem::create_directories(outPath.parent_path(), ec);

        if (stlOpts.binaryFormat) {
            std::ofstream ofs(outPath, std::ios::binary | std::ios::trunc);
            if (!ofs) {
                if (errorOut) *errorOut = "Failed to open binary STL for writing.";
                return false;
            }
            char hdr[80]{};
            std::snprintf(hdr, sizeof(hdr), "MechKit v%s Binary STL (Dev=%.4fmm Ang=%.1fdeg)",
                          MECHKIT_VERSION_STR, devMm, angDeg);
            ofs.write(hdr, 80);

            uint32_t triCount = static_cast<uint32_t>(std::min<size_t>(tris.size(), std::numeric_limits<uint32_t>::max()));
            ofs.write(reinterpret_cast<const char*>(&triCount), sizeof(uint32_t));

            const uint16_t attr = 0;
            for (size_t i = 0; i < triCount; ++i) {
                const auto& r = tris[i];
                double ux = r.v[1][0] - r.v[0][0], uy = r.v[1][1] - r.v[0][1], uz = r.v[1][2] - r.v[0][2];
                double vx = r.v[2][0] - r.v[0][0], vy = r.v[2][1] - r.v[0][1], vz = r.v[2][2] - r.v[0][2];
                double nx = uy * vz - uz * vy;
                double ny = uz * vx - ux * vz;
                double nz = ux * vy - uy * vx;
                double mag = std::sqrt(nx * nx + ny * ny + nz * nz);
                float nrm[3] = {
                    static_cast<float>(nx / mag),
                    static_cast<float>(ny / mag),
                    static_cast<float>(nz / mag)
                };
                ofs.write(reinterpret_cast<const char*>(nrm), 12);
                for (int k = 0; k < 3; ++k) {
                    float pt[3] = {
                        static_cast<float>((r.v[k][0] - shiftX) * unitScale),
                        static_cast<float>((r.v[k][1] - shiftY) * unitScale),
                        static_cast<float>((r.v[k][2] - shiftZ) * unitScale)
                    };
                    ofs.write(reinterpret_cast<const char*>(pt), 12);
                }
                ofs.write(reinterpret_cast<const char*>(&attr), sizeof(uint16_t));
            }
            if (!ofs.good()) {
                if (errorOut) *errorOut = "I/O error while writing binary STL.";
                return false;
            }
        } else {
            std::ofstream ofs(outPath, std::ios::binary | std::ios::trunc);
            if (!ofs) {
                if (errorOut) *errorOut = "Failed to open ASCII STL for writing.";
                return false;
            }
            ofs << std::scientific << std::setprecision(6);
            ofs << "solid mechkit_optimized\n";
            for (const auto& r : tris) {
                double ux = r.v[1][0] - r.v[0][0], uy = r.v[1][1] - r.v[0][1], uz = r.v[1][2] - r.v[0][2];
                double vx = r.v[2][0] - r.v[0][0], vy = r.v[2][1] - r.v[0][1], vz = r.v[2][2] - r.v[0][2];
                double nx = uy * vz - uz * vy;
                double ny = uz * vx - ux * vz;
                double nz = ux * vy - uy * vx;
                double mag = std::sqrt(nx * nx + ny * ny + nz * nz);
                ofs << "  facet normal " << (nx / mag) << " " << (ny / mag) << " " << (nz / mag) << "\n"
                    << "    outer loop\n";
                for (int k = 0; k < 3; ++k) {
                    ofs << "      vertex "
                        << ((r.v[k][0] - shiftX) * unitScale) << " "
                        << ((r.v[k][1] - shiftY) * unitScale) << " "
                        << ((r.v[k][2] - shiftZ) * unitScale) << "\n";
                }
                ofs << "    endloop\n  endfacet\n";
            }
            ofs << "endsolid mechkit_optimized\n";
            if (!ofs.good()) {
                if (errorOut) *errorOut = "I/O error while writing ASCII STL.";
                return false;
            }
        }

        if (triangleCountOut) *triangleCountOut = static_cast<uint64_t>(tris.size());
        return true;
    } catch (const std::exception& e) {
        if (errorOut) *errorOut = std::string("Exception writing STL: ") + e.what();
        return false;
    } catch (...) {
        if (errorOut) *errorOut = "Unknown OpenCASCADE exception writing STL.";
        return false;
    }
}

} // namespace bto
