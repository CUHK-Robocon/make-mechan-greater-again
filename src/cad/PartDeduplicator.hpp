#pragma once

#include "core/BoardSimilarity.hpp"
#include "core/Types.hpp"
#include <TopoDS_Shape.hxx>
#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace bto::cad_detail {

struct Shape3DSignature {
    bool valid = false;
    std::array<double, 3> principalMoments{0.0, 0.0, 0.0}; // sorted descending I1 >= I2 >= I3
    double totalArea = 0.0;
    std::array<double, 6> typeAreas{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // Plane, Cyl, Cone, Torus, Sphere, Other
    std::vector<double> uniqueCylRadii;
    bool isChiral = false;
    int chiralitySign = 0;
};

std::string stripSwInstanceSuffix(std::string s);
std::string stripTrailingIndexSuffix(std::string s);
std::string deriveGroupRawName(const std::vector<size_t>& memberBodyIdx,
                               const std::vector<BodyRecord>& bodies);

Shape3DSignature computeShape3DSignature(const TopoDS_Shape& shape);

bool areShapes3DGeometricallySame(const BodyRecord& a,
                                  const Shape3DSignature& sigA,
                                  const BodyRecord& b,
                                  const Shape3DSignature& sigB);

bool areOptResultsEquivalent(const BoardGeometryInfo& boardA,
                             const TopOptResult& resA,
                             const TopOptResult& resB,
                             const BoardTransform2D& xform);

} // namespace bto::cad_detail
