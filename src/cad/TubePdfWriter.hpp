#pragma once

#include "core/Types.hpp"
#include <TopoDS_Shape.hxx>
#include <filesystem>
#include <string>

namespace bto {

struct TubePdfOptions {
    std::string partTitle;
    int quantity = 1;
};

class TubePdfWriter {
public:
    static bool writeTubePdf(const TopoDS_Shape& shape,
                             const BodyRecord& record,
                             const std::filesystem::path& outPdfPath,
                             const TubePdfOptions& opts,
                             std::string& errorOut);
};

} // namespace bto
