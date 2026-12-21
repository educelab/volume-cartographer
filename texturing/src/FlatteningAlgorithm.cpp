#include "vc/texturing/FlatteningAlgorithm.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "vc/core/util/MeshMath.hpp"

using namespace volcart;
using namespace volcart::texturing;

namespace mm = volcart::meshmath;

auto FlatteningAlgorithm::getUVMap() -> UVMap::Pointer
{
    // Get bounds
    auto uMin = std::numeric_limits<double>::max();
    auto uMax = std::numeric_limits<double>::lowest();
    auto vMin = uMin;
    auto vMax = uMax;
    for (std::size_t i = 0; i < output_->num_vertices(); ++i) {
        const auto& v = output_->vertex(i);
        uMin = std::min(uMin, v[0]);
        uMax = std::max(uMax, v[0]);
        vMin = std::min(vMin, v[2]);
        vMax = std::max(vMax, v[2]);
    }

    // Set the UV map ratio and get linear scale factor
    auto scale = std::sqrt(mm::SurfaceArea(mesh_) / mm::SurfaceArea(output_));
    auto aspectWidth = std::abs(uMax - uMin);
    auto aspectHeight = std::abs(vMax - vMin);

    // Calculate uv coordinates
    std::vector<cv::Vec2d> uvs;
    uvs.reserve(output_->num_vertices());
    for (std::size_t i = 0; i < output_->num_vertices(); ++i) {
        const auto& v = output_->vertex(i);
        uvs.emplace_back(
            (v[0] - uMin) / (uMax - uMin), (v[2] - vMin) / (vMax - vMin));
    }

    auto uvMap = UVMap::New(UVMap::FromVertexUVs(uvs, *output_));
    uvMap->ratio(aspectWidth * scale, aspectHeight * scale);
    return uvMap;
}
