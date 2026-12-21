#include "vc/texturing/FlatteningAlgorithm.hpp"

#include <vector>

#include "vc/core/util/FloatComparison.hpp"
#include "vc/core/util/MeshMath.hpp"

using namespace volcart;
using namespace volcart::texturing;

namespace mm = volcart::meshmath;

auto FlatteningAlgorithm::getUVMap() -> UVMap::Pointer
{
    // Get bounds
    auto bb = ITKMesh::BoundingBoxType::New();
    bb->SetPoints(output_->GetPoints());
    bb->ComputeBoundingBox();

    auto uMin = bb->GetBounds()[0];
    auto uMax = bb->GetBounds()[1];
    auto vMin = bb->GetBounds()[4];
    auto vMax = bb->GetBounds()[5];

    // Set the UV map ratio and get linear scale factor
    auto scale = sqrt(
        mm::SurfaceArea(ITKMeshToMesh(mesh_)) /
        mm::SurfaceArea(ITKMeshToMesh(output_)));
    auto aspectWidth = std::abs(uMax - uMin);
    auto aspectHeight = std::abs(vMax - vMin);

    // Calculate uv coordinates
    std::vector<cv::Vec2d> uvs;
    uvs.reserve(output_->GetNumberOfPoints());
    for (auto it = output_->GetPoints()->Begin();
         it != output_->GetPoints()->End(); ++it) {
        uvs.emplace_back(
            (it->Value()[0] - uMin) / (uMax - uMin),
            (it->Value()[2] - vMin) / (vMax - vMin));
    }

    auto uvMap = UVMap::New(UVMap::FromVertexUVs(uvs, *ITKMeshToMesh(output_)));
    uvMap->ratio(aspectWidth * scale, aspectHeight * scale);
    return uvMap;
}
