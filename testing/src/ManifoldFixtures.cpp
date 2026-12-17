#include "vc/testing/ManifoldFixtures.hpp"

#include <array>
#include <cstddef>
#include <vector>

using namespace volcart;
namespace vct = volcart::testing;

namespace
{
constexpr std::size_t GRID_QUADS{4};

using Face = std::array<std::size_t, 3>;

struct MeshData {
    std::vector<std::array<double, 3>> points;
    std::vector<Face> faces;
};

void AppendGrid(MeshData& data, std::size_t quads, double xOffset)
{
    const auto first = data.points.size();
    const auto cols = quads + 1;
    for (std::size_t i = 0; i < cols; ++i) {
        for (std::size_t j = 0; j < cols; ++j) {
            data.points.push_back(
                {xOffset + static_cast<double>(i), static_cast<double>(j), 0});
        }
    }
    for (std::size_t i = 0; i < quads; ++i) {
        for (std::size_t j = 0; j < quads; ++j) {
            const auto a = first + i * cols + j;
            const auto c = a + cols;
            data.faces.push_back({a, c, a + 1});
            data.faces.push_back({a + 1, c, c + 1});
        }
    }
}

auto DiskData() -> MeshData
{
    MeshData data;
    AppendGrid(data, GRID_QUADS, 0);
    return data;
}

auto ToITK(const MeshData& data) -> ITKMesh::Pointer
{
    auto mesh = ITKMesh::New();
    ITKPixel normal;
    normal[0] = 0;
    normal[1] = 0;
    normal[2] = 1;
    for (std::size_t i = 0; i < data.points.size(); ++i) {
        mesh->SetPoint(i, data.points[i].data());
        mesh->SetPointData(i, normal);
    }
    for (std::size_t i = 0; i < data.faces.size(); ++i) {
        ITKCell::CellAutoPointer cell;
        cell.TakeOwnership(new ITKTriangle);
        for (int j = 0; j < 3; ++j) {
            cell->SetPointId(j, data.faces[i][j]);
        }
        mesh->SetCell(i, cell);
    }
    return mesh;
}
}  // namespace

auto vct::CleanDisk() -> ITKMesh::Pointer { return ToITK(DiskData()); }

auto vct::BowtieDisk() -> ITKMesh::Pointer
{
    auto data = DiskData();
    // The middle one of the three faces around vertex 2
    data.faces.erase(data.faces.begin() + 3);
    return ToITK(data);
}

auto vct::OverusedEdgeDisk() -> ITKMesh::Pointer
{
    auto data = DiskData();
    data.points.push_back({2, 2.5, 1});
    data.faces.push_back({12, 13, data.points.size() - 1});
    return ToITK(data);
}

auto vct::DegenerateFaceDisk() -> ITKMesh::Pointer
{
    auto data = DiskData();
    data.faces.push_back({12, 12, 13});
    return ToITK(data);
}

auto vct::TwoComponents() -> ITKMesh::Pointer
{
    MeshData data;
    AppendGrid(data, 1, -5);
    AppendGrid(data, GRID_QUADS, 0);
    return ToITK(data);
}
