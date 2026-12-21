#include "vc/testing/ManifoldFixtures.hpp"

#include <array>
#include <cstddef>
#include <tuple>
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

auto ToMesh(const MeshData& data) -> Mesh::Pointer
{
    auto mesh = Mesh::New();
    for (const auto& p : data.points) {
        Mesh::Vertex v{p[0], p[1], p[2]};
        v.normal = educelab::Vec<double, 3>{0., 0., 1.};
        std::ignore = mesh->insert_vertex(v);
    }
    for (const auto& f : data.faces) {
        std::ignore = mesh->insert_face(f[0], f[1], f[2]);
    }
    return mesh;
}
}  // namespace

auto vct::CleanDisk() -> Mesh::Pointer { return ToMesh(DiskData()); }

auto vct::BowtieDisk() -> Mesh::Pointer
{
    auto data = DiskData();
    // The middle one of the three faces around vertex 2
    data.faces.erase(data.faces.begin() + 3);
    return ToMesh(data);
}

auto vct::OverusedEdgeDisk() -> Mesh::Pointer
{
    auto data = DiskData();
    data.points.push_back({2, 2.5, 1});
    data.faces.push_back({12, 13, data.points.size() - 1});
    return ToMesh(data);
}

auto vct::DegenerateFaceDisk() -> Mesh::Pointer
{
    auto data = DiskData();
    data.faces.push_back({12, 12, 13});
    return ToMesh(data);
}

auto vct::TwoComponents() -> Mesh::Pointer
{
    MeshData data;
    AppendGrid(data, 1, -5);
    AppendGrid(data, GRID_QUADS, 0);
    return ToMesh(data);
}
