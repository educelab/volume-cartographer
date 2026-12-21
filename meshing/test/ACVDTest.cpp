#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "vc/core/shapes/Arch.hpp"
#include "vc/core/types/SimpleMesh.hpp"
#include "vc/core/util/MeshMath.hpp"
#include "vc/meshing/ACVD.hpp"
#include "vc/testing/ParsingHelpers.hpp"

using namespace volcart;
using namespace volcart::meshing;

namespace
{
constexpr std::size_t CLUSTERS{300};

auto Resample(const Mesh::Pointer& input) -> Mesh::Pointer
{
    ACVD acvd;
    acvd.setInputMesh(input);
    acvd.setNumberOfClusters(CLUSTERS);
    acvd.setMode(ACVD::Mode::Isotropic);
    return acvd.compute();
}

using Bounds = std::array<std::array<double, 2>, 3>;

auto GetBounds(const Mesh& mesh) -> Bounds
{
    Bounds b;
    for (auto& axis : b) {
        axis = {
            std::numeric_limits<double>::max(),
            std::numeric_limits<double>::lowest()};
    }
    for (std::size_t i = 0; i < mesh.num_vertices(); ++i) {
        for (std::size_t d = 0; d < 3; ++d) {
            b[d][0] = std::min(b[d][0], mesh.vertex(i)[d]);
            b[d][1] = std::max(b[d][1], mesh.vertex(i)[d]);
        }
    }
    return b;
}
}  // namespace

// Runs on every platform, including those where MatchesSavedMesh is skipped
TEST(ACVDTest, ResamplesSurface)
{
    const auto input = shapes::Arch(40, 40).mesh();
    const auto out = Resample(input);

    // One vertex per cluster, give or take any ACVD drops
    EXPECT_LE(out->num_vertices(), CLUSTERS);
    EXPECT_GE(out->num_vertices(), CLUSTERS * 9 / 10);

    // Vertices stay near the input's bounds and have unit normals. Quadric
    // optimization can move them slightly off a curved surface.
    const auto bounds = GetBounds(*input);
    double extent{0};
    for (const auto& axis : bounds) {
        extent = std::max(extent, axis[1] - axis[0]);
    }
    const auto eps = 0.02 * extent;
    for (std::size_t i = 0; i < out->num_vertices(); ++i) {
        const auto& v = out->vertex(i);
        for (std::size_t d = 0; d < 3; ++d) {
            EXPECT_GE(v[d], bounds[d][0] - eps) << "vertex " << i;
            EXPECT_LE(v[d], bounds[d][1] + eps) << "vertex " << i;
        }
        ASSERT_TRUE(v.normal) << "vertex " << i;
        const auto& n = *v.normal;
        EXPECT_NEAR(std::hypot(n[0], n[1], n[2]), 1.0, 1e-6) << "vertex " << i;
    }

    // Triangles with valid indices. Clusters at the boundary pull it inward,
    // so the area shrinks a little.
    ASSERT_GT(out->num_faces(), 0U);
    for (std::size_t f = 0; f < out->num_faces(); ++f) {
        const auto& face = out->face(f);
        ASSERT_EQ(face.size(), 3U) << "face " << f;
        for (const auto id : face) {
            EXPECT_LT(id, out->num_vertices()) << "face " << f;
        }
    }
    const auto inArea = meshmath::SurfaceArea(input);
    const auto outArea = meshmath::SurfaceArea(out);
    EXPECT_LE(outArea, inArea * 1.01);
    EXPECT_GE(outArea, inArea * 0.75);
}

// ACVD_Arch_Isotropic.obj is develop's ACVD output (on ITKMesh) for the same
// input, at full precision. ACVD computes in float, hence the tolerance.
TEST(ACVDTest, MatchesSavedMesh)
{
#ifdef _LIBCPP_VERSION
    // ACVD seeds its clusters with std::shuffle, which libc++ implements
    // differently from libstdc++, so the saved mesh only matches the latter
    GTEST_SKIP() << "ACVD's output differs with libc++";
#endif
    const auto out = Resample(shapes::Arch(40, 40).mesh());

    std::vector<SimpleMesh::Vertex> points;
    std::vector<SimpleMesh::Cell> cells;
    volcart::testing::ParsingHelpers::ParseOBJFile(
        "ACVD_Arch_Isotropic.obj", points, cells);

    constexpr double eps{1e-5};
    ASSERT_EQ(out->num_vertices(), points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& v = out->vertex(i);
        EXPECT_NEAR(v[0], points[i].x, eps) << "vertex " << i;
        EXPECT_NEAR(v[1], points[i].y, eps) << "vertex " << i;
        EXPECT_NEAR(v[2], points[i].z, eps) << "vertex " << i;
        ASSERT_TRUE(v.normal) << "vertex " << i;
        EXPECT_NEAR((*v.normal)[0], points[i].nx, eps) << "vertex " << i;
        EXPECT_NEAR((*v.normal)[1], points[i].ny, eps) << "vertex " << i;
        EXPECT_NEAR((*v.normal)[2], points[i].nz, eps) << "vertex " << i;
    }

    ASSERT_EQ(out->num_faces(), cells.size());
    for (std::size_t f = 0; f < cells.size(); ++f) {
        const auto& face = out->face(f);
        ASSERT_EQ(face.size(), 3U) << "face " << f;
        EXPECT_EQ(face[0], cells[f].v1) << "face " << f;
        EXPECT_EQ(face[1], cells[f].v2) << "face " << f;
        EXPECT_EQ(face[2], cells[f].v3) << "face " << f;
    }
}

TEST(ACVDTest, DoesNotModifyInput)
{
    const auto input = shapes::Arch(40, 40).mesh();
    const Mesh copy(*input);
    Resample(input);

    ASSERT_EQ(input->num_vertices(), copy.num_vertices());
    for (std::size_t i = 0; i < copy.num_vertices(); ++i) {
        for (std::size_t d = 0; d < 3; ++d) {
            EXPECT_EQ(input->vertex(i)[d], copy.vertex(i)[d]);
        }
    }
    ASSERT_EQ(input->num_faces(), copy.num_faces());
    for (std::size_t f = 0; f < copy.num_faces(); ++f) {
        EXPECT_EQ(input->face(f), copy.face(f));
    }
}
