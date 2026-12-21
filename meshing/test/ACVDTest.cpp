#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "vc/core/shapes/Arch.hpp"
#include "vc/core/types/SimpleMesh.hpp"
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
}  // namespace

// ACVD_Arch_Isotropic.obj is develop's ACVD output (on ITKMesh) for the same
// input, at full precision. ACVD computes in float, hence the tolerance.
TEST(ACVDTest, MatchesSavedMesh)
{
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
