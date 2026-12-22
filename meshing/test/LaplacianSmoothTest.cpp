#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

#include "vc/core/shapes/Plane.hpp"
#include "vc/meshing/LaplacianSmooth.hpp"

using namespace volcart;
using namespace volcart::meshing;

namespace
{
// Plane::mesh() lies in y = 0
auto SumSquaredY(const Mesh::Pointer& mesh) -> double
{
    double sum{0};
    for (std::size_t i = 0; i < mesh->num_vertices(); ++i) {
        sum += mesh->vertex(i)[1] * mesh->vertex(i)[1];
    }
    return sum;
}
}  // namespace

TEST(LaplacianSmooth, FlattensANoisyPlane)
{
    auto mesh = shapes::Plane(10, 10).mesh();
    for (std::size_t i = 0; i < mesh->num_vertices(); ++i) {
        mesh->vertex(i)[1] = (i % 2 == 0) ? 0.5 : -0.5;
    }

    LaplacianSmooth smoother;
    smoother.setInputMesh(mesh);
    smoother.setIterations(50);
    smoother.setRelaxationFactor(0.1);
    const auto out = smoother.compute();

    ASSERT_EQ(out->num_vertices(), mesh->num_vertices());
    ASSERT_EQ(out->num_faces(), mesh->num_faces());
    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        EXPECT_EQ(out->face(f), mesh->face(f));
    }
    EXPECT_LT(SumSquaredY(out), 0.5 * SumSquaredY(mesh));

    // Normals are recomputed for every vertex
    for (std::size_t i = 0; i < out->num_vertices(); ++i) {
        ASSERT_TRUE(out->vertex(i).normal);
        const auto& n = *out->vertex(i).normal;
        EXPECT_NEAR(
            std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]), 1, 1e-9);
    }
}
