#include <gtest/gtest.h>

#include <cmath>

#include "vc/core/shapes/Plane.hpp"
#include "vc/meshing/CalculateNormals.hpp"

using namespace volcart;
using namespace volcart::meshing;

TEST(CalculateNormals, ComputePlaneNormals)
{
    const auto inMesh = shapes::Plane().mesh();
    CalculateNormals calcNorm(inMesh);
    calcNorm.compute();
    const auto outMesh = calcNorm.getMesh();

    ASSERT_EQ(outMesh->num_vertices(), inMesh->num_vertices());
    for (std::size_t i = 0; i < outMesh->num_vertices(); ++i) {
        const auto& out = *outMesh->vertex(i).normal;
        const auto& in = *inMesh->vertex(i).normal;
        EXPECT_DOUBLE_EQ(out[0], in[0]);
        EXPECT_DOUBLE_EQ(out[1], in[1]);
        EXPECT_DOUBLE_EQ(out[2], in[2]);
    }
}

// Each face adds its unnormalized normal, so larger faces weigh more
TEST(CalculateNormals, WeightsByFaceArea)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(2., 0., 0.);
    mesh->insert_vertex(0., 2., 0.);
    mesh->insert_vertex(0., 0., 1.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_face(0, 1, 2);  // area 2, normal +z
    mesh->insert_face(0, 3, 4);  // area 0.5, normal +y

    const auto out = CalculateNormals(mesh).compute();
    const auto& n = *out->vertex(0).normal;
    const auto len = std::sqrt(17.);
    EXPECT_DOUBLE_EQ(n[0], 0.);
    EXPECT_DOUBLE_EQ(n[1], 1. / len);
    EXPECT_DOUBLE_EQ(n[2], 4. / len);

    // The input is unchanged
    EXPECT_FALSE(mesh->vertex(0).normal.has_value());
}
