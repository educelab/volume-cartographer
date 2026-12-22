#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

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

// Faces are weighted by their angle at the vertex, whatever their area
TEST(CalculateNormals, WeightsByFaceAngle)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(2., 0., 0.);
    mesh->insert_vertex(0., 2., 0.);
    mesh->insert_vertex(1., 0., 1.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_face(0, 1, 2);  // 90 degrees at vertex 0, normal +z
    mesh->insert_face(0, 3, 4);  // 45 degrees at vertex 0, normal +y

    const auto out = CalculateNormals(mesh).compute();
    const auto& n = *out->vertex(0).normal;
    const auto len = std::sqrt(5.);
    EXPECT_DOUBLE_EQ(n[0], 0.);
    EXPECT_DOUBLE_EQ(n[1], 1. / len);
    EXPECT_DOUBLE_EQ(n[2], 2. / len);

    // The input is unchanged
    EXPECT_FALSE(mesh->vertex(0).normal.has_value());
}

// Splitting a face through a vertex doesn't change the normal there
TEST(CalculateNormals, DoesNotDependOnTriangulation)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_vertex(0., 1., 0.);
    mesh->insert_vertex(0., 0., 1.);
    mesh->insert_face(0, 1, 2);
    mesh->insert_face(0, 2, 3);
    mesh->insert_face(0, 3, 1);
    const auto whole = CalculateNormals(mesh).compute();

    auto split = Mesh::New();
    split->insert_vertex(0., 0., 0.);
    split->insert_vertex(1., 0., 0.);
    split->insert_vertex(0., 1., 0.);
    split->insert_vertex(0., 0., 1.);
    split->insert_vertex(0.9, 0.1, 0.);
    split->insert_face(0, 1, 4);
    split->insert_face(0, 4, 2);
    split->insert_face(0, 2, 3);
    split->insert_face(0, 3, 1);
    const auto out = CalculateNormals(split).compute();

    for (std::size_t i = 0; i < 3; ++i) {
        EXPECT_NEAR(
            (*out->vertex(0).normal)[i], (*whole->vertex(0).normal)[i], 1e-15);
    }
}

// Faces with no area are ignored, even if rounding gives them a tiny one
TEST(CalculateNormals, IgnoresCollinearFaces)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0.1, 0.1, 0.);
    mesh->insert_vertex(1.1, 0.1, 0.);
    mesh->insert_vertex(0.1, 1.1, 0.);
    mesh->insert_vertex(0.1 - 0.1, 0.1 - 0.3, 0.1);
    mesh->insert_vertex(0.1 + 0.2, 0.1 + 0.6, -0.2);
    mesh->insert_face(0, 1, 2);  // normal +z
    mesh->insert_face(0, 3, 4);  // vertex 0 is between the other two
    mesh->insert_face(0, 0, 1);  // repeated vertex

    const auto out = CalculateNormals(mesh).compute();
    const auto& n = *out->vertex(0).normal;
    EXPECT_DOUBLE_EQ(n[0], 0.);
    EXPECT_DOUBLE_EQ(n[1], 0.);
    EXPECT_DOUBLE_EQ(n[2], 1.);
}

// A vertex with no area around it has no direction, so its normal is zero
TEST(CalculateNormals, NoAreaGivesZeroNormal)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_vertex(2., 0., 0.);
    mesh->insert_vertex(0., 0., 5.);
    mesh->insert_face(0, 1, 2);  // collinear; vertex 3 is in no face

    const auto out = CalculateNormals(mesh).compute();
    for (std::size_t i = 0; i < out->num_vertices(); ++i) {
        ASSERT_TRUE(out->vertex(i).normal.has_value());
        for (const auto n : *out->vertex(i).normal) {
            EXPECT_EQ(n, 0.);
        }
    }
}

TEST(CalculateNormals, TinyFacesHaveUnitNormals)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(1e-9, 0., 0.);
    mesh->insert_vertex(0., 1e-9, 0.);
    mesh->insert_face(0, 1, 2);

    const auto out = CalculateNormals(mesh).compute();
    EXPECT_DOUBLE_EQ((*out->vertex(0).normal)[2], 1.);
}
