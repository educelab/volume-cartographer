#include <gtest/gtest.h>

#include <algorithm>

#include "vc/core/shapes/Cube.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/meshing/OrientNormals.hpp"

using namespace volcart;
using namespace volcart::shapes;
using namespace volcart::meshing;

namespace
{
void ExpectNormals(
    const Mesh::Pointer& result, const Mesh::Pointer& expected, double sign)
{
    ASSERT_EQ(result->num_vertices(), expected->num_vertices());
    for (std::size_t i = 0; i < result->num_vertices(); ++i) {
        const auto& r = *result->vertex(i).normal;
        const auto& e = *expected->vertex(i).normal;
        EXPECT_DOUBLE_EQ(r[0], sign * e[0]);
        EXPECT_DOUBLE_EQ(r[1], sign * e[1]);
        EXPECT_DOUBLE_EQ(r[2], sign * e[2]);
    }
}

void ExpectNormalEq(const Mesh::Pointer& result, const Mesh::Pointer& expected)
{
    ExpectNormals(result, expected, 1);
}

void ExpectNormalInverse(
    const Mesh::Pointer& result, const Mesh::Pointer& expected)
{
    ExpectNormals(result, expected, -1);
}
}  // namespace

TEST(OrientNormals, Centroid)
{
    auto input = Cube().mesh();

    OrientNormals orient;
    orient.setReferenceMode(OrientNormals::ReferenceMode::Centroid);
    orient.setMesh(input);
    auto output = orient.compute();

    // Check the output has changed
    ExpectNormalInverse(output, input);
    // Check that the input hasn't changed
    ExpectNormalEq(input, Cube().mesh());
}

TEST(OrientNormals, FlippingReversesFaceWinding)
{
    auto input = Cube().mesh();

    OrientNormals orient;
    orient.setReferenceMode(OrientNormals::ReferenceMode::Centroid);
    orient.setMesh(input);
    auto output = orient.compute();

    ASSERT_EQ(output->num_faces(), input->num_faces());
    for (std::size_t f = 0; f < input->num_faces(); ++f) {
        auto expected = input->face(f);
        std::reverse(expected.begin(), expected.end());
        EXPECT_EQ(output->face(f), expected);
    }
}

TEST(OrientNormals, ManualPositive)
{
    auto input = Plane().mesh();

    OrientNormals orient;
    orient.setReferencePoint({0, 1, 0});
    orient.setMesh(input);
    auto output = orient.compute();

    // Check the output hasn't changed
    ExpectNormalEq(output, input);
    EXPECT_EQ(output->face(0), input->face(0));
    // Check that the input hasn't changed
    ExpectNormalEq(input, Plane().mesh());
}

TEST(OrientNormals, ManualNegative)
{
    auto input = Plane().mesh();

    OrientNormals orient;
    orient.setReferencePoint({0, -1, 0});
    orient.setMesh(input);
    auto output = orient.compute();

    // Check the output has changed
    ExpectNormalInverse(output, input);
    // Check that the input hasn't changed
    ExpectNormalEq(input, Plane().mesh());
}
