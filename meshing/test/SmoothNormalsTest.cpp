#include <gtest/gtest.h>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Cone.hpp"
#include "vc/core/shapes/Cube.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/Sphere.hpp"
#include "vc/core/types/SimpleMesh.hpp"
#include "vc/meshing/SmoothNormals.hpp"
#include "vc/testing/ParsingHelpers.hpp"
#include "vc/testing/TestingUtils.hpp"

using namespace volcart;
using volcart::meshing::SmoothNormals;
using volcart::testing::SmallOrClose;

namespace
{
constexpr double RADIUS{2};

struct ShapeCase {
    std::string name;
    std::shared_ptr<shapes::ShapePrimitive> shape;
};

auto Shapes() -> std::vector<ShapeCase>
{
    return {
        {"Plane", std::make_shared<shapes::Plane>()},
        {"Cube", std::make_shared<shapes::Cube>()},
        {"Arch", std::make_shared<shapes::Arch>()},
        {"Sphere", std::make_shared<shapes::Sphere>()},
        {"Cone", std::make_shared<shapes::Cone>()}};
}

// Average of the vertex's own normal and those of every vertex within the
// radius, itself included. Points on the radius count, allowing for rounding.
auto BruteForceSmooth(const Mesh::Pointer& mesh, double radius)
    -> std::vector<educelab::Vec<double, 3>>
{
    std::vector<educelab::Vec<double, 3>> result;
    for (std::size_t i = 0; i < mesh->num_vertices(); ++i) {
        const auto& vi = mesh->vertex(i);
        auto sum = *vi.normal;
        double count{1};
        for (std::size_t j = 0; j < mesh->num_vertices(); ++j) {
            const auto& vj = mesh->vertex(j);
            const auto dx = vj[0] - vi[0];
            const auto dy = vj[1] - vi[1];
            const auto dz = vj[2] - vi[2];
            if (dx * dx + dy * dy + dz * dz <= radius * radius * (1 + 1e-9)) {
                sum += *vj.normal;
                ++count;
            }
        }
        result.push_back(sum / count);
    }
    return result;
}
}  // namespace

class SmoothNormalsShapes : public ::testing::TestWithParam<ShapeCase>
{
};

TEST_P(SmoothNormalsShapes, MatchesBruteForceNeighbourhoods)
{
    const auto input = GetParam().shape->mesh();
    const auto output = SmoothNormals(input, RADIUS);
    const auto expected = BruteForceSmooth(input, RADIUS);

    ASSERT_EQ(output->num_vertices(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        const auto& n = *output->vertex(i).normal;
        EXPECT_NEAR(n[0], expected[i][0], 1e-12);
        EXPECT_NEAR(n[1], expected[i][1], 1e-12);
        EXPECT_NEAR(n[2], expected[i][2], 1e-12);
    }
}

// Golden files were written with ITKPointsLocator by
// examples/src/SmoothNormalsExample.cpp
TEST_P(SmoothNormalsShapes, MatchesSavedMesh)
{
    const auto output = SmoothNormals(GetParam().shape->mesh(), RADIUS);

    std::vector<SimpleMesh::Vertex> points;
    std::vector<SimpleMesh::Cell> cells;
    volcart::testing::ParsingHelpers::ParseOBJFile(
        GetParam().name + "WithSmoothedNormals.obj", points, cells);

    ASSERT_EQ(output->num_vertices(), points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& v = output->vertex(i);
        SmallOrClose(v[0], points[i].x);
        SmallOrClose(v[1], points[i].y);
        SmallOrClose(v[2], points[i].z);
        const auto& n = *v.normal;
        SmallOrClose(n[0], points[i].nx);
        SmallOrClose(n[1], points[i].ny);
        SmallOrClose(n[2], points[i].nz);
    }

    ASSERT_EQ(output->num_faces(), cells.size());
    for (std::size_t c = 0; c < cells.size(); ++c) {
        const auto& f = output->face(c);
        EXPECT_EQ(f[0], cells[c].v1);
        EXPECT_EQ(f[1], cells[c].v2);
        EXPECT_EQ(f[2], cells[c].v3);
    }
}

INSTANTIATE_TEST_SUITE_P(
    Shapes,
    SmoothNormalsShapes,
    ::testing::ValuesIn(Shapes()),
    [](const auto& info) { return info.param.name; });

// With a zero radius, each vertex only finds itself
TEST(SmoothNormals, ZeroRadiusKeepsNormals)
{
    const auto input = shapes::Arch().mesh();
    const auto output = SmoothNormals(input, 0);

    ASSERT_EQ(output->num_vertices(), input->num_vertices());
    for (std::size_t i = 0; i < input->num_vertices(); ++i) {
        const auto& in = input->vertex(i);
        const auto& out = output->vertex(i);
        EXPECT_EQ(out[0], in[0]);
        EXPECT_EQ(out[1], in[1]);
        EXPECT_EQ(out[2], in[2]);
        SmallOrClose((*out.normal)[0], (*in.normal)[0]);
        SmallOrClose((*out.normal)[1], (*in.normal)[1]);
        SmallOrClose((*out.normal)[2], (*in.normal)[2]);
    }
    ASSERT_EQ(output->num_faces(), input->num_faces());
    for (std::size_t f = 0; f < input->num_faces(); ++f) {
        EXPECT_EQ(output->face(f), input->face(f));
    }
}
