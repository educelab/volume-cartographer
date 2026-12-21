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
#include "vc/meshing/ScaleMesh.hpp"
#include "vc/testing/ParsingHelpers.hpp"
#include "vc/testing/TestingUtils.hpp"

using namespace volcart;
using volcart::meshing::ScaleMesh;
using volcart::testing::SmallOrClose;

namespace
{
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
}  // namespace

class ScaleMeshShapes : public ::testing::TestWithParam<ShapeCase>
{
};

// Positive, zero and negative factors
TEST_P(ScaleMeshShapes, ScalesEveryVertex)
{
    const auto input = GetParam().shape->mesh();
    for (double factor = 3; factor > -1.5; factor -= 0.5) {
        const auto output = ScaleMesh(input, factor);
        ASSERT_EQ(output->num_vertices(), input->num_vertices());
        ASSERT_EQ(output->num_faces(), input->num_faces());
        for (std::size_t i = 0; i < input->num_vertices(); ++i) {
            const auto& in = input->vertex(i);
            const auto& out = output->vertex(i);
            EXPECT_DOUBLE_EQ(out[0], in[0] * factor);
            EXPECT_DOUBLE_EQ(out[1], in[1] * factor);
            EXPECT_DOUBLE_EQ(out[2], in[2] * factor);
            EXPECT_EQ(out.normal, in.normal);
        }
    }
}

TEST_P(ScaleMeshShapes, InputIsUnchanged)
{
    const auto input = GetParam().shape->mesh();
    std::ignore = ScaleMesh(input, 25);

    const auto fresh = GetParam().shape->mesh();
    ASSERT_EQ(input->num_vertices(), fresh->num_vertices());
    for (std::size_t i = 0; i < input->num_vertices(); ++i) {
        EXPECT_EQ(input->vertex(i), fresh->vertex(i));
    }
    ASSERT_EQ(input->num_faces(), fresh->num_faces());
    for (std::size_t f = 0; f < input->num_faces(); ++f) {
        EXPECT_EQ(input->face(f), fresh->face(f));
    }
}

// Golden files were written by examples/src/ScaleMeshExample.cpp
TEST_P(ScaleMeshShapes, MatchesSavedMesh)
{
    const auto output = ScaleMesh(GetParam().shape->mesh(), 3);

    std::vector<SimpleMesh::Vertex> points;
    std::vector<SimpleMesh::Cell> cells;
    volcart::testing::ParsingHelpers::ParseOBJFile(
        "Scaled" + GetParam().name + "Mesh.obj", points, cells);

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
    ScaleMeshShapes,
    ::testing::ValuesIn(Shapes()),
    [](const auto& info) { return info.param.name; });
