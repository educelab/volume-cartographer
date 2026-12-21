#include <gtest/gtest.h>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <vtkCellArray.h>
#include <vtkNew.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>

#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Cone.hpp"
#include "vc/core/shapes/Cube.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/Sphere.hpp"
#include "vc/core/types/SimpleMesh.hpp"
#include "vc/meshing/MeshToVTK.hpp"
#include "vc/testing/ParsingHelpers.hpp"
#include "vc/testing/TestingUtils.hpp"

using namespace volcart;
using namespace volcart::meshing;
using volcart::testing::SmallOrClose;
namespace vct = volcart::testing;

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

auto TrianglePolyData() -> vtkSmartPointer<vtkPolyData>
{
    vtkNew<vtkPoints> points;
    points->InsertNextPoint(0, 0, 0);
    points->InsertNextPoint(1, 0, 0);
    points->InsertNextPoint(0, 1, 0);
    vtkNew<vtkCellArray> polys;
    polys->InsertNextCell({0, 1, 2});
    auto mesh = vtkSmartPointer<vtkPolyData>::New();
    mesh->SetPoints(points);
    mesh->SetPolys(polys);
    return mesh;
}
}  // namespace

class MeshToVTKShapes : public ::testing::TestWithParam<ShapeCase>
{
};

// Golden files were written by examples/src/ITK2VTKExample.cpp
TEST_P(MeshToVTKShapes, MatchesSavedPLY)
{
    const auto out = MeshToVTK(GetParam().shape->mesh());

    std::vector<SimpleMesh::Vertex> points;
    std::vector<SimpleMesh::Cell> cells;
    vct::ParsingHelpers::ParsePLYFile(
        "MeshToVTK_" + GetParam().name + ".ply", points, cells);

    ASSERT_EQ(out->GetNumberOfPoints(), points.size());
    auto* normals = out->GetPointData()->GetNormals();
    ASSERT_NE(normals, nullptr);
    for (vtkIdType i = 0; i < out->GetNumberOfPoints(); ++i) {
        const auto* p = out->GetPoint(i);
        SmallOrClose(p[0], points[i].x);
        SmallOrClose(p[1], points[i].y);
        SmallOrClose(p[2], points[i].z);
        const auto* n = normals->GetTuple(i);
        SmallOrClose(n[0], points[i].nx);
        SmallOrClose(n[1], points[i].ny);
        SmallOrClose(n[2], points[i].nz);
    }

    ASSERT_EQ(out->GetNumberOfCells(), cells.size());
    for (vtkIdType c = 0; c < out->GetNumberOfCells(); ++c) {
        auto* ids = out->GetCell(c)->GetPointIds();
        EXPECT_EQ(ids->GetId(0), cells[c].v1);
        EXPECT_EQ(ids->GetId(1), cells[c].v2);
        EXPECT_EQ(ids->GetId(2), cells[c].v3);
    }
}

TEST_P(MeshToVTKShapes, VTKToMeshMatchesSavedOBJ)
{
    const auto out = VTKToMesh(GetParam().shape->vtkMesh());

    std::vector<SimpleMesh::Vertex> points;
    std::vector<SimpleMesh::Cell> cells;
    vct::ParsingHelpers::ParseOBJFile(
        "VTKToMesh_" + GetParam().name + ".obj", points, cells);

    ASSERT_EQ(out->num_vertices(), points.size());
    for (std::size_t i = 0; i < out->num_vertices(); ++i) {
        const auto& v = out->vertex(i);
        SmallOrClose(v[0], points[i].x);
        SmallOrClose(v[1], points[i].y);
        SmallOrClose(v[2], points[i].z);
        ASSERT_TRUE(v.normal);
        SmallOrClose((*v.normal)[0], points[i].nx);
        SmallOrClose((*v.normal)[1], points[i].ny);
        SmallOrClose((*v.normal)[2], points[i].nz);
    }

    ASSERT_EQ(out->num_faces(), cells.size());
    for (std::size_t c = 0; c < out->num_faces(); ++c) {
        const auto& f = out->face(c);
        EXPECT_EQ(f[0], cells[c].v1);
        EXPECT_EQ(f[1], cells[c].v2);
        EXPECT_EQ(f[2], cells[c].v3);
    }
}

// Positions pass through VTK as float; normals stay double
TEST_P(MeshToVTKShapes, RoundTripKeepsFloatPositionsAndExactNormals)
{
    const auto mesh = GetParam().shape->mesh();
    const auto out = VTKToMesh(MeshToVTK(mesh));

    ASSERT_EQ(out->num_vertices(), mesh->num_vertices());
    for (std::size_t i = 0; i < mesh->num_vertices(); ++i) {
        const auto& a = mesh->vertex(i);
        const auto& b = out->vertex(i);
        EXPECT_EQ(b[0], static_cast<float>(a[0]));
        EXPECT_EQ(b[1], static_cast<float>(a[1]));
        EXPECT_EQ(b[2], static_cast<float>(a[2]));
        ASSERT_TRUE(b.normal);
        EXPECT_EQ(*b.normal, *a.normal);
    }
    ASSERT_EQ(out->num_faces(), mesh->num_faces());
    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        EXPECT_EQ(out->face(f), mesh->face(f));
    }
}

INSTANTIATE_TEST_SUITE_P(
    Shapes,
    MeshToVTKShapes,
    ::testing::ValuesIn(Shapes()),
    [](const auto& info) { return info.param.name; });

TEST(MeshToVTK, MeshWithoutNormals)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_vertex(0., 1., 0.);
    mesh->insert_face(0, 1, 2);

    const auto vtk = MeshToVTK(mesh);
    EXPECT_EQ(vtk->GetNumberOfPoints(), 3);
    EXPECT_EQ(vtk->GetNumberOfCells(), 1);
    EXPECT_EQ(vtk->GetPointData()->GetNormals(), nullptr);

    const auto out = VTKToMesh(vtk);
    ASSERT_EQ(out->num_vertices(), 3);
    EXPECT_FALSE(out->vertex(0).normal.has_value());
}

// VTK filters can turn triangles with coincident corners into lines, which
// vtkPolyData stores before the triangles
TEST(VTKToMesh, SkipsCellsThatAreNotTriangles)
{
    auto mesh = TrianglePolyData();
    vtkNew<vtkCellArray> lines;
    lines->InsertNextCell({0, 1});
    mesh->SetLines(lines);
    ASSERT_EQ(mesh->GetNumberOfCells(), 2);

    const auto out = VTKToMesh(mesh);
    EXPECT_EQ(out->num_vertices(), 3);
    ASSERT_EQ(out->num_faces(), 1);
    EXPECT_EQ(out->face(0), (Mesh::Face{0, 1, 2}));
}
