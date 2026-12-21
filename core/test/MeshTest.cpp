#include <gtest/gtest.h>

#include <type_traits>

#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/types/ITKMesh.hpp"
#include "vc/core/types/Mesh.hpp"

using namespace volcart;

namespace
{
void ExpectSameMesh(const ITKMesh::Pointer& a, const ITKMesh::Pointer& b)
{
    ASSERT_EQ(a->GetNumberOfPoints(), b->GetNumberOfPoints());
    ASSERT_EQ(a->GetNumberOfCells(), b->GetNumberOfCells());

    for (auto it = a->GetPoints()->Begin(); it != a->GetPoints()->End(); ++it) {
        const auto id = it.Index();
        EXPECT_EQ(it.Value(), b->GetPoint(id));

        ITKPixel na;
        ITKPixel nb;
        const auto hasA = a->GetPointData(id, &na);
        const auto hasB = b->GetPointData(id, &nb);
        ASSERT_EQ(hasA, hasB);
        if (hasA) {
            EXPECT_EQ(na, nb);
        }
    }

    for (auto it = a->GetCells()->Begin(); it != a->GetCells()->End(); ++it) {
        ITKCell::CellAutoPointer cell;
        ASSERT_TRUE(b->GetCell(it.Index(), cell));
        ASSERT_EQ(it.Value()->GetNumberOfPoints(), cell->GetNumberOfPoints());
        auto ida = it.Value()->PointIdsBegin();
        auto idb = cell->PointIdsBegin();
        for (; ida != it.Value()->PointIdsEnd(); ++ida, ++idb) {
            EXPECT_EQ(*ida, *idb);
        }
    }
}
}  // namespace

TEST(Mesh, IsDoublePrecisionWithNormals)
{
    using Vertex = Mesh::Vertex;
    static_assert(std::is_same_v<decltype(Vertex{}[0]), double&>);
    static_assert(educelab::traits::has_normal<Vertex>::value);
    SUCCEED();
}

TEST(Mesh, ConvertFromITKMesh)
{
    auto itk = shapes::Plane(3, 2).itkMesh();
    auto mesh = ITKMeshToMesh(itk);

    ASSERT_EQ(mesh->num_vertices(), itk->GetNumberOfPoints());
    ASSERT_EQ(mesh->num_faces(), itk->GetNumberOfCells());

    for (std::size_t i = 0; i < mesh->num_vertices(); ++i) {
        const auto& v = mesh->vertex(i);
        const auto p = itk->GetPoint(i);
        EXPECT_EQ(v[0], p[0]);
        EXPECT_EQ(v[1], p[1]);
        EXPECT_EQ(v[2], p[2]);

        ITKPixel n;
        ASSERT_TRUE(itk->GetPointData(i, &n));
        ASSERT_TRUE(v.normal.has_value());
        EXPECT_EQ((*v.normal)[0], n[0]);
        EXPECT_EQ((*v.normal)[1], n[1]);
        EXPECT_EQ((*v.normal)[2], n[2]);
    }

    ITKCell::CellAutoPointer cell;
    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        ASSERT_TRUE(itk->GetCell(f, cell));
        const auto& face = mesh->face(f);
        ASSERT_EQ(face.size(), 3);
        for (std::size_t c = 0; c < 3; ++c) {
            EXPECT_EQ(face[c], cell->GetPointIds()[c]);
        }
    }
}

TEST(Mesh, ITKRoundTripKeepsVerticesFacesWindingAndNormals)
{
    auto original = shapes::Arch(10, 10).itkMesh();
    auto restored = MeshToITKMesh(ITKMeshToMesh(original));
    ExpectSameMesh(original, restored);
}

TEST(Mesh, ITKRoundTripWithoutNormals)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_vertex(0., 1., 0.);
    mesh->insert_vertex(1., 1., 0.);
    mesh->insert_face(0, 2, 1);
    mesh->insert_face(1, 2, 3);

    auto itk = MeshToITKMesh(mesh);
    ITKPixel n;
    EXPECT_FALSE(itk->GetPointData(0, &n));

    auto restored = ITKMeshToMesh(itk);
    ASSERT_EQ(restored->num_vertices(), 4);
    ASSERT_EQ(restored->num_faces(), 2);
    for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_EQ(restored->vertex(i), mesh->vertex(i));
        EXPECT_FALSE(restored->vertex(i).normal.has_value());
    }
    EXPECT_EQ(restored->face(0), (Mesh::Face{0, 2, 1}));
    EXPECT_EQ(restored->face(1), (Mesh::Face{1, 2, 3}));
}

TEST(Mesh, ConvertingNonTriangleFaceThrows)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_vertex(1., 1., 0.);
    mesh->insert_vertex(0., 1., 0.);
    mesh->insert_face(0, 1, 2, 3);
    EXPECT_THROW(MeshToITKMesh(mesh), std::invalid_argument);
}
