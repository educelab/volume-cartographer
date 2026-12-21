#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <vector>

#include "vc/core/shapes/Plane.hpp"
#include "vc/core/types/ITKMesh.hpp"
#include "vc/meshing/NonManifold.hpp"
#include "vc/testing/ManifoldFixtures.hpp"

using namespace volcart;
using namespace volcart::meshing;
using namespace volcart::testing;

using Ids = std::vector<std::size_t>;
using Edges = std::vector<std::array<std::size_t, 2>>;

namespace
{
void AddFace(
    const ITKMesh::Pointer& mesh,
    std::size_t id,
    const std::array<std::size_t, 3>& face)
{
    ITKCell::CellAutoPointer cell;
    cell.TakeOwnership(new ITKTriangle);
    for (int i = 0; i < 3; ++i) {
        cell->SetPointId(i, face[i]);
    }
    mesh->SetCell(id, cell);
}
}  // namespace

TEST(NonManifoldTest, CleanMeshesReportNothing)
{
    for (const auto& mesh :
         {MeshToITKMesh(CleanDisk()), MeshToITKMesh(TwoComponents()),
          shapes::Plane().itkMesh(), ITKMesh::New()}) {
        const auto report = FindNonManifold(mesh);
        EXPECT_TRUE(report.isManifold());
        EXPECT_TRUE(report.degenerateFaces.empty());
        EXPECT_TRUE(report.edges.empty());
        EXPECT_TRUE(report.vertices.empty());
    }
}

TEST(NonManifoldTest, BowtieVertex)
{
    const auto report = FindNonManifold(MeshToITKMesh(BowtieDisk()));
    EXPECT_FALSE(report.isManifold());
    EXPECT_TRUE(report.degenerateFaces.empty());
    EXPECT_TRUE(report.edges.empty());
    EXPECT_EQ(report.vertices, Ids{2});
}

TEST(NonManifoldTest, OverusedEdge)
{
    const auto report = FindNonManifold(MeshToITKMesh(OverusedEdgeDisk()));
    EXPECT_FALSE(report.isManifold());
    EXPECT_TRUE(report.degenerateFaces.empty());
    EXPECT_EQ(report.edges, (Edges{{12, 13}}));
    EXPECT_TRUE(report.vertices.empty());
}

TEST(NonManifoldTest, DegenerateFace)
{
    const auto report = FindNonManifold(MeshToITKMesh(DegenerateFaceDisk()));
    EXPECT_FALSE(report.isManifold());
    EXPECT_EQ(report.degenerateFaces, Ids{32});
    EXPECT_TRUE(report.edges.empty());
    EXPECT_TRUE(report.vertices.empty());
}

// Connectivity doesn't depend on winding
TEST(NonManifoldTest, IgnoresWinding)
{
    auto mesh = MeshToITKMesh(CleanDisk());
    AddFace(mesh, 0, {0, 1, 5});
    EXPECT_TRUE(FindNonManifold(mesh).isManifold());
}

// Two closed fans meeting at a point, away from any boundary
TEST(NonManifoldTest, InteriorBowtie)
{
    auto mesh = ITKMesh::New();
    for (std::size_t i = 0; i < 7; ++i) {
        mesh->SetPoint(i, ITKPoint());
    }
    // Two tetrahedra sharing vertex 0
    std::size_t id{0};
    for (const std::size_t i : {1, 4}) {
        AddFace(mesh, id++, {0, i, i + 1});
        AddFace(mesh, id++, {0, i + 1, i + 2});
        AddFace(mesh, id++, {0, i + 2, i});
        AddFace(mesh, id++, {i, i + 2, i + 1});
    }
    const auto report = FindNonManifold(mesh);
    EXPECT_TRUE(report.edges.empty());
    EXPECT_EQ(report.vertices, Ids{0});
}

// Both neighbors of the edge {12, 13} are fine, so it isn't overused
TEST(NonManifoldTest, MissingVertexIsDegenerate)
{
    auto mesh = MeshToITKMesh(CleanDisk());
    AddFace(mesh, 32, {12, 13, 25});
    const auto report = FindNonManifold(mesh);
    EXPECT_EQ(report.degenerateFaces, Ids{32});
    EXPECT_TRUE(report.edges.empty());
    EXPECT_TRUE(report.vertices.empty());
}
