#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <tuple>
#include <vector>

#include "vc/core/shapes/Plane.hpp"
#include "vc/core/types/Mesh.hpp"
#include "vc/meshing/NonManifold.hpp"
#include "vc/testing/ManifoldFixtures.hpp"

using namespace volcart;
using namespace volcart::meshing;
using namespace volcart::testing;

using Ids = std::vector<std::size_t>;
using Edges = std::vector<std::array<std::size_t, 2>>;

TEST(NonManifoldTest, CleanMeshesReportNothing)
{
    for (const auto& mesh :
         {CleanDisk(), TwoComponents(), shapes::Plane().mesh(), Mesh::New()}) {
        const auto report = FindNonManifold(mesh);
        EXPECT_TRUE(report.isManifold());
        EXPECT_TRUE(report.degenerateFaces.empty());
        EXPECT_TRUE(report.edges.empty());
        EXPECT_TRUE(report.vertices.empty());
    }
}

TEST(NonManifoldTest, BowtieVertex)
{
    const auto report = FindNonManifold(BowtieDisk());
    EXPECT_FALSE(report.isManifold());
    EXPECT_TRUE(report.degenerateFaces.empty());
    EXPECT_TRUE(report.edges.empty());
    EXPECT_EQ(report.vertices, Ids{2});
}

TEST(NonManifoldTest, OverusedEdge)
{
    const auto report = FindNonManifold(OverusedEdgeDisk());
    EXPECT_FALSE(report.isManifold());
    EXPECT_TRUE(report.degenerateFaces.empty());
    EXPECT_EQ(report.edges, (Edges{{12, 13}}));
    EXPECT_TRUE(report.vertices.empty());
}

TEST(NonManifoldTest, DegenerateFace)
{
    const auto report = FindNonManifold(DegenerateFaceDisk());
    EXPECT_FALSE(report.isManifold());
    EXPECT_EQ(report.degenerateFaces, Ids{32});
    EXPECT_TRUE(report.edges.empty());
    EXPECT_TRUE(report.vertices.empty());
}

// Connectivity doesn't depend on winding
TEST(NonManifoldTest, IgnoresWinding)
{
    auto mesh = CleanDisk();
    mesh->face(0) = {0, 1, 5};
    EXPECT_TRUE(FindNonManifold(mesh).isManifold());
}

// Two closed fans meeting at a point, away from any boundary
TEST(NonManifoldTest, InteriorBowtie)
{
    auto mesh = Mesh::New();
    for (std::size_t i = 0; i < 7; ++i) {
        std::ignore = mesh->insert_vertex(0, 0, 0);
    }
    // Two tetrahedra sharing vertex 0
    for (const std::size_t i : {1, 4}) {
        std::ignore = mesh->insert_face(0, i, i + 1);
        std::ignore = mesh->insert_face(0, i + 1, i + 2);
        std::ignore = mesh->insert_face(0, i + 2, i);
        std::ignore = mesh->insert_face(i, i + 2, i + 1);
    }
    const auto report = FindNonManifold(mesh);
    EXPECT_TRUE(report.edges.empty());
    EXPECT_EQ(report.vertices, Ids{0});
}

// Both neighbors of the edge {12, 13} are fine, so it isn't overused
TEST(NonManifoldTest, MissingVertexIsDegenerate)
{
    auto mesh = CleanDisk();
    std::ignore = mesh->insert_face(12, 13, 25);
    const auto report = FindNonManifold(mesh);
    EXPECT_EQ(report.degenerateFaces, Ids{32});
    EXPECT_TRUE(report.edges.empty());
    EXPECT_TRUE(report.vertices.empty());
}
