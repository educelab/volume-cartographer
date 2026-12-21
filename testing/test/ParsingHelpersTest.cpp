#include <gtest/gtest.h>

#include <cstddef>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/types/SimpleMesh.hpp"
#include "vc/testing/ParsingHelpers.hpp"

using namespace volcart;
using namespace volcart::testing;

class PlaneFixture : public ::testing::Test
{
public:
    PlaneFixture()
    {
        volcart::shapes::Plane plane;
        _input = plane.mesh();
    }

    Mesh::Pointer _input;
    std::vector<SimpleMesh::Vertex> _SavedPoints;
    std::vector<SimpleMesh::Cell> _SavedCells;
};

TEST_F(PlaneFixture, ParseOBJTest)
{

    // Write the mesh
    WriteMesh("ParsingHelpers_Plane.obj", _input);

    // Parse the mesh
    volcart::testing::ParsingHelpers::ParseOBJFile(
        "ParsingHelpers_Plane.obj", _SavedPoints, _SavedCells);

    // Check Points and Normals
    EXPECT_EQ(_input->num_vertices(), _SavedPoints.size());
    for (std::size_t pnt_id = 0; pnt_id < _SavedPoints.size(); pnt_id++) {
        const auto& v = _input->vertex(pnt_id);
        EXPECT_DOUBLE_EQ(v[0], _SavedPoints[pnt_id].x);
        EXPECT_DOUBLE_EQ(v[1], _SavedPoints[pnt_id].y);
        EXPECT_DOUBLE_EQ(v[2], _SavedPoints[pnt_id].z);

        // Now compare the normals for the two meshes
        const auto& n = *v.normal;
        EXPECT_DOUBLE_EQ(n[0], _SavedPoints[pnt_id].nx);
        EXPECT_DOUBLE_EQ(n[1], _SavedPoints[pnt_id].ny);
        EXPECT_DOUBLE_EQ(n[2], _SavedPoints[pnt_id].nz);
    }

    // Check Cells, Checks Point normals by ensuring that the first vertex is
    // the same in both
    EXPECT_EQ(_input->num_faces(), _SavedCells.size());
    for (std::size_t cell_id = 0; cell_id < _SavedCells.size(); cell_id++) {
        const auto& face = _input->face(cell_id);
        EXPECT_EQ(face[0], _SavedCells[cell_id].v1);
        EXPECT_EQ(face[1], _SavedCells[cell_id].v2);
        EXPECT_EQ(face[2], _SavedCells[cell_id].v3);
    }
}

TEST_F(PlaneFixture, ParsePLYTest)
{

    // Write the mesh
    WriteMesh("ParsingHelpers_Plane.ply", _input);

    // Parse the mesh
    volcart::testing::ParsingHelpers::ParsePLYFile(
        "ParsingHelpers_Plane.ply", _SavedPoints, _SavedCells);

    // Check Points and Normals
    EXPECT_EQ(_input->num_vertices(), _SavedPoints.size());
    for (std::size_t pnt_id = 0; pnt_id < _SavedPoints.size(); pnt_id++) {
        const auto& v = _input->vertex(pnt_id);
        EXPECT_DOUBLE_EQ(v[0], _SavedPoints[pnt_id].x);
        EXPECT_DOUBLE_EQ(v[1], _SavedPoints[pnt_id].y);
        EXPECT_DOUBLE_EQ(v[2], _SavedPoints[pnt_id].z);

        // Now compare the normals for the two meshes
        const auto& n = *v.normal;
        EXPECT_DOUBLE_EQ(n[0], _SavedPoints[pnt_id].nx);
        EXPECT_DOUBLE_EQ(n[1], _SavedPoints[pnt_id].ny);
        EXPECT_DOUBLE_EQ(n[2], _SavedPoints[pnt_id].nz);
    }

    // Check Cells, Checks Point normals by ensuring that the first vertex is
    // the same in both
    EXPECT_EQ(_SavedCells.size(), _input->num_faces());
    for (std::size_t cell_id = 0; cell_id < _SavedCells.size(); cell_id++) {
        const auto& face = _input->face(cell_id);
        EXPECT_EQ(face[0], _SavedCells[cell_id].v1);
        EXPECT_EQ(face[1], _SavedCells[cell_id].v2);
        EXPECT_EQ(face[2], _SavedCells[cell_id].v3);
    }
}