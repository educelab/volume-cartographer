#include <gtest/gtest.h>

#include <cstdint>

#include <opencv2/core.hpp>

#include "vc/core/types/OrderedPointSet.hpp"
#include "vc/core/types/SimpleMesh.hpp"
#include "vc/meshing/OrderedPointSetMesher.hpp"
#include "vc/testing/ParsingHelpers.hpp"
#include "vc/testing/TestingUtils.hpp"

using namespace volcart;

class OrderedPlaneFixture : public ::testing::Test
{
public:
    OrderedPlaneFixture() : _Plane(5)
    {
        _Plane.pushRow(
            {{0.0, 0.0, 0.0},
             {0.0, 0.0, 2.0},
             {0.0, 0.0, 4.0},
             {0.0, 0.0, 6.0},
             {0.0, 0.0, 8.0}});
        _Plane.pushRow(
            {{2.0, 0.0, 0.0},
             {2.0, 0.0, 2.0},
             {2.0, 0.0, 4.0},
             {2.0, 0.0, 6.0},
             {2.0, 0.0, 8.0}});
        _Plane.pushRow(
            {{4.0, 0.0, 0.0},
             {4.0, 0.0, 2.0},
             {4.0, 0.0, 4.0},
             {4.0, 0.0, 6.0},
             {4.0, 0.0, 8.0}});
        _Plane.pushRow(
            {{6.0, 0.0, 0.0},
             {6.0, 0.0, 2.0},
             {6.0, 0.0, 4.0},
             {6.0, 0.0, 6.0},
             {6.0, 0.0, 8.0}});
        _Plane.pushRow(
            {{8.0, 0.0, 0.0},
             {8.0, 0.0, 2.0},
             {8.0, 0.0, 4.0},
             {8.0, 0.0, 6.0},
             {8.0, 0.0, 8.0}});

        volcart::testing::ParsingHelpers::ParseOBJFile(
            "OrderedPointSetMesher_Plane.obj", _SavedPoints, _SavedCells);
    }
    OrderedPointSet<cv::Vec3d> _Plane;
    Mesh::Pointer _out_Mesh;
    std::vector<SimpleMesh::Vertex> _SavedPoints;
    std::vector<SimpleMesh::Cell> _SavedCells;
};

class OrderedArchFixture : public ::testing::Test
{
public:
    OrderedArchFixture() : _Arch(5)
    {
        _Arch.pushRow(
            {{5.0, 0.0, 0.0},
             {4.04508, 2.93893, 0.0},
             {1.54508, 4.75528, 0.0},
             {-1.54508, 4.75528, 0.0},
             {-4.04508, 2.93893, 0.0}});
        _Arch.pushRow(
            {{5.0, 0.0, 2.0},
             {4.04508, 2.93893, 2.0},
             {1.54508, 4.75528, 2.0},
             {-1.54508, 4.75528, 2.0},
             {-4.04508, 2.93893, 2.0}});
        _Arch.pushRow(
            {{5.0, 0.0, 4.0},
             {4.04508, 2.93893, 4.0},
             {1.54508, 4.75528, 4.0},
             {-1.54508, 4.75528, 4.0},
             {-4.04508, 2.93893, 4.0}});
        _Arch.pushRow(
            {{5.0, 0.0, 6.0},
             {4.04508, 2.93893, 6.0},
             {1.54508, 4.75528, 6.0},
             {-1.54508, 4.75528, 6.0},
             {-4.04508, 2.93893, 6.0}});
        _Arch.pushRow(
            {{5.0, 0.0, 8.0},
             {4.04508, 2.93893, 8.0},
             {1.54508, 4.75528, 8.0},
             {-1.54508, 4.75528, 8.0},
             {-4.04508, 2.93893, 8.0}});

        volcart::testing::ParsingHelpers::ParseOBJFile(
            "OrderedPointSetMesher_Arch.obj", _SavedPoints, _SavedCells);
    }
    OrderedPointSet<cv::Vec3d> _Arch;
    Mesh::Pointer _out_Mesh;
    std::vector<SimpleMesh::Vertex> _SavedPoints;
    std::vector<SimpleMesh::Cell> _SavedCells;
};

TEST_F(OrderedPlaneFixture, MeshedPlaneTest)
{
    volcart::meshing::OrderedPointSetMesher mesher_plane(_Plane);
    mesher_plane.compute();
    _out_Mesh = mesher_plane.getOutputMesh();

    // Check Points and Normals
    EXPECT_EQ(_out_Mesh->num_vertices(), _SavedPoints.size());
    for (std::uint64_t pnt_id = 0; pnt_id < _SavedPoints.size(); pnt_id++) {
        const auto& v = _out_Mesh->vertex(pnt_id);
        volcart::testing::SmallOrClose(v[0], _SavedPoints[pnt_id].x);
        volcart::testing::SmallOrClose(v[1], _SavedPoints[pnt_id].y);
        volcart::testing::SmallOrClose(v[2], _SavedPoints[pnt_id].z);

        const auto& out_Normal = *v.normal;

        // Now compare the normals for the two meshes
        volcart::testing::SmallOrClose(out_Normal[0], _SavedPoints[pnt_id].nx);
        volcart::testing::SmallOrClose(out_Normal[1], _SavedPoints[pnt_id].ny);
        volcart::testing::SmallOrClose(out_Normal[2], _SavedPoints[pnt_id].nz);
    }

    // Check Cells, Checks Point normals by ensuring that the first vertex is
    // the same in both
    EXPECT_EQ(_SavedCells.size(), _out_Mesh->num_faces());
    for (std::uint64_t cell_id = 0; cell_id < _SavedCells.size(); cell_id++) {
        const auto& face = _out_Mesh->face(cell_id);
        EXPECT_EQ(face[0], _SavedCells[cell_id].v1);
        EXPECT_EQ(face[1], _SavedCells[cell_id].v2);
        EXPECT_EQ(face[2], _SavedCells[cell_id].v3);
    }
}

TEST_F(OrderedArchFixture, MeshedArchTest)
{
    volcart::meshing::OrderedPointSetMesher mesher_arch(_Arch);
    mesher_arch.compute();
    _out_Mesh = mesher_arch.getOutputMesh();

    // Check Points and Normals
    EXPECT_EQ(_out_Mesh->num_vertices(), _SavedPoints.size());
    for (std::uint64_t pnt_id = 0; pnt_id < _SavedPoints.size(); pnt_id++) {
        const auto& v = _out_Mesh->vertex(pnt_id);
        volcart::testing::SmallOrClose(v[0], _SavedPoints[pnt_id].x);
        volcart::testing::SmallOrClose(v[1], _SavedPoints[pnt_id].y);
        volcart::testing::SmallOrClose(v[2], _SavedPoints[pnt_id].z);

        const auto& out_Normal = *v.normal;

        // Now compare the normals for the two meshes
        volcart::testing::SmallOrClose(out_Normal[0], _SavedPoints[pnt_id].nx);
        volcart::testing::SmallOrClose(out_Normal[1], _SavedPoints[pnt_id].ny);
        volcart::testing::SmallOrClose(out_Normal[2], _SavedPoints[pnt_id].nz);
    }

    // Check Cells, Checks Point normals by ensuring that the first vertex is
    // the same in both
    EXPECT_EQ(_SavedCells.size(), _out_Mesh->num_faces());
    for (std::uint64_t cell_id = 0; cell_id < _SavedCells.size(); cell_id++) {
        const auto& face = _out_Mesh->face(cell_id);
        EXPECT_EQ(face[0], _SavedCells[cell_id].v1);
        EXPECT_EQ(face[1], _SavedCells[cell_id].v2);
        EXPECT_EQ(face[2], _SavedCells[cell_id].v3);
    }
}