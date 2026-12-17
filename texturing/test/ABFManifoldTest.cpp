#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/types/ITKMesh.hpp"
#include "vc/core/util/MeshMath.hpp"
#include "vc/meshing/ManifoldCleanup.hpp"
#include "vc/meshing/NonManifold.hpp"
#include "vc/texturing/AngleBasedFlattening.hpp"

using namespace volcart;
using volcart::meshing::FindNonManifold;
using volcart::meshing::ManifoldCleanup;
using volcart::texturing::AngleBasedFlattening;

// Part of a real ACVD result that ABF couldn't flatten (#151)
TEST(ABFManifoldTest, FlattensCleanedACVDMesh)
{
    const auto mesh = ReadMesh("ACVDBowtie.obj").mesh;
    ASSERT_EQ(FindNonManifold(mesh).vertices.size(), 1U);

    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    const auto clean = cleanup.compute();
    EXPECT_TRUE(FindNonManifold(clean).isManifold());
    EXPECT_GT(cleanup.removedFaces(), 0U);
    EXPECT_LT(cleanup.removedFaces(), 10U);
    EXPECT_EQ(cleanup.removedComponents(), 0U);

    AngleBasedFlattening abf(clean);
    const auto flat = abf.compute();
    EXPECT_FALSE(abf.overlapReport().first.hasOverlap());
    ASSERT_EQ(flat->GetNumberOfPoints(), clean->GetNumberOfPoints());
    for (std::size_t i = 0; i < flat->GetNumberOfPoints(); ++i) {
        const auto p = flat->GetPoint(i);
        EXPECT_TRUE(std::isfinite(p[0]) and std::isfinite(p[2])) << i;
    }
    const auto area = meshmath::SurfaceArea(clean);
    EXPECT_NEAR(meshmath::SurfaceArea(flat), area, area * 1e-9);
}
