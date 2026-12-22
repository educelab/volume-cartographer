#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "vc/core/shapes/Plane.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/texturing/ProjectMesh.hpp"

namespace vc = volcart;
namespace vct = volcart::texturing;

// The Plane shape lies in y = 0, so every ray that hits it lands at y = 0 and
// takes the plane's normal
TEST(ProjectMeshTest, ProjectsPlane)
{
    const auto mesh = vc::shapes::Plane(10, 10).mesh();

    vct::ProjectMesh projector;
    projector.setMesh(mesh);
    projector.setSampleMode(vct::ProjectMesh::SampleMode::Dimensions);
    projector.setPPMDimensions(30, 30);
    const auto ppm = projector.compute();

    ASSERT_EQ(ppm.width(), 30U);
    ASSERT_EQ(ppm.height(), 30U);
    std::size_t mapped{0};
    for (const auto [y, x] : vc::range2D(ppm.height(), ppm.width())) {
        if (not ppm.hasMapping(y, x)) {
            continue;
        }
        ++mapped;
        const auto& m = ppm.getMapping(y, x);
        EXPECT_NEAR(m[1], 0, 1e-12) << y << ", " << x;
        EXPECT_NEAR(std::abs(m[4]), 1, 1e-6) << y << ", " << x;
        const auto face = ppm.cellMap().at<std::int32_t>(
            static_cast<int>(y), static_cast<int>(x));
        EXPECT_GE(face, 0) << y << ", " << x;
        EXPECT_LT(static_cast<std::size_t>(face), mesh->num_faces())
            << y << ", " << x;
    }
    EXPECT_GT(mapped, 30U * 30U / 2);
}
