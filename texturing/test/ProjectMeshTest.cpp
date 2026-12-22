#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

#include "vc/core/shapes/Plane.hpp"
#include "vc/core/types/Transforms.hpp"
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

namespace
{
constexpr int SIZE{30};

// Project with the PPM and texture the same size
auto Project(const vc::Transform3D::Pointer& tfm) -> vc::PerPixelMap
{
    vct::ProjectMesh projector;
    projector.setMesh(vc::shapes::Plane(10, 10).mesh());
    projector.setSampleMode(vct::ProjectMesh::SampleMode::Dimensions);
    projector.setTextureDimensions(SIZE, SIZE);
    projector.setPPMDimensions(SIZE, SIZE);
    projector.setTransform(tfm);
    return projector.compute();
}

// Expect that output pixel (x, y) maps where (x + dx, y + dy) does in expected
void ExpectShifted(
    const vc::PerPixelMap& ppm,
    const vc::PerPixelMap& expected,
    const int dx,
    const int dy)
{
    std::size_t compared{0};
    // Stay off the border, where rounding decides if a ray hits
    for (const auto [y, x] : vc::range2D(SIZE, SIZE)) {
        const auto ex = x + dx;
        const auto ey = y + dy;
        if (ex < 1 or ex >= SIZE - 1 or ey < 1 or ey >= SIZE - 1) {
            continue;
        }
        ASSERT_TRUE(ppm.hasMapping(y, x)) << y << ", " << x;
        ASSERT_TRUE(expected.hasMapping(ey, ex)) << ey << ", " << ex;
        EXPECT_LT(
            cv::norm(ppm.getMapping(y, x) - expected.getMapping(ey, ex)), 1e-9)
            << y << ", " << x;
        ++compared;
    }
    EXPECT_GT(compared, 0U);
}
}  // namespace

// On a flat mesh, positions move by the same amount from pixel to pixel
TEST(ProjectMeshTest, PositionsAreEvenlySpaced)
{
    const auto ppm = Project(nullptr);
    const auto pos = [&](const int y, const int x) {
        const auto& m = ppm.getMapping(y, x);
        return cv::Vec3d{m[0], m[1], m[2]};
    };
    const cv::Vec3d origin = pos(1, 1);
    const cv::Vec3d dx = (pos(1, SIZE - 2) - origin) / (SIZE - 3);
    const cv::Vec3d dy = (pos(SIZE - 2, 1) - origin) / (SIZE - 3);
    EXPECT_NEAR(cv::norm(dx), 9. / SIZE, 1e-9);
    EXPECT_NEAR(cv::norm(dy), 9. / SIZE, 1e-9);
    for (int y = 1; y < SIZE - 1; ++y) {
        for (int x = 1; x < SIZE - 1; ++x) {
            const cv::Vec3d expected = origin + dx * (x - 1) + dy * (y - 1);
            EXPECT_LT(cv::norm(pos(y, x) - expected), 1e-9) << y << ", " << x;
        }
    }
}

TEST(ProjectMeshTest, IdentityMatchesNoTransform)
{
    const auto expected = Project(nullptr);
    ExpectShifted(Project(vc::IdentityTransform::New()), expected, 0, 0);
    ExpectShifted(Project(vc::AffineTransform::New()), expected, 0, 0);
}

TEST(ProjectMeshTest, TransformMapsTargetToTexture)
{
    const auto expected = Project(nullptr);
    const auto affine = vc::AffineTransform::New();
    affine->translate(4, -3, 0);
    ExpectShifted(Project(affine), expected, 4, -3);

    // A composite applies every transform
    const auto composite = vc::CompositeTransform::New();
    composite->push_back(affine);
    affine->reset();
    affine->translate(2, 1, 0);
    composite->push_back(affine);
    ExpectShifted(Project(composite), expected, 6, -2);
}

// Pixels must stay in the image
TEST(ProjectMeshTest, RejectsTransformsOutOfThePlane)
{
    const auto affine = vc::AffineTransform::New();
    affine->translate(0, 0, 1);
    EXPECT_THROW(Project(affine), std::invalid_argument);
    affine->reset();
    affine->rotate(10, 1, 0, 0);
    EXPECT_THROW(Project(affine), std::invalid_argument);
    affine->reset();
    affine->rotate(10, 0, 1, 0);
    EXPECT_THROW(Project(affine), std::invalid_argument);

    // In-plane rotations and z scaling are fine
    affine->reset();
    affine->rotate(10, 0, 0, 1);
    affine->scale(1, 1, 2);
    EXPECT_NO_THROW(Project(affine));
}
