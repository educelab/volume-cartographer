#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

#include "vc/core/shapes/Plane.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/texturing/SurfaceClearance.hpp"

namespace vc = volcart;
namespace vct = volcart::texturing;

namespace
{
// XZ plane at the given y
auto MakePlane(double y) -> vc::ITKMesh::Pointer
{
    auto mesh = vc::shapes::Plane(5, 5).itkMesh();
    for (std::size_t i = 0; i < mesh->GetNumberOfPoints(); i++) {
        auto p = mesh->GetPoint(i);
        p[1] = y;
        mesh->SetPoint(i, p);
    }
    return mesh;
}

// PPM over the interior of the y = 0 plane, normals along +y
auto MakePPM() -> vc::PerPixelMap::Pointer
{
    auto ppm = vc::PerPixelMap::New(4, 4);
    for (const auto [y, x] : vc::range2D(4, 4)) {
        ppm->getMapping(y, x) = {x + 0.4, 0, y + 0.3, 0, 1, 0};
    }
    return ppm;
}
}  // namespace

TEST(SurfaceClearance, FindsSurfacesOnEachSide)
{
    vct::SurfaceClearance clearance;
    clearance.setPerPixelMap(MakePPM());
    clearance.addMesh(MakePlane(0));
    clearance.addMesh(MakePlane(4));
    clearance.addMesh(MakePlane(-3));
    auto map = clearance.compute();

    ASSERT_EQ(map.type(), CV_32FC2);
    for (const auto [y, x] : vc::range2D(4, 4)) {
        const auto& c = map.at<cv::Vec2f>(y, x);
        EXPECT_FLOAT_EQ(c[0], 3.F);
        EXPECT_FLOAT_EQ(c[1], 4.F);
    }
}

TEST(SurfaceClearance, IgnoresOwnAndDistantSurfaces)
{
    vct::SurfaceClearance clearance;
    clearance.setPerPixelMap(MakePPM());
    clearance.addMesh(MakePlane(0));
    clearance.addMesh(MakePlane(4));
    clearance.setMaxDistance(2);
    auto map = clearance.compute();

    for (const auto [y, x] : vc::range2D(4, 4)) {
        const auto& c = map.at<cv::Vec2f>(y, x);
        EXPECT_TRUE(std::isinf(c[0]));
        EXPECT_TRUE(std::isinf(c[1]));
    }
}

TEST(SurfaceClearance, SkipsUnmappedPixels)
{
    auto ppm = MakePPM();
    cv::Mat mask = cv::Mat::zeros(4, 4, CV_8UC1);
    mask.at<std::uint8_t>(1, 2) = 255;
    ppm->setMask(mask);

    vct::SurfaceClearance clearance;
    clearance.setPerPixelMap(ppm);
    clearance.addMesh(MakePlane(4));
    auto map = clearance.compute();

    EXPECT_FLOAT_EQ(map.at<cv::Vec2f>(1, 2)[1], 4.F);
    EXPECT_FLOAT_EQ(map.at<cv::Vec2f>(0, 0)[1], 0.F);
}
