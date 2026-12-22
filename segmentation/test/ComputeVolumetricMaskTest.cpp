#include <gtest/gtest.h>

#include "vc/core/types/VolumePkg.hpp"
#include "vc/segmentation/ComputeVolumetricMask.hpp"

using namespace volcart;
using namespace volcart::segmentation;

// Seeds that are slightly below their slice should fill that slice
TEST(ComputeVolumetricMask, FillsNearestSlice)
{
    VolumePkg pkg("Testing.volpkg");
    const auto row = pkg.segmentation("starting-path")->getPointSet().getRow(0);

    // One row just below slice 5 and one exactly on slice 6
    ComputeVolumetricMask::PointSet seeds;
    for (auto pt : row) {
        pt[2] = 4.9999;
        seeds.push_back(pt);
        pt[2] = 6;
        seeds.push_back(pt);
    }

    ComputeVolumetricMask masker;
    masker.setPointSet(seeds);
    masker.setVolume(pkg.volume());
    EXPECT_EQ(masker.progressIterations(), 2);
    const auto mask = masker.compute();

    // Each seed's own slice is filled, and the one below is not
    std::size_t below{0};
    std::size_t first{0};
    std::size_t second{0};
    for (const auto& pt : row) {
        const auto x = static_cast<int>(pt[0]);
        const auto y = static_cast<int>(pt[1]);
        below += mask->isIn(cv::Vec3i{x, y, 4}) ? 1 : 0;
        first += mask->isIn(cv::Vec3i{x, y, 5}) ? 1 : 0;
        second += mask->isIn(cv::Vec3i{x, y, 6}) ? 1 : 0;
    }
    EXPECT_EQ(below, 0);
    EXPECT_GT(first, 0);
    EXPECT_GT(second, 0);
}
