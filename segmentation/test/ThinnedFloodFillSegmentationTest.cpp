#include <gtest/gtest.h>

#include "vc/core/types/VolumePkg.hpp"
#include "vc/segmentation/ThinnedFloodFillSegmentation.hpp"

using namespace volcart;
using namespace volcart::segmentation;

// Seeds that are slightly off their slice should start on the nearest one
TEST(ThinnedFloodFillSegmentation, StartsOnNearestSlice)
{
    VolumePkg pkg("Testing.volpkg");
    auto seed = pkg.segmentation("starting-path")->getPointSet().getRow(0);
    for (auto& pt : seed) {
        pt[2] = 5.6;
    }

    ThinnedFloodFillSegmentation segmenter;
    segmenter.setSeedPoints(seed);
    segmenter.setVolume(pkg.volume());
    segmenter.setFFLowThreshold(14135);
    segmenter.setIterations(1);
    const auto result = segmenter.compute();

    ASSERT_FALSE(result.empty());
    for (const auto& pt : result) {
        ASSERT_EQ(pt[2], 6);
    }
}
