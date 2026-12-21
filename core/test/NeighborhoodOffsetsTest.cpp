#include <gtest/gtest.h>

#include <stdexcept>

#include "vc/core/neighborhood/CuboidGenerator.hpp"
#include "vc/core/neighborhood/LineGenerator.hpp"

using namespace volcart;

namespace
{
template <class Generator>
void ExpectOffsets(Direction dir, double first, double last)
{
    Generator gen;
    gen.setSamplingRadius(4, 1, 1);
    gen.setSamplingInterval(0.5);
    gen.setSamplingDirection(dir);
    const auto offsets = gen.offsets();
    ASSERT_EQ(offsets.size(), gen.extents()[0]);
    EXPECT_DOUBLE_EQ(offsets.front(), first);
    EXPECT_DOUBLE_EQ(offsets.back(), last);
    EXPECT_DOUBLE_EQ(offsets[1] - offsets[0], 0.5);
}
}  // namespace

TEST(NeighborhoodOffsets, Line)
{
    ExpectOffsets<LineGenerator>(Direction::Bidirectional, -4, 4);
    ExpectOffsets<LineGenerator>(Direction::Positive, 0, 4);
    ExpectOffsets<LineGenerator>(Direction::Negative, -4, 0);
}

TEST(NeighborhoodOffsets, Cuboid)
{
    ExpectOffsets<CuboidGenerator>(Direction::Bidirectional, -4, 4);
    ExpectOffsets<CuboidGenerator>(Direction::Positive, 0, 4);
    ExpectOffsets<CuboidGenerator>(Direction::Negative, -4, 0);
}

TEST(NeighborhoodOffsets, RejectsNegativeRadius)
{
    volcart::LineGenerator gen;
    EXPECT_THROW(gen.setSamplingRadius(-1), std::invalid_argument);
    EXPECT_THROW(gen.setSamplingRadius(1, -1, 1), std::invalid_argument);
    EXPECT_THROW(
        gen.setSamplingRadius(cv::Vec3d{1, 1, -1}), std::invalid_argument);
    EXPECT_NO_THROW(gen.setSamplingRadius(0));
}
