#include <gtest/gtest.h>

#include <cstddef>
#include <stdexcept>
#include <vector>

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

template <class Generator>
void ExpectOffsets(
    double radius,
    double interval,
    Direction dir,
    const std::vector<double>& expected)
{
    SCOPED_TRACE(
        testing::Message() << "radius " << radius << ", interval " << interval
                           << ", direction " << static_cast<int>(dir));
    Generator gen;
    gen.setSamplingRadius(radius, 0, 0);
    gen.setSamplingInterval(interval);
    gen.setSamplingDirection(dir);
    const auto offsets = gen.offsets();
    ASSERT_EQ(offsets.size(), expected.size());
    ASSERT_EQ(gen.extents()[0], expected.size());
    for (std::size_t i = 0; i < expected.size(); i++) {
        EXPECT_NEAR(offsets[i], expected[i], 1e-12);
    }
}

// The center is always sampled, whatever the radius
template <class Generator>
void ExpectCentered()
{
    using D = Direction;
    ExpectOffsets<Generator>(1.2, 1, D::Bidirectional, {-1, 0, 1});
    ExpectOffsets<Generator>(1.5, 1, D::Bidirectional, {-1, 0, 1});
    ExpectOffsets<Generator>(1.5, 1, D::Positive, {0, 1});
    ExpectOffsets<Generator>(1.5, 1, D::Negative, {-1, 0});
    ExpectOffsets<Generator>(0.7, 1, D::Bidirectional, {0});
    ExpectOffsets<Generator>(1, 0.4, D::Bidirectional, {-.8, -.4, 0, .4, .8});
    // 0.3 / 0.1 is slightly less than 3
    ExpectOffsets<Generator>(0.3, 0.1, D::Positive, {0, .1, .2, .3});
}

template <class Generator>
void ExpectBadIntervalsThrow()
{
    for (const auto interval : {0.0, -1.0}) {
        Generator gen;
        gen.setSamplingInterval(interval);
        EXPECT_THROW((void)gen.offsets(), std::domain_error);
        EXPECT_THROW((void)gen.extents(), std::domain_error);
    }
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

TEST(NeighborhoodOffsets, FractionalRadiusIsCentered)
{
    ExpectCentered<LineGenerator>();
    ExpectCentered<CuboidGenerator>();
}

TEST(NeighborhoodOffsets, IntervalMustBePositive)
{
    ExpectBadIntervalsThrow<LineGenerator>();
    ExpectBadIntervalsThrow<CuboidGenerator>();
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
