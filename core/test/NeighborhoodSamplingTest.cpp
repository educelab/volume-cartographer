#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>

#include "vc/core/filesystem.hpp"
#include "vc/core/neighborhood/CuboidGenerator.hpp"
#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/core/types/Volume.hpp"
#include "vc/testing/TestingUtils.hpp"

using namespace volcart;
namespace fs = volcart::filesystem;

namespace
{
constexpr int SIZE{32};

// Every voxel has a unique value so samples identify their source voxel
auto VoxelValue(int x, int y, int z) -> std::uint16_t
{
    return static_cast<std::uint16_t>(x * SIZE * SIZE + y * SIZE + z);
}

// Trilinear sampling of a ramp is exact, so values reveal positions
auto Ramp(int x, int, int) -> std::uint16_t
{
    return static_cast<std::uint16_t>(100 * x);
}

class NeighborhoodSampling : public ::testing::Test
{
protected:
    void TearDown() override { fs::remove_all(dir_); }

    template <class Fn>
    void makeVolume(Fn fn)
    {
        volume_ =
            volcart::testing::MakeVolume(dir_, SIZE, SIZE, SIZE, std::move(fn));
    }

    // Max filter over pure noise, sampled on voxel centers (x = 15) minus
    // between them (x = 15.5). Nonzero values draw moiré in textures.
    auto phaseBias(LineGenerator& gen) const -> double
    {
        const auto meanMax = [&](const double x) {
            double sum{0};
            std::size_t count{0};
            for (int z = 4; z < SIZE - 4; z++) {
                for (int y = 4; y < SIZE - 4; y++) {
                    auto n = gen.compute(
                        volume_, {x, y + 0.0, z + 0.0}, {{1, 0, 0}});
                    sum += *std::max_element(n.begin(), n.end());
                    count++;
                }
            }
            return sum / static_cast<double>(count);
        };
        return meanMax(15) - meanMax(15.5);
    }

    fs::path dir_{fs::temp_directory_path() / "vc_neighborhood_sampling_test"};
    Volume::Pointer volume_;
};
}  // namespace

TEST_F(NeighborhoodSampling, DefaultsToTrilinear)
{
    makeVolume(VoxelValue);
    LineGenerator gen;
    EXPECT_EQ(gen.interpolation(), Interpolation::Trilinear);
    EXPECT_EQ(gen.samplingJitter(), 0.0);

    // Halfway between x = 2 and x = 3
    gen.setSamplingRadius(0);
    const auto n = gen.compute(volume_, {2.5, 3, 3}, {{1, 0, 0}});
    ASSERT_EQ(n.size(), 1U);
    EXPECT_EQ(n(0), volume_->interpolateAt(2.5, 3, 3));
    EXPECT_NE(n(0), VoxelValue(2, 3, 3));
    EXPECT_NE(n(0), VoxelValue(3, 3, 3));
}

TEST_F(NeighborhoodSampling, LineNearestNeighbor)
{
    makeVolume(VoxelValue);
    LineGenerator gen;
    gen.setInterpolation(Interpolation::NearestNeighbor);
    EXPECT_EQ(gen.interpolation(), Interpolation::NearestNeighbor);
    gen.setSamplingRadius(1);

    // Samples at x = 1.4, 2.4, 3.4 round to voxels 1, 2, 3
    const auto n = gen.compute(volume_, {2.4, 3.6, 3.2}, {{1, 0, 0}});
    ASSERT_EQ(n.size(), 3U);
    EXPECT_EQ(n(0), VoxelValue(1, 4, 3));
    EXPECT_EQ(n(1), VoxelValue(2, 4, 3));
    EXPECT_EQ(n(2), VoxelValue(3, 4, 3));
}

TEST_F(NeighborhoodSampling, CuboidNearestNeighbor)
{
    makeVolume(VoxelValue);
    CuboidGenerator gen;
    gen.setInterpolation(Interpolation::NearestNeighbor);
    gen.setSamplingRadius(1, 1, 1);

    // Axes in (z, y, x) order so output(k, j, i) walks the volume's z, y, x
    const auto n = gen.compute(
        volume_, {3.3, 3.3, 3.3}, {{0, 0, 1}, {0, 1, 0}, {1, 0, 0}});
    ASSERT_EQ(n.size(), 27U);
    for (std::size_t k = 0; k < 3; k++) {
        for (std::size_t j = 0; j < 3; j++) {
            for (std::size_t i = 0; i < 3; i++) {
                const auto x = static_cast<int>(2 + i);
                const auto y = static_cast<int>(2 + j);
                const auto z = static_cast<int>(2 + k);
                EXPECT_EQ(n(k, j, i), VoxelValue(x, y, z));
            }
        }
    }
}

// Samples are where offsets() says, and centered on every axis
TEST_F(NeighborhoodSampling, FractionalRadiusSamplesMatchOffsets)
{
    const cv::Vec3d pt{15, 15, 15};
    for (const auto dir :
         {Direction::Bidirectional, Direction::Positive, Direction::Negative}) {
        makeVolume(Ramp);
        LineGenerator line;
        line.setSamplingRadius(2.6);
        line.setSamplingDirection(dir);
        CuboidGenerator cuboid;
        cuboid.setSamplingRadius(2.6, 1.6, 1.6);
        cuboid.setSamplingDirection(dir);

        const auto n = line.compute(volume_, pt, {{1, 0, 0}});
        const auto c = cuboid.compute(volume_, pt, {{1, 0, 0}});
        const auto offsets = line.offsets();
        ASSERT_EQ(n.size(), offsets.size());
        ASSERT_EQ(cuboid.offsets(), offsets);
        ASSERT_EQ(c.extents(), (Neighborhood::Extent{offsets.size(), 3, 3}));
        for (std::size_t i = 0; i < offsets.size(); i++) {
            EXPECT_EQ(n(i), 100 * (pt[0] + offsets[i]));
            EXPECT_EQ(c(i, 1, 1), n(i));
        }

        // In-plane axes: y and z order may differ, but the center doesn't
        makeVolume([](int, int y, int z) { return 1000 * y + z; });
        const auto plane = cuboid.compute(volume_, pt, {{1, 0, 0}});
        EXPECT_EQ(plane(0, 1, 1), 15015);
    }
}

TEST_F(NeighborhoodSampling, NegativeJitterThrows)
{
    LineGenerator gen;
    EXPECT_THROW(gen.setSamplingJitter(-0.1), std::invalid_argument);
}

TEST_F(NeighborhoodSampling, JitterIsBoundedAndReproducible)
{
    makeVolume(Ramp);
    LineGenerator gen;
    gen.setSamplingRadius(5);
    gen.setSamplingJitter(0.5);
    const cv::Vec3d pt{15.3, 15.6, 15.2};
    const auto a = gen.compute(volume_, pt, {{1, 0, 0}});
    const auto b = gen.compute(volume_, pt, {{1, 0, 0}});

    const auto offsets = gen.offsets();
    std::size_t moved{0};
    for (std::size_t i = 0; i < a.size(); i++) {
        EXPECT_EQ(a(i), b(i));
        const auto exact = 100 * (pt[0] + offsets[i]);
        EXPECT_LE(std::abs(a(i) - exact), 50.5);
        moved += std::abs(a(i) - exact) > 1;
    }
    EXPECT_GT(moved, a.size() / 2);

    // Another seed gives another, equally valid, set of positions
    gen.setJitterSeed(gen.jitterSeed() + 1);
    const auto c = gen.compute(volume_, pt, {{1, 0, 0}});
    EXPECT_FALSE(std::equal(a.begin(), a.end(), c.begin()));
}

TEST_F(NeighborhoodSampling, CuboidIsJittered)
{
    makeVolume(Ramp);
    CuboidGenerator gen;
    gen.setSamplingRadius(2, 2, 2);
    const cv::Vec3d pt{15, 15, 15};
    const auto plain = gen.compute(volume_, pt, {{1, 0, 0}});
    gen.setSamplingJitter(0.5);
    const auto jittered = gen.compute(volume_, pt, {{1, 0, 0}});
    ASSERT_EQ(plain.size(), jittered.size());
    for (std::size_t i = 0; i < plain.size(); i++) {
        EXPECT_LE(
            std::abs(*(plain.begin() + i) - *(jittered.begin() + i)), 50.5);
    }
    EXPECT_FALSE(std::equal(plain.begin(), plain.end(), jittered.begin()));
}

// Trilinear smooths noise by an amount that depends on where a sample lands
// between voxels. B-splines smooth by nearly the same amount everywhere, and
// jitter spreads samples over all positions.
TEST_F(NeighborhoodSampling, ReducesPhaseDependenceOfMaxFilter)
{
    std::mt19937 rng(7);
    std::normal_distribution<double> noise(30000, 1000);
    makeVolume([&](int, int, int) { return noise(rng); });

    LineGenerator gen;
    gen.setSamplingRadius(7);
    const auto trilinear = phaseBias(gen);
    gen.setInterpolation(Interpolation::QuadraticBSpline);
    const auto quadratic = phaseBias(gen);
    gen.setInterpolation(Interpolation::CubicBSpline);
    const auto cubic = phaseBias(gen);
    gen.setInterpolation(Interpolation::Trilinear);
    gen.setSamplingJitter(0.5);
    const auto jittered = phaseBias(gen);

    EXPECT_GT(trilinear, 300);
    EXPECT_LT(std::abs(quadratic), 0.25 * trilinear);
    EXPECT_LT(std::abs(cubic), 0.1 * trilinear);
    EXPECT_LT(std::abs(jittered), 100);
}

TEST_F(NeighborhoodSampling, NonFiniteJitterThrows)
{
    LineGenerator gen;
    EXPECT_THROW(
        gen.setSamplingJitter(std::numeric_limits<double>::quiet_NaN()),
        std::invalid_argument);
    EXPECT_THROW(
        gen.setSamplingJitter(std::numeric_limits<double>::infinity()),
        std::invalid_argument);
    EXPECT_NO_THROW(gen.setSamplingJitter(0));
}

TEST_F(NeighborhoodSampling, ZeroJitterMatchesNoJitter)
{
    makeVolume(VoxelValue);
    LineGenerator gen;
    gen.setSamplingRadius(3);
    const cv::Vec3d pt{10.3, 11.6, 12.2};
    const auto plain = gen.compute(volume_, pt, {{1, 0, 0}});
    gen.setSamplingJitter(0.5);
    gen.setSamplingJitter(0);
    const auto again = gen.compute(volume_, pt, {{1, 0, 0}});
    EXPECT_TRUE(std::equal(plain.begin(), plain.end(), again.begin()));
}

// Offsets depend on the center, so neighboring pixels don't share a pattern
TEST_F(NeighborhoodSampling, JitterDependsOnCenter)
{
    makeVolume(Ramp);
    LineGenerator gen;
    gen.setSamplingRadius(5);
    gen.setSamplingJitter(0.5);
    // Shift the center by a whole voxel: the ramp adds exactly 100 everywhere
    const auto a = gen.compute(volume_, {15, 15, 15}, {{1, 0, 0}});
    const auto b = gen.compute(volume_, {16, 15, 15}, {{1, 0, 0}});
    std::size_t same{0};
    for (std::size_t i = 0; i < a.size(); i++) {
        same += b(i) == a(i) + 100;
    }
    EXPECT_LT(same, a.size() / 2);
}

TEST_F(NeighborhoodSampling, CuboidJitterIsReproducible)
{
    makeVolume(Ramp);
    CuboidGenerator gen;
    gen.setSamplingRadius(2, 2, 2);
    gen.setSamplingJitter(0.5);
    const cv::Vec3d pt{15.2, 14.7, 15.9};
    const auto a = gen.compute(volume_, pt, {{1, 0, 0}});
    const auto b = gen.compute(volume_, pt, {{1, 0, 0}});
    EXPECT_TRUE(std::equal(a.begin(), a.end(), b.begin()));
}

// Jittered samples that leave the volume read as 0 instead of failing
TEST_F(NeighborhoodSampling, JitterAtVolumeEdge)
{
    makeVolume([](int, int, int) { return std::uint16_t(1000); });
    LineGenerator gen;
    gen.setSamplingRadius(3);
    gen.setSamplingJitter(0.5);
    const auto n = gen.compute(volume_, {0, 0, 0}, {{1, 0, 0}});
    std::size_t zeros{0};
    for (const auto v : n) {
        EXPECT_LE(v, 1000);
        zeros += v == 0;
    }
    EXPECT_GT(zeros, 0U);
}

// computeAt(idx) is element idx of compute(), for every direction, interval,
// interpolation and jitter setting
TEST_F(NeighborhoodSampling, ComputeAtMatchesCompute)
{
    std::mt19937 rng(5);
    std::uniform_int_distribution<int> value(0, 65535);
    makeVolume([&](int, int, int) { return value(rng); });

    const cv::Vec3d pt{15.3, 14.6, 16.2};
    const cv::Vec3d axis = cv::normalize(cv::Vec3d{0.3, -0.5, 0.8});
    LineGenerator gen;
    gen.setSamplingRadius(4);
    for (const auto dir :
         {Direction::Bidirectional, Direction::Positive, Direction::Negative}) {
        for (const auto interval : {1.0, 0.4}) {
            for (const auto jitter : {0.0, 0.5}) {
                for (const auto mode :
                     {Interpolation::Trilinear, Interpolation::NearestNeighbor,
                      Interpolation::QuadraticBSpline,
                      Interpolation::CubicBSpline}) {
                    gen.setSamplingDirection(dir);
                    gen.setSamplingInterval(interval);
                    gen.setSamplingJitter(jitter);
                    gen.setInterpolation(mode);
                    const auto n = gen.compute(volume_, pt, {axis});
                    ASSERT_EQ(n.size(), gen.extents()[0]);
                    for (std::size_t i = 0; i < n.size(); i++) {
                        ASSERT_EQ(gen.computeAt(volume_, pt, axis, i), n(i))
                            << "idx " << i << ", direction "
                            << static_cast<int>(dir) << ", interval "
                            << interval << ", jitter " << jitter << ", mode "
                            << static_cast<int>(mode);
                    }
                }
            }
        }
    }
}
