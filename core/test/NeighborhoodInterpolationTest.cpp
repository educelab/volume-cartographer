#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>

#include "vc/core/filesystem.hpp"
#include "vc/core/neighborhood/CuboidGenerator.hpp"
#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/core/types/Volume.hpp"

using namespace volcart;
namespace fs = volcart::filesystem;

namespace
{
constexpr int SIZE{8};

// Every voxel has a unique value so samples identify their source voxel
auto VoxelValue(int x, int y, int z) -> std::uint16_t
{
    return static_cast<std::uint16_t>(x * SIZE * SIZE + y * SIZE + z);
}

class NeighborhoodInterpolation : public testing::Test
{
protected:
    void SetUp() override
    {
        dir_ = fs::temp_directory_path() / "vc_neighborhood_interp_test";
        fs::remove_all(dir_);
        fs::create_directories(dir_);
        volume_ = Volume::New(dir_, "test", "test");
        volume_->setSliceWidth(SIZE);
        volume_->setSliceHeight(SIZE);
        volume_->setNumberOfSlices(SIZE);
        for (int z = 0; z < SIZE; z++) {
            cv::Mat slice(SIZE, SIZE, CV_16UC1);
            for (int y = 0; y < SIZE; y++) {
                for (int x = 0; x < SIZE; x++) {
                    slice.at<std::uint16_t>(y, x) = VoxelValue(x, y, z);
                }
            }
            volume_->setSliceData(z, slice);
        }
    }

    void TearDown() override { fs::remove_all(dir_); }

    fs::path dir_;
    Volume::Pointer volume_;
};
}  // namespace

TEST_F(NeighborhoodInterpolation, DefaultsToTrilinear)
{
    LineGenerator gen;
    EXPECT_EQ(gen.interpolation(), Interpolation::Trilinear);

    // Halfway between x = 2 and x = 3
    gen.setSamplingRadius(0);
    const auto n = gen.compute(volume_, {2.5, 3, 3}, {{1, 0, 0}});
    ASSERT_EQ(n.size(), 1U);
    EXPECT_EQ(n(0), volume_->interpolateAt(2.5, 3, 3));
    EXPECT_NE(n(0), VoxelValue(2, 3, 3));
    EXPECT_NE(n(0), VoxelValue(3, 3, 3));
}

TEST_F(NeighborhoodInterpolation, LineNearestNeighbor)
{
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

TEST_F(NeighborhoodInterpolation, CuboidNearestNeighbor)
{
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

TEST_F(NeighborhoodInterpolation, NearestNeighborOutOfBoundsIsZero)
{
    LineGenerator gen;
    gen.setInterpolation(Interpolation::NearestNeighbor);
    gen.setSamplingRadius(0);
    EXPECT_EQ(gen.compute(volume_, {-0.6, 3, 3}, {{1, 0, 0}})(0), 0);
    EXPECT_EQ(gen.compute(volume_, {SIZE - 0.4, 3, 3}, {{1, 0, 0}})(0), 0);
}

namespace
{
constexpr int BIG{32};

// A BIG^3 volume filled from fn(x, y, z)
class BSplineInterpolation : public testing::Test
{
protected:
    void TearDown() override
    {
        if (not dir_.empty()) {
            fs::remove_all(dir_);
        }
    }

    template <class Fn>
    void makeVolume(Fn fn)
    {
        dir_ = fs::temp_directory_path() / "vc_bspline_interp_test";
        fs::remove_all(dir_);
        fs::create_directories(dir_);
        volume_ = Volume::New(dir_, "test", "test");
        volume_->setSliceWidth(BIG);
        volume_->setSliceHeight(BIG);
        volume_->setNumberOfSlices(BIG);
        for (int z = 0; z < BIG; z++) {
            cv::Mat slice(BIG, BIG, CV_16UC1);
            for (int y = 0; y < BIG; y++) {
                for (int x = 0; x < BIG; x++) {
                    slice.at<std::uint16_t>(y, x) = fn(x, y, z);
                }
            }
            volume_->setSliceData(z, slice);
        }
    }

    // One sample at p
    auto at(Interpolation i, const cv::Vec3d& p) -> double
    {
        LineGenerator gen;
        gen.setInterpolation(i);
        gen.setSamplingRadius(0);
        return gen.compute(volume_, p, {{1, 0, 0}})(0);
    }

    fs::path dir_;
    Volume::Pointer volume_;
};

constexpr Interpolation BSPLINES[]{
    Interpolation::QuadraticBSpline, Interpolation::CubicBSpline};

// Mean of the max filter over a grid of points with the given x position
auto MeanMax(LineGenerator& gen, const Volume::Pointer& v, double x) -> double
{
    double sum{0};
    std::size_t count{0};
    for (int z = 4; z < BIG - 4; z++) {
        for (int y = 4; y < BIG - 4; y++) {
            auto n = gen.compute(v, {x, y + 0.0, z + 0.0}, {{1, 0, 0}});
            sum += *std::max_element(n.begin(), n.end());
            count++;
        }
    }
    return sum / static_cast<double>(count);
}
}  // namespace

TEST_F(BSplineInterpolation, PreservesConstantsAndGradients)
{
    makeVolume([](int x, int y, int z) {
        return std::uint16_t(1000 + 100 * x + 30 * y + 10 * z);
    });
    for (const auto i : BSPLINES) {
        for (const cv::Vec3d p : {cv::Vec3d{10, 10, 10}, {10.3, 11.5, 12.8}}) {
            const auto exact = 1000 + 100 * p[0] + 30 * p[1] + 10 * p[2];
            EXPECT_NEAR(at(i, p), exact, 0.5);
        }
    }
}

TEST_F(BSplineInterpolation, KernelWeights)
{
    // A single bright voxel reveals the kernel
    constexpr double PEAK{64000};
    makeVolume([](int x, int y, int z) {
        return std::uint16_t(x == 10 and y == 10 and z == 10 ? PEAK : 0);
    });
    const auto quad = Interpolation::QuadraticBSpline;
    EXPECT_NEAR(at(quad, {10, 10, 10}), PEAK * 0.75 * 0.75 * 0.75, 0.5);
    EXPECT_NEAR(at(quad, {11, 10, 10}), PEAK * 0.125 * 0.75 * 0.75, 0.5);
    EXPECT_NEAR(at(quad, {12, 10, 10}), 0, 0.5);

    const auto cubic = Interpolation::CubicBSpline;
    constexpr double C{2.0 / 3.0};
    EXPECT_NEAR(at(cubic, {10, 10, 10}), PEAK * C * C * C, 0.5);
    EXPECT_NEAR(at(cubic, {11, 10, 10}), PEAK / 6 * C * C, 0.5);
    EXPECT_NEAR(at(cubic, {12, 10, 10}), 0, 0.5);
}

TEST_F(BSplineInterpolation, OutOfBoundsIsZero)
{
    makeVolume([](int, int, int) { return std::uint16_t(1000); });
    for (const auto i : BSPLINES) {
        EXPECT_EQ(at(i, {-0.6, 3, 3}), 0);
        EXPECT_EQ(at(i, {3, 3, BIG + 0.1}), 0);
    }
}

// Trilinear smooths noise by an amount that depends on where a sample lands
// between voxels, so the max filter over pure noise is brighter on voxel
// centers. B-splines smooth by nearly the same amount everywhere.
TEST_F(BSplineInterpolation, ReducesPhaseDependenceOfMaxFilter)
{
    std::mt19937 rng(7);
    std::normal_distribution<double> noise(30000, 1000);
    makeVolume([&](int, int, int) { return std::uint16_t(noise(rng)); });

    LineGenerator gen;
    gen.setSamplingRadius(7);
    auto phaseBias = [&](Interpolation i) {
        gen.setInterpolation(i);
        return MeanMax(gen, volume_, 15) - MeanMax(gen, volume_, 15.5);
    };
    const auto trilinear = phaseBias(Interpolation::Trilinear);
    const auto quadratic = phaseBias(Interpolation::QuadraticBSpline);
    const auto cubic = phaseBias(Interpolation::CubicBSpline);
    EXPECT_GT(trilinear, 300);
    EXPECT_LT(std::abs(quadratic), 0.25 * trilinear);
    EXPECT_LT(std::abs(cubic), 0.1 * trilinear);
}
