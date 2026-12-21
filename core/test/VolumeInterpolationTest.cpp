#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "vc/core/filesystem.hpp"
#include "vc/core/types/Volume.hpp"

using namespace volcart;
namespace fs = volcart::filesystem;

namespace
{
constexpr int W{12};
constexpr int H{10};
constexpr int D{9};

// The original trilinear implementation, reading every voxel through
// intensityAt(). interpolateAt() must match it exactly.
auto Reference(const Volume& v, double x, double y, double z) -> std::uint16_t
{
    if (not v.isInBounds(x, y, z)) {
        return 0;
    }
    double intPart{};
    const double dx = std::modf(x, &intPart);
    const auto x0 = static_cast<int>(intPart);
    const int x1 = x0 + 1;
    const double dy = std::modf(y, &intPart);
    const auto y0 = static_cast<int>(intPart);
    const int y1 = y0 + 1;
    const double dz = std::modf(z, &intPart);
    const auto z0 = static_cast<int>(intPart);
    const int z1 = z0 + 1;

    const auto c00 =
        v.intensityAt(x0, y0, z0) * (1 - dx) + v.intensityAt(x1, y0, z0) * dx;
    const auto c01 =
        v.intensityAt(x0, y0, z1) * (1 - dx) + v.intensityAt(x1, y0, z1) * dx;
    const auto c10 =
        v.intensityAt(x0, y1, z0) * (1 - dx) + v.intensityAt(x1, y1, z0) * dx;
    const auto c11 =
        v.intensityAt(x0, y1, z1) * (1 - dx) + v.intensityAt(x1, y1, z1) * dx;
    const auto c0 = c00 * (1 - dy) + c10 * dy;
    const auto c1 = c01 * (1 - dy) + c11 * dy;
    return static_cast<std::uint16_t>(cvRound(c0 * (1 - dz) + c1 * dz));
}

class VolumeInterpolation : public testing::Test
{
protected:
    void SetUp() override
    {
        dir_ = fs::temp_directory_path() / "vc_volume_interp_test";
        fs::remove_all(dir_);
        fs::create_directories(dir_);
        volume_ = Volume::New(dir_, "test", "test");
        volume_->setSliceWidth(W);
        volume_->setSliceHeight(H);
        volume_->setNumberOfSlices(D);
        std::mt19937 rng(3);
        std::uniform_int_distribution<int> value(0, 65535);
        for (int z = 0; z < D; z++) {
            cv::Mat slice(H, W, CV_16UC1);
            for (int y = 0; y < H; y++) {
                for (int x = 0; x < W; x++) {
                    slice.at<std::uint16_t>(y, x) = value(rng);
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

TEST_F(VolumeInterpolation, MatchesReferenceEverywhere)
{
    // Covers the interior, the last voxel on each axis, and outside the volume
    std::mt19937 rng(5);
    std::uniform_real_distribution<double> x(-1, W + 1);
    std::uniform_real_distribution<double> y(-1, H + 1);
    std::uniform_real_distribution<double> z(-1, D + 1);
    for (int i = 0; i < 20000; i++) {
        const cv::Vec3d p{x(rng), y(rng), z(rng)};
        ASSERT_EQ(
            volume_->interpolateAt(p), Reference(*volume_, p[0], p[1], p[2]))
            << "at " << p;
    }
}

TEST_F(VolumeInterpolation, MatchesReferenceOnVoxelsAndEdges)
{
    for (int z = 0; z < D; z++) {
        for (int y = 0; y < H; y++) {
            for (int x = 0; x < W; x++) {
                for (const auto d : {0.0, 0.5, 0.999}) {
                    ASSERT_EQ(
                        volume_->interpolateAt(x + d, y + d, z + d),
                        Reference(*volume_, x + d, y + d, z + d));
                }
            }
        }
    }
}

namespace
{
constexpr std::array ALL_MODES{
    Interpolation::Trilinear, Interpolation::NearestNeighbor,
    Interpolation::QuadraticBSpline, Interpolation::CubicBSpline};
}  // namespace

// Memory-mapped slices aren't refcounted, so with one slice cached, loading a
// slice can unmap another that a kernel is still reading
TEST_F(VolumeInterpolation, OneCachedMappedSlice)
{
    for (int z = 0; z < D; z++) {
        volume_->setSliceData(z, volume_->getSliceDataCopy(z), false);
    }
    volume_->cachePurge();

    std::mt19937 rng(11);
    std::uniform_real_distribution<double> x(0, W);
    std::uniform_real_distribution<double> y(0, H);
    std::uniform_real_distribution<double> z(0, D);
    std::vector<cv::Vec3d> points;
    std::vector<std::uint16_t> expected;
    for (int i = 0; i < 500; i++) {
        points.emplace_back(x(rng), y(rng), z(rng));
        for (const auto mode : ALL_MODES) {
            expected.push_back(volume_->interpolateAt(points.back(), mode));
        }
    }

    volume_->cachePurge();
    volume_->setCacheCapacity(1);
    std::size_t idx{0};
    for (const auto& p : points) {
        for (const auto mode : ALL_MODES) {
            ASSERT_EQ(volume_->interpolateAt(p, mode), expected[idx++])
                << "at " << p << ", mode " << static_cast<int>(mode);
        }
    }
}

// A slice that fails to load reads as zeros rather than crashing
TEST_F(VolumeInterpolation, MissingSliceReadsAsZeros)
{
    constexpr int MISSING{4};
    volume_->setSliceData(MISSING, cv::Mat::zeros(H, W, CV_16UC1));
    const cv::Vec3d p{5.3, 4.6, MISSING + 0.2};
    std::vector<std::uint16_t> expected;
    for (const auto mode : ALL_MODES) {
        expected.push_back(volume_->interpolateAt(p, mode));
    }

    fs::remove(volume_->getSlicePath(MISSING));
    volume_->cachePurge();
    for (std::size_t i = 0; i < ALL_MODES.size(); i++) {
        EXPECT_EQ(volume_->interpolateAt(p, ALL_MODES[i]), expected[i])
            << "mode " << static_cast<int>(ALL_MODES[i]);
    }
    EXPECT_EQ(volume_->intensityAt(5, 5, MISSING), 0);
}

namespace
{
constexpr int SIZE{24};

// A SIZE^3 volume filled from fn(x, y, z)
class VolumeKernels : public testing::Test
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
        dir_ = fs::temp_directory_path() / "vc_volume_kernels_test";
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
                    slice.at<std::uint16_t>(y, x) = fn(x, y, z);
                }
            }
            volume_->setSliceData(z, slice);
        }
    }

    auto at(Interpolation i, const cv::Vec3d& p) const -> double
    {
        return volume_->interpolateAt(p, i);
    }

    fs::path dir_;
    Volume::Pointer volume_;
};

constexpr Interpolation BSPLINES[]{
    Interpolation::QuadraticBSpline, Interpolation::CubicBSpline};
}  // namespace

TEST_F(VolumeKernels, TrilinearIsTheDefault)
{
    makeVolume([](int x, int y, int z) {
        return std::uint16_t(x * 1000 + y * 10 + z);
    });
    const cv::Vec3d p{3.3, 4.6, 5.2};
    EXPECT_EQ(at(Interpolation::Trilinear, p), volume_->interpolateAt(p));
}

TEST_F(VolumeKernels, NearestNeighbor)
{
    makeVolume([](int x, int y, int z) {
        return std::uint16_t(x * 1000 + y * 10 + z);
    });
    const auto nn = Interpolation::NearestNeighbor;
    EXPECT_EQ(at(nn, {3.4, 4.6, 5.2}), 3 * 1000 + 5 * 10 + 5);
    EXPECT_EQ(at(nn, {-0.6, 3, 3}), 0);
    EXPECT_EQ(at(nn, {3, -0.4, 3}), 0);
    EXPECT_EQ(at(nn, {SIZE - 0.4, 3, 3}), 0);
}

TEST_F(VolumeKernels, PreservesConstantsAndGradients)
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

TEST_F(VolumeKernels, KernelWeights)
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

TEST_F(VolumeKernels, OutOfBoundsIsZero)
{
    makeVolume([](int, int, int) { return std::uint16_t(1000); });
    for (const auto i : BSPLINES) {
        EXPECT_EQ(at(i, {-0.6, 3, 3}), 0);
        EXPECT_EQ(at(i, {3, 3, SIZE + 0.1}), 0);
    }
}

// A layer thinner than a voxel reads dimmer when it sits between voxel centers
// than on one. Nearest and trilinear keep the full dip; B-splines spread each
// sample over more voxels, which shrinks it. Expected drops are from the
// kernel weights for a Gaussian layer with sigma 0.6 voxels.
TEST_F(VolumeKernels, ThinLayerPeakDependsOnPosition)
{
    constexpr double BASE{1000};
    constexpr double PEAK{40000};
    constexpr double SIGMA{0.6};
    auto drop = [&](Interpolation i) {
        auto peakAt = [&](double c) {
            makeVolume([&](int x, int, int) {
                const auto d = (x - c) / SIGMA;
                return std::uint16_t(BASE + PEAK * std::exp(-0.5 * d * d));
            });
            return at(i, {c, 10, 10}) - BASE;
        };
        return 1 - peakAt(10.5) / peakAt(10);
    };
    EXPECT_NEAR(drop(Interpolation::NearestNeighbor), 0.293, 0.01);
    EXPECT_NEAR(drop(Interpolation::Trilinear), 0.293, 0.01);
    EXPECT_NEAR(drop(Interpolation::QuadraticBSpline), 0.130, 0.01);
    EXPECT_NEAR(drop(Interpolation::CubicBSpline), 0.095, 0.01);
}
