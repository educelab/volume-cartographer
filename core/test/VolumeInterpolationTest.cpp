#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <random>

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
