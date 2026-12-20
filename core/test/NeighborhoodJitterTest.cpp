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
constexpr int SIZE{32};

class NeighborhoodJitter : public testing::Test
{
protected:
    void TearDown() override
    {
        if (not dir_.empty()) {
            fs::remove_all(dir_);
        }
    }

    // Fill a SIZE^3 volume, slice by slice, from fn(x, y, z)
    template <class Fn>
    void makeVolume(Fn fn)
    {
        dir_ = fs::temp_directory_path() / "vc_neighborhood_jitter_test";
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

    fs::path dir_;
    Volume::Pointer volume_;
};

// Mean of the max filter over a grid of points with the given x position
auto MeanMax(LineGenerator& gen, const Volume::Pointer& v, double x) -> double
{
    double sum{0};
    std::size_t count{0};
    for (int z = 4; z < SIZE - 4; z++) {
        for (int y = 4; y < SIZE - 4; y++) {
            auto n = gen.compute(v, {x, y + 0.0, z + 0.0}, {{1, 0, 0}});
            sum += *std::max_element(n.begin(), n.end());
            count++;
        }
    }
    return sum / static_cast<double>(count);
}
}  // namespace

TEST_F(NeighborhoodJitter, OffByDefault)
{
    LineGenerator gen;
    EXPECT_EQ(gen.samplingJitter(), 0.0);
    EXPECT_THROW(gen.setSamplingJitter(-0.1), std::invalid_argument);
}

TEST_F(NeighborhoodJitter, BoundedAndReproducible)
{
    // Trilinear sampling of a ramp is exact, so values reveal positions
    makeVolume([](int x, int, int) { return std::uint16_t(100 * x); });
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

TEST_F(NeighborhoodJitter, CuboidIsJittered)
{
    makeVolume([](int x, int, int) { return std::uint16_t(100 * x); });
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

// Without jitter, the max filter over pure noise is brighter when samples land
// on voxel centers than between them, which is what draws moiré in textures
TEST_F(NeighborhoodJitter, RemovesPhaseDependenceOfMaxFilter)
{
    std::mt19937 rng(7);
    std::normal_distribution<double> noise(30000, 1000);
    makeVolume([&](int, int, int) { return std::uint16_t(noise(rng)); });

    LineGenerator gen;
    gen.setSamplingRadius(7);
    const auto plain = MeanMax(gen, volume_, 15) - MeanMax(gen, volume_, 15.5);
    EXPECT_GT(plain, 300);

    gen.setSamplingJitter(0.5);
    const auto jittered =
        MeanMax(gen, volume_, 15) - MeanMax(gen, volume_, 15.5);
    EXPECT_LT(std::abs(jittered), 100);
}
