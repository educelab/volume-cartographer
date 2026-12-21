#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "vc/core/filesystem.hpp"
#include "vc/core/neighborhood/CuboidGenerator.hpp"
#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/types/Volume.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/texturing/CompositeTexture.hpp"
#include "vc/texturing/IntegralTexture.hpp"
#include "vc/texturing/LayerTexture.hpp"

namespace vc = volcart;
namespace vct = volcart::texturing;
namespace fs = volcart::filesystem;

namespace
{
constexpr int SIZE{24};
constexpr int OWN_Z{10};
constexpr int OTHER_Z{14};
constexpr std::uint16_t BACKGROUND{100};
constexpr std::uint16_t OWN{1000};
constexpr std::uint16_t OTHER{5000};
constexpr float INF{std::numeric_limits<float>::infinity()};

/**
 * A dim layer at OWN_Z with a bright layer 4 voxels above it. The PPM follows
 * the dim layer. Columns x >= 4 know about the bright layer.
 */
class AdaptiveNeighborhood : public testing::Test
{
protected:
    void SetUp() override
    {
        dir = fs::temp_directory_path() / "vc_adaptive_neighborhood_test";
        fs::remove_all(dir);
        fs::create_directories(dir);
        volume = vc::Volume::New(dir, "test", "test");
        volume->setSliceWidth(SIZE);
        volume->setSliceHeight(SIZE);
        volume->setNumberOfSlices(SIZE);
        for (int z = 0; z < SIZE; z++) {
            auto value = BACKGROUND;
            if (z == OWN_Z) {
                value = OWN;
            } else if (z == OTHER_Z) {
                value = OTHER;
            }
            volume->setSliceData(
                z, cv::Mat(SIZE, SIZE, CV_16UC1, cv::Scalar(value)));
        }

        ppm = vc::PerPixelMap::New(8, 8);
        clearance = cv::Mat(8, 8, CV_32FC2, cv::Scalar(INF, INF));
        for (const auto [y, x] : vc::range2D(8, 8)) {
            ppm->getMapping(y, x) = {x + 8.0, y + 8.0, OWN_Z, 0, 0, 1};
            if (x >= 4) {
                clearance.at<cv::Vec2f>(y, x)[1] = OTHER_Z - OWN_Z;
            }
        }

        line = vc::LineGenerator::New();
        line->setSamplingRadius(5);
    }

    void TearDown() override { fs::remove_all(dir); }

    fs::path dir;
    vc::Volume::Pointer volume;
    vc::PerPixelMap::Pointer ppm;
    cv::Mat clearance;
    vc::LineGenerator::Pointer line;
};
}  // namespace

TEST_F(AdaptiveNeighborhood, CompositeUnchangedUnlessEnabled)
{
    // A clearance map on the PPM alone changes nothing
    ppm->setClearanceMap(clearance);
    vct::CompositeTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    auto image = texture.compute().at(0);
    for (const auto [y, x] : vc::range2D(8, 8)) {
        EXPECT_EQ(image.at<std::uint16_t>(y, x), OTHER);
    }
}

TEST_F(AdaptiveNeighborhood, CompositeStopsBeforeNextSurface)
{
    vct::CompositeTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    ppm->setClearanceMap(clearance);
    texture.setAdaptiveNeighborhood(true);
    auto image = texture.compute().at(0);
    for (const auto [y, x] : vc::range2D(8, 8)) {
        EXPECT_EQ(image.at<std::uint16_t>(y, x), x >= 4 ? OWN : OTHER);
    }
}

TEST_F(AdaptiveNeighborhood, ClearanceMapSetOnAlgorithm)
{
    // The PPM carries no clearance map of its own
    vct::CompositeTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    texture.setAdaptiveNeighborhood(true);
    EXPECT_THROW(texture.compute(), std::runtime_error);

    texture.setClearanceMap(clearance);
    auto image = texture.compute().at(0);
    for (const auto [y, x] : vc::range2D(8, 8)) {
        EXPECT_EQ(image.at<std::uint16_t>(y, x), x >= 4 ? OWN : OTHER);
    }
    EXPECT_TRUE(ppm->clearanceMap().empty());

    // A map of the wrong size is rejected
    texture.setClearanceMap(cv::Mat(2, 2, CV_32FC2, cv::Scalar::all(1)));
    EXPECT_THROW(texture.compute(), std::runtime_error);
}

TEST_F(AdaptiveNeighborhood, CompositeCuboid)
{
    auto cuboid = vc::CuboidGenerator::New();
    cuboid->setSamplingRadius(5, 1, 1);

    vct::CompositeTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(cuboid);
    ppm->setClearanceMap(clearance);
    texture.setAdaptiveNeighborhood(true);
    auto image = texture.compute().at(0);
    for (const auto [y, x] : vc::range2D(8, 8)) {
        EXPECT_EQ(image.at<std::uint16_t>(y, x), x >= 4 ? OWN : OTHER);
    }
}

TEST_F(AdaptiveNeighborhood, MinimumRadiusIsKept)
{
    // Touching surfaces: the limit falls back on the minimum radius
    clearance.setTo(cv::Scalar(INF, 0.5F));

    vct::LayerTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    ppm->setClearanceMap(clearance);
    texture.setAdaptiveNeighborhood(true);
    texture.setMinimumRadius(2);
    auto layers = texture.compute();

    // Offsets -5..5: index 7 is +2, index 8 is +3
    ASSERT_EQ(layers.size(), 11);
    EXPECT_EQ(layers[7].at<std::uint16_t>(0, 0), BACKGROUND);
    EXPECT_EQ(layers[8].at<std::uint16_t>(0, 0), 0);
}

TEST_F(AdaptiveNeighborhood, LayersBeyondLimitAreEmpty)
{
    for (const auto eager : {false, true}) {
        vct::LayerTexture texture;
        texture.setVolume(volume);
        texture.setPerPixelMap(ppm);
        texture.setGenerator(line);
        ppm->setClearanceMap(clearance);
        texture.setAdaptiveNeighborhood(true);
        texture.setEagerMode(eager);
        texture.setEagerCache(true);
        auto layers = texture.compute();

        // Limit is 4 / 2 - 0.5 = 1.5: offsets -5..1 are kept
        ASSERT_EQ(layers.size(), 11);
        EXPECT_EQ(layers[5].at<std::uint16_t>(0, 7), OWN);
        EXPECT_EQ(layers[6].at<std::uint16_t>(0, 7), BACKGROUND);
        EXPECT_EQ(layers[7].at<std::uint16_t>(0, 7), 0);
        EXPECT_EQ(layers[9].at<std::uint16_t>(0, 7), 0);
        EXPECT_EQ(layers[0].at<std::uint16_t>(0, 7), BACKGROUND);
        // Unlimited column
        EXPECT_EQ(layers[9].at<std::uint16_t>(0, 0), OTHER);
    }
}

TEST_F(AdaptiveNeighborhood, IntegralExcludesNextSurface)
{
    vct::IntegralTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    ppm->setClearanceMap(clearance);
    texture.setAdaptiveNeighborhood(true);
    auto image = texture.compute().at(0);

    // Output is min-max normalized
    EXPECT_NEAR(image.at<float>(0, 0), 1.F, 1e-6);
    EXPECT_NEAR(image.at<float>(0, 7), 0.F, 1e-6);
}

TEST_F(AdaptiveNeighborhood, RequiresClearanceMap)
{
    vct::CompositeTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    texture.setAdaptiveNeighborhood(true);
    EXPECT_THROW(texture.compute(), std::runtime_error);
}
