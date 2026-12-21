#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "vc/core/filesystem.hpp"
#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/types/Volume.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/texturing/CompositeTexture.hpp"
#include "vc/texturing/LayerTexture.hpp"
#include "vc/texturing/UnmixedTexture.hpp"

namespace vc = volcart;
namespace vct = volcart::texturing;
namespace fs = volcart::filesystem;

namespace
{
constexpr int SIZE{40};
constexpr double OWN_Z{16};
constexpr double SIGMA{1.5};
constexpr double BACKGROUND{500};
constexpr double OWN{10000};
constexpr double OTHER{20000};
constexpr float INF{std::numeric_limits<float>::infinity()};

/**
 * Two blurred layers which run together across the volume: a dim layer at
 * OWN_Z and a bright one above it, 12 voxels away at x = 0 and touching at
 * the far side. The PPM follows the dim layer along one row.
 */
class UnmixedTexture : public testing::Test
{
protected:
    static auto Gap(double x) -> double { return 12.0 - 0.3 * x; }

    void SetUp() override
    {
        dir = fs::temp_directory_path() / "vc_unmixed_texture_test";
        fs::remove_all(dir);
        fs::create_directories(dir);
        volume = vc::Volume::New(dir, "test", "test");
        volume->setSliceWidth(SIZE);
        volume->setSliceHeight(SIZE);
        volume->setNumberOfSlices(SIZE);
        for (int z = 0; z < SIZE; z++) {
            cv::Mat slice(SIZE, SIZE, CV_16UC1);
            for (const auto [y, x] : vc::range2D(SIZE, SIZE)) {
                const auto a = (z - OWN_Z) / SIGMA;
                const auto b = (z - OWN_Z - Gap(x)) / SIGMA;
                const auto value = BACKGROUND + OWN * std::exp(-0.5 * a * a) +
                                   OTHER * std::exp(-0.5 * b * b);
                slice.at<std::uint16_t>(y, x) =
                    static_cast<std::uint16_t>(std::round(value));
            }
            volume->setSliceData(z, slice);
        }

        ppm = vc::PerPixelMap::New(1, SIZE);
        clearance = cv::Mat(1, SIZE, CV_32FC2, cv::Scalar(INF, INF));
        for (int x = 0; x < SIZE; x++) {
            ppm->getMapping(0, x) = {double(x), 20, OWN_Z, 0, 0, 1};
            clearance.at<cv::Vec2f>(0, x)[1] = static_cast<float>(Gap(x));
        }

        line = vc::LineGenerator::New();
        line->setSamplingRadius(6);
    }

    void TearDown() override { fs::remove_all(dir); }

    fs::path dir;
    vc::Volume::Pointer volume;
    vc::PerPixelMap::Pointer ppm;
    cv::Mat clearance;
    vc::LineGenerator::Pointer line;
};
}  // namespace

TEST_F(UnmixedTexture, RecoversOwnLayerWhereResolvable)
{
    vct::UnmixedTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    ppm->setClearanceMap(clearance);
    texture.setLayerSigma(SIGMA);
    auto image = texture.compute().at(0);

    // Down to a gap of three sigmas, the bright layer is removed
    for (int x = 0; x < SIZE; x++) {
        if (Gap(x) >= 3 * SIGMA) {
            EXPECT_NEAR(image.at<std::uint16_t>(0, x), OWN + BACKGROUND, 1500)
                << "gap " << Gap(x);
        }
    }
}

TEST_F(UnmixedTexture, SplitsCoincidentLayersEvenly)
{
    vct::UnmixedTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    ppm->setClearanceMap(clearance);
    texture.setLayerSigma(SIGMA);
    auto image = texture.compute().at(0);

    // Gap is ~0.3 voxels at the last pixel: half the combined ridge
    const auto expected = (OWN + OTHER) / 2 + BACKGROUND;
    EXPECT_NEAR(image.at<std::uint16_t>(0, SIZE - 1), expected, 1500);
}

TEST_F(UnmixedTexture, BeatsFixedNeighborhood)
{
    vct::CompositeTexture composite;
    composite.setVolume(volume);
    composite.setPerPixelMap(ppm);
    composite.setGenerator(line);
    auto fixed = composite.compute().at(0);

    vct::UnmixedTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    ppm->setClearanceMap(clearance);
    texture.setLayerSigma(SIGMA);
    auto image = texture.compute().at(0);

    // Gap of 4.5 voxels: the max filter returns the bright layer
    const int x = 25;
    EXPECT_GT(fixed.at<std::uint16_t>(0, x), 0.9 * OTHER);
    EXPECT_LT(image.at<std::uint16_t>(0, x), 1.15 * (OWN + BACKGROUND));
}

TEST_F(UnmixedTexture, EstimatesLayerSigma)
{
    // Only the far-apart pixels count as isolated
    clearance.setTo(cv::Scalar(INF, INF));
    cv::Mat mask = cv::Mat::zeros(1, SIZE, CV_8UC1);
    mask.at<std::uint8_t>(0, 0) = 255;
    ppm->setMask(mask);
    line->setSamplingRadius(4);

    vct::UnmixedTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    ppm->setClearanceMap(clearance);
    texture.compute();

    EXPECT_NEAR(texture.usedLayerSigma(), SIGMA, 0.15);
}

TEST_F(UnmixedTexture, SingleLayerWithoutClearance)
{
    cv::Mat mask = cv::Mat::zeros(1, SIZE, CV_8UC1);
    mask.at<std::uint8_t>(0, 0) = 255;
    ppm->setMask(mask);
    line->setSamplingRadius(4);

    vct::UnmixedTexture texture;
    texture.setVolume(volume);
    texture.setPerPixelMap(ppm);
    texture.setGenerator(line);
    texture.setLayerSigma(SIGMA);
    auto image = texture.compute().at(0);

    EXPECT_NEAR(image.at<std::uint16_t>(0, 0), OWN + BACKGROUND, 500);
}

TEST_F(UnmixedTexture, UnmixNeighborhoodRemovesNeighbor)
{
    vct::CompositeTexture composite;
    composite.setVolume(volume);
    composite.setPerPixelMap(ppm);
    composite.setGenerator(line);
    composite.setUnmixNeighborhood(true);
    composite.setLayerSigma(SIGMA);

    // Needs a clearance map
    EXPECT_THROW(composite.compute(), std::runtime_error);

    composite.setClearanceMap(clearance);
    auto image = composite.compute().at(0);

    // Down to a gap of three sigmas, the max filter finds the own layer
    for (int x = 0; x < SIZE; x++) {
        if (Gap(x) >= 3 * SIGMA) {
            EXPECT_NEAR(image.at<std::uint16_t>(0, x), OWN + BACKGROUND, 1500)
                << "gap " << Gap(x);
        }
    }
}

TEST_F(UnmixedTexture, UnmixNeighborhoodEstimatesLayerSigma)
{
    // Isolated pixels to estimate from
    for (int x = 0; x < 5; x++) {
        clearance.at<cv::Vec2f>(0, x)[1] = INF;
    }
    vct::CompositeTexture composite;
    composite.setVolume(volume);
    composite.setPerPixelMap(ppm);
    composite.setGenerator(line);
    composite.setClearanceMap(clearance);
    composite.setUnmixNeighborhood(true);
    composite.compute();
    EXPECT_GT(composite.usedLayerSigma(), 0);
    EXPECT_EQ(composite.layerSigma(), 0);
}

TEST_F(UnmixedTexture, UnmixNeighborhoodLayers)
{
    vct::LayerTexture::Texture results[2];
    for (const auto eager : {false, true}) {
        vct::LayerTexture layers;
        layers.setVolume(volume);
        layers.setPerPixelMap(ppm);
        layers.setGenerator(line);
        layers.setClearanceMap(clearance);
        layers.setUnmixNeighborhood(true);
        layers.setLayerSigma(SIGMA);
        layers.setEagerMode(eager);
        layers.setEagerCache(true);
        results[eager ? 1 : 0] = layers.compute();
    }

    // Both modes give the same stack
    ASSERT_EQ(results[0].size(), results[1].size());
    for (std::size_t i = 0; i < results[0].size(); i++) {
        EXPECT_EQ(cv::norm(results[0][i], results[1][i], cv::NORM_INF), 0);
    }

    // Gap of 4.5 voxels: the bright layer is gone from the whole stack
    const int x = 25;
    for (const auto& layer : results[0]) {
        EXPECT_LT(layer.at<std::uint16_t>(0, x), 1.15 * (OWN + BACKGROUND));
    }
}
