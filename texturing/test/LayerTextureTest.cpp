#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>

#include "vc/core/filesystem.hpp"
#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/types/Volume.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/testing/TestingUtils.hpp"
#include "vc/texturing/LayerTexture.hpp"

namespace vc = volcart;
namespace vct = volcart::texturing;
namespace fs = volcart::filesystem;

namespace
{
constexpr int SIZE{16};
constexpr int LAYER_Z{8};

// A bright layer at LAYER_Z on a dim background, with a flat PPM through it
class LayerTextureSampling : public ::testing::Test
{
protected:
    void SetUp() override
    {
        dir_ = fs::temp_directory_path() / "vc_layer_texture_test";
        volume_ = vc::testing::MakeVolume(
            dir_, SIZE, SIZE, SIZE,
            [](int, int, int z) { return z == LAYER_Z ? 1000 : 100; });

        ppm_ = vc::PerPixelMap::New(4, 4);
        for (const auto [y, x] : vc::range2D(4, 4)) {
            ppm_->getMapping(y, x) = {x + 6.0, y + 6.0, LAYER_Z, 0, 0, 1};
        }
    }

    void TearDown() override { fs::remove_all(dir_); }

    auto render(const vc::LineGenerator::Pointer& gen, bool eager) const
    {
        vct::LayerTexture texture;
        texture.setVolume(volume_);
        texture.setPerPixelMap(ppm_);
        texture.setGenerator(gen);
        texture.setEagerMode(eager);
        texture.setEagerCache(true);
        return texture.compute();
    }

    fs::path dir_;
    vc::Volume::Pointer volume_;
    vc::PerPixelMap::Pointer ppm_;
};
}  // namespace

TEST_F(LayerTextureSampling, EagerMatchesRegular)
{
    auto line = vc::LineGenerator::New();
    line->setSamplingRadius(2);
    line->setInterpolation(vc::Interpolation::QuadraticBSpline);
    line->setSamplingJitter(0.5);

    const auto regular = render(line, false);
    const auto eager = render(line, true);
    ASSERT_EQ(regular.size(), 5);
    ASSERT_EQ(eager.size(), regular.size());
    for (std::size_t i = 0; i < regular.size(); i++) {
        EXPECT_EQ(cv::countNonZero(eager[i] != regular[i]), 0) << "layer " << i;
    }

    // Trilinear without jitter would read the layer exactly
    EXPECT_NE(eager[2].at<std::uint16_t>(0, 0), 1000);
}

// Eager mode places each layer at the generator's offsets in every direction
TEST_F(LayerTextureSampling, EagerMatchesRegularInEveryDirection)
{
    auto line = vc::LineGenerator::New();
    line->setSamplingRadius(2);
    line->setSamplingInterval(0.5);
    line->setSamplingJitter(0.3);
    for (const auto dir :
         {vc::Direction::Bidirectional, vc::Direction::Positive,
          vc::Direction::Negative}) {
        line->setSamplingDirection(dir);
        const auto regular = render(line, false);
        const auto eager = render(line, true);
        ASSERT_EQ(eager.size(), regular.size());
        ASSERT_EQ(regular.size(), line->offsets().size());
        for (std::size_t i = 0; i < regular.size(); i++) {
            EXPECT_EQ(cv::countNonZero(eager[i] != regular[i]), 0)
                << "direction " << static_cast<int>(dir) << ", layer " << i;
        }
    }
}
