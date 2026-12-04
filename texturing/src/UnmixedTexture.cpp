#include "vc/texturing/UnmixedTexture.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "Clearance.hpp"
#include "LayerModel.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/core/util/Logging.hpp"

using namespace volcart;
using namespace volcart::texturing;

using Texture = UnmixedTexture::Texture;

auto UnmixedTexture::New() -> Pointer
{
    return std::make_shared<UnmixedTexture>();
}

void UnmixedTexture::setGenerator(LineGenerator::Pointer g)
{
    gen_ = std::move(g);
}

auto UnmixedTexture::compute() -> Texture
{
    if (not gen_) {
        throw std::runtime_error("Missing generator");
    }
    const auto offsets = gen_->offsets();

    // Setup
    result_.clear();
    const auto clearanceMap =
        detail::ResolveClearanceMap(clearance_, *ppm_, false);
    const auto height = static_cast<int>(ppm_->height());
    const auto width = static_cast<int>(ppm_->width());
    cv::Mat image = cv::Mat::zeros(height, width, CV_16UC1);

    // Layer model
    usedLayerSigma_ = layerSigma_ > 0 ? layerSigma_
                                      : detail::EstimateLayerSigma(
                                            *ppm_, vol_, gen_, clearanceMap);
    Logger()->debug("[UnmixedTexture] Layer sigma: {}", usedLayerSigma_);
    const detail::LayerModel model(offsets, usedLayerSigma_, splitPenalty_);

    // Get the mappings
    auto mappings = ppm_->getMappingCoords();

    // Sort the mappings by Z-value
    std::sort(
        mappings.begin(), mappings.end(),
        [&](const auto& lhs, const auto& rhs) {
            return (*ppm_)(lhs.y, lhs.x)[2] < (*ppm_)(rhs.y, rhs.x)[2];
        });

    // Iterate through the mappings
    constexpr auto INF = std::numeric_limits<float>::infinity();
    progressStarted();
    for (const auto [idx, coord] : enumerate(mappings)) {
        progressUpdated(idx);

        // Sample the profile
        const auto [y, x] = coord;
        const auto v = static_cast<int>(y);
        const auto u = static_cast<int>(x);
        const auto& m = ppm_->getMapping(y, x);
        const cv::Vec3d pos{m[0], m[1], m[2]};
        const cv::Vec3d normal{m[3], m[4], m[5]};
        const auto profile = gen_->compute(vol_, pos, {normal});

        // Fit the layers
        cv::Vec2f clearance{INF, INF};
        if (not clearanceMap.empty()) {
            clearance = clearanceMap.at<cv::Vec2f>(v, u);
        }
        const std::vector<double> samples(profile.begin(), profile.end());
        const auto fit = model.fit(samples, clearance);

        // Own layer on the local background
        const auto value = std::max(fit[0], 0.0) + fit[3];
        image.at<std::uint16_t>(v, u) = static_cast<std::uint16_t>(
            std::clamp(std::round(value), 0.0, 65535.0));
    }
    progressComplete();

    // Set output
    result_.push_back(image);

    return result_;
}
