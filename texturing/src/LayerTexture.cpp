#include "vc/texturing/LayerTexture.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>

#include <opencv2/core.hpp>

#include "Clearance.hpp"
#include "LayerModel.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/core/util/Logging.hpp"

using namespace volcart;
using namespace volcart::texturing;

auto LayerTexture::New() -> Pointer { return std::make_shared<LayerTexture>(); }

void LayerTexture::setGenerator(LineGenerator::Pointer g)
{
    gen_ = std::move(g);
}

void LayerTexture::setEagerMode(const bool enable) { eager_ = enable; }

auto LayerTexture::getEagerMode() const -> bool { return eager_; }

void LayerTexture::setEagerCache(const bool enable) { eagerCache_ = enable; }

auto LayerTexture::getEagerCache() const -> bool { return eagerCache_; }

auto LayerTexture::compute() -> Texture
{
    // Setup
    result_.clear();
    cv::Mat clearance;
    if (adaptive_ or unmix_) {
        clearance = detail::ResolveClearanceMap(clearance_, *ppm_, true);
    }
    const auto limits = adaptive_ ? clearance : cv::Mat{};
    std::size_t numCompleted{0};
    const auto height = static_cast<int>(ppm_->height());
    const auto width = static_cast<int>(ppm_->width());

    // Get the mappings
    auto mappings = ppm_->getMappingCoords();

    // Sort the mappings by Z-value
    std::sort(
        mappings.begin(), mappings.end(),
        [&](const auto& lhs, const auto& rhs) {
            return (*ppm_)(lhs.y, lhs.x)[2] < (*ppm_)(rhs.y, rhs.x)[2];
        });

    // Layers beyond a pixel's sample range belong to another surface and
    // are left empty
    const auto offsets = gen_->offsets();

    // Layer model for unmixing
    std::optional<detail::LayerModel> layers;
    if (unmix_) {
        usedLayerSigma_ = layerSigma_ > 0 ? layerSigma_
                                          : detail::EstimateLayerSigma(
                                                *ppm_, vol_, gen_, clearance);
        Logger()->debug("[LayerTexture] Layer sigma: {}", usedLayerSigma_);
        layers.emplace(offsets, usedLayerSigma_, splitPenalty_);
    }

    // Generate the images
    progressStarted();
    // Eager mode: Iterate the layer stack
    if (eager_) {
        Logger()->debug("[LayerTexture] Starting layer generation (eager)");
        // Unmixing needs each pixel's whole profile: fit the neighbors first
        cv::Mat neighbors;
        if (layers) {
            neighbors = cv::Mat(height, width, CV_64FC2, cv::Scalar::all(0));
            for (const auto [y, x] : mappings) {
                const auto yy = static_cast<int>(y);
                const auto xx = static_cast<int>(x);
                const auto& c = clearance.at<cv::Vec2f>(yy, xx);
                if (not layers->hasNeighbors(c)) {
                    continue;
                }
                const auto& m = ppm_->getMapping(y, x);
                const auto n = gen_->compute(
                    vol_, {m[0], m[1], m[2]}, {cv::Vec3d{m[3], m[4], m[5]}});
                const auto f = layers->fit(detail::SliceMeans(n, 1), c);
                neighbors.at<cv::Vec2d>(yy, xx) = cv::Vec2d{f[1], f[2]};
            }
        }
        // Iterate over the output offsets
        for (std::size_t it = 0; it < offsets.size(); it++) {
            cv::Mat result = cv::Mat::zeros(height, width, CV_16UC1);
            // Precompute base progress for this layer
            const auto baseProgress = it * mappings.size();
            // Iterate over the pixels
            for (const auto [idx, coord] : enumerate(mappings)) {
                progressUpdated((idx + baseProgress) / offsets.size());
                // Get the mapping position
                const auto [y, x] = coord;
                const auto& m = ppm_->getMapping(y, x);
                const cv::Vec3d pos{m[0], m[1], m[2]};
                const cv::Vec3d normal{m[3], m[4], m[5]};
                const auto [first, last] = detail::SampleRange(
                    limits, y, x, offsets, clearanceMargin_, minRadius_);
                if (it < first or it >= last) {
                    continue;
                }

                // Interpolate the pixel
                const auto yy = static_cast<int>(y);
                const auto xx = static_cast<int>(x);
                auto v = gen_->computeAt(vol_, pos, normal, it);
                if (layers) {
                    v = detail::LayerModel::Subtract(
                        v, layers->neighbors(
                               neighbors.at<cv::Vec2d>(yy, xx),
                               clearance.at<cv::Vec2f>(yy, xx), it));
                }
                result.at<std::uint16_t>(yy, xx) = v;
            }

            // Notify that the image is complete
            numCompleted += 1;
            imageComplete.send(it, offsets.size(), result);
            if (eagerCache_) {
                result_.reserve(offsets.size());
                result_.emplace_back(result);
            }
        }
    }
    // Regular mode: Iterate the pixel stack
    else {
        Logger()->debug("[LayerTexture] Starting layer generation");
        // Preallocate output images
        for (std::size_t i = 0; i < gen_->extents()[0]; i++) {
            result_.emplace_back(cv::Mat::zeros(height, width, CV_16UC1));
        }
        for (const auto [idx, coord] : enumerate(mappings)) {
            progressUpdated(idx);

            // Generate the neighborhood
            const auto [y, x] = coord;
            const auto& m = ppm_->getMapping(y, x);
            const cv::Vec3d pos{m[0], m[1], m[2]};
            const cv::Vec3d normal{m[3], m[4], m[5]};
            auto neighborhood = gen_->compute(vol_, pos, {normal});
            const auto yy = static_cast<int>(y);
            const auto xx = static_cast<int>(x);

            // Remove the neighboring layers
            if (layers) {
                layers->unmix(neighborhood, 1, clearance.at<cv::Vec2f>(yy, xx));
            }

            // Assign to the output images
            const auto [first, last] = detail::SampleRange(
                limits, y, x, offsets, clearanceMargin_, minRadius_);
            for (const auto [it, v] : enumerate(neighborhood)) {
                if (it < first or it >= last) {
                    continue;
                }
                result_.at(it).at<std::uint16_t>(yy, xx) = v;
            }
        }
        numCompleted = result_.size();
    }
    progressComplete();
    Logger()->debug("[LayerTexture] Generated {} layers", numCompleted);
    return result_;
}