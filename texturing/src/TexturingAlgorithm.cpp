#include "vc/texturing/TexturingAlgorithm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

using namespace volcart::texturing;

void TexturingAlgorithm::setPerPixelMap(PerPixelMap::Pointer ppm)
{
    ppm_ = std::move(ppm);
}

void TexturingAlgorithm::setVolume(Volume::Pointer vol)
{
    vol_ = std::move(vol);
}

void TexturingAlgorithm::setAdaptiveNeighborhood(bool b) { adaptive_ = b; }

auto TexturingAlgorithm::adaptiveNeighborhood() const -> bool
{
    return adaptive_;
}

void TexturingAlgorithm::load_clearance_(bool required)
{
    clearance_ = clearanceInput_;
    if (clearance_.empty()) {
        clearance_ = ppm_->clearanceMap();
    }
    if (clearance_.empty()) {
        if (required) {
            throw std::runtime_error(
                "No clearance map provided. Generate one with "
                "SurfaceClearance.");
        }
        return;
    }
    if (clearance_.type() != CV_32FC2 or
        clearance_.rows != static_cast<int>(ppm_->height()) or
        clearance_.cols != static_cast<int>(ppm_->width())) {
        throw std::runtime_error(
            "Clearance map does not match the PerPixelMap");
    }
}

void TexturingAlgorithm::setClearanceMap(cv::Mat m)
{
    clearanceInput_ = std::move(m);
}

void TexturingAlgorithm::setClearanceMargin(double m) { clearanceMargin_ = m; }

auto TexturingAlgorithm::clearanceMargin() const -> double
{
    return clearanceMargin_;
}

void TexturingAlgorithm::setMinimumRadius(double r) { minRadius_ = r; }

auto TexturingAlgorithm::minimumRadius() const -> double { return minRadius_; }

auto TexturingAlgorithm::sample_range_(
    std::size_t y, std::size_t x, const std::vector<double>& offsets) const
    -> IndexRange
{
    if (clearance_.empty() or offsets.empty()) {
        return {0, offsets.size()};
    }

    // Stop short of the midpoint to the next surface on each side
    const auto& c =
        clearance_.at<cv::Vec2f>(static_cast<int>(y), static_cast<int>(x));
    const auto limit = [this](double clearance) {
        return std::max(clearance / 2 - clearanceMargin_, minRadius_);
    };
    const auto first =
        std::lower_bound(offsets.begin(), offsets.end(), -limit(c[0]));
    const auto last = std::upper_bound(first, offsets.end(), limit(c[1]));
    if (first != last) {
        return {first - offsets.begin(), last - offsets.begin()};
    }

    // Nothing in range: keep the sample nearest the surface
    const auto nearest = std::min_element(
        offsets.begin(), offsets.end(),
        [](double a, double b) { return std::abs(a) < std::abs(b); });
    const auto idx = static_cast<std::size_t>(nearest - offsets.begin());
    return {idx, idx + 1};
}

auto TexturingAlgorithm::getTexture() -> Texture { return result_; }

auto TexturingAlgorithm::progressIterations() const -> std::size_t
{
    return ppm_->numMappings();
}