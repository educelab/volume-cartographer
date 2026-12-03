#include "Clearance.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace volcart::texturing::detail
{
auto ResolveClearanceMap(
    const cv::Mat& clearance, const PerPixelMap& ppm, bool required) -> cv::Mat
{
    auto result = clearance.empty() ? ppm.clearanceMap() : clearance;
    if (result.empty()) {
        if (required) {
            throw std::runtime_error(
                "No clearance map provided. Generate one with "
                "SurfaceClearance.");
        }
        return result;
    }
    if (result.type() != CV_32FC2 or
        result.rows != static_cast<int>(ppm.height()) or
        result.cols != static_cast<int>(ppm.width())) {
        throw std::runtime_error(
            "Clearance map does not match the PerPixelMap");
    }
    return result;
}

auto SampleRange(
    const cv::Mat& clearance,
    std::size_t y,
    std::size_t x,
    const std::vector<double>& offsets,
    double margin,
    double minRadius) -> std::pair<std::size_t, std::size_t>
{
    if (clearance.empty() or offsets.empty()) {
        return {0, offsets.size()};
    }

    // Stop short of the midpoint to the next surface on each side
    const auto& c =
        clearance.at<cv::Vec2f>(static_cast<int>(y), static_cast<int>(x));
    const auto limit = [&](double d) {
        return std::max(d / 2 - margin, minRadius);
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
}  // namespace volcart::texturing::detail
