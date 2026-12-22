#include "vc/core/neighborhood/LineGenerator.hpp"

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <educelab/core/utils/Iteration.hpp>

#include "SampleSteps.hpp"

using namespace volcart;
namespace el = educelab;

auto LineGenerator::compute(
    const Volume::Pointer& v,
    const cv::Vec3d& pt,
    const std::vector<cv::Vec3d>& axes) -> Neighborhood
{
    // If we don't have enough axes by this point, we're doing it wrong
    if (axes.empty()) {
        auto msg = "Invalid number of axes (" + std::to_string(axes.size()) +
                   "). Need 1.";
        throw std::invalid_argument(msg);
    }

    // Pregenerate the offsets
    const auto offsets = this->offsets();

    // Fill the neighborhood
    Neighborhood n(1, offsets.size());
    for (const auto [it, offset] : el::enumerate(offsets)) {
        n(it) = sample(v, pt, pt + axes[0] * offset, it);
    }

    return n;
}

LineGenerator::LineGenerator() : NeighborhoodGenerator(1) {}

LineGenerator::Pointer LineGenerator::New()
{
    return std::make_shared<LineGenerator>();
}

auto LineGenerator::extents() const -> Neighborhood::Extent
{
    return {detail::SampleSteps(radius_[0], interval_, direction_).count};
}

auto LineGenerator::offsets() const -> std::vector<double>
{
    return detail::SampleSteps(radius_[0], interval_, direction_).offsets();
}

auto LineGenerator::computeAt(
    const Volume::Pointer& v,
    const cv::Vec3d& pt,
    const cv::Vec3d& axis,
    const std::size_t idx) const -> std::uint16_t
{
    const detail::SampleSteps steps(radius_[0], interval_, direction_);
    return sample(v, pt, pt + axis * steps.offset(idx), idx);
}
