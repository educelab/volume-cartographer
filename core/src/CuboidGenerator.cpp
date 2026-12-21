#include "vc/core/neighborhood/CuboidGenerator.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

static const std::vector<cv::Vec3d> BASIS_VECTORS = {
    {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

using namespace volcart;

auto CuboidGenerator::compute(
    const Volume::Pointer& v,
    const cv::Vec3d& pt,
    const std::vector<cv::Vec3d>& axes) -> Neighborhood
{
    // Auto-generate missing axes
    auto bases = axes;
    if (autoGenAxes_) {
        if (bases.size() == 1) {
            // Find a basis vector not parallel to n
            cv::Vec3d basis;
            for (const auto& b : BASIS_VECTORS) {
                if (bases[0].dot(b) != 1.0) {
                    basis = b;
                    break;
                }
            }
            bases.emplace_back(cv::normalize(bases[0].cross(basis)));
        }

        if (bases.size() == 2) {
            bases.emplace_back(cv::normalize(bases[0].cross(bases[1])));
        }
    }

    // If we don't have enough axes by this point, we're doing it wrong
    if (bases.size() < 3) {
        auto msg = "Invalid number of axes (" + std::to_string(bases.size()) +
                   "). Need 3.";
        throw std::invalid_argument(msg);
    }

    // Get center and primary radius of directional subvolume
    auto center = pt;
    auto radius = radius_;
    if (direction_ != Direction::Bidirectional) {
        radius[0] /= 2.0;
        auto offset = bases[0] * radius[0];
        if (direction_ == Direction::Negative) {
            offset *= -1;
        }
        center += offset;
    }

    // Get the number of samples along each basis
    auto extent = extents();

    // Iterate over the axes
    Neighborhood output(3, extent);
    for (std::size_t z = 0; z < extent[0]; ++z) {
        for (std::size_t y = 0; y < extent[1]; ++y) {
            for (std::size_t x = 0; x < extent[2]; ++x) {

                // Offset along each axis
                auto zOffset = -radius[0] + (z * interval_);
                auto yOffset = -radius[1] + (y * interval_);
                auto xOffset = -radius[2] + (x * interval_);

                // Current 3D position
                auto p = center + (bases[2] * xOffset) + (bases[1] * yOffset) +
                         (bases[0] * zOffset);

                // Assign to the subvolume array
                const auto idx = (z * extent[1] + y) * extent[2] + x;
                output(z, y, x) = sample(v, pt, p, idx);
            }
        }
    }

    return output;
}

auto CuboidGenerator::extents() const -> Neighborhood::Extent
{
    auto radius =
        (direction_ != Direction::Bidirectional) ? radius_[0] / 2 : radius_[0];

    Neighborhood::Extent extent;
    extent.emplace_back(
        static_cast<std::size_t>(std::floor(2.0 * radius / interval_) + 1));
    extent.emplace_back(
        static_cast<std::size_t>(std::floor(2.0 * radius_[1] / interval_) + 1));
    extent.emplace_back(
        static_cast<std::size_t>(std::floor(2.0 * radius_[2] / interval_) + 1));

    return extent;
}

auto CuboidGenerator::offsets() const -> std::vector<double>
{
    // Directional neighborhoods start at the center point
    const auto start =
        (direction_ == Direction::Positive) ? 0.0 : -std::abs(radius_[0]);
    const auto count = extents()[0];
    std::vector<double> offsets;
    offsets.reserve(count);
    for (std::size_t i = 0; i < count; i++) {
        offsets.push_back(start + static_cast<double>(i) * interval_);
    }
    return offsets;
}
