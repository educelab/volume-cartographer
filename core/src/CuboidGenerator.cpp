#include "vc/core/neighborhood/CuboidGenerator.hpp"

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "SampleSteps.hpp"

static const std::vector<cv::Vec3d> BASIS_VECTORS = {
    {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

using namespace volcart;

namespace
{
// The direction only limits the primary axis
auto PlaneSteps(double radius, double interval) -> detail::SampleSteps
{
    return {radius, interval, Direction::Bidirectional};
}
}  // namespace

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

    // Sample positions along each basis
    const auto zOffsets = offsets();
    const auto yOffsets = PlaneSteps(radius_[1], interval_).offsets();
    const auto xOffsets = PlaneSteps(radius_[2], interval_).offsets();
    const Neighborhood::Extent extent{
        zOffsets.size(), yOffsets.size(), xOffsets.size()};

    // Iterate over the axes
    Neighborhood output(3, extent);
    for (std::size_t z = 0; z < extent[0]; ++z) {
        for (std::size_t y = 0; y < extent[1]; ++y) {
            for (std::size_t x = 0; x < extent[2]; ++x) {
                // Current 3D position
                const cv::Vec3d p = pt + (bases[2] * xOffsets[x]) +
                                    (bases[1] * yOffsets[y]) +
                                    (bases[0] * zOffsets[z]);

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
    return {
        detail::SampleSteps(radius_[0], interval_, direction_).count,
        PlaneSteps(radius_[1], interval_).count,
        PlaneSteps(radius_[2], interval_).count};
}

auto CuboidGenerator::offsets() const -> std::vector<double>
{
    return detail::SampleSteps(radius_[0], interval_, direction_).offsets();
}
