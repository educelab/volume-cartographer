#pragma once

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include "vc/core/neighborhood/NeighborhoodGenerator.hpp"

namespace volcart::detail
{

/**
 * Sample positions along one axis of a neighborhood, counted in whole
 * intervals from the center so that the center is always sampled.
 */
struct SampleSteps {
    /** Intervals from the center to the first sample. Never positive. */
    double first{0};
    /** Number of samples */
    std::size_t count{1};
    /** Distance between samples */
    double interval{1};

    SampleSteps(double radius, double interval, Direction direction)
        : interval{interval}
    {
        if (not(interval > 0)) {
            throw std::domain_error("Sampling interval must be positive");
        }
        // The tolerance keeps the last step when, e.g., 0.3 / 0.1 < 3
        const auto steps = std::floor(std::abs(radius) / interval + 1e-6);
        first = direction == Direction::Positive ? 0 : -steps;
        const auto last = direction == Direction::Negative ? 0 : steps;
        count = static_cast<std::size_t>(last - first) + 1;
    }

    /** Signed distance of a sample from the center */
    [[nodiscard]] auto offset(std::size_t idx) const -> double
    {
        return (first + static_cast<double>(idx)) * interval;
    }

    /** Signed distances of all samples from the center */
    [[nodiscard]] auto offsets() const -> std::vector<double>
    {
        std::vector<double> result;
        result.reserve(count);
        for (std::size_t i = 0; i < count; i++) {
            result.push_back(offset(i));
        }
        return result;
    }
};

}  // namespace volcart::detail
