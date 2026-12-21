#pragma once

/** @file Layer unmixing helpers shared by the texturing algorithms */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

#include <opencv2/core.hpp>

#include "vc/core/neighborhood/NeighborhoodGenerator.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/types/Volume.hpp"

namespace volcart::texturing::detail
{
/** @brief Get the mean of each primary-axis slice of a neighborhood */
template <class Neighborhood>
auto SliceMeans(const Neighborhood& n, std::size_t stride)
    -> std::vector<double>
{
    std::vector<double> means;
    std::size_t count{0};
    double sum{0};
    for (const auto& v : n) {
        sum += static_cast<double>(v);
        if (++count == stride) {
            means.push_back(sum / static_cast<double>(stride));
            sum = 0;
            count = 0;
        }
    }
    return means;
}

/**
 * @brief Estimate the blur width of a single layer (Gaussian sigma)
 *
 * Fits the mean profile of the pixels which have no other surface nearby.
 *
 * @throws std::runtime_error if there are no such pixels
 */
auto EstimateLayerSigma(
    const PerPixelMap& ppm,
    const Volume::Pointer& vol,
    const NeighborhoodGenerator::Pointer& gen,
    const cv::Mat& clearance) -> double;

/**
 * @brief Model of the intensity profile along a pixel's normal
 *
 * The profile is fit as a sum of blurred layers: the pixel's own layer at
 * the surface, the next surface on each side at its clearance distance, and
 * a constant background.
 */
class LayerModel
{
public:
    /**
     * @param offsets Sample positions along the normal
     * @param sigma Layer blur width
     * @param splitPenalty How strongly unresolved layers are tied to an even
     * split
     * @throws std::runtime_error if there are fewer than 4 samples
     */
    LayerModel(std::vector<double> offsets, double sigma, double splitPenalty);

    /** @brief Whether a pixel has a neighbor close enough to be fit */
    [[nodiscard]] auto hasNeighbors(const cv::Vec2f& clearance) const -> bool;

    /**
     * @brief Fit a profile
     *
     * @return The intensities of the own layer, the negative neighbor, the
     * positive neighbor, and the background
     */
    [[nodiscard]] auto fit(
        const std::vector<double>& profile, const cv::Vec2f& clearance) const
        -> cv::Vec4d;

    /** @brief Get the neighbor layers' intensity at a sample index */
    [[nodiscard]] auto neighbors(
        const cv::Vec2d& intensities,
        const cv::Vec2f& clearance,
        std::size_t idx) const -> double;

    /** @brief Remove the neighbor layers from a neighborhood */
    template <class Neighborhood>
    void unmix(
        Neighborhood& n, std::size_t stride, const cv::Vec2f& clearance) const
    {
        if (not hasNeighbors(clearance)) {
            return;
        }
        const auto f = fit(SliceMeans(n, stride), clearance);
        std::size_t i{0};
        for (auto& v : n) {
            v = Subtract(v, neighbors({f[1], f[2]}, clearance, i++ / stride));
        }
    }

    /** @brief Subtract from a sample, clamping to the sample type's range */
    template <typename T>
    static auto Subtract(T v, double amount) -> T
    {
        constexpr auto MAX = static_cast<double>(std::numeric_limits<T>::max());
        const auto r = std::round(static_cast<double>(v) - amount);
        return static_cast<T>(std::clamp(r, 0.0, MAX));
    }

private:
    /** Sample positions */
    std::vector<double> offsets_;
    /** Layer width */
    double sigma_;
    /** Even-split penalty */
    double splitPenalty_;
    /** Own layer profile */
    std::vector<double> own_;
    /** Squared norm of the own layer profile */
    double ownNorm_{0};
    /** Farthest neighbor which is fit */
    double reach_{0};
};
}  // namespace volcart::texturing::detail
