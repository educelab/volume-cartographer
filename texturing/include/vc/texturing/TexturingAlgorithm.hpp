#pragma once

/** @file */

#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "vc/core/neighborhood/NeighborhoodGenerator.hpp"
#include "vc/core/types/Mixins.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/types/Volume.hpp"

namespace volcart::texturing
{
class TexturingAlgorithm : public IterationsProgress
{
public:
    /** Pointer type */
    using Pointer = std::shared_ptr<TexturingAlgorithm>;

    /** Image outputs */
    using Texture = std::vector<cv::Mat>;

    /** Default destructor for virtual base class */
    virtual ~TexturingAlgorithm() = default;

    /** @brief Set the input PerPixelMap */
    void setPerPixelMap(PerPixelMap::Pointer ppm);

    /** @brief Set the input Volume */
    void setVolume(Volume::Pointer vol);

    /**
     * @brief Enable/Disable adaptive neighborhoods
     *
     * When enabled, each pixel only uses the samples which lie closer to its
     * own surface than to the next surface along the normal, as given by the
     * clearance map. Algorithms which do not sample a neighborhood ignore
     * this setting. Default: disabled
     *
     * @see SurfaceClearance
     * @see setClearanceMap()
     */
    void setAdaptiveNeighborhood(bool b);

    /** @brief Whether adaptive neighborhoods are enabled */
    [[nodiscard]] auto adaptiveNeighborhood() const -> bool;

    /**
     * @brief Set the surface clearance map
     *
     * Used in place of the PerPixelMap's own clearance map. If empty
     * (default), the PerPixelMap's is used.
     *
     * @see PerPixelMap::clearanceMap()
     */
    void setClearanceMap(cv::Mat m);

    /**
     * @brief Set the gap left between the neighborhood and the midpoint to
     * the next surface
     *
     * Default: 0.5
     */
    void setClearanceMargin(double m);

    /** @brief Get the gap left before the midpoint to the next surface */
    [[nodiscard]] auto clearanceMargin() const -> double;

    /**
     * @brief Set the smallest distance a neighborhood is limited to
     *
     * Applies in each normal direction. Default: 1.0
     */
    void setMinimumRadius(double r);

    /** @brief Get the smallest distance a neighborhood is limited to */
    [[nodiscard]] auto minimumRadius() const -> double;

    /** @brief Compute the Texture */
    virtual auto compute() -> Texture = 0;

    /** @brief Get the generated Texture */
    auto getTexture() -> Texture;

    /** @brief Returns the maximum progress value */
    [[nodiscard]] auto progressIterations() const -> std::size_t override;

protected:
    /** Default constructor */
    TexturingAlgorithm() = default;
    /** Default copy constructor */
    TexturingAlgorithm(TexturingAlgorithm&) = default;
    /** Default move constructor */
    TexturingAlgorithm(TexturingAlgorithm&&) = default;
    /** Default copy operator */
    auto operator=(const TexturingAlgorithm&) -> TexturingAlgorithm& = default;
    /** Default move operator */
    auto operator=(TexturingAlgorithm&&) -> TexturingAlgorithm& = default;

    /** PPM */
    PerPixelMap::Pointer ppm_;
    /** Volume */
    Volume::Pointer vol_;
    /** Result */
    Texture result_;
    /** Adaptive neighborhood flag */
    bool adaptive_{false};
    /** Surface clearance map set by the user */
    cv::Mat clearanceInput_;
    /** Surface clearance map in use by the current compute */
    cv::Mat clearance_;
    /** Gap between the neighborhood and the midpoint to the next surface */
    double clearanceMargin_{0.5};
    /** Smallest per-direction neighborhood limit */
    double minRadius_{1.0};

    /** Half-open range of neighborhood indices */
    using IndexRange = std::pair<std::size_t, std::size_t>;

    /**
     * @brief Load the clearance map for the current compute
     *
     * @throws std::runtime_error if required but there is none, or if it
     * does not match the PerPixelMap
     */
    void load_clearance_(bool required);

    /**
     * @brief Get the range of primary-axis sample indices a pixel may use
     *
     * Returns the full range if no clearance map is loaded. Never empty: the
     * sample nearest the surface is always kept.
     */
    [[nodiscard]] auto sample_range_(
        std::size_t y, std::size_t x, const std::vector<double>& offsets) const
        -> IndexRange;
};
}  // namespace volcart::texturing
