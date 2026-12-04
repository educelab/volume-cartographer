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

    /**
     * @brief Enable/Disable neighborhood unmixing
     *
     * When enabled, the intensity profile along each pixel's normal is fit
     * as a sum of blurred layers: the pixel's own layer plus the next surface
     * on each side, as given by the clearance map. The neighboring layers
     * are subtracted from the neighborhood before it is used. Algorithms
     * which do not sample a neighborhood ignore this setting.
     * Default: disabled
     *
     * @see SurfaceClearance
     * @see setClearanceMap()
     */
    void setUnmixNeighborhood(bool b);

    /** @brief Whether neighborhood unmixing is enabled */
    [[nodiscard]] auto unmixNeighborhood() const -> bool;

    /**
     * @brief Set the blur width of a single layer (Gaussian sigma, in voxels)
     *
     * Used when unmixing. If not positive, the width is estimated from the
     * pixels which have no other surface nearby. Default: 0 (estimate)
     */
    void setLayerSigma(double s);

    /** @brief Get the layer width setting */
    [[nodiscard]] auto layerSigma() const -> double;

    /** @brief Get the layer width used by the last compute() */
    [[nodiscard]] auto usedLayerSigma() const -> double;

    /**
     * @brief Set how strongly unresolved layers are tied to an even split
     *
     * Used when unmixing. 0 disables the tie and overcorrects where layers
     * nearly coincide. Default: 1
     */
    void setSplitPenalty(double p);

    /** @brief Get the even-split penalty */
    [[nodiscard]] auto splitPenalty() const -> double;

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
    /** Surface clearance map */
    cv::Mat clearance_;
    /** Gap between the neighborhood and the midpoint to the next surface */
    double clearanceMargin_{0.5};
    /** Smallest per-direction neighborhood limit */
    double minRadius_{1.0};
    /** Neighborhood unmixing flag */
    bool unmix_{false};
    /** Layer width */
    double layerSigma_{0};
    /** Layer width used by the last compute */
    double usedLayerSigma_{0};
    /** Even-split penalty */
    double splitPenalty_{1.0};
};
}  // namespace volcart::texturing
