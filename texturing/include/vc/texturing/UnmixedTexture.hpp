#pragma once

/** @file */

#include <memory>

#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/texturing/TexturingAlgorithm.hpp"

namespace volcart::texturing
{
/**
 * @brief Generate a Texture of a surface's own layer where layers touch
 *
 * Where two layers are closer than the scan can resolve, their intensities
 * merge into a single ridge and no neighborhood can sample one without the
 * other. This algorithm instead fits the intensity profile along each pixel's
 * normal as a sum of blurred layers: the pixel's own layer, plus the next
 * surface on either side at the distance given by the PerPixelMap's clearance
 * map. The
 * texture is the fitted intensity of the pixel's own layer.
 *
 * As two layers approach each other they become indistinguishable, and the
 * fit is increasingly tied to splitting their combined intensity evenly.
 *
 * Without a clearance map, every pixel is fit as a single layer.
 *
 * @see SurfaceClearance
 * @ingroup Texture
 */
class UnmixedTexture : public TexturingAlgorithm
{
public:
    /** Pointer type */
    using Pointer = std::shared_ptr<UnmixedTexture>;

    /** Make shared pointer */
    static auto New() -> Pointer;

    /**
     * @brief Set the generator which samples the profile along the normal
     *
     * The sampling radius should cover a few layer widths.
     */
    void setGenerator(LineGenerator::Pointer g);

    /**
     * @brief Set the blur width of a single layer (Gaussian sigma, in voxels)
     *
     * If not positive, the width is estimated from the pixels which have no
     * other surface nearby. Default: 0 (estimate)
     */
    void setLayerSigma(double s);

    /** @brief Get the layer width used by the last compute() */
    [[nodiscard]] auto layerSigma() const -> double;

    /**
     * @brief Set how strongly unresolved layers are tied to an even split
     *
     * 0 disables the tie and overcorrects where layers nearly coincide.
     * Default: 1
     */
    void setSplitPenalty(double p);

    /** @brief Compute the Texture */
    auto compute() -> Texture override;

private:
    /** Estimate the layer width from isolated pixels */
    [[nodiscard]] auto estimate_sigma_(const std::vector<double>& offsets) const
        -> double;

    /** Profile generator */
    LineGenerator::Pointer gen_;
    /** Layer width */
    double sigma_{0};
    /** Layer width used by the last compute */
    double usedSigma_{0};
    /** Even-split penalty */
    double splitPenalty_{1.0};
};
}  // namespace volcart::texturing
