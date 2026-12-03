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
 * map. The texture is the fitted intensity of the pixel's own layer, which
 * is assumed to be centered on the surface.
 *
 * As two layers approach each other they become indistinguishable, and the
 * fit is increasingly tied to splitting their combined intensity evenly.
 *
 * Without a clearance map, every pixel is fit as a single layer.
 *
 * @see SurfaceClearance
 * @see TexturingAlgorithm::setLayerSigma()
 * @see TexturingAlgorithm::setSplitPenalty()
 * @see TexturingAlgorithm::setUnmixNeighborhood()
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

    /** @brief Compute the Texture */
    auto compute() -> Texture override;

private:
    /** Profile generator */
    LineGenerator::Pointer gen_;
};
}  // namespace volcart::texturing
