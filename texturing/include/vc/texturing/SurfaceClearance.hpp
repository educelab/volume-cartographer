#pragma once

/** @file */

#include <cstddef>
#include <vector>

#include <opencv2/core.hpp>

#include "vc/core/types/ITKMesh.hpp"
#include "vc/core/types/Mixins.hpp"
#include "vc/core/types/PerPixelMap.hpp"

namespace volcart::texturing
{
/**
 * @brief Measure the free space around a surface along its normals
 *
 * For every mapped pixel of a PerPixelMap, casts a ray in the negative and
 * positive normal directions and records the distance to the first surface
 * hit. The surfaces tested are the provided meshes, which normally include the
 * mesh the PPM was generated from (to find adjacent wraps of the same surface).
 *
 * The result is a 2-channel, 32-bit float image the size of the PPM:
 * `{negative clearance, positive clearance}`. A value is infinity where
 * nothing was hit within the maximum distance and 0 for unmapped pixels.
 *
 * Texturing algorithms use this map to keep their neighborhoods from sampling
 * an adjacent surface.
 *
 * @see TexturingAlgorithm::setClearanceMap()
 * @ingroup Texture
 */
class SurfaceClearance : public IterationsProgress
{
public:
    /** @brief Set the input PerPixelMap */
    void setPerPixelMap(PerPixelMap::Pointer ppm);

    /** @brief Add a surface to test against */
    void addMesh(const ITKMesh::Pointer& mesh);

    /** @brief Remove all test surfaces */
    void clearMeshes();

    /**
     * @brief Set the maximum search distance
     *
     * Surfaces farther than this are ignored. Default: 50
     */
    void setMaxDistance(double d);

    /**
     * @brief Set the distance from the surface at which rays start
     *
     * Keeps a ray from hitting the face it starts on. Default: 0.25
     */
    void setStartOffset(double d);

    /** @brief Compute the clearance map */
    auto compute() -> cv::Mat;

    /** @brief Get the computed clearance map */
    [[nodiscard]] auto getClearanceMap() const -> cv::Mat;

    /** @brief Returns the maximum progress value */
    [[nodiscard]] auto progressIterations() const -> std::size_t override;

private:
    /** Input PPM */
    PerPixelMap::Pointer ppm_;
    /** Test surfaces */
    std::vector<ITKMesh::Pointer> meshes_;
    /** Max search distance */
    double maxDist_{50.0};
    /** Ray start offset */
    double startOffset_{0.25};
    /** Result */
    cv::Mat result_;
};
}  // namespace volcart::texturing
