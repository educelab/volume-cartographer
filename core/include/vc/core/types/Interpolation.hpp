#pragma once

/** @file */

namespace volcart
{

/**
 * @brief How Volume samples between voxel centers are computed
 *
 * @see Volume::interpolateAt(const cv::Vec3d&, Interpolation) const
 */
enum class Interpolation {
    /** @brief Blend the 8 surrounding voxels */
    Trilinear = 0,
    /**
     * @brief Use the closest voxel
     *
     * Avoids the moiré that trilinear sampling can add to filtered textures,
     * at the cost of subvoxel detail.
     */
    NearestNeighbor,
    /**
     * @brief Blend the 27 surrounding voxels with a quadratic B-spline
     *
     * Smooths noise by nearly the same amount at every subvoxel position,
     * which removes most of the moiré that trilinear sampling can add to
     * filtered textures. Slightly blurrier than trilinear.
     */
    QuadraticBSpline,
    /**
     * @brief Blend the 64 surrounding voxels with a cubic B-spline
     *
     * Like QuadraticBSpline, but removes the moiré almost completely, at a
     * higher cost and with slightly more blur.
     */
    CubicBSpline
};

}  // namespace volcart
