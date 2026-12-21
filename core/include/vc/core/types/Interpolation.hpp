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
     * Avoids the noise-driven moiré that trilinear sampling can add to
     * filtered textures, at the cost of subvoxel detail. Doesn't help with
     * layers thinner than about a voxel, whose peak reads lower between voxel
     * centers.
     */
    NearestNeighbor,
    /**
     * @brief Blend the 27 surrounding voxels with a quadratic B-spline
     *
     * Smooths by nearly the same amount at every subvoxel position, which
     * removes most of the moiré that trilinear sampling can add to filtered
     * textures, from both noise and thin layers. Slightly blurrier than
     * trilinear, and lowers thin peaks slightly.
     */
    QuadraticBSpline,
    /**
     * @brief Blend the 64 surrounding voxels with a cubic B-spline
     *
     * Like QuadraticBSpline, but removes a little more of the moiré, at a
     * higher cost and with slightly more blur.
     */
    CubicBSpline
};

}  // namespace volcart
