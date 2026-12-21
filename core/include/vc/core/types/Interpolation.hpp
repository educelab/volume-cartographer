#pragma once

/** @file */

namespace volcart
{

/**
 * @brief How Volume samples between voxel centers are computed
 *
 * The B-splines remove most of the moiré that trilinear sampling can add to
 * max/min-filtered textures. See docs/pages/apps-list.md for the trade-offs.
 *
 * @see Volume::interpolateAt(const cv::Vec3d&, Interpolation) const
 */
enum class Interpolation {
    /** @brief Blend the 8 surrounding voxels */
    Trilinear = 0,
    /** @brief Use the closest voxel; loses subvoxel detail */
    NearestNeighbor,
    /** @brief Blend the 27 surrounding voxels with a quadratic B-spline */
    QuadraticBSpline,
    /** @brief Blend the 64 surrounding voxels with a cubic B-spline */
    CubicBSpline
};

}  // namespace volcart
