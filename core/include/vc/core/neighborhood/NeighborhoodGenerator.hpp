#pragma once

/** @file */

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>

#include "vc/core/types/NDArray.hpp"
#include "vc/core/types/Volume.hpp"

namespace volcart
{

/**
 * @brief N-dimensional neighborhood class
 *
 * @ingroup Neighborhoods
 */
using Neighborhood = NDArray<std::uint16_t>;

/**
 * @brief Neighborhood directional filtering options
 */
enum class Direction {
    /** @brief Only consider data in the negative normal direction */
    Negative = -1,
    /** @brief Consider data in both the positive and negative normal */
    Bidirectional = 0,
    /** @brief Only consider data in the positive normal direction */
    Positive = 1
};

/**
 * @brief How samples between voxel centers are computed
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
    NearestNeighbor
};

/**
 * @brief Base class for neighborhood generating classes
 *
 * @ingroup Neighborhoods
 */
class NeighborhoodGenerator
{
public:
    /** Pointer type */
    using Pointer = std::shared_ptr<NeighborhoodGenerator>;

    /**@{*/
    /** @brief Get the dimensionality of the neighborhood generator */
    std::size_t dim() { return dim_; }

    /** @brief Get the size of the neighborhood returned by this class
     *
     * The result of this function may vary based on the value of this class's
     * parameters
     */
    virtual Neighborhood::Extent extents() const = 0;

    /**
     * @brief Get the sample offsets along the primary (first) axis
     *
     * One signed distance from the center point per index of the
     * neighborhood's first dimension, in increasing order.
     */
    [[nodiscard]] virtual auto offsets() const -> std::vector<double> = 0;
    /**@}*/

    /**@{*/
    /**
     * @brief Set the sampling search radius by axis
     *
     * @throws std::invalid_argument if the radius is negative
     */
    void setSamplingRadius(double r, std::size_t axis = 0)
    {
        if (r < 0) {
            throw std::invalid_argument("Sampling radius cannot be negative");
        }
        radius_[axis] = r;
    }

    /**
     * @brief Set the sampling search radius for all axes
     *
     * @throws std::invalid_argument if a radius is negative
     */
    void setSamplingRadius(double r0, double r1, double r2)
    {
        setSamplingRadius(cv::Vec3d{r0, r1, r2});
    }

    /** @overload setSamplingRadius(double, double, double) */
    void setSamplingRadius(const cv::Vec3d& radii)
    {
        if (radii[0] < 0 or radii[1] < 0 or radii[2] < 0) {
            throw std::invalid_argument("Sampling radius cannot be negative");
        }
        radius_ = radii;
    }

    /**
     * @brief Set the sampling interval: how frequently along the radius (in
     * Volume units) the samples are taken
     *
     * Default = 1.0
     */
    void setSamplingInterval(double i) { interval_ = i; }

    /**
     * @brief Set the filtering search direction
     *
     * Default: Bidirectional
     */
    void setSamplingDirection(Direction d) { direction_ = d; }

    /**
     * @brief Enable/Disable auto-generation of missing axes
     *
     * Derived classes are not guaranteed to make use of this functionality
     */
    void setAutoGenAxes(bool b) { autoGenAxes_ = b; }

    /**
     * @brief Set how samples between voxel centers are computed
     *
     * Default: Trilinear
     */
    void setInterpolation(Interpolation i) { interp_ = i; }

    /** @copybrief setInterpolation() */
    [[nodiscard]] auto interpolation() const -> Interpolation
    {
        return interp_;
    }
    /**@}*/

    /**@{*/
    /** @brief Compute a neighborhood centered on a point */
    virtual Neighborhood compute(
        const Volume::Pointer& v,
        const cv::Vec3d& pt,
        const std::vector<cv::Vec3d>& axes) = 0;
    /**@}*/

protected:
    /** Default constructor */
    explicit NeighborhoodGenerator(std::size_t dim) : dim_{dim} {}

    virtual ~NeighborhoodGenerator() = default;

    /** @brief Sample the volume using the configured interpolation */
    [[nodiscard]] auto sample_(
        const Volume::Pointer& v, const cv::Vec3d& p) const -> std::uint16_t
    {
        if (interp_ == Interpolation::NearestNeighbor) {
            return v->intensityAt(cvRound(p[0]), cvRound(p[1]), cvRound(p[2]));
        }
        return v->interpolateAt(p);
    }

    /** Dimensionality of the generator */
    const std::size_t dim_{0};

    /** Radius of calculation */
    cv::Vec3d radius_{1.0, 1.0, 1.0};

    /** Sampling interval */
    double interval_{1.0};

    /** Filtering direction */
    Direction direction_{Direction::Bidirectional};

    /** Auto-generate Axes flag */
    bool autoGenAxes_{true};

    /** Sample interpolation */
    Interpolation interp_{Interpolation::Trilinear};
};

}  // namespace volcart
