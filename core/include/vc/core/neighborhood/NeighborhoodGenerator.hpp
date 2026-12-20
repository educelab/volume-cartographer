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

    /**
     * @brief Set the sampling jitter, in voxels
     *
     * Moves each sample by a pseudo-random offset in [-j, j] along each volume
     * axis. A jitter of 0.5 removes the moiré that trilinear sampling can add
     * to filtered textures while keeping subvoxel detail. Offsets depend only
     * on the seed, the neighborhood's center, and the sample's index, so
     * results are reproducible.
     *
     * Default: 0 (disabled)
     *
     * @throws std::invalid_argument if the jitter is negative
     */
    void setSamplingJitter(double j);

    /** @copybrief setSamplingJitter() */
    [[nodiscard]] auto samplingJitter() const -> double { return jitter_; }

    /**
     * @brief Set the seed for the sampling jitter
     *
     * Default: 0
     */
    void setJitterSeed(std::uint64_t s) { jitterSeed_ = s; }

    /** @copybrief setJitterSeed() */
    [[nodiscard]] auto jitterSeed() const -> std::uint64_t
    {
        return jitterSeed_;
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

    /**
     * @brief Sample the volume at p, the idx-th sample of the neighborhood
     * centered on pt, applying the configured jitter and interpolation
     */
    [[nodiscard]] auto sample_(
        const Volume::Pointer& v,
        const cv::Vec3d& pt,
        const cv::Vec3d& p,
        std::size_t idx) const -> std::uint16_t;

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

    /** Sampling jitter */
    double jitter_{0};

    /** Sampling jitter seed */
    std::uint64_t jitterSeed_{0};
};

}  // namespace volcart
