#pragma once

/** @file */

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "vc/core/neighborhood/NeighborhoodGenerator.hpp"

namespace volcart
{

/**
 * @brief Class for generating line-like neighborhoods from a point in a Volume
 *
 * @ingroup Neighborhoods
 */
class LineGenerator : public NeighborhoodGenerator
{
public:
    /** Pointer type */
    using Pointer = std::shared_ptr<LineGenerator>;

    /**@{*/
    /** @brief Default Constructor */
    LineGenerator();

    /** @overload LineGenerator() */
    static Pointer New();
    /**@}*/

    /**@{*/
    [[nodiscard]] auto extents() const -> Neighborhood::Extent override;

    /**
     * @copybrief NeighborhoodGenerator::offsets()
     *
     * The offsets are computed from the generator's radius, interval, and
     * direction settings and correspond 1-to-1 with the samples returned by
     * compute().
     */
    [[nodiscard]] auto offsets() const -> std::vector<double> override;
    /**@}*/

    /**@{*/
    /**
     * @brief @copybrief NeighborhoodGenerator::compute()
     *
     * This method computes a line-like neighborhood, centered on a
     * point embedded in a Volume. The orientation of the neighborhood is
     * determined by the first provided axis. At least one axis vector is
     * required.
     *
     * This class does not make use of the value of `setAutoGenAxes()`.
     */
    Neighborhood compute(
        const Volume::Pointer& v,
        const cv::Vec3d& pt,
        const std::vector<cv::Vec3d>& axes) override;

    /**
     * @brief Compute only element idx of compute(v, pt, {axis})
     *
     * For callers that need one element at a time, such as one layer of a
     * layer stack. idx must be less than extents()[0].
     */
    [[nodiscard]] auto computeAt(
        const Volume::Pointer& v,
        const cv::Vec3d& pt,
        const cv::Vec3d& axis,
        std::size_t idx) const -> std::uint16_t;
    /**@}*/
};

}  // namespace volcart
