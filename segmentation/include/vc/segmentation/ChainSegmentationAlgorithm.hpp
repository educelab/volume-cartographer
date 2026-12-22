#pragma once

/** @file */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include "vc/core/types/BoundingBox.hpp"
#include "vc/core/types/Mixins.hpp"
#include "vc/core/types/OrderedPointSet.hpp"
#include "vc/core/types/Volume.hpp"

namespace volcart::segmentation
{
/**
 * @class ChainSegmentationAlgorithm
 * @author Seth Parker
 * @brief Base class for segmentation algorithms that propagate a collected
 * chain of points
 */
class ChainSegmentationAlgorithm : public IterationsProgress
{
public:
    /** Shared pointer type */
    using Pointer = std::shared_ptr<ChainSegmentationAlgorithm>;

    /** Default destructor for virtual base class */
    ~ChainSegmentationAlgorithm() override = default;

    /** Chain type */
    using Chain = std::vector<cv::Vec3d>;
    /** PointSet type */
    using PointSet = OrderedPointSet<cv::Vec3d>;
    /** Bounding Box type */
    using Bounds = BoundingBox<double, 3>;
    /** Computation result status */
    enum class Status { Success, Failure, ReturnedEarly };

    /**@{*/
    /** @brief Set the input Volume */
    void setVolume(Volume::Pointer vol)
    {
        vol_ = std::move(vol);
        bb_ = vol_->bounds();
    }

    /**
     * @brief Set the bounding box for computation
     *
     * Used by a derived algorithm to determine an out-of-bounds stop condition
     * for computation.
     */
    void setBounds(Bounds b) { bb_ = std::move(b); }

    /** @brief Set the input chain of seed points */
    void setChain(Chain c) { startingChain_ = std::move(c); }
    /**@}*/

    /**
     * @brief Get the slice that a chain is on
     *
     * This is the slice nearest to the chain's median z, so a few points can
     * be off the slice. The chain can't be empty.
     */
    static auto StartSlice(Chain chain) -> int
    {
        const auto mid =
            chain.begin() + static_cast<std::ptrdiff_t>(chain.size() / 2);
        std::nth_element(
            chain.begin(), mid, chain.end(),
            [](const auto& a, const auto& b) { return a[2] < b[2]; });
        return static_cast<int>(std::lround((*mid)[2]));
    }

    /**
     * @brief Combine the result of a one-ended run with existing rows
     *
     * Replaces the starting row and every row past it in the direction of the
     * run, because the result only lines up with the existing surface at its
     * start. Rows on the other side of the start are kept. See ADR 0003.
     *
     * @param existing Rows in ascending z
     * @param startRow Row of `existing` that the run started from
     * @param run Result of the run, including the starting chain
     * @param backwards True if the run went toward lower z
     */
    static auto CombineRun(
        const PointSet& existing,
        std::size_t startRow,
        const PointSet& run,
        bool backwards) -> PointSet
    {
        if (not backwards) {
            auto result = existing.copyRows(0, startRow);
            result.append(run);
            return result;
        }
        auto result = run;
        if (startRow + 1 < existing.height()) {
            result.append(existing.copyRows(startRow + 1, existing.height()));
        }
        return result;
    }

    /**@{*/
    /** @brief Set the number of propagation steps
     *
     * Typically, the expected number of output iterations. Derived algorithms
     * may produce intermediate iterations that are not included in the output.
     */
    void setNumberOfSteps(std::size_t n) { numSteps_ = n; }

    /** @brief Set the propagation step size
     *
     * Typically the expected unit distance between each output iteration in
     * voxel units. Must be at least 1. Fractions are dropped.
     */
    void setStepSize(double s) { stepSize_ = s; }
    /**@}*/

    /**@{*/
    /** @brief Compute the segmentation */
    virtual auto compute() -> PointSet = 0;

    /** @brief Get the status of the previous computation */
    auto getStatus() const -> Status { return status_; }
    /**@}*/

    /**@{*/
    /** @brief Get the segmented pointset */
    [[nodiscard]] auto getPointSet() const -> const PointSet&
    {
        return result_;
    }

    /** @copydoc getPointSet() const */
    auto getPointSet() -> PointSet& { return result_; }
    /**@}*/

    /** @brief Returns the maximum progress value */
    auto progressIterations() const -> std::size_t override
    {
        return numSteps_;
    }

protected:
    /** @brief Throw if the step is below 1 or too large for a slice index */
    void check_step_size_() const
    {
        if (not(stepSize_ >= 1 and
                stepSize_ <= std::numeric_limits<int>::max())) {
            throw std::domain_error("Step size out of range");
        }
    }

    /** Default constructor */
    ChainSegmentationAlgorithm() = default;
    /** Volume */
    Volume::Pointer vol_;
    /** Seed chain */
    Chain startingChain_;
    /** Bounding box */
    Bounds bb_;
    /** Number of propagation steps */
    std::size_t numSteps_{0};
    /** Propagation step size */
    double stepSize_{1.0};
    /** Result */
    PointSet result_;
    /** Computation status */
    Status status_{Status::Success};
};
}  // namespace volcart::segmentation
