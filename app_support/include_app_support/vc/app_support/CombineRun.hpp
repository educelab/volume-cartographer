#pragma once

/** @file */

#include <cstddef>

#include <opencv2/core.hpp>

#include "vc/core/types/OrderedPointSet.hpp"

namespace volcart
{

/**
 * @brief Combine the result of a one-ended chain segmentation run with existing
 * rows
 *
 * Replaces the starting row and every row past it in the direction of the run,
 * because the result only lines up with the existing surface at its start. Rows
 * on the other side of the start are kept. See ADR 0003.
 *
 * @param existing Rows in ascending z
 * @param startRow Row of `existing` that the run started from
 * @param run Result of the run, including the starting chain
 * @param backwards True if the run went toward lower z
 */
auto CombineRun(
    const OrderedPointSet<cv::Vec3d>& existing,
    std::size_t startRow,
    const OrderedPointSet<cv::Vec3d>& run,
    bool backwards) -> OrderedPointSet<cv::Vec3d>;

}  // namespace volcart
