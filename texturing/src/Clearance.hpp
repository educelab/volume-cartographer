#pragma once

/** @file Clearance map helpers shared by the texturing algorithms */

#include <cstddef>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "vc/core/types/PerPixelMap.hpp"

namespace volcart::texturing::detail
{
/**
 * @brief Get the clearance map to use: the given one, else the PPM's
 *
 * @throws std::runtime_error if required but there is none, or if it does
 * not match the PerPixelMap
 */
auto ResolveClearanceMap(
    const cv::Mat& clearance, const PerPixelMap& ppm, bool required) -> cv::Mat;

/**
 * @brief Get the half-open range of primary-axis sample indices a pixel may
 * use
 *
 * Returns the full range if the clearance map is empty. Never empty: the
 * sample nearest the surface is always kept.
 */
auto SampleRange(
    const cv::Mat& clearance,
    std::size_t y,
    std::size_t x,
    const std::vector<double>& offsets,
    double margin,
    double minRadius) -> std::pair<std::size_t, std::size_t>;
}  // namespace volcart::texturing::detail
