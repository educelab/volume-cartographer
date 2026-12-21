#pragma once

/** @file */

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <opencv2/core.hpp>

namespace volcart
{

/**
 * @brief How samples between voxel centers are computed
 *
 * The B-splines remove most of the moiré-like rings that trilinear sampling
 * adds to max/min-filtered textures by aliasing against the voxel grid. See
 * docs/pages/apps-list.md for the trade-offs.
 *
 * @see Interpolate(), Volume::interpolateAt(const cv::Vec3d&, Interpolation)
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

/**
 * @brief Sample a 16-bit volume at a subvoxel position
 *
 * The volume is described by its size (width, height, slices) and by
 * getSlice(z), which returns slice z as a CV_16UC1 cv::Mat, or an empty
 * cv::Mat if the slice can't be read. Voxels outside the volume or in empty
 * slices read as 0. Each call fetches a slice at most once and releases it
 * before fetching the next.
 *
 * Volume::interpolateAt() calls this with its slice cache. It works the same
 * with any other source of slices, such as a std::vector<cv::Mat>.
 */
template <class GetSlice>
auto Interpolate(
    const cv::Vec3d& p,
    Interpolation i,
    const cv::Vec3i& size,
    GetSlice&& getSlice) -> std::uint16_t;

namespace detail
{
inline auto InBounds(const cv::Vec3d& p, const cv::Vec3i& size) -> bool
{
    return p[0] >= 0 && p[0] < size[0] && p[1] >= 0 && p[1] < size[1] &&
           p[2] >= 0 && p[2] < size[2];
}

template <class GetSlice>
auto Nearest(const cv::Vec3d& p, const cv::Vec3i& size, GetSlice& getSlice)
    -> std::uint16_t
{
    // Not cvRound(): it rounds halves to even, skipping voxels
    const auto x = static_cast<int>(std::lround(p[0]));
    const auto y = static_cast<int>(std::lround(p[1]));
    const auto z = static_cast<int>(std::lround(p[2]));
    if (x >= size[0] or y >= size[1] or z >= size[2]) {
        return 0;
    }
    const cv::Mat slice = getSlice(z);
    return slice.empty() ? 0 : slice.at<std::uint16_t>(y, x);
}

template <class GetSlice>
auto Trilinear(const cv::Vec3d& p, const cv::Vec3i& size, GetSlice& getSlice)
    -> std::uint16_t
{
    double intPart;
    const double dx = std::modf(p[0], &intPart);
    const auto x0 = static_cast<int>(intPart);
    const int x1 = x0 + 1;
    const double dy = std::modf(p[1], &intPart);
    const auto y0 = static_cast<int>(intPart);
    const int y1 = y0 + 1;
    const double dz = std::modf(p[2], &intPart);
    const auto z0 = static_cast<int>(intPart);
    const int z1 = z0 + 1;

    const auto plane = [&](const int z) -> double {
        if (z >= size[2]) {
            return 0;
        }
        const cv::Mat s = getSlice(z);
        if (s.empty()) {
            return 0;
        }
        const auto at = [&](const int x, const int y) -> std::uint16_t {
            if (x >= size[0] or y >= size[1]) {
                return 0;
            }
            return s.at<std::uint16_t>(y, x);
        };
        const auto c0 = at(x0, y0) * (1 - dx) + at(x1, y0) * dx;
        const auto c1 = at(x0, y1) * (1 - dx) + at(x1, y1) * dx;
        return c0 * (1 - dy) + c1 * dy;
    };

    const auto c0 = plane(z0);
    const auto c1 = plane(z1);
    return static_cast<std::uint16_t>(cvRound(c0 * (1 - dz) + c1 * dz));
}

// Quadratic B-spline weights for the voxels at round(x) - 1 .. round(x) + 1
inline auto QuadraticWeights(const double x, int& first)
    -> std::array<double, 3>
{
    const auto c = std::round(x);
    const auto t = x - c;
    first = static_cast<int>(c) - 1;
    return {
        0.5 * (0.5 - t) * (0.5 - t), 0.75 - t * t, 0.5 * (0.5 + t) * (0.5 + t)};
}

// Cubic B-spline weights for the voxels at floor(x) - 1 .. floor(x) + 2
inline auto CubicWeights(const double x, int& first) -> std::array<double, 4>
{
    const auto f = std::floor(x);
    const auto t = x - f;
    const auto t2 = t * t;
    const auto t3 = t2 * t;
    first = static_cast<int>(f) - 1;
    return {
        (1 - t) * (1 - t) * (1 - t) / 6, (3 * t3 - 6 * t2 + 4) / 6,
        (-3 * t3 + 3 * t2 + 3 * t + 1) / 6, t3 / 6};
}

template <
    std::size_t N,
    std::array<double, N> (*Weights)(double, int&),
    class GetSlice>
auto BSpline(const cv::Vec3d& p, const cv::Vec3i& size, GetSlice& getSlice)
    -> std::uint16_t
{
    constexpr auto taps = static_cast<int>(N);
    std::array<int, 3> first{};
    const std::array<std::array<double, N>, 3> w{
        Weights(p[0], first[0]), Weights(p[1], first[1]),
        Weights(p[2], first[2])};

    double sum{0};
    for (int k = 0; k < taps; k++) {
        const auto z = first[2] + k;
        if (z < 0 or z >= size[2]) {
            continue;
        }
        const cv::Mat slice = getSlice(z);
        if (slice.empty()) {
            continue;
        }
        double plane{0};
        for (int j = 0; j < taps; j++) {
            const auto y = first[1] + j;
            if (y < 0 or y >= size[1]) {
                continue;
            }
            const auto* row = slice.ptr<std::uint16_t>(y);
            double line{0};
            for (int i = 0; i < taps; i++) {
                const auto x = first[0] + i;
                if (x >= 0 and x < size[0]) {
                    line += w[0][i] * row[x];
                }
            }
            plane += w[1][j] * line;
        }
        sum += w[2][k] * plane;
    }
    return static_cast<std::uint16_t>(cvRound(sum));
}
}  // namespace detail

template <class GetSlice>
auto Interpolate(
    const cv::Vec3d& p,
    const Interpolation i,
    const cv::Vec3i& size,
    GetSlice&& getSlice) -> std::uint16_t
{
    if (not detail::InBounds(p, size)) {
        return 0;
    }
    switch (i) {
        case Interpolation::NearestNeighbor:
            return detail::Nearest(p, size, getSlice);
        case Interpolation::QuadraticBSpline:
            return detail::BSpline<3, detail::QuadraticWeights>(
                p, size, getSlice);
        case Interpolation::CubicBSpline:
            return detail::BSpline<4, detail::CubicWeights>(p, size, getSlice);
        case Interpolation::Trilinear:
        default:
            return detail::Trilinear(p, size, getSlice);
    }
}

}  // namespace volcart
