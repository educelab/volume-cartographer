#include "vc/core/neighborhood/NeighborhoodGenerator.hpp"

#include <array>
#include <cmath>
#include <cstring>

using namespace volcart;

namespace
{
// splitmix64 finalizer: a fast, well-mixed 64-bit hash step
auto Mix(std::uint64_t x) -> std::uint64_t
{
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27U)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31U);
}

auto Bits(double d) -> std::uint64_t
{
    std::uint64_t b{};
    std::memcpy(&b, &d, sizeof(b));
    return b;
}

// Quadratic B-spline weights for the voxels at round(x) - 1 .. round(x) + 1
auto QuadraticWeights(double x, int& first) -> std::array<double, 4>
{
    const auto c = std::round(x);
    const auto t = x - c;
    first = static_cast<int>(c) - 1;
    return {
        0.5 * (0.5 - t) * (0.5 - t), 0.75 - t * t, 0.5 * (0.5 + t) * (0.5 + t),
        0};
}

// Cubic B-spline weights for the voxels at floor(x) - 1 .. floor(x) + 2
auto CubicWeights(double x, int& first) -> std::array<double, 4>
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

// Separable B-spline sample. Fetches each slice once; voxels outside the
// volume count as 0, matching Volume::interpolateAt().
auto BSplineAt(const Volume& v, const cv::Vec3d& p, bool cubic) -> std::uint16_t
{
    if (not v.isInBounds(p)) {
        return 0;
    }

    const auto taps = cubic ? 4 : 3;
    const auto weights = cubic ? CubicWeights : QuadraticWeights;
    std::array<int, 3> first{};
    const std::array<std::array<double, 4>, 3> w{
        weights(p[0], first[0]), weights(p[1], first[1]),
        weights(p[2], first[2])};

    const auto width = v.sliceWidth();
    const auto height = v.sliceHeight();
    double sum{0};
    for (int k = 0; k < taps; k++) {
        const auto z = first[2] + k;
        if (z < 0 or z >= v.numSlices()) {
            continue;
        }
        const auto slice = v.getSliceData(z);
        double plane{0};
        for (int j = 0; j < taps; j++) {
            const auto y = first[1] + j;
            if (y < 0 or y >= height) {
                continue;
            }
            const auto* row = slice.ptr<std::uint16_t>(y);
            double line{0};
            for (int i = 0; i < taps; i++) {
                const auto x = first[0] + i;
                if (x >= 0 and x < width) {
                    line += w[0][i] * row[x];
                }
            }
            plane += w[1][j] * line;
        }
        sum += w[2][k] * plane;
    }
    return static_cast<std::uint16_t>(cvRound(sum));
}

// Uniform value in [-1, 1) from a hash
auto Signed(std::uint64_t h) -> double
{
    constexpr double SCALE{1.0 / static_cast<double>(1ULL << 53U)};
    return 2.0 * static_cast<double>(h >> 11U) * SCALE - 1.0;
}
}  // namespace

void NeighborhoodGenerator::setSamplingJitter(double j)
{
    if (j < 0) {
        throw std::invalid_argument("Sampling jitter cannot be negative");
    }
    jitter_ = j;
}

auto NeighborhoodGenerator::sample_(
    const Volume::Pointer& v,
    const cv::Vec3d& pt,
    const cv::Vec3d& p,
    std::size_t idx) const -> std::uint16_t
{
    auto pos = p;
    if (jitter_ > 0) {
        auto key = Mix(jitterSeed_);
        key = Mix(key ^ Bits(pt[0]));
        key = Mix(key ^ Bits(pt[1]));
        key = Mix(key ^ Bits(pt[2]));
        key = Mix(key ^ idx);
        for (int axis = 0; axis < 3; axis++) {
            key = Mix(key);
            pos[axis] += jitter_ * Signed(key);
        }
    }

    switch (interp_) {
        case Interpolation::NearestNeighbor:
            return v->intensityAt(
                cvRound(pos[0]), cvRound(pos[1]), cvRound(pos[2]));
        case Interpolation::QuadraticBSpline:
            return BSplineAt(*v, pos, false);
        case Interpolation::CubicBSpline:
            return BSplineAt(*v, pos, true);
        case Interpolation::Trilinear:
        default:
            return v->interpolateAt(pos);
    }
}
