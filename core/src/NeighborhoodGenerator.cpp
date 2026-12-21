#include "vc/core/neighborhood/NeighborhoodGenerator.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>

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

// Uniform value in [-1, 1) from a hash
auto Signed(std::uint64_t h) -> double
{
    constexpr double SCALE{1.0 / static_cast<double>(1ULL << 53U)};
    return 2.0 * static_cast<double>(h >> 11U) * SCALE - 1.0;
}
}  // namespace

NeighborhoodGenerator::NeighborhoodGenerator(const std::size_t dim) : dim_{dim}
{
}

auto NeighborhoodGenerator::dim() -> std::size_t { return dim_; }

void NeighborhoodGenerator::setSamplingRadius(
    const double r, const std::size_t axis)
{
    if (r < 0) {
        throw std::invalid_argument("Sampling radius cannot be negative");
    }
    radius_[axis] = r;
}

void NeighborhoodGenerator::setSamplingRadius(
    const double r0, const double r1, const double r2)
{
    setSamplingRadius(cv::Vec3d{r0, r1, r2});
}

void NeighborhoodGenerator::setSamplingRadius(const cv::Vec3d& radii)
{
    if (radii[0] < 0 or radii[1] < 0 or radii[2] < 0) {
        throw std::invalid_argument("Sampling radius cannot be negative");
    }
    radius_ = radii;
}

void NeighborhoodGenerator::setSamplingInterval(const double i)
{
    interval_ = i;
}

void NeighborhoodGenerator::setSamplingDirection(const Direction d)
{
    direction_ = d;
}

void NeighborhoodGenerator::setAutoGenAxes(const bool b) { autoGenAxes_ = b; }

void NeighborhoodGenerator::setInterpolation(const Interpolation i)
{
    interp_ = i;
}

auto NeighborhoodGenerator::interpolation() const -> Interpolation
{
    return interp_;
}

void NeighborhoodGenerator::setSamplingJitter(const double j)
{
    // Also rejects NaN, which would turn every sample into 0
    if (not(j >= 0) or std::isinf(j)) {
        throw std::invalid_argument("Sampling jitter must be finite and >= 0");
    }
    jitter_ = j;
}

auto NeighborhoodGenerator::samplingJitter() const -> double { return jitter_; }

void NeighborhoodGenerator::setJitterSeed(const std::uint64_t s)
{
    jitterSeed_ = s;
}

auto NeighborhoodGenerator::jitterSeed() const -> std::uint64_t
{
    return jitterSeed_;
}

auto NeighborhoodGenerator::sample(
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

    return v->interpolateAt(pos, interp_);
}
