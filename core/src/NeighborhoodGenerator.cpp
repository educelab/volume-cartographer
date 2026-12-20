#include "vc/core/neighborhood/NeighborhoodGenerator.hpp"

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

    if (interp_ == Interpolation::NearestNeighbor) {
        return v->intensityAt(
            cvRound(pos[0]), cvRound(pos[1]), cvRound(pos[2]));
    }
    return v->interpolateAt(pos);
}
