#include "LayerModel.hpp"

#include <array>
#include <functional>
#include <iterator>
#include <numeric>
#include <stdexcept>
#include <utility>

#include <Eigen/Dense>

#include "vc/core/util/Iteration.hpp"

namespace volcart::texturing::detail
{
namespace
{
// Most isolated pixels averaged when estimating the layer width
constexpr std::size_t MAX_SIGMA_SAMPLES{20000};
// Neighbors farther than the sampling radius plus this many sigmas are ignored
constexpr double REACH_SIGMAS{2.0};

auto Gaussian(double t, double sigma) -> double
{
    return std::exp(-0.5 * (t / sigma) * (t / sigma));
}

// Residual of fitting a * gaussian + c to a profile
auto SingleLayerResidual(
    const std::vector<double>& offsets,
    const std::vector<double>& profile,
    double sigma) -> double
{
    Eigen::MatrixXd a(offsets.size(), 2);
    Eigen::VectorXd y(offsets.size());
    for (std::size_t i = 0; i < offsets.size(); i++) {
        a(i, 0) = Gaussian(offsets[i], sigma);
        a(i, 1) = 1;
        y(i) = profile[i];
    }
    const Eigen::Vector2d x = a.colPivHouseholderQr().solve(y);
    return (a * x - y).squaredNorm();
}
}  // namespace

auto EstimateLayerSigma(
    const PerPixelMap& ppm,
    const Volume::Pointer& vol,
    const NeighborhoodGenerator::Pointer& gen,
    const cv::Mat& clearance) -> double
{
    const auto offsets = gen->offsets();
    if (offsets.size() < 4) {
        throw std::runtime_error("Need at least 4 samples along the normal");
    }
    const auto extents = gen->extents();
    const auto stride = std::accumulate(
        std::next(extents.begin()), extents.end(), std::size_t{1},
        std::multiplies<>());

    // Pixels with nothing else in the sampled range
    const auto radius = std::max(-offsets.front(), offsets.back());
    std::vector<std::pair<std::size_t, std::size_t>> isolated;
    for (const auto [y, x] : ppm.getMappingCoords()) {
        if (not clearance.empty()) {
            const auto& c = clearance.at<cv::Vec2f>(
                static_cast<int>(y), static_cast<int>(x));
            if (std::min(c[0], c[1]) < 3 * radius) {
                continue;
            }
        }
        isolated.emplace_back(y, x);
    }
    if (isolated.empty()) {
        throw std::runtime_error(
            "No isolated pixels to estimate the layer width from. Set it "
            "manually.");
    }

    // Even subset, sorted by Z-value to keep the volume's slice cache warm
    const auto step =
        std::max<std::size_t>(isolated.size() / MAX_SIGMA_SAMPLES, 1);
    std::vector<std::pair<std::size_t, std::size_t>> subset;
    for (std::size_t i = 0; i < isolated.size(); i += step) {
        subset.push_back(isolated[i]);
    }
    std::sort(
        subset.begin(), subset.end(), [&](const auto& lhs, const auto& rhs) {
            return ppm(lhs.first, lhs.second)[2] <
                   ppm(rhs.first, rhs.second)[2];
        });

    // Mean profile
    std::vector<double> mean(offsets.size(), 0);
    for (const auto& [y, x] : subset) {
        const auto& m = ppm.getMapping(y, x);
        const auto n = gen->compute(
            vol, {m[0], m[1], m[2]}, {cv::Vec3d{m[3], m[4], m[5]}});
        for (const auto [it, v] : enumerate(SliceMeans(n, stride))) {
            mean[it] += v;
        }
    }
    for (auto& v : mean) {
        v /= static_cast<double>(subset.size());
    }

    // Search the widths the sampling can resolve
    const auto interval = offsets[1] - offsets[0];
    auto best = interval;
    auto bestResidual = std::numeric_limits<double>::max();
    for (auto s = interval / 2; s <= radius; s += interval / 20) {
        const auto r = SingleLayerResidual(offsets, mean, s);
        if (r < bestResidual) {
            bestResidual = r;
            best = s;
        }
    }
    return best;
}

LayerModel::LayerModel(
    std::vector<double> offsets, double sigma, double splitPenalty)
    : offsets_{std::move(offsets)}, sigma_{sigma}, splitPenalty_{splitPenalty}
{
    if (offsets_.size() < 4) {
        throw std::runtime_error("Need at least 4 samples along the normal");
    }
    for (const auto& t : offsets_) {
        own_.push_back(Gaussian(t, sigma_));
        ownNorm_ += own_.back() * own_.back();
    }
    reach_ = std::max(-offsets_.front(), offsets_.back()) +
             REACH_SIGMAS * sigma_;
}

auto LayerModel::hasNeighbors(const cv::Vec2f& clearance) const -> bool
{
    return clearance[0] <= reach_ or clearance[1] <= reach_;
}

auto LayerModel::fit(
    const std::vector<double>& profile, const cv::Vec2f& clearance) const
    -> cv::Vec4d
{
    // Signed positions of the next surface on each side
    const std::array<double, 2> neighbors{-clearance[0], clearance[1]};

    // Normal equations for: own layer, two neighbors, background
    Eigen::Matrix4d ata = Eigen::Matrix4d::Zero();
    Eigen::Vector4d aty = Eigen::Vector4d::Zero();
    for (const auto [it, value] : enumerate(profile)) {
        Eigen::Vector4d row{own_[it], 0, 0, 1};
        for (const auto i : {0, 1}) {
            if (std::abs(neighbors[i]) <= reach_) {
                row[i + 1] = Gaussian(offsets_[it] - neighbors[i], sigma_);
            }
        }
        ata += row * row.transpose();
        aty += row * value;
    }
    for (const auto i : {0, 1}) {
        const auto j = i + 1;
        if (not(std::abs(neighbors[i]) <= reach_)) {
            // Unused term
            ata(j, j) = 1;
            continue;
        }
        // Tie the layers together as their profiles become the same
        const auto d = neighbors[i];
        const auto overlap = std::exp(-d * d / (4 * sigma_ * sigma_));
        const auto w = splitPenalty_ * ownNorm_ * overlap * overlap /
                       std::max(1 - overlap, 1e-3);
        ata(0, 0) += w;
        ata(j, j) += w;
        ata(0, j) -= w;
        ata(j, 0) -= w;
    }
    const Eigen::Vector4d x = ata.ldlt().solve(aty);
    return {x[0], x[1], x[2], x[3]};
}

auto LayerModel::neighbors(
    const cv::Vec2d& intensities,
    const cv::Vec2f& clearance,
    std::size_t idx) const -> double
{
    const std::array<double, 2> positions{-clearance[0], clearance[1]};
    double value{0};
    for (const auto i : {0, 1}) {
        if (std::abs(positions[i]) <= reach_ and intensities[i] > 0) {
            value += intensities[i] *
                     Gaussian(offsets_[idx] - positions[i], sigma_);
        }
    }
    return value;
}
}  // namespace volcart::texturing::detail
