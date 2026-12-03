#include "vc/texturing/UnmixedTexture.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "vc/core/util/Iteration.hpp"
#include "vc/core/util/Logging.hpp"

using namespace volcart;
using namespace volcart::texturing;

using Texture = UnmixedTexture::Texture;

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

auto UnmixedTexture::New() -> Pointer
{
    return std::make_shared<UnmixedTexture>();
}

void UnmixedTexture::setGenerator(LineGenerator::Pointer g)
{
    gen_ = std::move(g);
}

void UnmixedTexture::setLayerSigma(double s) { sigma_ = s; }

auto UnmixedTexture::layerSigma() const -> double { return usedSigma_; }

void UnmixedTexture::setSplitPenalty(double p) { splitPenalty_ = p; }

auto UnmixedTexture::estimate_sigma_(const std::vector<double>& offsets) const
    -> double
{
    // Pixels with nothing else in the sampled range
    const auto radius = std::max(-offsets.front(), offsets.back());
    std::vector<std::pair<std::size_t, std::size_t>> isolated;
    for (const auto [y, x] : ppm_->getMappingCoords()) {
        if (not clearance_.empty()) {
            const auto& c = clearance_.at<cv::Vec2f>(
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
            return (*ppm_)(lhs.first, lhs.second)[2] <
                   (*ppm_)(rhs.first, rhs.second)[2];
        });

    // Mean profile
    std::vector<double> mean(offsets.size(), 0);
    for (const auto& [y, x] : subset) {
        const auto& m = ppm_->getMapping(y, x);
        const auto n = gen_->compute(
            vol_, {m[0], m[1], m[2]}, {cv::Vec3d{m[3], m[4], m[5]}});
        for (const auto [it, v] : enumerate(n)) {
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

auto UnmixedTexture::compute() -> Texture
{
    if (not gen_) {
        throw std::runtime_error("Missing generator");
    }
    const auto offsets = gen_->offsets();
    if (offsets.size() < 4) {
        throw std::runtime_error("Need at least 4 samples along the normal");
    }

    // Setup
    result_.clear();
    load_clearance_(false);
    const auto height = static_cast<int>(ppm_->height());
    const auto width = static_cast<int>(ppm_->width());
    cv::Mat image = cv::Mat::zeros(height, width, CV_16UC1);

    // Layer profile
    usedSigma_ = sigma_ > 0 ? sigma_ : estimate_sigma_(offsets);
    const auto sigma = usedSigma_;
    Logger()->debug("[UnmixedTexture] Layer sigma: {}", sigma);
    std::vector<double> own;
    double ownNorm{0};
    for (const auto& t : offsets) {
        own.push_back(Gaussian(t, sigma));
        ownNorm += own.back() * own.back();
    }
    const auto reach =
        std::max(-offsets.front(), offsets.back()) + REACH_SIGMAS * sigma;

    // Get the mappings
    auto mappings = ppm_->getMappingCoords();

    // Sort the mappings by Z-value
    std::sort(
        mappings.begin(), mappings.end(),
        [&](const auto& lhs, const auto& rhs) {
            return (*ppm_)(lhs.y, lhs.x)[2] < (*ppm_)(rhs.y, rhs.x)[2];
        });

    // Iterate through the mappings
    constexpr auto INF = std::numeric_limits<float>::infinity();
    progressStarted();
    for (const auto [idx, coord] : enumerate(mappings)) {
        progressUpdated(idx);

        // Sample the profile
        const auto [y, x] = coord;
        const auto v = static_cast<int>(y);
        const auto u = static_cast<int>(x);
        const auto& m = ppm_->getMapping(y, x);
        const cv::Vec3d pos{m[0], m[1], m[2]};
        const cv::Vec3d normal{m[3], m[4], m[5]};
        const auto profile = gen_->compute(vol_, pos, {normal});

        // Signed positions of the next surface on each side
        cv::Vec2f clearance{INF, INF};
        if (not clearance_.empty()) {
            clearance = clearance_.at<cv::Vec2f>(v, u);
        }
        const std::array<double, 2> neighbors{-clearance[0], clearance[1]};

        // Normal equations for: own layer, two neighbors, background
        Eigen::Matrix4d ata = Eigen::Matrix4d::Zero();
        Eigen::Vector4d aty = Eigen::Vector4d::Zero();
        for (const auto [it, value] : enumerate(profile)) {
            Eigen::Vector4d row{own[it], 0, 0, 1};
            for (const auto i : {0, 1}) {
                if (std::abs(neighbors[i]) <= reach) {
                    row[i + 1] = Gaussian(offsets[it] - neighbors[i], sigma);
                }
            }
            ata += row * row.transpose();
            aty += row * static_cast<double>(value);
        }
        for (const auto i : {0, 1}) {
            const auto j = i + 1;
            if (std::abs(neighbors[i]) > reach) {
                // Unused term
                ata(j, j) = 1;
                continue;
            }
            // Tie the layers together as their profiles become the same
            const auto d = neighbors[i];
            const auto overlap = std::exp(-d * d / (4 * sigma * sigma));
            const auto w = splitPenalty_ * ownNorm * overlap * overlap /
                           std::max(1 - overlap, 1e-3);
            ata(0, 0) += w;
            ata(j, j) += w;
            ata(0, j) -= w;
            ata(j, 0) -= w;
        }
        const Eigen::Vector4d fit = ata.ldlt().solve(aty);

        // Own layer on the local background
        const auto value = std::max(fit[0], 0.0) + fit[3];
        image.at<std::uint16_t>(v, u) = static_cast<std::uint16_t>(
            std::clamp(std::round(value), 0.0, 65535.0));
    }
    progressComplete();

    // Set output
    result_.push_back(image);

    return result_;
}
