#include "vc/apps/render/SamplingOptions.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/core/util/Logging.hpp"

namespace po = boost::program_options;
using volcart::Interpolation;

namespace
{
// Indexed by Interpolation
constexpr std::array<const char*, 4> NAMES{
    "Trilinear", "Nearest neighbor", "Quadratic B-spline", "Cubic B-spline"};
static_assert(
    NAMES.size() == static_cast<std::size_t>(Interpolation::CubicBSpline) + 1);

const auto MAX_INTERP = std::to_string(NAMES.size() - 1);
}  // namespace

auto GetSamplingOpts() -> po::options_description
{
    std::string interpHelp = "Sample interpolation:\n";
    for (std::size_t i = 0; i < NAMES.size(); i++) {
        interpHelp += "  " + std::to_string(i) + " = " + NAMES[i] + "\n";
    }
    interpHelp +=
        "2 and 3 remove most of the rings that max/min filtering shows from "
        "aliasing against the voxel grid, but blur slightly. 1 only removes "
        "the noise-driven part and loses subvoxel "
        "detail.";

    const auto checkInterp = [](const int i) {
        if (i < 0 or i > static_cast<int>(NAMES.size()) - 1) {
            throw po::error(
                "--interpolation must be between 0 and " + MAX_INTERP);
        }
    };
    const auto checkJitter = [](const double j) {
        if (not(j >= 0) or std::isinf(j)) {
            throw po::error("--jitter must be a finite number >= 0");
        }
    };

    // clang-format off
    po::options_description opts("Sampling Options");
    opts.add_options()
        ("interpolation",
            po::value<int>()->default_value(0)->notifier(checkInterp),
            interpHelp.c_str())
        ("jitter", po::value<double>()->default_value(0)->notifier(checkJitter),
            "Move each sample by a reproducible pseudo-random offset of up "
            "to this many voxels along each axis. 0.5 breaks up "
            "aliasing rings from max/min filtering into fine grain.")
        ("jitter-seed", po::value<std::uint64_t>()->default_value(0),
            "Seed for --jitter");
    // clang-format on
    return opts;
}

void CheckInterval(const double i)
{
    if (not(i > 0) or std::isinf(i)) {
        throw po::error("--interval must be a finite number > 0");
    }
}

void ReportEffectiveRadius(
    const std::vector<double>& radii,
    const double interval,
    const std::size_t numRequested)
{
    std::string given;
    std::string effective;
    bool differs{false};
    bool warn{false};
    for (std::size_t i = 0; i < radii.size(); i++) {
        volcart::LineGenerator line;
        line.setSamplingRadius(radii[i]);
        line.setSamplingInterval(interval);
        const auto r = line.offsets().back();
        if (std::abs(radii[i] - r) > 1e-5 * interval) {
            differs = true;
            warn = warn or i < numRequested;
        }
        const std::string sep = i > 0 ? " x " : "";
        given += sep + fmt::format("{:.4g}", radii[i]);
        effective += sep + fmt::format("{:.4g}", r);
    }
    if (differs) {
        volcart::Logger()->log(
            warn ? spdlog::level::warn : spdlog::level::info,
            "Effective radius is {}, not {}, because samples are {:.4g} apart",
            effective, given, interval);
    }
}

auto InterpolationName(const Interpolation i) -> std::string
{
    return NAMES.at(static_cast<std::size_t>(i));
}
