#include "vc/apps/render/RenderTexturing.hpp"

#include <cstdint>

#include <boost/program_options.hpp>

namespace po = boost::program_options;

auto GetFilteringOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Generic Texture Filtering Options");
    opts.add_options()
        ("method,m", po::value<int>()->default_value(0),
             "Texturing method: \n"
                 "  0 = Composite\n"
                 "  1 = Intersection\n"
                 "  2 = Integral\n"
                 "  3 = Thickness\n"
                 "  5 = Unmixed (separates touching layers)")
        ("neighborhood-shape,n", po::value<int>()->default_value(0),
             "Neighborhood shape:\n"
                 "  0 = Linear\n"
                 "  1 = Cuboid")
        ("radius,r", po::value<std::vector<double>>()->multitoken(), "Search "
            "radius. Defaults to value calculated from estimated layer "
            "thickness.")
        ("interval,i", po::value<double>()->default_value(1.0),
            "Sampling interval")
        ("direction,d", po::value<int>()->default_value(0),
            "Sample Direction:\n"
                " -1 = Negative\n"
                "  0 = Omni\n"
                "  1 = Positive")
        ("interpolation", po::value<int>()->default_value(0),
            "Sample interpolation:\n"
                "  0 = Trilinear\n"
                "  1 = Nearest neighbor\n"
                "  2 = Quadratic B-spline\n"
                "  3 = Cubic B-spline\n"
                "Options 1-3 avoid moire patterns from max/min filtering. "
                "Nearest neighbor loses subvoxel detail; the B-splines blur "
                "slightly and are slower.")
        ("jitter", po::value<double>()->default_value(0),
            "Move each sample by a reproducible pseudo-random offset of up "
            "to this many voxels along each axis. 0.5 avoids moire "
            "patterns from max/min filtering and keeps subvoxel detail.")
        ("jitter-seed", po::value<std::uint64_t>()->default_value(0),
            "Seed for --jitter")
        ("shading", po::value<int>()->default_value(1),
            "Surface Normal Shading:\n"
                "  0 = Flat\n"
                "  1 = Smooth");
    // clang-format on

    return opts;
}

auto GetAdaptiveNeighborhoodOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Adaptive Neighborhood Options");
    opts.add_options()
        ("adaptive-neighborhood", "Limit each pixel's neighborhood to the "
            "midpoint between its surface and the next surface along the "
            "normal. Keeps touching layers from blending. Applies to the "
            "Composite and Integral methods.")
        ("unmix-neighborhood", "Fit each pixel's profile along the normal "
            "as its own layer plus the next surface on each side, and "
            "subtract the neighbors from the neighborhood before it is used. "
            "Applies to the Composite and Integral methods.")
        ("clearance-mesh", po::value<std::vector<std::string>>()->composing(),
            "Surface to measure clearance against, in the same space as the "
            "PPM. Replaces the PPM's clearance map. To find adjacent wraps, "
            "include the exact mesh the PPM was generated from (e.g. the "
            "--intermediate-mesh of vc_render). May be given multiple times.")
        ("clearance-max-distance", po::value<double>()->default_value(50),
            "Farthest distance at which to look for the next surface.")
        ("clearance-margin", po::value<double>()->default_value(0.5),
            "Adaptive neighborhood: gap left between the neighborhood and "
            "the midpoint to the next surface.")
        ("clearance-min-radius", po::value<double>()->default_value(1.0),
            "Adaptive neighborhood: smallest distance a neighborhood is "
            "limited to in each direction.")
        ("layer-sigma", po::value<double>()->default_value(0),
            "Unmixing: blur width of a single layer (Gaussian sigma "
            "in voxels). Estimated from the data if not positive.")
        ("split-penalty", po::value<double>()->default_value(1.0),
            "Unmixing: how strongly unresolved layers are tied to an "
            "even split of their combined intensity.");
    // clang-format on

    return opts;
}

auto GetCompositeOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Composite Texture Options");
    opts.add_options()
        ("filter,f", po::value<int>()->default_value(1),
            "Filter:\n"
                "  0 = Minimum\n"
                "  1 = Maximum\n"
                "  2 = Median\n"
                "  3 = Mean\n"
                "  4 = Median w/ Averaging");
    // clang-format on

    return opts;
}

auto GetIntegralOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Integral Texture Options");
    opts.add_options()
        ("weight-type,w", po::value<int>()->default_value(0),
            "Weight Type:\n"
                "  0 = None\n"
                "  1 = Linear\n"
                "  2 = Exponential Difference")
        ("linear-weight-direction", po::value<int>()->default_value(0),
            "Linear Weight Direction:\n"
                "  0 = Favor the + normal direction\n"
                "  1 = Favor the - normal direction")
        ("expodiff-exponent", po::value<int>()->default_value(2), "Exponent "
            "applied to the absolute difference values.")
        ("expodiff-base-method", po::value<int>()->default_value(0),
            "Exponential Difference Base Calculation Method:\n"
                "  0 = Mean\n"
                "  1 = Mode\n"
                "  2 = Manually specified")
        ("expodiff-base", po::value<double>()->default_value(0.0), "If the "
            "base calculation method is set to Manual, the value from which "
            "voxel values are differenced.")
        ("clamp-to-max", po::value<std::uint16_t>(), "Clamp values to the specified "
            "maximum.");
    // clang-format on

    return opts;
}

auto GetThicknessOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Thickness Texture Options");
    opts.add_options()
        ("volume-mask", po::value<std::string>(),
            "Path to volumetric mask point set")
        ("normalize-output", po::value<bool>()->default_value(true),
            "Normalize the output image between [0, 1]. If enabled "
            "(default), the output file should be a TIFF file and the "
            "--tiff-floating-point flag should be provided.");
    // clang-format on

    return opts;
}
