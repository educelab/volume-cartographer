#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <unordered_map>

#include <Eigen/Eigen>
#include <boost/program_options.hpp>
#include <smgl/smgl.hpp>

#include "vc/app_support/GetMemorySize.hpp"
#include "vc/core/Version.hpp"
#include "vc/core/filesystem.hpp"
#include "vc/core/io/FileFilters.hpp"
#include "vc/core/io/PointSetIO.hpp"
#include "vc/core/types/VolumePkg.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/core/util/MemorySizeStringParser.hpp"
#include "vc/core/util/String.hpp"
#include "vc/graph.hpp"

namespace vc = volcart;
namespace fs = volcart::filesystem;
namespace po = boost::program_options;

using namespace volcart;

// Volpkg version required by this app
static constexpr int VOLPKG_MIN_VERSION = 6;

// When to smooth the mesh
enum class SmoothOpt { Off = 0, Before, After, Both };

// Flattening algorithm opt
// NOTE: Integer values are part of the CLI interface. New entries must be
// appended after existing values to preserve backward compatibility.
enum class FlatteningAlgorithm {
    ABF_LSCM = 0,
    LSCM = 1,
    Orthographic = 2,
    ABF_HLSCM = 3,
    HLSCM = 4,
};

// Flattening solver opt
using FlatteningSolver = texturing::AngleBasedFlattening::Solver;

// Available texturing algorithms
enum class Method {
    Composite = 0,
    Intersection,
    Integral,
    Thickness,
    Layers,
    Unmixed
};

// What to transform to the target volume
enum class TransformInput { Raw = 0, Resampled, PerPixelMap };

namespace
{

auto GetGeneralOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("General Options");
    opts.add_options()
        ("help,h", "Show this message")
        ("cache-memory-limit", po::value<std::string>(),
         "Maximum size of the slice cache in bytes. Accepts the suffixes: "
         "(K|M|G|T)(B). Default: 50% of the total system memory.")
        ("threads", po::value<int>()->default_value(0),
            "Maximum number of threads.")
        ("log-level", po::value<std::string>()->default_value("info"),
         "Options: off, critical, error, warn, info, debug");
    // clang-format on
    return opts;
}

auto GetIOOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Input/Output Options");
    opts.add_options()
    ("volpkg,v", po::value<std::string>()->required(), "VolumePkg path")
    ("seg,s", po::value<std::string>(), "Segmentation ID")
    ("input-mesh", po::value<std::string>(), "Path to input OBJ or PLY")
    ("volume", po::value<std::string>(),
        "Volume to use for texturing. Default: Segmentation's associated "
        "volume or the first volume in the volume package.")
    ("output-file,o", po::value<std::string>(),
        "Output file path. If not specified, an OBJ file and texture image "
        "will be placed in the current working directory.")
    ("output-ppm", po::value<std::string>(),
        "Output file path for the generated PPM.")
    ("compression", po::value<int>(), "Image compression level")
    ("eager", "Perform eager IO operations where supported")
    ("save-graph", po::value<bool>()->default_value(true),
        "Save the generated render graph into the volume package.");
    // clang-format on

    return opts;
}

auto GetTransformOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Transform Options");
    opts.add_options()
        ("transform", po::value<std::string>(), "The ID of a transform in the "
            "VolumePkg or a path to a Transform3D .json file. If provided, "
            "perform coordinate transforms with the given transform. "
            "Otherwise, uses the default volume-to-volume transform only if "
            "required.")
        ("apply-transform-to", po::value<TransformInput>()->default_value(TransformInput::Raw, "raw"),
            "Selects the input to which the coordinate transform will be "
            "applied. Options: raw (default), resampled, PPM.")
        ("invert-transform", "When provided, invert the transform.")
        ("disable-transform", "When provided, disable all transforms.");
    // clang-format on

    return opts;
}

auto GetMeshingOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Meshing Options");
    opts.add_options()
        ("scale-mesh", po::value<double>(), "Scale the mesh by a linear scale "
            "factor")
        ("enable-mesh-resampling", "Enable ACVD mesh resampling. Automatically "
            "enabled if the input is a Segmentation")
        ("mesh-resample-factor", po::value<double>()->default_value(50),
            "Roughly, the number of vertices per square millimeter in the "
            "output mesh")
        ("mesh-resample-vcount", po::value<std::size_t>(), "The target number of vertices "
            "in the resampled mesh. If specified, overrides both the mesh-resample-factor "
            "and mesh-resample-keep-vcount options.")
        ("mesh-resample-keep-vcount", "If enabled, mesh resampling will "
            "attempt to maintain the number of vertices in the input mesh. "
            "Overrides the value set by --mesh-resample-factor.")
        ("mesh-resample-anisotropic", "Enable the anisotropic extension "
            "of the mesh resampler.")
        ("mesh-resample-gradation", po::value<double>()->default_value(0),
            "Set the resampling gradation constraint.")
        ("mesh-resample-quadrics-level", po::value<std::size_t>()->default_value(1),
            "Set the mesh resampling quadrics optimization level.")
        ("mesh-resample-smoothing", po::value<int>()->default_value(0),
            "Smoothing Options:\n"
            "  0 = Off\n"
            "  1 = Before mesh resampling\n"
            "  2 = After mesh resampling\n"
            "  3 = Both before and after mesh resampling")
        ("mesh-resample-no-cleanup", "Keep the resampled mesh as is. By "
            "default, faces that make it non-manifold are removed, along "
            "with all but its largest connected piece, because ABF and LSCM "
            "can't flatten it otherwise. Orthographic Projection always "
            "keeps the mesh as is.")
        ("intermediate-mesh", po::value<std::string>(),"Output file path for the "
            "intermediate (i.e. scale + resampled) mesh. File is saved prior "
            "to flattening. Useful for testing meshing parameters.")
        ("orient-normals", "Auto-orient surface normals towards the mesh centroid");
    // clang-format on

    return opts;
}

auto GetUVOpts() -> po::options_description
{
    // clang-format off
    po::options_description opts("Flattening & UV Options");
    opts.add_options()
        ("uv-algorithm", po::value<int>()->default_value(0),
            "Select the flattening algorithm:\n"
                "  0 = ABF + LSCM\n"
                "  1 = LSCM\n"
                "  2 = Orthographic Projection\n"
                "  3 = ABF + HierarchicalLSCM\n"
                "  4 = HierarchicalLSCM")
        ("uv-solver", po::value<int>()->default_value(0),
            "Numerical solver method for ABF/LSCM flattening. Affects both\n"
            "the ABF and LSCM steps. Ignored for the LSCM step when using\n"
            "HierarchicalLSCM options:\n"
            "  0 = SparseLU\n"
            "  1 = Conjugate Gradient")
        ("uv-repair-overlaps", "Repair overlap in the ABF/LSCM layout. "
            "Separates parts of the boundary that lie on top of each other. "
            "Ignored for orthographic projection and reused UV maps.")
        ("uv-reuse", "If input-mesh is specified, attempt to use its existing "
            "UV map instead of generating a new one.")
        ("uv-align-to-axis", po::value<UVMap::AlignmentAxis>(),
            "Rotate the UV map so that the specified volume direction is aligned "
            "as well as possible to \'up\' in the texture image (-Y). "
            "Performed before uv-rotate and uv-flip. Options: None, +Z, -Z, "
            "+Y, -Y, +X, -X")
        ("uv-rotate", po::value<double>(), "Rotate the generated UV map by an "
            "angle in degrees (counterclockwise). Performed after "
            "uv-align-to-axis and before uv-flip.")
        ("uv-flip", po::value<int>(),
            "Flip the UV map along an axis. Performed after uv-align-to-axis "
            "and uv-rotate.\n"
            "Axis along which to flip:\n"
                "  0 = Vertical\n"
                "  1 = Horizontal\n"
                "  2 = Both")
        ("uv-plot", po::value<std::string>(), "Plot the UV points and save "
            "it to the provided image path.")
        ("uv-plot-error", po::value<std::string>(), "Plot the UV L-stretch "
            "error metrics and save them to the provided image path. The "
            "provided filename will have \'_l2\' and \'lInf\' appended for "
            "each metric: e.g. providing \'foo.png\' to this argument will "
            "produce image files \'foo_l2.png\' and \'foo_lInf.png\'")
        ("uv-plot-error-legend", po::value<bool>()->default_value(true),
            "If enabled (default), add a legend to the UV error plot images");
    // clang-format on

    return opts;
}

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
                 "  4 = Layers\n"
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
            "Composite, Integral, and Layers methods.")
        ("unmix-neighborhood", "Fit each pixel's profile along the normal "
            "as its own layer plus the next surface on each side, and "
            "subtract the neighbors from the neighborhood before it is used. "
            "Applies to the Composite, Integral, and Layers methods.")
        ("clearance-mesh", po::value<std::vector<std::string>>()->composing(),
            "Additional surface which neighborhoods must not sample, in the "
            "same space as the mesh the PPM was generated from. May be given "
            "multiple times. Pieces dropped by the manifold cleanup after "
            "resampling aren't included unless given here.")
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
            "Normalize the output image between [0, 1]");
    // clang-format on

    return opts;
}
}  // namespace

auto main(int argc, char* argv[]) -> int
{
    ///// Parse the command line options /////
    po::options_description all("Usage");
    all.add(::GetGeneralOpts())
        .add(::GetIOOpts())
        .add(::GetTransformOpts())
        .add(::GetMeshingOpts())
        .add(::GetUVOpts())
        .add(::GetFilteringOpts())
        .add(::GetAdaptiveNeighborhoodOpts())
        .add(::GetCompositeOpts())
        .add(::GetIntegralOpts())
        .add(::GetThicknessOpts());

    // Parse the cmd line
    po::variables_map parsed;
    try {
        po::store(
            po::command_line_parser(argc, argv).options(all).run(), parsed);
    } catch (const po::error& e) {
        Logger()->error(e.what());
        return EXIT_FAILURE;
    }

    // Show the help message
    if (parsed.count("help") > 0 || argc < 5) {
        std::cout << all << "\n";
        return EXIT_SUCCESS;
    }

    // Warn of missing options
    try {
        po::notify(parsed);
    } catch (po::error& e) {
        Logger()->error(e.what());
        return EXIT_FAILURE;
    }

    // Set logging level
    auto logLevel = parsed["log-level"].as<std::string>();
    logging::SetLogLevel(logLevel);
    smgl::SetLogLevel(logLevel);

    // Register VC graph nodes
    vc::RegisterNodes();

    // Limit threads (Eigen+OpenMP)
    Eigen::setNbThreads(parsed["threads"].as<int>());

    ///// Load the volume package /////
    fs::path volpkgPath = parsed["volpkg"].as<std::string>();
    Logger()->info(
        "Loading VolumePkg: {}",
        fs::weakly_canonical(volpkgPath).filename().string());
    VolumePkg::Pointer vpkg;
    try {
        vpkg = VolumePkg::New(volpkgPath);
    } catch (const std::exception& e) {
        Logger()->critical(e.what());
        return EXIT_FAILURE;
    }

    if (vpkg->version() < VOLPKG_MIN_VERSION) {
        vc::Logger()->error(
            "Volume Package is version {} but this program requires version "
            "{}+. ",
            vpkg->version(), VOLPKG_MIN_VERSION);
        return EXIT_FAILURE;
    }

    //// Create the graph pipeline ////
    std::shared_ptr<smgl::Graph> graph;
    if (parsed["save-graph"].as<bool>()) {
        auto render = vpkg->newRender();
        graph = render->graph();
        vc::Logger()->info(
            "Created new Render graph in VolPkg: {}", render->id());
    } else {
        graph = std::make_shared<smgl::Graph>();
    }

    // Add the project metadata
    // clang-format off
    const smgl::Metadata projectInfo{{
        vc::ProjectInfo::Name(), {
            {"version", ProjectInfo::VersionString()},
            {"git-url", ProjectInfo::RepositoryURL()},
            {"git-hash", ProjectInfo::RepositoryHash()},
            {"volpkg", {
                {"path", fs::weakly_canonical(volpkgPath).filename().string()},
                {"name", vpkg->name()}
            }}
        }}
    };
    // clang-format on
    graph->setProjectMetadata(projectInfo);
    // Set up a map to keep a reference to important output ports
    std::unordered_map<std::string, smgl::Output*> results;

    // Detect eager mode
    auto eagerMode = parsed.count("eager") > 0;

    //// Load the segmentation/mesh ////
    const bool loadSeg = parsed.count("seg") > 0;
    const bool loadMesh = parsed.count("input-mesh") > 0;
    if (loadSeg and loadMesh) {
        Logger()->error(
            "Specified mutually exclusive flags: --seg and --input-mesh");
        return EXIT_FAILURE;
    }
    if (not loadSeg and not loadMesh) {
        Logger()->error("Missing required flag: --seg or --input-mesh");
        return EXIT_FAILURE;
    }

    std::string outStem;
    if (loadSeg) {
        Logger()->debug("Loading segmentation");
        const auto id = parsed["seg"].as<std::string>();
        outStem = id;

        auto seg = graph->insertNode<SegmentationSelectorNode>();
        seg->volpkg = vpkg;
        seg->id = id;

        auto getPts = graph->insertNode<SegmentationPropertiesNode>();
        getPts->segmentation = seg->segmentation;

        auto mesher = graph->insertNode<MeshingNode>();
        mesher->points = getPts->pointSet;
        results["mesh"] = &mesher->mesh;
    } else {
        Logger()->debug("Loading mesh");
        const fs::path inputPath = parsed["input-mesh"].as<std::string>();
        outStem = inputPath.stem().string();

        auto reader = graph->insertNode<LoadMeshNode>();
        reader->path = inputPath;
        reader->cacheArgs = true;
        results["mesh"] = &reader->mesh;
        if (parsed.count("uv-reuse") > 0) {
            results["uvMap"] = &reader->uvMap;
        }
    }

    //// Setup the output file path ////
    fs::path outDir;
    fs::path outputPath;
    bool userOutFile{false};
    if (parsed.count("output-file") > 0) {
        auto p = parsed["output-file"].as<std::string>();
        if (fs::is_directory(fs::weakly_canonical(p))) {
            outDir = p;
        } else {
            Logger()->debug("Saving to user-provided output file");
            outputPath = p;
            userOutFile = true;
        }
    }
    if (not userOutFile) {
        Logger()->debug("Saving to default output file");
        outputPath = outDir / (outStem + "_render.obj");
    }

    //// Load the Volume(s) ////
    if (not vpkg->hasVolumes()) {
        Logger()->error("Volume package does not contain any volumes");
        return EXIT_FAILURE;
    }

    // Load the source volume from the segmentation
    Volume::Identifier srcVolId;
    if (loadSeg) {
        auto segId = parsed["seg"].as<std::string>();
        auto seg = vpkg->segmentation(segId);
        if (seg->hasVolumeID()) {
            srcVolId = seg->getVolumeID();
            Logger()->debug("Segmentation associated volume: {}", srcVolId);
        }
    }

    // Get the target volume from options
    Volume::Identifier tgtVolId;
    if (parsed.count("volume") > 0) {
        tgtVolId = parsed["volume"].as<std::string>();
    }

    // helpful booleans
    const bool hasSrc = not srcVolId.empty();
    bool hasTgt = not tgtVolId.empty();
    bool volsDontMatch = srcVolId != tgtVolId;

    // If source is empty and target is empty: default volume, no auto useTfm
    // If source is empty and target is set: tgtVol = tgtVol, no auto useTfm
    // If source is set and target is empty: tgtVol = srcVol, no auto useTfm
    if (hasSrc and not hasTgt) {
        tgtVolId = srcVolId;
        hasTgt = true;
        volsDontMatch = false;
    }

    // Report selected volume
    Logger()->debug("Target volume: {}", (hasTgt) ? tgtVolId : "auto");

    // Verify the target volume is in the vpkg
    Logger()->debug("Adding target volume selector node");
    auto tgtVolSelector = graph->insertNode<VolumeSelectorNode>();
    tgtVolSelector->volpkg = vpkg;
    if (not tgtVolId.empty() and not vpkg->hasVolume(tgtVolId)) {
        Logger()->error(
            "Volume package does not contain volume with ID: {}", tgtVolId);
        return EXIT_FAILURE;
    }
    tgtVolSelector->id = tgtVolId;

    // Set the cache size
    std::size_t cacheBytes{2'000'000'000};
    if (parsed.count("cache-memory-limit") > 0) {
        Logger()->debug("Using user-provided cache size");
        auto cacheSizeOpt = parsed["cache-memory-limit"].as<std::string>();
        cacheBytes = MemorySizeStringParser(cacheSizeOpt);
    } else {
        Logger()->debug("Using automatic cache size");
        cacheBytes = SystemMemorySize() / 2;
    }
    auto tgtVolProps = graph->insertNode<VolumePropertiesNode>();
    tgtVolProps->volumeIn = tgtVolSelector->volume;
    tgtVolProps->cacheMemory = cacheBytes;
    results["voxelsize"] = &tgtVolProps->voxelSize;
    results["volume"] = &tgtVolProps->volumeOut;

    //// Setup transform ////
    Transform3D::Identifier tfmId;
    const bool disableTfm = parsed.count("disable-transform") > 0;
    bool useTfm{false};
    bool tfmIdInVpkg{false};

    // Prioritize transform flag
    if (not disableTfm and parsed.count("transform") > 0) {
        tfmId = parsed["transform"].as<std::string>();
        useTfm = true;
        tfmIdInVpkg = vpkg->hasTransform(tfmId);
    }

    // Source is set and target is set and srcVol != tgtVol: auto useTfm
    else if (not disableTfm and hasSrc and hasTgt and volsDontMatch) {
        // Ask the volume package for transforms
        auto tfms = vpkg->transform(srcVolId, tgtVolId);
        useTfm = tfmIdInVpkg = not tfms.empty();
        tfmId = tfmIdInVpkg ? tfms[0].first : "";

        // Report no and multiple transforms
        if (tfms.empty()) {
            Logger()->warn(
                "Could not find transform from {} to {}. No transform will be "
                "applied.",
                srcVolId, tgtVolId);
        } else if (tfms.size() > 1) {
            Logger()->warn(
                "Found {} transforms from {} to {}. Using transform \"{}\"",
                tfms.size(), srcVolId, tgtVolId, tfmId);
        }
    }

    // When to apply transform
    auto tfmInputType = parsed["apply-transform-to"].as<TransformInput>();

    //// Load transform ////
    if (useTfm and tfmIdInVpkg) {
        Logger()->debug("Loading transform from volpkg: {}", tfmId);
        auto loadTfm = graph->insertNode<TransformSelectorNode>();
        loadTfm->volpkg = vpkg;
        loadTfm->id = tfmId;
        results["transform"] = &loadTfm->transform;
    } else if (useTfm) {
        Logger()->debug("Loading transform from path/ID: {}", tfmId);
        auto loadTfm = graph->insertNode<LoadTransformNode>();
        loadTfm->path = tfmId;
        loadTfm->cacheArgs = true;
        results["transform"] = &loadTfm->transform;
    }

    //// Invert the transform ////
    if (useTfm and parsed.count("invert-transform") > 0) {
        Logger()->debug("Adding invert transform node");
        auto invTfm = graph->insertNode<InvertTransformNode>();
        invTfm->input = *results["transform"];
        results["transform"] = &invTfm->output;
    }

    //// Transform raw input ////
    if (useTfm and tfmInputType == TransformInput::Raw) {
        Logger()->debug("Adding transform raw mesh node");
        auto tfmNode = graph->insertNode<TransformMeshNode>();
        tfmNode->input = *results["mesh"];
        tfmNode->transform = *results["transform"];
        results["mesh"] = &tfmNode->output;
    }

    //// Scale the mesh /////
    if (parsed.count("scale-mesh") > 0) {
        Logger()->debug("Adding scale mesh node");
        auto scaleMesh = graph->insertNode<ScaleMeshNode>();
        scaleMesh->input = *results["mesh"];
        scaleMesh->scaleFactor = parsed["scale-mesh"].as<double>();
        results["mesh"] = &scaleMesh->output;
    }

    ///// Resample and smooth the mesh /////
    auto needResample = loadSeg || parsed.count("enable-mesh-resampling") > 0;
    if (needResample) {
        // Pre-smooth
        auto smoothType =
            static_cast<SmoothOpt>(parsed["mesh-resample-smoothing"].as<int>());
        if (smoothType == SmoothOpt::Both || smoothType == SmoothOpt::Before) {
            Logger()->debug("Adding mesh smoothing node (pre-resample)");
            auto smooth = graph->insertNode<LaplacianSmoothMeshNode>();
            smooth->input = *results["mesh"];
            results["mesh"] = &smooth->output;
        }

        // Setup resampling
        Logger()->debug("Adding mesh resample node");
        auto resample = graph->insertNode<ResampleMeshNode>();
        resample->input = *results["mesh"];
        if (parsed.count("mesh-resample-anisotropic") > 0) {
            resample->mode = ResampleMeshNode::Mode::Anisotropic;
        } else {
            resample->mode = ResampleMeshNode::Mode::Isotropic;
        }
        resample->gradation = parsed["mesh-resample-gradation"].as<double>();
        resample->quadricsOptimizationLevel =
            parsed["mesh-resample-quadrics-level"].as<std::size_t>();

        if (parsed.count("mesh-resample-vcount") > 0) {
            resample->numVertices =
                parsed["mesh-resample-vcount"].as<std::size_t>();
        }

        else if (parsed.count("mesh-resample-keep-vcount") > 0) {
            auto meshProps = graph->insertNode<MeshPropertiesNode>();
            meshProps->mesh = *results["mesh"];
            resample->numVertices = meshProps->numVertices;
        }

        else {
            // Load source volume properties if needed
            if (volsDontMatch and tfmInputType > TransformInput::Raw) {
                Logger()->debug("Adding source volume selector node");
                auto srcVolSelector = graph->insertNode<VolumeSelectorNode>();
                srcVolSelector->volpkg = vpkg;
                if (not srcVolId.empty() and not vpkg->hasVolume(srcVolId)) {
                    Logger()->error(
                        "Volume package does not contain volume with ID: {}",
                        tgtVolId);
                    return EXIT_FAILURE;
                }
                srcVolSelector->id = srcVolId;
                auto srcVolProps = graph->insertNode<VolumePropertiesNode>();
                srcVolProps->volumeIn = srcVolSelector->volume;
                results["voxelsize"] = &srcVolProps->voxelSize;
            }

            Logger()->debug("Using automatic resample factor");
            auto calcVerts = graph->insertNode<CalculateNumVertsNode>();
            calcVerts->mesh = *results["mesh"];
            calcVerts->voxelSize = *results["voxelsize"];
            calcVerts->density = parsed["mesh-resample-factor"].as<double>();
            resample->numVertices = calcVerts->numVerts;
        }
        results["mesh"] = &resample->output;

        // Post-smooth
        if (smoothType == SmoothOpt::Both || smoothType == SmoothOpt::After) {
            Logger()->debug("Adding mesh smoothing node (post-resample)");
            auto smooth = graph->insertNode<LaplacianSmoothMeshNode>();
            smooth->input = *results["mesh"];
            results["mesh"] = &smooth->output;
        }

        // Resampling can make a manifold mesh non-manifold. Orthographic
        // projection doesn't mind, and can also use disconnected pieces.
        const auto orthographic = static_cast<FlatteningAlgorithm>(
                                      parsed["uv-algorithm"].as<int>()) ==
                                  FlatteningAlgorithm::Orthographic;
        if (parsed.count("mesh-resample-no-cleanup") == 0 and
            not orthographic) {
            Logger()->debug("Adding manifold cleanup node");
            auto cleanup = graph->insertNode<ManifoldCleanupNode>();
            cleanup->input = *results["mesh"];
            results["mesh"] = &cleanup->output;
        }
    }

    ///// Reorient the mesh normals /////
    if (parsed.count("orient-normals") > 0) {
        Logger()->debug("Adding normal reorientation node");
        auto orient = graph->insertNode<OrientNormalsNode>();
        orient->input = *results["mesh"];
        orient->referenceMode = OrientNormalsNode::ReferenceMode::Centroid;
        results["mesh"] = &orient->output;
    }

    //// Transform resampled input ////
    if (useTfm and tfmInputType == TransformInput::Resampled) {
        Logger()->debug("Adding transform resampled mesh node");
        auto tfmNode = graph->insertNode<TransformMeshNode>();
        tfmNode->input = *results["mesh"];
        tfmNode->transform = *results["transform"];
        results["mesh"] = &tfmNode->output;
    }

    ///// Save the intermediate mesh /////
    if (parsed.count("intermediate-mesh") > 0) {
        Logger()->debug("Adding node to save intermediate mesh");
        const fs::path meshPath = parsed["intermediate-mesh"].as<std::string>();
        auto writer = graph->insertNode<WriteMeshNode>();
        writer->path = meshPath;
        writer->mesh = *results["mesh"];
    }

    ///// Flattening /////
    if (needResample and results.count("uvMap") > 0) {
        Logger()->warn(
            "Provided '--uv-reuse' option, but input mesh has been "
            "resampled. Ignoring loaded UV map.");
        results.erase("uvMap");
    }

    // Compute a UV map if we're not using a loaded one
    if (results.count("uvMap") == 0) {
        Logger()->debug("Adding UV computation node");
        auto algInt = parsed["uv-algorithm"].as<int>();
        if (algInt < 0 || algInt > 4) {
            Logger()->error("Invalid --uv-algorithm value: {}", algInt);
            return EXIT_FAILURE;
        }
        auto method = static_cast<FlatteningAlgorithm>(algInt);

        auto solverInt = parsed["uv-solver"].as<int>();
        if (solverInt < 0 || solverInt > 1) {
            Logger()->error("Invalid --uv-solver value: {}", solverInt);
            return EXIT_FAILURE;
        }
        auto solver = static_cast<FlatteningSolver>(solverInt);
        if (method == FlatteningAlgorithm::ABF_LSCM ||
            method == FlatteningAlgorithm::ABF_HLSCM ||
            method == FlatteningAlgorithm::LSCM ||
            method == FlatteningAlgorithm::HLSCM) {
            auto flatten = graph->insertNode<ABFNode>();
            flatten->input = *results["mesh"];
            flatten->useABF =
                (method == FlatteningAlgorithm::ABF_LSCM ||
                 method == FlatteningAlgorithm::ABF_HLSCM);
            flatten->useHLSCM =
                (method == FlatteningAlgorithm::ABF_HLSCM ||
                 method == FlatteningAlgorithm::HLSCM);
            flatten->solver = solver;
            flatten->repairOverlaps = parsed.count("uv-repair-overlaps") > 0;
            results["uvMap"] = &flatten->uvMap;
            results["uvMesh"] = &flatten->output;

            auto calcError = graph->insertNode<FlatteningErrorNode>();
            calcError->mesh3D = *results["mesh"];
            calcError->mesh2D = flatten->output;
            results["flatteningError"] = &calcError->error;
        }

        // Orthographic
        else if (method == FlatteningAlgorithm::Orthographic) {
            if (parsed.count("uv-repair-overlaps") > 0) {
                Logger()->warn(
                    "Provided '--uv-repair-overlaps', but overlap repair isn't "
                    "available for orthographic projection. Ignoring.");
            }
            auto flatten = graph->insertNode<OrthographicFlatteningNode>();
            flatten->input = *results["mesh"];
            results["uvMap"] = &flatten->uvMap;
            results["uvMesh"] = &flatten->output;
        }

        // Error
        else {
            Logger()->error(
                "Provided unrecognized flattening option: {}",
                parsed["uv-algorithm"].as<int>());
            return EXIT_FAILURE;
        }
    } else if (parsed.count("uv-repair-overlaps") > 0) {
        Logger()->warn(
            "Provided '--uv-repair-overlaps', but overlap repair isn't "
            "available for UV maps loaded with '--uv-reuse'. Ignoring.");
    }

    // Align to axis
    // Default: +Z
    auto uvAlignAxis{UVMap::AlignmentAxis::ZPos};
    // --uv-reuse Default: None
    if (parsed.count("uv-reuse") > 0) {
        uvAlignAxis = UVMap::AlignmentAxis::None;
    }
    // Override both defaults
    if (parsed.count("uv-align-to-axis") > 0) {
        uvAlignAxis = parsed["uv-align-to-axis"].as<UVMap::AlignmentAxis>();
    }
    if (uvAlignAxis != UVMap::AlignmentAxis::None) {
        Logger()->debug("Adding UV align to axis node");
        auto align = graph->insertNode<AlignUVMapToAxisNode>();
        align->uvMapIn = *results["uvMap"];
        align->mesh = *results["mesh"];
        align->axis = uvAlignAxis;
        results["uvMap"] = &align->uvMapOut;

        // UV Mesh needs to be recalculated after transform
        results.erase("uvMesh");
    }

    // Rotate
    if (parsed.count("uv-rotate") > 0) {
        Logger()->debug("Adding UV rotation node");
        auto rotate = graph->insertNode<RotateUVMapNode>();
        rotate->uvMapIn = *results["uvMap"];
        rotate->theta = parsed["uv-rotate"].as<double>();
        results["uvMap"] = &rotate->uvMapOut;

        // UV Mesh needs to be recalculated after transform
        results.erase("uvMesh");
    }

    // Flip
    if (parsed.count("uv-flip") > 0) {
        Logger()->debug("Adding UV flip node");
        auto axis = static_cast<UVMap::FlipAxis>(parsed["uv-flip"].as<int>());
        auto flip = graph->insertNode<FlipUVMapNode>();
        flip->uvMapIn = *results["uvMap"];
        flip->flipAxis = axis;
        results["uvMap"] = &flip->uvMapOut;

        // UV Mesh needs to be recalculated after transform
        results.erase("uvMesh");
    }

    // UV plotting options
    auto plotUV = parsed.count("uv-plot") > 0;
    auto plotUVError = parsed.count("uv-plot-error") > 0;

    // Make a UV Mesh if we don't have one yet
    if ((plotUV or plotUVError) and results.count("uvMesh") == 0) {
        Logger()->debug("Adding UV meshing node");
        auto mesher = graph->insertNode<UVMapToMeshNode>();
        mesher->inputMesh = *results["mesh"];
        mesher->uvMap = *results["uvMap"];
        mesher->scaleToUVDimensions = true;
        results["uvMesh"] = &mesher->outputMesh;
    }

    // Plot the UV Map
    if (plotUV) {
        Logger()->debug("Adding UV plotting node");
        auto plot = graph->insertNode<PlotUVMapNode>();
        plot->uvMap = *results["uvMap"];
        plot->uvMesh = *results["uvMesh"];

        auto writer = graph->insertNode<WriteImageNode>();
        writer->path = parsed["uv-plot"].as<std::string>();
        writer->image = plot->plot;
    }

    // Generate the PPM
    Logger()->debug("Adding PPM generator node");
    using Shading = PPMGeneratorNode::Shading;
    auto ppmGen = graph->insertNode<PPMGeneratorNode>();
    ppmGen->mesh = *results["mesh"];
    ppmGen->uvMap = *results["uvMap"];
    ppmGen->shading = static_cast<Shading>(parsed["shading"].as<int>());
    results["ppm"] = &ppmGen->ppm;

    // Measure the clearance to the next surface along each pixel's normal
    const auto method = static_cast<Method>(parsed["method"].as<int>());
    const auto adaptive = parsed.count("adaptive-neighborhood") > 0;
    const auto unmix = parsed.count("unmix-neighborhood") > 0;
    const auto unmixed = method == Method::Unmixed;
    const auto hasClearanceMeshes = parsed.count("clearance-mesh") > 0;

    // Skip the measurement when nothing will use or save the result
    const auto limitsNeighborhood = method == Method::Composite or
                                    method == Method::Integral or
                                    method == Method::Layers;
    const auto clearanceUsed =
        unmixed or ((adaptive or unmix) and limitsNeighborhood);
    const auto clearanceSaved =
        parsed.count("output-ppm") > 0 and
        (adaptive or unmix or unmixed or hasClearanceMeshes);
    if (clearanceUsed or clearanceSaved) {
        Logger()->debug("Adding surface clearance nodes");
        const auto maxDist = parsed["clearance-max-distance"].as<double>();

        // The PPM's own mesh finds adjacent wraps of the same surface
        auto meshes = graph->insertNode<CollectMeshesNode>();
        meshes->item = *results["mesh"];

        // Other surfaces
        if (hasClearanceMeshes) {
            // These are used as given, unlike the input mesh
            const auto meshMoved =
                parsed.count("scale-mesh") > 0 or
                (useTfm and tfmInputType != TransformInput::PerPixelMap);
            if (meshMoved) {
                Logger()->warn(
                    "--clearance-mesh surfaces are not scaled or transformed "
                    "with the input mesh. They must already be in the space "
                    "of the scaled and transformed mesh.");
            }

            std::vector<fs::path> paths;
            for (const auto& path :
                 parsed["clearance-mesh"].as<std::vector<std::string>>()) {
                paths.emplace_back(path);
            }
            auto reader = graph->insertNode<LoadMeshesNode>();
            reader->paths = paths;
            reader->cacheArgs = true;
            meshes->list = reader->meshes;
        }

        auto clearance = graph->insertNode<SurfaceClearanceNode>();
        clearance->ppm = *results["ppm"];
        clearance->meshes = meshes->output;
        clearance->maxDistance = maxDist;
        clearance->threads =
            static_cast<std::size_t>(std::max(parsed["threads"].as<int>(), 0));
        results["clearance"] = &clearance->clearance;
    }

    //// Transform resampled input ////
    if (useTfm and tfmInputType == TransformInput::PerPixelMap) {
        // Clearance is re-measured from the PPM as it was before the transform
        if (results.count("clearance") > 0) {
            Logger()->debug("Adding transform clearance node");
            auto tfmClearance = graph->insertNode<TransformClearanceNode>();
            tfmClearance->ppm = *results["ppm"];
            tfmClearance->input = *results["clearance"];
            tfmClearance->transform = *results["transform"];
            results["clearance"] = &tfmClearance->output;
        }

        Logger()->debug("Adding transform PPM node");
        auto tfmNode = graph->insertNode<TransformPPMNode>();
        tfmNode->input = *results["ppm"];
        tfmNode->transform = *results["transform"];
        results["ppm"] = &tfmNode->output;
    }

    // Save the PPM
    if (parsed.count("output-ppm") > 0) {
        Logger()->debug("Adding PPM writer node");
        auto writer = graph->insertNode<WritePPMNode>();
        writer->path = parsed["output-ppm"].as<std::string>();
        writer->ppm = *results["ppm"];
        if (results.count("clearance") > 0) {
            writer->clearance = *results["clearance"];
        }
    }

    // Plot the UV error maps
    // Needs PPM to compute
    if (plotUVError) {
        if (results.count("flatteningError") == 0) {
            Logger()->debug("Adding UV error node");
            auto calcError = graph->insertNode<FlatteningErrorNode>();
            calcError->mesh3D = *results["mesh"];
            calcError->mesh2D = *results["uvMesh"];
            results["flatteningError"] = &calcError->error;
        }

        // PPM properties
        Logger()->debug("Adding PPM properties node");
        auto ppmProps = graph->insertNode<PPMPropertiesNode>();
        ppmProps->ppm = ppmGen->ppm;

        // Generate the error plots
        Logger()->debug("Adding UV error plotting node");
        auto plotErr = graph->insertNode<PlotLStretchErrorNode>();
        plotErr->error = *results["flatteningError"];
        plotErr->cellMap = ppmProps->cellMap;
        plotErr->drawLegend = parsed["uv-plot-error-legend"].as<bool>();

        // Save the images
        Logger()->debug("Adding UV error writer nodes");
        const fs::path baseName = parsed["uv-plot-error"].as<std::string>();
        auto l2File =
            baseName.stem().string() + "_l2" + baseName.extension().string();
        auto writerL2 = graph->insertNode<WriteImageNode>();
        writerL2->path = baseName.parent_path() / l2File;
        writerL2->image = plotErr->l2Plot;

        auto lInfFile =
            baseName.stem().string() + "_lInf" + baseName.extension().string();
        auto writerLInf = graph->insertNode<WriteImageNode>();
        writerLInf->path = baseName.parent_path() / lInfFile;
        writerLInf->image = plotErr->lInfPlot;
    }

    // Neighborhood generator
    Signal<std::size_t, std::size_t, cv::Mat>* imageGeneratedSignal{nullptr};
    if (method != Method::Intersection and method != Method::Thickness) {
        Logger()->debug("Adding neighborhood generator node");
        auto neighborGen = graph->insertNode<NeighborhoodGeneratorNode>();

        // Get shape
        using Shape = NeighborhoodGeneratorNode::Shape;
        auto shape = static_cast<Shape>(parsed["neighborhood-shape"].as<int>());
        const auto lineOnly =
            method == Method::Layers or method == Method::Unmixed;
        if (lineOnly and shape != Shape::Line) {
            Logger()->warn("Forcing linear neighborhood for texturing method.");
            neighborGen->shape = Shape::Line;
        } else {
            neighborGen->shape = shape;
        }

        // Simple parameters
        neighborGen->interval = parsed["interval"].as<double>();
        neighborGen->direction =
            static_cast<Direction>(parsed["direction"].as<int>());
        const auto interpolation =
            static_cast<Interpolation>(parsed["interpolation"].as<int>());
        if (interpolation < Interpolation::Trilinear or
            interpolation > Interpolation::CubicBSpline) {
            Logger()->error("--interpolation must be between 0 and 3");
            return EXIT_FAILURE;
        }
        neighborGen->interpolation = interpolation;
        const auto jitter = parsed["jitter"].as<double>();
        if (jitter < 0) {
            Logger()->error("--jitter cannot be negative");
            return EXIT_FAILURE;
        }
        neighborGen->jitter = jitter;
        neighborGen->jitterSeed = parsed["jitter-seed"].as<std::uint64_t>();

        // Calculate neighbordhood radius
        if (parsed.count("radius") > 0) {
            cv::Vec3d radius;
            auto parsedRadius = parsed["radius"].as<std::vector<double>>();
            if (std::any_of(
                    parsedRadius.begin(), parsedRadius.end(),
                    [](double r) { return r < 0; })) {
                Logger()->error("--radius cannot be negative");
                return EXIT_FAILURE;
            }
            radius[0] = parsedRadius[0];
            radius[1] = radius[2] = std::sqrt(std::abs(radius[0]));
            if (parsedRadius.size() >= 2) {
                radius[1] = parsedRadius[1];
            }
            if (parsedRadius.size() >= 3) {
                radius[2] = parsedRadius[2];
            }
            neighborGen->radius = radius;
        } else {
            auto radiusCalc =
                graph->insertNode<CalculateNeighborhoodRadiusNode>();
            radiusCalc->thickness = vpkg->materialThickness();
            radiusCalc->voxelSize = tgtVolProps->voxelSize;
            neighborGen->radius = radiusCalc->radius;
        }

        results["generator"] = &neighborGen->generator;
    }

    // Setup texturing method
    smgl::Node::Pointer texturing;
    bool textureIsSeq = false;
    if (method == Method::Intersection) {
        Logger()->debug("Adding intersection texture node");
        auto t = graph->insertNode<IntersectionTextureNode>();
        texturing = t;
    }

    else if (method == Method::Composite) {
        Logger()->debug("Adding composite texture node");
        using Filter = CompositeTextureNode::Filter;
        auto filter = static_cast<Filter>(parsed["filter"].as<int>());
        auto t = graph->insertNode<CompositeTextureNode>();
        t->generator = *results["generator"];
        t->adaptive = adaptive;
        t->clearanceMargin = parsed["clearance-margin"].as<double>();
        t->minRadius = parsed["clearance-min-radius"].as<double>();
        t->unmix = unmix;
        t->layerSigma = parsed["layer-sigma"].as<double>();
        t->splitPenalty = parsed["split-penalty"].as<double>();
        t->filter = filter;
        texturing = t;
    }

    else if (method == Method::Integral) {
        Logger()->debug("Adding integral texture node");
        using WeightMethod = IntegralTextureNode::WeightMethod;
        using WeightDirection = IntegralTextureNode::WeightDirection;
        using ExpoDiffBaseMethod = IntegralTextureNode::ExpoDiffBaseMethod;

        auto wType = static_cast<WeightMethod>(parsed["weight-type"].as<int>());
        auto wDir = static_cast<WeightDirection>(
            parsed["linear-weight-direction"].as<int>());
        auto wExponent = parsed["expodiff-exponent"].as<int>();
        auto expoMethod = static_cast<ExpoDiffBaseMethod>(
            parsed["expodiff-base-method"].as<int>());
        auto expoDiffBase = parsed["expodiff-base"].as<double>();
        auto clampToMax = parsed.count("clamp-to-max") > 0;

        auto t = graph->insertNode<IntegralTextureNode>();
        t->generator = *results["generator"];
        t->adaptive = adaptive;
        t->clearanceMargin = parsed["clearance-margin"].as<double>();
        t->minRadius = parsed["clearance-min-radius"].as<double>();
        t->unmix = unmix;
        t->layerSigma = parsed["layer-sigma"].as<double>();
        t->splitPenalty = parsed["split-penalty"].as<double>();
        t->weightMethod = wType;
        t->linearWeightDirection = wDir;
        t->exponentialDiffExponent = wExponent;
        t->exponentialDiffBaseMethod = expoMethod;
        t->exponentialDiffBaseValue = expoDiffBase;
        t->clampValuesToMax = clampToMax;
        if (clampToMax) {
            t->clampMax = parsed["clamp-to-max"].as<std::uint16_t>();
        }
        texturing = t;
    }

    else if (method == Method::Thickness) {
        // Load mask
        if (parsed.count("volume-mask") == 0) {
            vc::Logger()->error(
                "Selected Thickness texturing, but did not provide volume mask "
                "path.");
            std::exit(EXIT_FAILURE);
        }
        Logger()->debug("Adding volume mask reader node");
        auto reader = graph->insertNode<LoadVolumetricMaskNode>();
        reader->cacheArgs = true;
        reader->path = parsed["volume-mask"].as<std::string>();

        Logger()->debug("Adding thickness texture node");
        auto t = graph->insertNode<ThicknessTextureNode>();
        t->volumetricMask = reader->volumetricMask;
        t->normalizeOutput = parsed["normalize-output"].as<bool>();
        t->samplingInterval = parsed["interval"].as<double>();
        texturing = t;
    }

    else if (method == Method::Unmixed) {
        Logger()->debug("Adding unmixed texture node");
        auto t = graph->insertNode<UnmixedTextureNode>();
        t->generator = *results["generator"];
        t->layerSigma = parsed["layer-sigma"].as<double>();
        t->splitPenalty = parsed["split-penalty"].as<double>();
        texturing = t;
    }

    else if (method == Method::Layers) {
        Logger()->debug("Adding layer texture node");
        auto t = graph->insertNode<LayerTextureNode>();
        t->generator = *results["generator"];
        t->adaptive = adaptive;
        t->clearanceMargin = parsed["clearance-margin"].as<double>();
        t->minRadius = parsed["clearance-min-radius"].as<double>();
        t->unmix = unmix;
        t->layerSigma = parsed["layer-sigma"].as<double>();
        t->splitPenalty = parsed["split-penalty"].as<double>();
        t->eagerMode = eagerMode;
        if (eagerMode) {
            imageGeneratedSignal = t->imageComplete();
        }
        texturing = t;
        textureIsSeq = true;
    }

    else {
        Logger()->error(
            "Unrecognized texturing method: {}", parsed["method"].as<int>());
        return EXIT_FAILURE;
    }

    // Set/get generic parameters
    texturing->getInputPort("ppm") = *results["ppm"];
    const auto usesClearance =
        method == Method::Composite or method == Method::Integral or
        method == Method::Layers or method == Method::Unmixed;
    if (adaptive and (not usesClearance or method == Method::Unmixed)) {
        Logger()->warn(
            "--adaptive-neighborhood has no effect with this texturing "
            "method.");
    } else if (
        parsed.count("clearance-mesh") > 0 and not adaptive and not unmix and
        method != Method::Unmixed and parsed.count("output-ppm") == 0) {
        Logger()->warn(
            "--clearance-mesh has no effect without --adaptive-neighborhood, "
            "--unmix-neighborhood, the Unmixed method, or --output-ppm.");
    }
    if (unmix and (not usesClearance or method == Method::Unmixed)) {
        Logger()->warn(
            "--unmix-neighborhood has no effect with this texturing method.");
    }
    if (usesClearance and results.count("clearance") > 0) {
        texturing->getInputPort("clearance") = *results["clearance"];
    }
    texturing->getInputPort("volume") = *results["volume"];
    results["texture"] = &texturing->getOutputPort("texture");

    // If we're generating an image sequence and using the default output file
    // change the name to a sequence
    if (not userOutFile and textureIsSeq) {
        outputPath = outputPath.replace_filename(outStem + "_{}.tif");
    }

    // Set image writer options
    vc::WriteImageOpts writeOpts;
    if (parsed.count("compression") > 0) {
        writeOpts.compression = parsed["compression"].as<int>();
    } else if (vc::IsFileType(outputPath, {"tiff", "tif"})) {
        // Default for tiff in this app: No compression
        writeOpts.compression = 1;
    }

    // Save final outputs
    if (vc::IsFileType(outputPath, {"png", "jpg", "jpeg", "tiff", "tif"})) {
        if (textureIsSeq) {
            Logger()->debug(
                "Adding result image sequence writer node (eager: {})",
                eagerMode);
            auto writer = graph->insertNode<WriteImageSequenceNode>();
            writer->path(outputPath, true);
            writer->images = *results["texture"];
            writer->options(writeOpts, true);
            writer->eagerMode(eagerMode, true);
            if (eagerMode and imageGeneratedSignal) {
                imageGeneratedSignal->connect([writer](
                                                  const std::size_t idx,
                                                  const std::size_t count,
                                                  const cv::Mat& img) {
                    writer->eagerWrite(idx, count, img);
                });
            }
        } else {
            Logger()->debug("Adding result image writer node");
            auto writer = graph->insertNode<WriteImageNode>();
            writer->path = outputPath;
            writer->image = *results["texture"];
            writer->options = writeOpts;
        }
    } else if (vc::IsFileType(outputPath, {"obj", "ply"})) {
        if (textureIsSeq) {
            auto ext = outputPath.extension().string();
            Logger()->error(
                "Image sequences cannot be saved with mesh format: {}", ext);
            return EXIT_FAILURE;
        }
        Logger()->debug("Adding result mesh writer node");
        auto writer = graph->insertNode<WriteMeshNode>();
        writer->path = outputPath;
        writer->mesh = *results["mesh"];
        writer->uvMap = *results["uvMap"];
        writer->texture = *results["texture"];
    } else {
        vc::Logger()->error(
            "Unrecognized output format: {}", outputPath.extension().string());
    }

    // Update the graph
    try {
        Logger()->debug("Starting graph update");
        auto status = graph->update();
        if (status == smgl::Graph::State::Updating) {
            Logger()->error("Graph already updating");
        } else if (status == smgl::Graph::State::Error) {
            Logger()->error("Graph pipeline failed to update");
        } else {
            Logger()->debug("Graph is idle");
        }
    } catch (const std::exception& e) {
        Logger()->error(e.what());
        return EXIT_FAILURE;
    }
    Logger()->info("Done.");
}

///*** Custom program_options validators ***///

// UVAlignmentAxis
// NOLINTNEXTLINE(readability-identifier-naming): Must be exact signature
void validate(
    boost::any& v,
    const std::vector<std::string>& values,
    UVMap::AlignmentAxis* /* target type */,
    int /* unused */)
{
    using namespace boost::program_options;
    // argument only passed once
    validators::check_first_occurrence(v);
    // get a single string, error ir more than one
    const auto& s = validators::get_single_string(values);
    // cast to type
    v = boost::any(boost::lexical_cast<UVMap::AlignmentAxis>(s));
}

namespace volcart
{
auto operator>>(std::istream& is, UVMap::AlignmentAxis& v) -> std::istream&
{
    // get the first token
    std::string s;
    if (not(is >> s)) {
        return is;
    };

    // find a match
    vc::to_lower(s);
    if (s == "none") {
        v = UVMap::AlignmentAxis::None;
        is.clear();
    } else if (s == "+z") {
        v = UVMap::AlignmentAxis::ZPos;
        is.clear();
    } else if (s == "-z") {
        v = UVMap::AlignmentAxis::ZNeg;
        is.clear();
    } else if (s == "+y") {
        v = UVMap::AlignmentAxis::YPos;
        is.clear();
    } else if (s == "-y") {
        v = UVMap::AlignmentAxis::YNeg;
        is.clear();
    } else if (s == "+x") {
        v = UVMap::AlignmentAxis::XPos;
        is.clear();
    } else if (s == "-x") {
        v = UVMap::AlignmentAxis::XNeg;
        is.clear();
    } else {
        is.setstate(std::ios_base::failbit);
    }
    return is;
}
}  // namespace volcart

// TransformInput
// NOLINTNEXTLINE(readability-identifier-naming): Must be exact signature
void validate(
    boost::any& v,
    const std::vector<std::string>& values,
    TransformInput* /* target type */,
    int /* unused */)
{
    using namespace boost::program_options;
    // argument only passed once
    validators::check_first_occurrence(v);
    // get a single string, error ir more than one
    const auto& s = validators::get_single_string(values);
    // cast to type
    v = boost::any(boost::lexical_cast<TransformInput>(s));
}

auto operator>>(std::istream& is, TransformInput& v) -> std::istream&
{
    // get the first token
    std::string s;
    if (not(is >> s)) {
        return is;
    };

    // find a match
    vc::to_lower(s);
    if (s == "raw") {
        v = TransformInput::Raw;
        is.clear();
    } else if (s == "resampled") {
        v = TransformInput::Resampled;
        is.clear();
    } else if (s == "flattened" or s == "perpixelmap" or s == "ppm") {
        v = TransformInput::PerPixelMap;
        is.clear();
    } else {
        is.setstate(std::ios_base::failbit);
    }
    return is;
}