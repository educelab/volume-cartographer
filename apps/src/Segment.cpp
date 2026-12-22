#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>

#include <boost/program_options.hpp>

#include "vc/app_support/GeneralOptions.hpp"
#include "vc/app_support/GetMemorySize.hpp"
#include "vc/app_support/ProgressIndicator.hpp"
#include "vc/core/filesystem.hpp"
#include "vc/core/io/PointSetIO.hpp"
#include "vc/core/types/VolumePkg.hpp"
#include "vc/core/util/DateTime.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/core/util/MemorySizeStringParser.hpp"
#include "vc/meshing/OrderedPointSetMesher.hpp"
#include "vc/segmentation/LocalResliceParticleSim.hpp"
#include "vc/segmentation/OpticalFlowSegmentation.hpp"
#include "vc/segmentation/ThinnedFloodFillSegmentation.hpp"

namespace fs = volcart::filesystem;
namespace po = boost::program_options;
namespace vc = volcart;
namespace vs = vc::segmentation;

// Volpkg version required by this app
static constexpr int VOLPKG_MIN_VERSION = 6;

// Default values for global options
static const double kDefaultStep = 1;

// Default values for LRPS options
static const int kDefaultNumIters = 15;
static const double kDefaultAlpha = 1.0 / 3.0;
static const double kDefaultK1 = 0.5;
static const double kDefaultK2 = 0.5;
static const double kDefaultBeta = 1.0 / 3.0;
static const double kDefaultDelta = 1.0 / 3.0;
static const int kDefaultPeakDistanceWeight = 50;
static const bool kDefaultConsiderPrevious = false;
static constexpr int kDefaultResliceSize = 32;

// Default values for OFS options
static constexpr int kDefaultOutsideThreshold = 80;
static constexpr int kDefaultFlowThreshold = 80;
static constexpr int kDefaultMaxDisplacement = 10;
static constexpr int kDefaultSmoothThreshold = 180;

static int SaveInterval{-1};
static int CurrentIteration{0};

enum class Algorithm { LRPS, OFS, TFF };

using PointSet = vs::ThinnedFloodFillSegmentation::PointSet;
using VoxelMask = vs::ThinnedFloodFillSegmentation::VoxelMask;

static void WritePointset(const PointSet& pointset);
static void WriteIntermediatePointset(const PointSet& pointset);
static void WriteMaskPointset(const VoxelMask& pointset);

auto main(int argc, char* argv[]) -> int
{
    // Set up options
    // clang-format off
    po::options_description required("Required arguments");
    required.add_options()
        ("volpkg,v", po::value<std::string>()->required(), "VolumePkg path")
        ("seg,s", po::value<std::string>()->required(), "Segmentation ID")
        ("method,m", po::value<std::string>()->required(),
            "Segmentation method: LRPS, OFS, TFF")
        ("volume", po::value<std::string>(),
            "Volume to use for texturing. Default: Segmentation's associated "
            "volume or the first volume in the volume package.")
        ("start-index", po::value<std::size_t>(),
            "Starting slice index. Default to highest z-index in path. "
            "Required to segment backward.")
        ("end-index", po::value<std::size_t>(),
            "Ending slice index. Mutually exclusive with 'stride'")
        ("stride", po::value<std::size_t>(),
            "Number of slices to propagate through relative to the starting slice index. "
            "Mutually exclusive with 'end-index'")
        ("step-size", po::value<double>()->default_value(kDefaultStep),
            "Z distance travelled per iteration")
        ("dump-vis", "Write full visualization information to disk as algorithm runs")
            ("verbose","Output debugging information");

    // LRPS options
    po::options_description lrpsOptions("Local Reslice Particle Sim Options");
    lrpsOptions.add_options()
        ("num-iters,n", po::value<int>()->default_value(kDefaultNumIters),
            "Number of optimization iterations")
        ("reslice-size,r", po::value<int>()->default_value(kDefaultResliceSize),
         "Size of reslice window")
        ("alpha,a", po::value<double>()->default_value(kDefaultAlpha),
            "Coefficient for internal energy metric")
        ("k1", po::value<double>()->default_value(kDefaultK1),
            "Coefficient for first derivative term in internal energy metric")
        ("k2", po::value<double>()->default_value(kDefaultK2),
            "Coefficient for second derivative term in internal energy metric")
        ("beta,b", po::value<double>()->default_value(kDefaultBeta),
            "Coefficient for curve tension energy metric")
        ("delta,d", po::value<double>()->default_value(kDefaultDelta),
            "Coefficient for curve curvature energy metric")
        ("distance-weight",
            po::value<int>()->default_value(kDefaultPeakDistanceWeight),
            "Weighting for distance vs maxima intensity")
        ("consider-previous,p",
            po::value<bool>()->default_value(kDefaultConsiderPrevious),
            "Consider propagation of a point's previous XY position as a "
            "candidate when optimizing each iteration")
        ("visualize", "Display curve visualization as algorithm runs");

    // OFS options
    po::options_description ofsOptions("Optical Flow Segmentation Options");
    ofsOptions.add_options()
        ("ofs-outside-thresh",
            po::value<int>()->default_value(kDefaultOutsideThreshold),
            "Smooth points darker than this, which are likely to be outside "
            "the sheet [0-255]")
        ("ofs-flow-thresh",
            po::value<int>()->default_value(kDefaultFlowThreshold),
            "Ignore pixels darker than this when averaging the optical flow "
            "of a region [0-255]")
        ("ofs-max-displacement",
            po::value<int>()->default_value(kDefaultMaxDisplacement),
            "If a point moves more than this many pixels in one step, use the "
            "average optical flow of its region")
        ("ofs-smooth-thresh",
            po::value<int>()->default_value(kDefaultSmoothThreshold),
            "Smooth points brighter than this [0-255]");

    // TFF options
    po::options_description tffOptions("Thinned Flood Fill Segmentation Options");
    tffOptions.add_options()
        ("tff-low-thresh,l", po::value<std::uint16_t>()->default_value(14135),
             "Low threshold for the bounded flood-fill component [0-65535]")
        ("tff-high-thresh,t", po::value<std::uint16_t>()->default_value(65535),
             "High threshold for the bounded flood-fill component [0-65535]")
        ("tff-dt-thresh", po::value<float>(),
             "Low threshold for the normalized distance transform [0-1]")
        ("closing-kernel-size,k", po::value<int>()->default_value(5),
             "Size of the kernel used for closing")
        ("spur-length", po::value<std::size_t>()->default_value(6),
            "Spurs smaller than this size will be removed from the skeleton.")
        ("max-seed-radius", po::value<std::size_t>(),
            "Max radius a seed point can have when measuring the thickness of the page.")
        ("measure-vert", "Measure the thickness of the page by going vertically (+/- y) "
            "from each seed point (measures horizontally by default)")
        ("save-interval", po::value<int>(),
            "Save the segmentation after a specified number of slices.")
        ("save-mask","Save the mask created by the segmentation algorithm.");
    // clang-format on
    po::options_description all("Usage");
    all.add(GetGeneralOpts())
        .add(required)
        .add(lrpsOptions)
        .add(ofsOptions)
        .add(tffOptions);

    // Parse and handle options
    po::variables_map parsed;
    po::store(po::parse_command_line(argc, argv, all), parsed);

    // Display help
    if (argc == 1 || parsed.count("help")) {
        std::cout << all << '\n';
        std::exit(1);
    }

    // Set logging level
    if (parsed.count("verbose") > 0) {
        vc::Logger()->set_level(spdlog::level::debug);
    }

    // Check mutually exclusive arguments
    if (parsed.count("end-index") && parsed.count("stride")) {
        std::cerr << "[error]: 'end-index' and 'stride' are mutually exclusive"
                  << '\n';
        std::exit(1);
    }

    // Warn of missing options
    try {
        po::notify(parsed);
    } catch (po::error& e) {
        std::cerr << "[error]: " << e.what() << '\n';
        return EXIT_FAILURE;
    }

    Algorithm alg;
    auto method = parsed["method"].as<std::string>();
    std::transform(method.begin(), method.end(), method.begin(), ::tolower);
    std::cout << "Segmentation method: " << method << std::endl;
    if (method == "lrps") {
        alg = Algorithm::LRPS;
    } else if (method == "ofs") {
        alg = Algorithm::OFS;
    } else if (method == "tff") {
        alg = Algorithm::TFF;
    } else {
        std::cerr << "[error]: Unknown algorithm type. Must be one of ['LRPS', "
                     "'OFS', 'TFF']"
                  << '\n';
        std::exit(1);
    }

    // Check the OFS thresholds, which are compared to 8-bit intensities
    for (const std::string opt :
         {"ofs-outside-thresh", "ofs-flow-thresh", "ofs-smooth-thresh"}) {
        const auto val = parsed[opt].as<int>();
        if (val < 0 or val > 255) {
            std::cerr << "[error]: '" << opt << "' must be between 0 and 255"
                      << '\n';
            return EXIT_FAILURE;
        }
    }
    if (parsed["ofs-max-displacement"].as<int>() < 0) {
        std::cerr << "[error]: 'ofs-max-displacement' can't be negative"
                  << '\n';
        return EXIT_FAILURE;
    }

    ///// Load the volume package /////
    fs::path volpkgPath = parsed["volpkg"].as<std::string>();
    if (not fs::exists(volpkgPath)) {
        vc::Logger()->error("VolPkg does not exist: {}", volpkgPath.string());
        return EXIT_FAILURE;
    }
    vc::VolumePkg vpkg(volpkgPath);
    if (vpkg.version() < VOLPKG_MIN_VERSION) {
        vc::Logger()->error(
            "Volume Package is version {} but this program requires version "
            "{}+. ",
            vpkg.version(), VOLPKG_MIN_VERSION);
        return EXIT_FAILURE;
    }

    ///// Load the segmentation /////
    vc::Segmentation::Pointer seg;
    auto segID = parsed["seg"].as<std::string>();
    try {
        seg = vpkg.segmentation(segID);
    } catch (const std::exception& e) {
        std::cerr << "Cannot load segmentation. ";
        std::cerr << "Please check the provided ID: " << segID << '\n';
        std::cerr << e.what() << '\n';
        return EXIT_FAILURE;
    }

    ///// Load the Volume /////
    vc::Volume::Pointer volume;
    vc::Volume::Identifier volID;

    if (parsed.count("volume")) {
        volID = parsed["volume"].as<std::string>();
    } else if (seg->hasVolumeID()) {
        volID = seg->getVolumeID();
    }

    try {
        if (!volID.empty()) {
            volume = vpkg.volume(volID);
        } else {
            volume = vpkg.volume();
        }
    } catch (const std::exception& e) {
        std::cerr << "Cannot load volume. ";
        std::cerr << "Please check that the Volume Package has volumes and "
                     "that the volume ID is correct. "
                  << volID << '\n';
        std::cerr << e.what() << '\n';
        return EXIT_FAILURE;
    }

    // Set the cache size
    std::size_t cacheBytes;
    if (parsed.count("cache-memory-limit")) {
        auto cacheSizeOpt = parsed["cache-memory-limit"].as<std::string>();
        cacheBytes = vc::MemorySizeStringParser(cacheSizeOpt);
    } else {
        cacheBytes = SystemMemorySize() / 2;
    }
    volume->setCacheMemoryInBytes(cacheBytes);
    std::cout << "Volume Cache :: ";
    std::cout << "Capacity: " << volume->getCacheCapacity() << " || ";
    std::cout << "Size: " << vc::BytesToMemorySizeString(cacheBytes);
    std::cout << std::endl;

    // Setup
    // Load the segmentation
    auto masterCloud = seg->getPointSet();

    auto chainLength = masterCloud.width();

    // Find the last row on the starting slice. Rows can be more than one slice
    // apart. If no start index is given, use the last row that isn't null.
    const auto haveStart = parsed.count("start-index") > 0;
    std::size_t startIndex{0};
    if (haveStart) {
        startIndex = parsed["start-index"].as<std::size_t>();
    }
    bool foundStart{false};
    auto startRow = masterCloud.height();
    while (startRow > 0) {
        const auto slice = vs::ChainSegmentationAlgorithm::StartSlice(
            masterCloud.getRow(--startRow));
        if (slice < 0) {
            continue;
        }
        const auto z = static_cast<std::size_t>(slice);
        if (not haveStart or z == startIndex) {
            startIndex = z;
            foundStart = true;
            break;
        }
    }
    if (not foundStart) {
        std::cerr << "[error]: Segmentation has no points on "
                  << (haveStart ? "slice " + std::to_string(startIndex)
                                : "any slice")
                  << std::endl;
        return EXIT_FAILURE;
    }
    if (not haveStart) {
        std::cout
            << "No starting index given. Defaulting to max Z in point set: "
            << startIndex << std::endl;
    }

    // Step size
    auto step = parsed["step-size"].as<double>();
    if (alg != Algorithm::TFF and
        not(step >= 1 and step <= std::numeric_limits<int>::max() and
            std::floor(step) == step)) {
        std::cerr << "[error]: 'step-size' must be a whole number of at least 1"
                  << std::endl;
        return EXIT_FAILURE;
    }

    // Figure out endIndex using either start-index or stride
    std::size_t endIndex{0};
    if (parsed.count("end-index") > 0) {
        endIndex = parsed["end-index"].as<std::size_t>();
    } else if (parsed.count("stride") > 0) {
        // Negative values wrap around when parsed
        const auto stride = parsed["stride"].as<std::size_t>();
        if (stride > std::size_t(std::numeric_limits<int>::max())) {
            std::cerr << "[error]: Stride is out of range. To segment "
                         "backward, use --end-index."
                      << std::endl;
            return EXIT_FAILURE;
        }
        endIndex = startIndex + stride;
        endIndex = std::min(endIndex, std::size_t(volume->numSlices() - 1));
    } else {
        endIndex = std::size_t(volume->numSlices() - 1);
        std::cout << "No end index given. Defaulting to max Z in volume: "
                  << endIndex << std::endl;
    }

    // The algorithms use int indices, so a larger value (or a negative one that
    // wrapped around when parsed) would change the direction of the run
    if (endIndex > std::size_t(std::numeric_limits<int>::max())) {
        std::cerr << "[error]: Ending slice is out of range" << std::endl;
        return EXIT_FAILURE;
    }

    // Sanity check for whether we actually need to run the algorithm
    if (startIndex == endIndex) {
        std::cerr << "[info]: Starting slice and ending slice are both "
                  << startIndex << ". Nothing to segment." << std::endl;
        std::exit(1);
    }
    const auto backwards = endIndex < startIndex;
    if (backwards and alg == Algorithm::TFF) {
        std::cerr << "[error]: Ending slice " << endIndex
                  << " is below starting slice " << startIndex
                  << ". TFF can't segment backward." << std::endl;
        std::exit(1);
    }

    // The default start is the highest slice, so a backward run from it would
    // replace nearly every row down to the target and remove the rest
    if (backwards and not haveStart) {
        std::cerr << "[error]: Ending slice " << endIndex
                  << " is below the highest slice, " << startIndex
                  << ". To segment backward, set --start-index." << std::endl;
        return EXIT_FAILURE;
    }

    // Prepare our clouds
    // Get the upper, immutable cloud
    auto immutableCloud = masterCloud.copyRows(0, startRow);

    // Get the starting path pts.
    auto segPath = masterCloud.getRow(startRow);

    // Filter -1 points
    segPath.erase(
        std::remove_if(
            std::begin(segPath), std::end(segPath),
            [](auto e) { return e[2] == -1; }),
        std::end(segPath));

    // Starting paths must have the same number of points as the input width to
    // maintain ordering
    if (segPath.size() != chainLength) {
        std::cerr << std::endl;
        std::cerr << "[error]: Starting chain length does not match expected "
                     "chain length."
                  << std::endl;
        std::cerr << "           Expected: " << chainLength << std::endl;
        std::cerr << "           Actual: " << segPath.size() << std::endl;
        std::cerr << "       Consider using a lower starting index value."
                  << std::endl
                  << std::endl;
        std::exit(1);
    }

    // Progress reporting
    auto enableProgress = parsed["progress"].as<bool>();
    vc::ProgressConfig cfg;
    if (parsed.count("progress-interval") > 0) {
        cfg.interval = vc::DurationFromString(
            parsed["progress-interval"].as<std::string>());
    }

    // Run the algorithms
    vc::OrderedPointSet<cv::Vec3d> mutableCloud;
    auto status = vs::ChainSegmentationAlgorithm::Status::Success;
    if (alg == Algorithm::LRPS) {
        // Run segmentation using path as our starting points
        vs::LocalResliceSegmentation segmenter;
        segmenter.setChain(segPath);
        segmenter.setVolume(volume);
        segmenter.setMaterialThickness(vpkg.materialThickness());
        segmenter.setTargetZIndex(endIndex);
        segmenter.setStepSize(step);
        segmenter.setOptimizationIterations(parsed["num-iters"].as<int>());
        segmenter.setResliceSize(parsed["reslice-size"].as<int>());
        segmenter.setAlpha(parsed["alpha"].as<double>());
        segmenter.setK1(parsed["k1"].as<double>());
        segmenter.setK2(parsed["k2"].as<double>());
        segmenter.setBeta(parsed["beta"].as<double>());
        segmenter.setDelta(parsed["delta"].as<double>());
        segmenter.setDistanceWeightFactor(parsed["distance-weight"].as<int>());
        segmenter.setConsiderPrevious(parsed["consider-previous"].as<bool>());
        segmenter.setVisualize(parsed.count("visualize") > 0);
        segmenter.setDumpVis(parsed.count("dump-vis") > 0);
        if (enableProgress) {
            vc::ReportProgress(segmenter, "Segmenting", cfg);
        }
        mutableCloud = segmenter.compute();
        status = segmenter.getStatus();
    }

    else if (alg == Algorithm::OFS) {
        vs::OpticalFlowSegmentation segmenter;
        segmenter.setChain(segPath);
        segmenter.setVolume(volume);
        segmenter.setMaterialThickness(vpkg.materialThickness());
        segmenter.setTargetZIndex(static_cast<int>(endIndex));
        segmenter.setStepSize(step);
        segmenter.setOutsideThreshold(
            static_cast<std::uint8_t>(parsed["ofs-outside-thresh"].as<int>()));
        segmenter.setOFThreshold(
            static_cast<std::uint8_t>(parsed["ofs-flow-thresh"].as<int>()));
        segmenter.setOFDispThreshold(
            static_cast<std::uint32_t>(
                parsed["ofs-max-displacement"].as<int>()));
        segmenter.setSmoothBrightnessThreshold(
            static_cast<std::uint8_t>(parsed["ofs-smooth-thresh"].as<int>()));
        segmenter.setDumpVis(parsed.count("dump-vis") > 0);
        if (enableProgress) {
            vc::ReportProgress(segmenter, "Segmenting", cfg);
        }
        mutableCloud = segmenter.compute();
        status = segmenter.getStatus();
    }

    else if (alg == Algorithm::TFF) {
        vs::ThinnedFloodFillSegmentation segmenter;
        segmenter.setSeedPoints(segPath);
        segmenter.setVolume(volume);
        segmenter.setIterations(endIndex - startIndex + 1);
        segmenter.setFFLowThreshold(
            parsed["tff-low-thresh"].as<std::uint16_t>());
        segmenter.setFFHighThreshold(
            parsed["tff-high-thresh"].as<std::uint16_t>());
        if (parsed.count("tff-dt-thresh") > 0) {
            auto dtt = parsed["tff-dt-thresh"].as<float>();
            segmenter.setDistanceTransformThreshold(dtt);
        }
        segmenter.setClosingKernelSize(parsed["closing-kernel-size"].as<int>());
        segmenter.setSpurLengthThreshold(
            parsed["spur-length"].as<std::size_t>());
        if (parsed.count("max-seed-radius") > 0) {
            auto r = parsed["max-seed-radius"].as<std::size_t>();
            segmenter.setMaxRadius(r);
        }
        segmenter.setMeasureVertical(parsed.count("measure-vert") > 0);
        segmenter.setDumpVis(parsed.count("dump-vis") > 0);

        if (parsed.count("save-interval") > 0) {
            SaveInterval = parsed["save-interval"].as<int>();
            if (SaveInterval > 0) {
                segmenter.pointsetUpdated.connect(WriteIntermediatePointset);
            }
        }
        if (parsed.count("save-mask") > 0) {
            segmenter.maskUpdated.connect(WriteMaskPointset);
        }
        if (enableProgress) {
            vc::ReportProgress(segmenter, "Segmenting", cfg);
        }
        auto skeleton = segmenter.compute();

        // Regular pointsets aren't fully supported in the main logic yet
        // Write our point set and exit early
        WritePointset(skeleton);
        return 0;
    }

    // Don't remove existing rows if the run only returned the starting chain
    if (mutableCloud.height() < 2) {
        std::cerr << "[error]: No new slices were segmented. The segmentation "
                     "was not changed."
                  << std::endl;
        return EXIT_FAILURE;
    }
    if (status == vs::ChainSegmentationAlgorithm::Status::ReturnedEarly) {
        const auto lastRow = backwards ? 0 : mutableCloud.height() - 1;
        std::cerr << "[warning]: Segmentation stopped early at slice "
                  << mutableCloud.getRow(lastRow)[0][2] << std::endl;
    }

    // The result only meets the existing surface at the starting slice, so
    // remove every row past the start in the direction of the run (ADR 0003)
    if (backwards) {
        immutableCloud = mutableCloud;
        if (startRow + 1 < masterCloud.height()) {
            immutableCloud.append(
                masterCloud.copyRows(startRow + 1, masterCloud.height()));
        }
    } else {
        immutableCloud.append(mutableCloud);
    }

    // Save point cloud and mesh
    seg->setPointSet(immutableCloud);
}

static void WritePointset(const PointSet& pointset)
{
    vc::PointSetIO<cv::Vec3d>::WritePointSet("pointset.vcps", pointset);
}

static void WriteIntermediatePointset(const PointSet& pointset)
{
    // Save intermediate pointsets if we're doing that
    if (++CurrentIteration % SaveInterval == 0) {
        WritePointset(pointset);
    }
}

static void WriteMaskPointset(const VoxelMask& pointset)
{
    vc::PointSetIO<cv::Vec3i>::WritePointSet("mask_pointset.vcps", pointset);
}
