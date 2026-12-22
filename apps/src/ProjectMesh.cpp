#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>

#include <boost/program_options.hpp>

#include "vc/core/filesystem.hpp"
#include "vc/core/io/ImageIO.hpp"
#include "vc/core/io/MeshIO.hpp"
#include "vc/core/types/Transforms.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/texturing/ProjectMesh.hpp"

namespace vc = volcart;
namespace fs = vc::filesystem;
namespace vct = vc::texturing;
namespace po = boost::program_options;

namespace
{
auto Invert(const vc::Transform3D::Pointer& tfm) -> vc::Transform3D::Pointer
{
    // A composite can't be inverted, but it can be reduced to one transform
    // that can be
    auto stack = vc::CompositeTransform::New();
    stack->push_back(tfm);
    stack->simplify();
    // An empty composite is its own inverse
    if (stack->size() == 0) {
        return tfm;
    }
    if (stack->size() != 1 or not stack->transforms().front()->invertible()) {
        throw std::runtime_error("Transform can't be inverted");
    }
    return stack->transforms().front()->invert();
}
}  // namespace

auto main(int argc, char* argv[]) -> int
{
    ///// Parse the command line options /////
    // All command line options
    // clang-format off
    po::options_description general("General Options");
    general.add_options()
        ("help,h", "Show this message")
        ("input-mesh,i", po::value<std::string>()->required(),
            "Input mesh with reordered texture")
        ("output-ppm,o", po::value<std::string>()->required(),
            "Output PPM file")
        ("target-image,t", po::value<std::string>(),
            "Input target (fixed) image")
        ("tfm", po::value<std::string>(),
            "Transform3D .json file that maps target image pixels to texture "
            "image pixels")
        ("use-first-intersection",
            "Use the ray's first intersection with the mesh rather than the last")
        ("inverse", "Invert the transform. Requires --tfm.");

    po::options_description all("Usage");
    all.add(general);
    // clang-format on

    // Parse the cmd line
    po::variables_map parsed;
    po::store(po::command_line_parser(argc, argv).options(all).run(), parsed);

    // Show the help message
    if (parsed.count("help") > 0 || argc < 2) {
        std::cout << all << '\n';
        return EXIT_SUCCESS;
    }

    // Warn of missing options
    try {
        po::notify(parsed);
        if (parsed.count("inverse") > 0 and parsed.count("tfm") == 0) {
            throw po::error("--inverse requires --tfm");
        }
    } catch (po::error& e) {
        vc::Logger()->error(e.what());
        return EXIT_FAILURE;
    }

    // Get cmd line params
    fs::path meshPath = parsed["input-mesh"].as<std::string>();
    fs::path targetPath;
    if (parsed.count("target-image") > 0) {
        targetPath = parsed["target-image"].as<std::string>();
    }
    fs::path tfmPath;
    if (parsed.count("tfm") > 0) {
        tfmPath = parsed["tfm"].as<std::string>();
    }
    fs::path outPath = parsed["output-ppm"].as<std::string>();
    auto useFirstIntersection = parsed.count("use-first-intersection") > 0;
    auto useInverse = parsed.count("inverse") > 0;

    // Load tfm
    vc::Transform3D::Pointer transform;
    if (!tfmPath.empty()) {
        try {
            transform = vc::Transform3D::Load(tfmPath);
            if (useInverse) {
                transform = Invert(transform);
            }
        } catch (const std::exception& e) {
            vc::Logger()->error(e.what());
            return EXIT_FAILURE;
        }
    }

    /** Load mesh **/
    vc::Logger()->info("Loading mesh...");
    auto meshReaderResult = vc::ReadMesh(meshPath);
    auto mesh = meshReaderResult.mesh;
    auto texture = meshReaderResult.texture;

    // Output
    int ppmWidth, ppmHeight;
    if (!targetPath.empty()) {
        auto target = vc::ReadImage(targetPath);
        ppmWidth = target.cols;
        ppmHeight = target.rows;
    } else {
        ppmWidth = texture.cols;
        ppmHeight = texture.rows;
    }

    /** Process mesh **/
    vc::Logger()->info("Projecting mesh...");
    vct::ProjectMesh projector;
    projector.setMesh(mesh);
    projector.setSampleMode(vct::ProjectMesh::SampleMode::Dimensions);
    projector.setTextureDimensions(texture.cols, texture.rows);
    projector.setPPMDimensions(ppmWidth, ppmHeight);
    projector.setTransform(transform);
    projector.setUseFirstIntersection(useFirstIntersection);
    vc::PerPixelMap ppm;
    try {
        ppm = projector.compute();
    } catch (const std::exception& e) {
        vc::Logger()->error(e.what());
        return EXIT_FAILURE;
    }

    /** Save PPM **/
    vc::Logger()->info("Saving PPM...");
    vc::PerPixelMap::WritePPM(outPath, ppm);

    return EXIT_SUCCESS;
}
