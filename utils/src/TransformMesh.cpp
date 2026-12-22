#include <cstdlib>
#include <exception>
#include <iostream>

#include <boost/program_options.hpp>

#include "vc/core/filesystem.hpp"
#include "vc/core/io/MeshIO.hpp"
#include "vc/core/types/Transforms.hpp"

namespace fs = volcart::filesystem;
namespace po = boost::program_options;
namespace vc = volcart;

auto main(int argc, char** argv) -> int
{
    ///// Parse the command line options /////
    // All command line options
    // clang-format off
    po::options_description required("General Options");
    required.add_options()
        ("help,h", "Show this message")
        ("input-mesh,i", po::value<std::string>()->required(),
           "Input mesh file")
        ("output-mesh,o", po::value<std::string>()->required(),
           "Output mesh file")
        ("input-tfm", po::value<std::string>(), "Input Transform3D .json "
           "file. Replaces the options below.")
        ("output-tfm,t", po::value<std::string>(), "Output Transform3D .json file");

    po::options_description transformOpts("Transformations");
    transformOpts.add_options()
        ("translate-x,x", po::value<double>()->default_value(0), "X translation")
        ("translate-y,y", po::value<double>()->default_value(0), "Y translation")
        ("translate-z,z", po::value<double>()->default_value(0), "Z translation")
        ("scale,s", po::value<double>()->default_value(1), "Linear scale factor")
        ("scale-precompose", "If enabled, precompose scale transform");

    po::options_description all("Usage");
    all.add(required).add(transformOpts);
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
    } catch (po::error& e) {
        std::cerr << "ERROR: " << e.what() << '\n';
        return EXIT_FAILURE;
    }

    // Load or build the transform
    vc::Transform3D::Pointer tfm;
    if (parsed.count("input-tfm") > 0) {
        try {
            tfm = vc::Transform3D::Load(parsed["input-tfm"].as<std::string>());
        } catch (const std::exception& e) {
            std::cerr << "ERROR: " << e.what() << '\n';
            return EXIT_FAILURE;
        }
    } else {
        // Each call applies after the ones before it
        auto affine = vc::AffineTransform::New();
        const auto scale = parsed["scale"].as<double>();
        const auto scaleFirst = parsed.count("scale-precompose") > 0;
        if (scaleFirst) {
            affine->scale(scale);
        }
        affine->translate(
            parsed["translate-x"].as<double>(),
            parsed["translate-y"].as<double>(),
            parsed["translate-z"].as<double>());
        if (not scaleFirst) {
            affine->scale(scale);
        }
        tfm = affine;
    }

    // Load mesh
    std::cout << "Loading mesh..." << std::endl;
    fs::path inputPath = parsed["input-mesh"].as<std::string>();
    auto meshGroup = vc::ReadMesh(inputPath);

    std::cout << "Applying transform..." << std::endl;
    const auto mesh = vc::ApplyTransform(meshGroup.mesh, tfm);

    // Write the new mesh
    std::cout << "Writing mesh..." << std::endl;
    fs::path outputPath = parsed["output-mesh"].as<std::string>();
    vc::WriteMesh(outputPath, mesh, meshGroup.uv, meshGroup.texture);

    ///// Write the final transformations /////
    if (parsed.count("output-tfm") > 0) {
        std::cout << "Writing transformation to file..." << std::endl;
        try {
            vc::Transform3D::Save(parsed["output-tfm"].as<std::string>(), tfm);
        } catch (const std::exception& e) {
            std::cerr << "ERROR: " << e.what() << '\n';
            return EXIT_FAILURE;
        }
    }

    return EXIT_SUCCESS;
}
