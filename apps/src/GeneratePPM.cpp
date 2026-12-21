#include <cstddef>
#include <cstdlib>
#include <exception>

#include <boost/program_options.hpp>
#include <educelab/core/utils/String.hpp>

#include "vc/app_support/ProgressIndicator.hpp"
#include "vc/core/filesystem.hpp"
#include "vc/core/io/MeshIO.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/meshing/OrientNormals.hpp"
#include "vc/texturing/AngleBasedFlattening.hpp"
#include "vc/texturing/PPMGenerator.hpp"

namespace vc = volcart;
namespace vcm = volcart::meshing;
namespace vct = volcart::texturing;
namespace fs = volcart::filesystem;
namespace po = boost::program_options;
namespace el = educelab;

using Solver = vct::AngleBasedFlattening::Solver;

auto main(int argc, char* argv[]) -> int
{
    // clang-format off
    po::options_description all("Usage");
    all.add_options()
        ("help,h", "Show this message")
        ("input-mesh,i", po::value<std::string>()->required(),
            "Path to the input mesh")
        ("output-ppm,o", po::value<std::string>()->required(),
            "Path for the output ppm")
        ("uv-reuse", "If input-mesh is specified, attempt to use its existing "
            "UV map instead of generating a new one.")
        ("uv-method,m", po::value<std::string>()->default_value("ABF"),
            "Flattening method: [ABF, ABF-HLSCM, LSCM, HLSCM]")
        ("uv-solver,s", po::value<std::string>()->default_value("SparseLU"),
            "Numerical solver method (ignored for HLSCM methods): "
            "[SparseLU, CG]")
        ("uv-repair-overlaps", "Repair overlap in the flattened layout. "
            "Separates parts of the boundary that lie on top of each other. "
            "Ignored for reused UV maps.")
        ("orient-normals", "Auto-orient surface normals towards the mesh centroid");
    // clang-format on

    // parsed will hold the values of all parsed options as a Map
    po::variables_map parsed;
    po::store(po::command_line_parser(argc, argv).options(all).run(), parsed);

    // Show the help message
    if (parsed.count("help") > 0 || argc < 3) {
        std::cout << all << '\n';
        return EXIT_SUCCESS;
    }

    // Warn of missing options
    try {
        po::notify(parsed);
    } catch (po::error& e) {
        vc::Logger()->error(e.what());
        return EXIT_FAILURE;
    }

    // Get inputs
    fs::path meshPath = parsed["input-mesh"].as<std::string>();
    fs::path ppmPath = parsed["output-ppm"].as<std::string>();

    // Load mesh
    vc::Logger()->info("Loading mesh");
    auto meshFile = vc::ReadMesh(meshPath);
    auto mesh = vc::MeshToITKMesh(meshFile.mesh);
    auto uvMap = meshFile.uv;

    // Reorient the surface normals
    if (parsed.count("orient-normals") > 0) {
        vcm::OrientNormals orient;
        orient.setReferenceMode(vcm::OrientNormals::ReferenceMode::Centroid);
        orient.setMesh(vc::ITKMeshToMesh(mesh));
        mesh = vc::MeshToITKMesh(orient.compute());
    }

    // Parse flattening method
    bool useABF{true};
    bool useHLSCM{false};
    auto method = el::to_lower_copy(parsed["uv-method"].as<std::string>());
    if (method == "abf") {
        useABF = true;
        useHLSCM = false;
    } else if (method == "abf-hlscm") {
        useABF = true;
        useHLSCM = true;
    } else if (method == "lscm") {
        useABF = false;
        useHLSCM = false;
    } else if (method == "hlscm") {
        useABF = false;
        useHLSCM = true;
    } else {
        vc::Logger()->error("Unknown flattening method: {}", method);
        return EXIT_FAILURE;
    }

    // Parse solver
    auto solver = Solver::SparseLU;
    auto solverStr = el::to_lower_copy(parsed["uv-solver"].as<std::string>());
    if (solverStr == "cg") {
        solver = Solver::ConjugateGradient;
    } else if (solverStr != "sparselu") {
        vc::Logger()->error("Unknown solver: {}", solverStr);
        return EXIT_FAILURE;
    }

    // Generate UV map
    auto genUV = parsed.count("uv-reuse") == 0;
    if (genUV or not uvMap) {
        vct::AngleBasedFlattening abf;
        abf.setUseABF(useABF);
        abf.setUseHLSCM(useHLSCM);
        abf.setSolver(solver);
        abf.setRepairOverlaps(parsed.count("uv-repair-overlaps") > 0);
        abf.setMesh(mesh);
        try {
            abf.compute();
        } catch (const std::exception& e) {
            vc::Logger()->error("Failed to flatten mesh: {}", e.what());
            return EXIT_FAILURE;
        }

        // Get UV map
        uvMap = abf.getUVMap();
    } else if (parsed.count("uv-repair-overlaps") > 0) {
        vc::Logger()->warn(
            "Provided '--uv-repair-overlaps', but overlap repair isn't "
            "available for UV maps loaded with '--uv-reuse'. Ignoring.");
    }

    auto width = static_cast<std::size_t>(std::ceil(uvMap->ratio().width));
    auto height =
        static_cast<std::size_t>(std::ceil(width / uvMap->ratio().aspect));

    // PPM
    vc::Logger()->info("Generating per-pixel map");
    vct::PPMGenerator p;
    p.setDimensions(height, width);
    p.setMesh(mesh);
    p.setUVMap(uvMap);
    p.compute();

    // Write PPM
    vc::Logger()->info("Writing per-pixel map");
    vc::PerPixelMap::WritePPM(ppmPath, *p.getPPM());

    return EXIT_SUCCESS;
}
