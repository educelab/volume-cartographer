/*
 * Purpose: Run volcart::meshing::ScaleMesh() on each shape and write the
 *          results. These are the golden files that
 *          meshing/test/ScaleMeshTest.cpp reads.
 */

#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Cone.hpp"
#include "vc/core/shapes/Cube.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/Sphere.hpp"
#include "vc/meshing/ScaleMesh.hpp"

auto main() -> int
{
    namespace vcs = volcart::shapes;
    const std::vector<
        std::pair<std::string, std::shared_ptr<vcs::ShapePrimitive>>>
        shapes{
            {"Plane", std::make_shared<vcs::Plane>()},
            {"Cube", std::make_shared<vcs::Cube>()},
            {"Arch", std::make_shared<vcs::Arch>()},
            {"Sphere", std::make_shared<vcs::Sphere>()},
            {"Cone", std::make_shared<vcs::Cone>()}};

    // A scale factor of 3 matches the tests
    for (const auto& [name, shape] : shapes) {
        const auto scaled = volcart::meshing::ScaleMesh(shape->mesh(), 3);
        volcart::WriteMesh("Scaled" + name + "Mesh.obj", scaled);
    }
    volcart::WriteMesh("Cone.obj", vcs::Cone().mesh());

    return EXIT_SUCCESS;
}
