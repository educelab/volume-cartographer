/*
 * Purpose: Run volcart::meshing::SmoothNormals() on each shape with a radius
 *          of 2 and write the results. These are the golden files that
 *          meshing/test/SmoothNormalsTest.cpp reads.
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
#include "vc/meshing/SmoothNormals.hpp"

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

    constexpr double radius{2};
    for (const auto& [name, shape] : shapes) {
        const auto smoothed =
            volcart::meshing::SmoothNormals(shape->mesh(), radius);
        volcart::WriteMesh(name + "WithSmoothedNormals.obj", smoothed);
    }

    return EXIT_SUCCESS;
}
