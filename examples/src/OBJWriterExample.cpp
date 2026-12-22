/*
 * Purpose: Write a Plane mesh to an OBJ file with volcart::WriteMesh()
 */

#include <cstdlib>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Plane.hpp"

auto main() -> int
{
    volcart::shapes::Plane plane;
    volcart::WriteMesh("OBJWriterPlaneData.obj", plane.mesh());
    return EXIT_SUCCESS;
}
