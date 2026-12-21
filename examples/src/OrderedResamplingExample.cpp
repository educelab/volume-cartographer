#include <iostream>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/meshing/OrderedResampling.hpp"

auto main() -> int
{

    volcart::shapes::Plane plane(10, 10);
    int width = plane.orderedWidth();
    int height = plane.orderedHeight();

    volcart::meshing::OrderedResampling orderedResampling;
    orderedResampling.setMesh(plane.mesh(), width, height);
    orderedResampling.compute();

    volcart::WriteMesh(
        "OrderedResampling_Plane.obj", orderedResampling.getOutputMesh());

    volcart::shapes::Arch arch(20, 20);
    width = arch.orderedWidth();
    height = arch.orderedHeight();

    orderedResampling.setMesh(arch.mesh(), width, height);
    orderedResampling.compute();

    volcart::WriteMesh(
        "OrderedResampling_Arch.obj", orderedResampling.getOutputMesh());

    return EXIT_SUCCESS;
}
