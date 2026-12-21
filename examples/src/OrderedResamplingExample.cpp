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
    orderedResampling.setMesh(plane.itkMesh(), width, height);
    orderedResampling.compute();

    volcart::WriteMesh(
        "OrderedResampling_Plane.obj",
        volcart::ITKMeshToMesh(orderedResampling.getOutputMesh()));

    volcart::shapes::Arch arch(20, 20);
    width = arch.orderedWidth();
    height = arch.orderedHeight();

    orderedResampling.setMesh(arch.itkMesh(), width, height);
    orderedResampling.compute();

    volcart::WriteMesh(
        "OrderedResampling_Arch.obj",
        volcart::ITKMeshToMesh(orderedResampling.getOutputMesh()));

    return EXIT_SUCCESS;
}
