/*
 * Purpose: Run volcart::texturing::AngleBasedFlattening and write results to
 * file for each shape. The ABF+LSCM and LSCM-only output files are read by
 * ABFTest.cpp as reference meshes. The ABF+HLSCM and HLSCM-only cases
 * demonstrate the new HierarchicalLSCM API but do not produce reference files.
 */

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/Spiral.hpp"
#include "vc/texturing/AngleBasedFlattening.hpp"

auto main() -> int
{
    // Create the mesh writer

    // Set up the test objects
    volcart::shapes::Plane plane;
    volcart::shapes::Arch arch;
    volcart::shapes::Spiral spiral(20, 10);
    volcart::texturing::AngleBasedFlattening abf;

    // Disable HLSCM for all reference-file cases so output matches ABFTest.cpp
    abf.setUseHLSCM(false);

    //// Plane tests ////
    // Plane ABF & LSCM
    abf.setMesh(plane.itkMesh());
    abf.setUseABF(true);
    abf.compute();
    volcart::WriteMesh("abf_Plane.obj", volcart::ITKMeshToMesh(abf.getMesh()));

    // Plane LSCM only
    abf.setMesh(plane.itkMesh());
    abf.setUseABF(false);
    abf.compute();
    volcart::WriteMesh(
        "abf_Plane_LSCMOnly.obj", volcart::ITKMeshToMesh(abf.getMesh()));

    //// Arch tests ////
    // Arch ABF & LSCM
    abf.setMesh(arch.itkMesh());
    abf.setUseABF(true);
    abf.compute();
    volcart::WriteMesh("abf_Arch.obj", volcart::ITKMeshToMesh(abf.getMesh()));

    // Arch LSCM only
    abf.setMesh(arch.itkMesh());
    abf.setUseABF(false);
    abf.compute();
    volcart::WriteMesh(
        "abf_Arch_LSCMOnly.obj", volcart::ITKMeshToMesh(abf.getMesh()));

    //// Spiral tests ////
    // Spiral ABF & LSCM
    abf.setMesh(spiral.itkMesh());
    abf.setUseABF(true);
    abf.compute();
    volcart::WriteMesh("abf_Spiral.obj", volcart::ITKMeshToMesh(abf.getMesh()));

    // Spiral LSCM only
    abf.setMesh(spiral.itkMesh());
    abf.setUseABF(false);
    abf.compute();
    volcart::WriteMesh(
        "abf_Spiral_LSCMOnly.obj", volcart::ITKMeshToMesh(abf.getMesh()));

    //// HierarchicalLSCM examples ////
    abf.setUseHLSCM(true);

    // Plane ABF + HierarchicalLSCM
    abf.setMesh(plane.itkMesh());
    abf.setUseABF(true);
    abf.compute();

    // Plane HierarchicalLSCM only
    abf.setMesh(plane.itkMesh());
    abf.setUseABF(false);
    abf.compute();

    // Arch ABF + HierarchicalLSCM
    abf.setMesh(arch.itkMesh());
    abf.setUseABF(true);
    abf.compute();

    // Arch HierarchicalLSCM only
    abf.setMesh(arch.itkMesh());
    abf.setUseABF(false);
    abf.compute();

    return EXIT_SUCCESS;
}
