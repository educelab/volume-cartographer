/*
 * Purpose: Run volcart::meshing::SmoothNormals() and write results to file.
 *          Saved file will be read in by the SmoothNormalsTest.cpp file under
 *          v-c/testing/meshing.
 *
 * Note: Uses a smoothing factor of 2, which is mirrored in the corresponding
 * test.
 *       Creates an obj file for each of the derived shapes after calling
 * SmoothNormals().
 */

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Cone.hpp"
#include "vc/core/shapes/Cube.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/Sphere.hpp"
#include "vc/meshing/SmoothNormals.hpp"

auto main() -> int
{

    // smoothing factor
    double factor = 2;

    // Declare shape objects
    volcart::shapes::Plane Plane;
    volcart::shapes::Cube Cube;
    volcart::shapes::Arch Arch;
    volcart::shapes::Sphere Sphere;
    volcart::shapes::Cone Cone;

    // Declare our obj writer

    ///////////
    // Plane //
    ///////////

    volcart::WriteMesh(
        "PlaneWithSmoothedNormals.obj",
        volcart::ITKMeshToMesh(
            volcart::meshing::SmoothNormals(Plane.itkMesh(), factor)));

    //////////
    // Cube //
    //////////

    // using our writer;
    volcart::WriteMesh(
        "CubeWithSmoothedNormals.obj",
        volcart::ITKMeshToMesh(
            volcart::meshing::SmoothNormals(Cube.itkMesh(), factor)));

    //////////
    // Arch //
    //////////

    volcart::WriteMesh(
        "ArchWithSmoothedNormals.obj",
        volcart::ITKMeshToMesh(
            volcart::meshing::SmoothNormals(Arch.itkMesh(), factor)));

    ////////////
    // Sphere //
    ////////////

    volcart::WriteMesh(
        "SphereWithSmoothedNormals.obj",
        volcart::ITKMeshToMesh(
            volcart::meshing::SmoothNormals(Sphere.itkMesh(), factor)));

    //////////
    // Cone //
    //////////

    volcart::WriteMesh(
        "ConeWithSmoothedNormals.obj",
        volcart::ITKMeshToMesh(
            volcart::meshing::SmoothNormals(Cone.itkMesh(), factor)));

    return EXIT_SUCCESS;
}
