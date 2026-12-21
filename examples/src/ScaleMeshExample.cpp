/*
 * Purpose: Run volcart::meshing::ScaleMesh() and write results to file
 *          for each shape.
 *          Saved file wills be read in by the ScaleMeshTest.cpp file under
 *          vc/testing/meshing.
 */

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Cone.hpp"
#include "vc/core/shapes/Cube.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/Sphere.hpp"
#include "vc/meshing/ScaleMesh.hpp"

auto main() -> int
{

    // init shapes
    volcart::shapes::Plane Plane;
    volcart::shapes::Cube Cube;
    volcart::shapes::Arch Arch;
    volcart::shapes::Sphere Sphere;
    volcart::shapes::Cone Cone;

    // create itkMesh
    volcart::ITKMesh::Pointer in_PlaneITKMesh = Plane.itkMesh();
    volcart::ITKMesh::Pointer in_CubeITKMesh = Cube.itkMesh();
    volcart::ITKMesh::Pointer in_ArchITKMesh = Arch.itkMesh();
    volcart::ITKMesh::Pointer in_SphereITKMesh = Sphere.itkMesh();
    volcart::ITKMesh::Pointer in_ConeITKMesh = Cone.itkMesh();

    // will hold results of ScaleMesh
    volcart::ITKMesh::Pointer out_PlaneMesh = volcart::ITKMesh::New();
    volcart::ITKMesh::Pointer out_CubeMesh = volcart::ITKMesh::New();
    volcart::ITKMesh::Pointer out_ArchMesh = volcart::ITKMesh::New();
    volcart::ITKMesh::Pointer out_SphereMesh = volcart::ITKMesh::New();
    volcart::ITKMesh::Pointer out_ConeMesh = volcart::ITKMesh::New();

    // call ScaleMesh() using scale Factor of 3 to match test cases
    volcart::meshing::ScaleMesh(in_PlaneITKMesh, out_PlaneMesh, 3);
    volcart::meshing::ScaleMesh(in_CubeITKMesh, out_CubeMesh, 3);
    volcart::meshing::ScaleMesh(in_ArchITKMesh, out_ArchMesh, 3);
    volcart::meshing::ScaleMesh(in_SphereITKMesh, out_SphereMesh, 3);
    volcart::meshing::ScaleMesh(in_ConeITKMesh, out_ConeMesh, 3);

    // write scaled mesh results to file

    // cycle through the shapes and write
    int ShapeCounter = 0;
    while (ShapeCounter < 5) {

        if (ShapeCounter == 0) {

            // write itk meshes
            volcart::WriteMesh(
                "ScaledPlaneMesh.obj", volcart::ITKMeshToMesh(out_PlaneMesh));
        } else if (ShapeCounter == 1) {

            volcart::WriteMesh(
                "ScaledCubeMesh.obj", volcart::ITKMeshToMesh(out_CubeMesh));
        } else if (ShapeCounter == 2) {

            volcart::WriteMesh(
                "ScaledArchMesh.obj", volcart::ITKMeshToMesh(out_ArchMesh));
        } else if (ShapeCounter == 3) {

            volcart::WriteMesh(
                "ScaledSphereMesh.obj", volcart::ITKMeshToMesh(out_SphereMesh));
        } else if (ShapeCounter == 4) {

            volcart::WriteMesh(
                "ScaledConeMesh.obj", volcart::ITKMeshToMesh(out_ConeMesh));

            volcart::WriteMesh(
                "Cone.obj", volcart::ITKMeshToMesh(in_ConeITKMesh));
        }

        ++ShapeCounter;
    }

    return EXIT_SUCCESS;
}
