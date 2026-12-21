/*
 * Purpose: Convert the shapes with volcart::meshing::MeshToVTK() and
 *          VTKToMesh() and write the results. These are the golden files that
 *          meshing/test/MeshToVTKTest.cpp reads.
 *
 *          The PLY is written here because vtkPLYWriter doesn't write normals.
 */

#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <vtkPointData.h>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Cone.hpp"
#include "vc/core/shapes/Cube.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/Sphere.hpp"
#include "vc/meshing/MeshToVTK.hpp"

namespace
{
void WritePLY(const std::string& path, vtkPolyData* mesh)
{
    std::ofstream out(path);
    out << "ply\n"
        << "format ascii 1.0\n"
        << "element vertex " << mesh->GetNumberOfPoints() << '\n'
        << "property float x\nproperty float y\nproperty float z\n"
        << "property float nx\nproperty float ny\nproperty float nz\n"
        << "element face " << mesh->GetNumberOfCells() << '\n'
        << "property list uchar int vertex_indices\n"
        << "end_header\n";

    auto* normals = mesh->GetPointData()->GetNormals();
    for (vtkIdType i = 0; i < mesh->GetNumberOfPoints(); ++i) {
        const auto* p = mesh->GetPoint(i);
        const auto* n = normals->GetTuple3(i);
        out << p[0] << ' ' << p[1] << ' ' << p[2] << ' ' << n[0] << ' ' << n[1]
            << ' ' << n[2] << '\n';
    }
    for (vtkIdType c = 0; c < mesh->GetNumberOfCells(); ++c) {
        auto* ids = mesh->GetCell(c)->GetPointIds();
        out << "3 " << ids->GetId(0) << ' ' << ids->GetId(1) << ' '
            << ids->GetId(2) << '\n';
    }
}
}  // namespace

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

    for (const auto& [name, shape] : shapes) {
        const auto vtk = volcart::meshing::MeshToVTK(shape->mesh());
        WritePLY("MeshToVTK_" + name + ".ply", vtk);

        const auto mesh = volcart::meshing::VTKToMesh(shape->vtkMesh());
        volcart::WriteMesh("VTKToMesh_" + name + ".obj", mesh);
    }

    return EXIT_SUCCESS;
}
