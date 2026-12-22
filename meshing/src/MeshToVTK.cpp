#include "vc/meshing/MeshToVTK.hpp"

#include <cstddef>
#include <tuple>

#include <vtkCellArray.h>
#include <vtkCellType.h>
#include <vtkDoubleArray.h>
#include <vtkPointData.h>
#include <vtkPoints.h>

namespace volcart::meshing
{

auto MeshToVTK(const Mesh::Pointer& input) -> vtkSmartPointer<vtkPolyData>
{
    const auto numVerts = static_cast<vtkIdType>(input->num_vertices());
    // Points use VTK's default float storage, which ACVD and the VTK
    // smoothers have always received
    auto points = vtkSmartPointer<vtkPoints>::New();
    points->SetNumberOfPoints(numVerts);
    auto normals = vtkSmartPointer<vtkDoubleArray>::New();
    normals->SetNumberOfComponents(3);
    normals->SetNumberOfTuples(numVerts);

    bool allNormals{true};
    for (vtkIdType i = 0; i < numVerts; ++i) {
        const auto& v = input->vertex(static_cast<std::size_t>(i));
        points->SetPoint(i, v[0], v[1], v[2]);
        if (v.normal) {
            const auto& n = *v.normal;
            normals->SetTuple3(i, n[0], n[1], n[2]);
        } else {
            allNormals = false;
        }
    }

    auto polys = vtkSmartPointer<vtkCellArray>::New();
    for (std::size_t f = 0; f < input->num_faces(); ++f) {
        const auto& face = input->face(f);
        polys->InsertNextCell(
            {static_cast<vtkIdType>(face[0]), static_cast<vtkIdType>(face[1]),
             static_cast<vtkIdType>(face[2])});
    }

    auto output = vtkSmartPointer<vtkPolyData>::New();
    output->SetPoints(points);
    output->SetPolys(polys);
    if (allNormals and numVerts > 0) {
        output->GetPointData()->SetNormals(normals);
    }
    return output;
}

auto VTKToMesh(const vtkSmartPointer<vtkPolyData>& input) -> Mesh::Pointer
{
    auto output = Mesh::New();
    auto* normals = input->GetPointData()->GetNormals();
    for (vtkIdType i = 0; i < input->GetNumberOfPoints(); ++i) {
        const auto* p = input->GetPoint(i);
        Mesh::Vertex v{p[0], p[1], p[2]};
        if (normals != nullptr) {
            const auto* n = normals->GetTuple3(i);
            v.normal = educelab::Vec<double, 3>{n[0], n[1], n[2]};
        }
        std::ignore = output->insert_vertex(v);
    }

    for (vtkIdType c = 0; c < input->GetNumberOfCells(); ++c) {
        // VTK filters can turn collapsed triangles into lines and points
        if (input->GetCellType(c) != VTK_TRIANGLE) {
            continue;
        }
        auto* ids = input->GetCell(c)->GetPointIds();
        std::ignore = output->insert_face(
            static_cast<std::size_t>(ids->GetId(0)),
            static_cast<std::size_t>(ids->GetId(1)),
            static_cast<std::size_t>(ids->GetId(2)));
    }
    return output;
}

}  // namespace volcart::meshing
