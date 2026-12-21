#include "vc/core/types/ITKMesh.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>
#include <tuple>

using namespace volcart;
namespace vc = volcart;

void vc::DeepCopy(
    const ITKMesh::Pointer& input,
    const ITKMesh::Pointer& output,
    bool copyVertices,
    bool copyFaces)
{
    // Copy the points and their normals
    if (copyVertices) {
        ITKPoint p;
        ITKPixel n;
        for (auto pt = input->GetPoints()->Begin();
             pt != input->GetPoints()->End(); ++pt) {
            p = pt->Value();
            input->GetPointData(pt.Index(), &n);

            output->SetPoint(pt.Index(), p);
            output->SetPointData(pt.Index(), n);
        }
    }

    // Copy the faces
    if (copyFaces) {
        ITKCell::CellAutoPointer c;
        for (auto cell = input->GetCells()->Begin();
             cell != input->GetCells()->End(); ++cell) {

            c.TakeOwnership(new ITKTriangle);
            for (std::uint32_t pointId = 0;
                 pointId < cell.Value()->GetNumberOfPoints(); ++pointId) {
                c->SetPointId(
                    pointId, cell.Value()->GetPointIdsContainer()[pointId]);
            }

            output->SetCell(cell->Index(), c);
        }
    }
}

auto vc::DeepCopy(
    const ITKMesh::Pointer& input, bool copyVertices, bool copyFaces)
    -> ITKMesh::Pointer
{
    auto output = ITKMesh::New();
    DeepCopy(input, output, copyVertices, copyFaces);
    return output;
}

auto vc::ITKMeshToMesh(const ITKMesh::Pointer& input) -> Mesh::Pointer
{
    auto output = Mesh::New();
    ITKPixel n;
    for (auto pt = input->GetPoints()->Begin(); pt != input->GetPoints()->End();
         ++pt) {
        const auto& p = pt.Value();
        Mesh::Vertex v{p[0], p[1], p[2]};
        if (input->GetPointData(pt.Index(), &n)) {
            v.normal = educelab::Vec<double, 3>{n[0], n[1], n[2]};
        }
        std::ignore = output->insert_vertex(v);
    }

    for (auto cell = input->GetCells()->Begin();
         cell != input->GetCells()->End(); ++cell) {
        const auto* ids = cell.Value()->GetPointIds();
        Mesh::Face face(ids, ids + cell.Value()->GetNumberOfPoints());
        std::ignore = output->insert_face(face);
    }
    return output;
}

auto vc::MeshToITKMesh(const Mesh::Pointer& input) -> ITKMesh::Pointer
{
    auto output = ITKMesh::New();
    for (std::size_t i = 0; i < input->num_vertices(); ++i) {
        const auto& v = input->vertex(i);
        output->SetPoint(i, ITKPoint{v.data()});
        if (v.normal) {
            const auto& n = *v.normal;
            ITKPixel pd;
            pd[0] = n[0];
            pd[1] = n[1];
            pd[2] = n[2];
            output->SetPointData(i, pd);
        }
    }

    ITKCell::CellAutoPointer cell;
    for (std::size_t f = 0; f < input->num_faces(); ++f) {
        const auto& face = input->face(f);
        if (face.size() != 3) {
            throw std::invalid_argument(
                "MeshToITKMesh: face " + std::to_string(f) +
                " is not a triangle");
        }
        cell.TakeOwnership(new ITKTriangle);
        for (std::size_t c = 0; c < 3; ++c) {
            cell->SetPointId(c, face[c]);
        }
        output->SetCell(f, cell);
    }
    return output;
}
