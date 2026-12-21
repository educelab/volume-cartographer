#include "vc/meshing/UVMapToITKMesh.hpp"

#include <cstddef>

using namespace volcart;
using namespace volcart::meshing;

void UVMapToITKMesh::setMesh(const ITKMesh::Pointer& m) { inputMesh_ = m; }

void UVMapToITKMesh::setUVMap(UVMap::Pointer u) { uvMap_ = std::move(u); }

void UVMapToITKMesh::setScaleToUVDimensions(bool b) { scaleMesh_ = b; }

auto UVMapToITKMesh::compute() -> ITKMesh::Pointer
{
    // One output vertex per UV, so seams split the flat mesh
    outputMesh_ = ITKMesh::New();

    // The vertex normal for UV faces is always the same
    ITKPixel n;
    n[0] = 0;
    n[1] = 1;
    n[2] = 0;

    ITKPoint p;
    for (std::size_t i = 0; i < uvMap_->size(); ++i) {
        const auto& uv = uvMap_->at(i);
        p[0] = uv[0];
        p[1] = 0;
        p[2] = uv[1];

        // If enabled, do position scaling
        if (scaleMesh_) {
            p[0] *= uvMap_->ratio().width;
            p[2] *= uvMap_->ratio().height;
        }

        outputMesh_->SetPoint(i, p);
        outputMesh_->SetPointData(i, n);
    }

    // Faces of the input mesh, with each corner on its UV
    ITKCell::CellAutoPointer cell;
    for (auto c = inputMesh_->GetCells()->Begin();
         c != inputMesh_->GetCells()->End(); ++c) {
        cell.TakeOwnership(new ITKTriangle);
        for (std::size_t corner = 0; corner < 3; ++corner) {
            cell->SetPointId(corner, uvMap_->get(c.Index(), corner));
        }
        outputMesh_->SetCell(c.Index(), cell);
    }

    return outputMesh_;
}

auto UVMapToITKMesh::getUVMesh() const -> ITKMesh::Pointer
{
    return outputMesh_;
}