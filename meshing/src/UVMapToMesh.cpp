#include "vc/meshing/UVMapToMesh.hpp"

#include <cstddef>
#include <tuple>
#include <utility>

using namespace volcart;
using namespace volcart::meshing;

void UVMapToMesh::setMesh(const Mesh::Pointer& m) { inputMesh_ = m; }

void UVMapToMesh::setUVMap(UVMap::Pointer u) { uvMap_ = std::move(u); }

void UVMapToMesh::setScaleToUVDimensions(bool b) { scaleMesh_ = b; }

auto UVMapToMesh::compute() -> Mesh::Pointer
{
    // One output vertex per UV, so seams split the flat mesh
    outputMesh_ = Mesh::New();
    for (std::size_t i = 0; i < uvMap_->size(); ++i) {
        const auto& uv = uvMap_->at(i);
        Mesh::Vertex v{uv[0], 0., uv[1]};

        // If enabled, do position scaling
        if (scaleMesh_) {
            v[0] *= uvMap_->ratio().width;
            v[2] *= uvMap_->ratio().height;
        }

        // The vertex normal for UV faces is always the same
        v.normal = educelab::Vec<double, 3>{0., 1., 0.};
        std::ignore = outputMesh_->insert_vertex(v);
    }

    // Faces of the input mesh, with each corner on its UV
    for (std::size_t f = 0; f < inputMesh_->num_faces(); ++f) {
        std::ignore = outputMesh_->insert_face(
            uvMap_->get(f, 0), uvMap_->get(f, 1), uvMap_->get(f, 2));
    }

    return outputMesh_;
}

auto UVMapToMesh::getUVMesh() const -> Mesh::Pointer { return outputMesh_; }