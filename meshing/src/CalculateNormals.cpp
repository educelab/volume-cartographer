#include "vc/meshing/CalculateNormals.hpp"

#include <cstddef>
#include <memory>

using namespace volcart;
using namespace volcart::meshing;

CalculateNormals::CalculateNormals(const Mesh::Pointer& mesh)
    : input_{mesh}, output_{std::make_shared<Mesh>(*mesh)}
{
}

void CalculateNormals::setMesh(const Mesh::Pointer& mesh) { input_ = mesh; }

auto CalculateNormals::compute() -> Mesh::Pointer
{
    output_ = std::make_shared<Mesh>(*input_);
    compute_normals_();
    assign_to_mesh_();
    return output_;
}

// Sum each face's unnormalized normal into its vertices, so larger faces
// weigh more
void CalculateNormals::compute_normals_()
{
    vertexNormals_.assign(output_->num_vertices(), {});
    for (std::size_t f = 0; f < input_->num_faces(); ++f) {
        const auto& face = input_->face(f);
        const auto& a = input_->vertex(face[0]);
        const auto& b = input_->vertex(face[1]);
        const auto& c = input_->vertex(face[2]);
        const auto normal = (b - a).cross(c - a);

        vertexNormals_[face[0]] += normal;
        vertexNormals_[face[1]] += normal;
        vertexNormals_[face[2]] += normal;
    }
}

void CalculateNormals::assign_to_mesh_()
{
    for (std::size_t i = 0; i < output_->num_vertices(); ++i) {
        // A zero sum has no direction and would normalize to NaN. Keep it zero.
        const auto& sum = vertexNormals_[i];
        output_->vertex(i).normal = sum.magnitude() > 0 ? sum.unit() : sum;
    }
}
