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
    vertexNormals_ = std::vector<cv::Vec3d>(output_->num_vertices(), 0);
    for (std::size_t f = 0; f < input_->num_faces(); ++f) {
        const auto& face = input_->face(f);
        const auto& a = input_->vertex(face[0]);
        const auto& b = input_->vertex(face[1]);
        const auto& c = input_->vertex(face[2]);
        const cv::Vec3d v0{a[0], a[1], a[2]};
        const cv::Vec3d v1{b[0], b[1], b[2]};
        const cv::Vec3d v2{c[0], c[1], c[2]};

        const cv::Vec3d e0 = v2 - v0;
        const cv::Vec3d e1 = v1 - v0;
        const cv::Vec3d normal = e1.cross(e0);

        vertexNormals_[face[0]] += normal;
        vertexNormals_[face[1]] += normal;
        vertexNormals_[face[2]] += normal;
    }
}

void CalculateNormals::assign_to_mesh_()
{
    for (std::size_t i = 0; i < output_->num_vertices(); ++i) {
        cv::Vec3d norm = vertexNormals_[i];
        cv::normalize(norm, norm);
        output_->vertex(i).normal =
            educelab::Vec<double, 3>{norm[0], norm[1], norm[2]};
    }
}
