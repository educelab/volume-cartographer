#include "vc/meshing/CalculateNormals.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>

using namespace volcart;
using namespace volcart::meshing;

// Smallest height of a face, relative to its largest coordinate. Points often
// come from float data, such as ACVD's, so a collinear face can have a height
// of up to about two float roundings. The rest is margin.
static constexpr double COLLINEAR_TOLERANCE{
    4. * std::numeric_limits<float>::epsilon()};

namespace
{
/** Largest absolute coordinate of a vertex */
auto MaxCoordinate(const Mesh::Vertex& v) -> double
{
    return std::max({std::abs(v[0]), std::abs(v[1]), std::abs(v[2])});
}
}  // namespace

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

// Weigh each face's unit normal by its angle at the vertex. libcore's
// vertex_normal() isn't used because a face with no area makes it return NaN.
void CalculateNormals::compute_normals_()
{
    vertexNormals_.assign(output_->num_vertices(), {});
    for (std::size_t f = 0; f < input_->num_faces(); ++f) {
        const auto& face = input_->face(f);
        const auto& a = input_->vertex(face[0]);
        const auto& b = input_->vertex(face[1]);
        const auto& c = input_->vertex(face[2]);
        const auto ab = b - a;
        const auto bc = c - b;
        const auto ca = a - c;
        const auto normal = ab.cross(bc);

        // The normal of a collinear face is only rounding error, but its angle
        // can be close to pi
        const auto mag = normal.magnitude();
        const auto maxEdge =
            std::sqrt(std::max({ab.dot(ab), bc.dot(bc), ca.dot(ca)}));
        const auto maxCoord =
            std::max({MaxCoordinate(a), MaxCoordinate(b), MaxCoordinate(c)});
        if (not(mag > COLLINEAR_TOLERANCE * maxCoord * maxEdge)) {
            continue;
        }

        // mag is |u x v| for the edges at every corner
        const auto unit = normal / mag;
        vertexNormals_[face[0]] += unit * std::atan2(mag, -ab.dot(ca));
        vertexNormals_[face[1]] += unit * std::atan2(mag, -bc.dot(ab));
        vertexNormals_[face[2]] += unit * std::atan2(mag, -ca.dot(bc));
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
