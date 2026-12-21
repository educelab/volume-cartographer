/** @file OrderedPointSetMesher.cpp */

#include "vc/meshing/OrderedPointSetMesher.hpp"
#include <stdexcept>
#include <tuple>
#include "vc/meshing/CalculateNormals.hpp"

using namespace volcart::meshing;

auto OrderedPointSetMesher::compute() -> volcart::Mesh::Pointer
{
    // Verify before computation
    if (input_.empty()) {
        throw std::invalid_argument("Attempted to mesh empty point set.");
    }

    // Create a clean output mesh
    output_ = Mesh::New();

    // Transfer the vertex info
    for (const auto& i : input_) {
        std::ignore = output_->insert_vertex(i[0], i[1], i[2]);
    }

    // Return early if we're not triangulating
    if (!generateTriangles_) {
        return output_;
    }

    // Creates 2 cells per iteration and adds them to the mesh
    std::size_t p0, p1, p2, p3;
    for (std::size_t i = 0; i < input_.height() - 1; i++) {
        for (std::size_t j = 0; j < input_.width() - 1; j++) {

            // Get the indices for the faces adjacent along the "hypotenuse"
            p0 = i * input_.width() + j;
            p1 = p0 + 1;
            p2 = p1 + input_.width();
            p3 = p2 - 1;

            if (p0 >= output_->num_vertices() ||
                p1 >= output_->num_vertices() ||
                p2 >= output_->num_vertices() ||
                p3 >= output_->num_vertices()) {
                throw std::out_of_range(
                    "Predicted vertex index for face generation out of range "
                    "of point set.");
            }

            add_cell_(p1, p2, p3);
            add_cell_(p0, p1, p3);
        }
    }

    // Sets the normals for the points and faces
    volcart::meshing::CalculateNormals calcNorm(output_);
    calcNorm.compute();
    output_ = calcNorm.getMesh();

    return output_;
}

void OrderedPointSetMesher::add_cell_(
    std::size_t a, std::size_t b, std::size_t c)
{
    std::ignore = output_->insert_face(a, b, c);
}
