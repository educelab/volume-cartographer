/* @file OrderedResampling.cpp*/

#include "vc/meshing/OrderedResampling.hpp"

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <tuple>

#include "vc/core/util/Logging.hpp"
#include "vc/meshing/CalculateNormals.hpp"

using namespace volcart::meshing;

//// Set Inputs/Get Output ////
void OrderedResampling::setMesh(
    const Mesh::Pointer& mesh, int inWidth, int inHeight)
{
    input_ = mesh;
    inWidth_ = inWidth;
    inHeight_ = inHeight;
}

auto OrderedResampling::getOutputMesh() const -> volcart::Mesh::Pointer
{
    if (not output_) {
        Logger()->error("Output mesh is null");
        return nullptr;
    } else {
        return output_;
    }
}

///// Processing /////
void OrderedResampling::compute()
{
    output_ = Mesh::New();

    // Dimensions of resampled, ordered mesh
    outWidth_ = (inWidth_ + 1) / 2;
    outHeight_ = (inHeight_ + 1) / 2;

    // Tells the loop whether or not the points in that line should be added to
    // the new mesh
    bool lineSkip = false;

    // Loop iterator
    int k = 0;
    // Adds certain points from old mesh into the new mesh
    for (std::size_t i = 0; i < input_->num_vertices(); ++i, ++k) {

        // If we've reached the end of a row, reset k and flip the lineSkip
        // bool
        if (k == inWidth_) {
            k = 0;
            lineSkip = !lineSkip;
        }

        // Skip this point if we're skipping this line
        if (lineSkip) {
            continue;
        }

        // Only add every other point
        if (k % 2 == 0) {
            // Positions only: the output's normals are recomputed
            const auto& v = input_->vertex(i);
            std::ignore = output_->insert_vertex(v[0], v[1], v[2]);
        }
    }

    // Something went wrong with resampling. Number of points aren't what we
    // expect...
    assert(
        static_cast<int>(output_->num_vertices()) == outWidth_ * outHeight_ &&
        "Error resampling. Output and expected output don't match.");

    // Vertices for each face in the new mesh
    std::uint32_t point1, point2, point3, point4;

    // Create two new faces each iteration based on new set of points and keeps
    // normals same as original
    for (int i = 0; i < outHeight_ - 1; i++) {
        for (int j = 0; j < outWidth_ - 1; j++) {

            // 4 points allows us to create the upper and lower faces at the
            // same time
            point1 = i * outWidth_ + j;
            point2 = point1 + 1;
            point3 = point2 + outWidth_;
            point4 = point3 - 1;

            if (point1 >= output_->num_vertices() ||
                point2 >= output_->num_vertices() ||
                point3 >= output_->num_vertices() ||
                point4 >= output_->num_vertices()) {
                throw std::out_of_range(
                    "Predicted vertex index for face generation out of range "
                    "of point set.");
            }

            // Add both these faces to the mesh
            add_cell_(point2, point3, point4);
            add_cell_(point1, point2, point4);
        }
    }

    volcart::meshing::CalculateNormals calcNorm(output_);
    calcNorm.compute();
    output_ = calcNorm.getMesh();

    Logger()->info(
        "OrderedResampling: Points in resampled mesh" +
        std::to_string(output_->num_vertices()));
    Logger()->info(
        "OrderedResampling: Cells in resampled mesh " +
        std::to_string(output_->num_faces()));
}

void OrderedResampling::add_cell_(
    std::uint32_t a, std::uint32_t b, std::uint32_t c)
{
    std::ignore = output_->insert_face(a, b, c);
}
