/**@file ScaleMesh.cpp  */

#include "vc/meshing/ScaleMesh.hpp"

#include <cstddef>
#include <memory>

namespace volcart::meshing
{

auto ScaleMesh(const Mesh::Pointer& input, double scaleFactor) -> Mesh::Pointer
{
    auto output = std::make_shared<Mesh>(*input);
    for (std::size_t i = 0; i < output->num_vertices(); ++i) {
        auto& v = output->vertex(i);
        v[0] *= scaleFactor;
        v[1] *= scaleFactor;
        v[2] *= scaleFactor;
    }
    return output;
}

}  // namespace volcart::meshing
