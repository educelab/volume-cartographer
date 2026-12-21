#include <cstddef>
#include <iostream>

#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/UVMap.hpp"

int main()
{
    // Two triangles that share the edge between vertices 1 and 2
    volcart::Mesh mesh;
    mesh.insert_vertex(0., 0., 0.);
    mesh.insert_vertex(1., 0., 0.);
    mesh.insert_vertex(0., 1., 0.);
    mesh.insert_vertex(1., 1., 0.);
    mesh.insert_face(0, 1, 2);
    mesh.insert_face(2, 1, 3);

    // One UV per vertex: every corner of a vertex uses the same UV
    auto uvMap =
        volcart::UVMap::FromVertexUVs({{0, 0}, {1, 0}, {0, 1}, {1, 1}}, mesh);

    // Cut a seam: vertex 1 gets its own UV in face 1
    const auto seam = uvMap.insert(0.9, 0.1);
    uvMap.map(1, 1, seam);

    for (std::size_t f = 0; f < mesh.num_faces(); ++f) {
        for (std::size_t c = 0; c < mesh.face(f).size(); ++c) {
            const auto& uv = uvMap.get_coordinate(f, c);
            std::cout << "Face " << f << ", vertex " << mesh.face(f)[c] << ": ("
                      << uv[0] << ", " << uv[1] << ")\n";
        }
    }

    return EXIT_SUCCESS;
}
