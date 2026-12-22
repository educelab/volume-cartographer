#include "vc/core/util/MeshMath.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "vc/core/util/Logging.hpp"

namespace volcart::meshmath
{

auto SurfaceArea(const Mesh::Pointer& mesh) -> double
{
    if (mesh == nullptr) {
        throw std::runtime_error(
            "Failed to calculate surface area. Mesh is nullptr.");
    }
    double surfaceArea{0};
    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        const auto& face = mesh->face(f);
        const auto& v0 = mesh->vertex(face[0]);
        const auto& v1 = mesh->vertex(face[1]);
        const auto& v2 = mesh->vertex(face[2]);

        // Get cell surface area
        auto sa = TriangleArea(
            (v1 - v0).magnitude(), (v2 - v0).magnitude(),
            (v2 - v1).magnitude());

        // Note: Can get NaN's when using std::math
        if (std::isnan(sa)) {
            Logger()->error(
                "volcart::meshMath: Warning: NaN surface area for face[{}]. "
                "Evaluating as 0.",
                f);
            sa = 0.0;
        }
        surfaceArea += sa;
    }

    return surfaceArea;
}
}  // namespace volcart::meshmath
