#include "vc/core/util/MeshMath.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "vc/core/util/Logging.hpp"

namespace volcart::meshmath
{

namespace
{
// Summed in the same order as itk::Point::EuclideanDistanceTo
auto Distance(const Mesh::Vertex& a, const Mesh::Vertex& b) -> double
{
    double sum{0};
    for (std::size_t i = 0; i < 3; ++i) {
        const auto d = b[i] - a[i];
        sum += d * d;
    }
    return std::sqrt(sum);
}
}  // namespace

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
        auto sa =
            TriangleArea(Distance(v0, v1), Distance(v0, v2), Distance(v1, v2));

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
