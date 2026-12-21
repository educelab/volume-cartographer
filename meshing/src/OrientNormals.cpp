#include "vc/meshing/OrientNormals.hpp"

#include <algorithm>
#include <cstddef>
#include <memory>

using namespace volcart;
using namespace volcart::meshing;

namespace
{
auto ComputeMeshCentroid(const Mesh::Pointer& mesh) -> cv::Vec3d
{
    cv::Vec3d centroid{0, 0, 0};
    double cnt = 1.;
    for (std::size_t i = 0; i < mesh->num_vertices(); ++i) {
        const auto& v = mesh->vertex(i);
        const cv::Vec3d point{v[0], v[1], v[2]};
        centroid = centroid + (point - centroid) / cnt;
        cnt += 1.;
    }
    return centroid;
}
}  // namespace

void OrientNormals::setMesh(const Mesh::Pointer& mesh) { input_ = mesh; }

auto OrientNormals::getMesh() const -> Mesh::Pointer { return output_; }

void OrientNormals::setReferenceMode(OrientNormals::ReferenceMode mode)
{
    mode_ = mode;
}

auto OrientNormals::referenceMode() const -> OrientNormals::ReferenceMode
{
    return mode_;
}

void OrientNormals::setReferencePoint(const cv::Vec3d& point)
{
    mode_ = ReferenceMode::Manual;
    refPt_ = point;
}

auto OrientNormals::referencePoint() const -> cv::Vec3d { return refPt_; }

auto OrientNormals::compute() -> Mesh::Pointer
{
    // Get the reference point based on the reference mode
    cv::Vec3d refPt;
    if (mode_ == ReferenceMode::Centroid) {
        refPt = ::ComputeMeshCentroid(input_);
    } else if (mode_ == ReferenceMode::Manual) {
        refPt = refPt_;
    } else {
        refPt = ::ComputeMeshCentroid(input_);
    }

    // Get a count of the vectors which points towards and away from the
    // reference point
    std::size_t coDir{0};
    std::size_t antiDir{0};
    for (std::size_t i = 0; i < input_->num_vertices(); ++i) {
        const auto& v = input_->vertex(i);
        const cv::Vec3d pt{v[0], v[1], v[2]};
        // A vertex without a normal counts against its current orientation
        cv::Vec3d n{0, 0, 0};
        if (v.normal) {
            n = {(*v.normal)[0], (*v.normal)[1], (*v.normal)[2]};
        }
        n = cv::normalize(n);
        if (n.dot(cv::normalize(refPt - pt)) > 0) {
            coDir++;
        } else {
            antiDir++;
        }
    }

    // Flip the normals and the face winding if most point away
    const auto flip = antiDir > coDir;
    output_ = std::make_shared<Mesh>(*input_);
    if (flip) {
        for (std::size_t i = 0; i < output_->num_vertices(); ++i) {
            auto& normal = output_->vertex(i).normal;
            if (normal) {
                *normal *= -1.;
            }
        }
        for (std::size_t f = 0; f < output_->num_faces(); ++f) {
            auto& face = output_->face(f);
            std::reverse(face.begin(), face.end());
        }
    }
    return output_;
}
