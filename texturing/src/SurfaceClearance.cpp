#include "vc/texturing/SurfaceClearance.hpp"

#include <limits>
#include <stdexcept>

#include <bvh/bvh.hpp>
#include <bvh/primitive_intersectors.hpp>
#include <bvh/ray.hpp>
#include <bvh/single_ray_traverser.hpp>
#include <bvh/sweep_sah_builder.hpp>
#include <bvh/triangle.hpp>
#include <bvh/vector.hpp>

#include "vc/core/util/Iteration.hpp"

using namespace volcart;
using namespace volcart::texturing;

using Scalar = double;
using Vector3 = bvh::Vector3<Scalar>;
using Triangle = bvh::Triangle<Scalar>;
using Ray = bvh::Ray<Scalar>;
using Bvh = bvh::Bvh<Scalar>;
using Intersector = bvh::ClosestPrimitiveIntersector<Bvh, Triangle>;
using Traverser = bvh::SingleRayTraverser<Bvh>;

void SurfaceClearance::setPerPixelMap(PerPixelMap::Pointer ppm)
{
    ppm_ = std::move(ppm);
}

void SurfaceClearance::addMesh(const ITKMesh::Pointer& mesh)
{
    meshes_.push_back(mesh);
}

void SurfaceClearance::clearMeshes() { meshes_.clear(); }

void SurfaceClearance::setMaxDistance(double d) { maxDist_ = d; }

void SurfaceClearance::setStartOffset(double d) { startOffset_ = d; }

auto SurfaceClearance::getClearanceMap() const -> cv::Mat { return result_; }

auto SurfaceClearance::progressIterations() const -> std::size_t
{
    return ppm_ ? ppm_->numMappings() : 0;
}

auto SurfaceClearance::compute() -> cv::Mat
{
    if (not ppm_ or not ppm_->initialized()) {
        throw std::invalid_argument("Missing or uninitialized PerPixelMap");
    }

    // Collect the faces of every test surface
    std::vector<Triangle> triangles;
    for (const auto& mesh : meshes_) {
        for (auto cell = mesh->GetCells()->Begin();
             cell != mesh->GetCells()->End(); ++cell) {
            const auto& ids = cell.Value()->GetPointIdsContainer();
            auto a = mesh->GetPoint(ids[0]);
            auto b = mesh->GetPoint(ids[1]);
            auto c = mesh->GetPoint(ids[2]);
            triangles.emplace_back(
                Vector3(a[0], a[1], a[2]), Vector3(b[0], b[1], b[2]),
                Vector3(c[0], c[1], c[2]));
        }
    }
    if (triangles.empty()) {
        throw std::invalid_argument("No test surfaces provided");
    }

    // Build the BVH
    Bvh bvh;
    bvh::SweepSahBuilder<Bvh> builder(bvh);
    auto [bboxes, centers] = bvh::compute_bounding_boxes_and_centers(
        triangles.data(), triangles.size());
    auto bbox =
        bvh::compute_bounding_boxes_union(bboxes.get(), triangles.size());
    builder.build(bbox, bboxes.get(), centers.get(), triangles.size());
    Intersector intersector(bvh, triangles.data());
    Traverser traverser(bvh);

    // Setup output
    constexpr auto INF = std::numeric_limits<float>::infinity();
    const auto height = static_cast<int>(ppm_->height());
    const auto width = static_cast<int>(ppm_->width());
    result_ = cv::Mat(height, width, CV_32FC2, cv::Scalar::all(0));

    // Cast a ray in each normal direction
    const auto mappings = ppm_->getMappingCoords();
    progressStarted();
    for (const auto [idx, coord] : enumerate(mappings)) {
        progressUpdated(idx);
        const auto [y, x] = coord;
        const auto& m = ppm_->getMapping(y, x);
        const Vector3 pos(m[0], m[1], m[2]);
        const auto normal = bvh::normalize(Vector3(m[3], m[4], m[5]));

        cv::Vec2f clearance{INF, INF};
        for (const auto i : {0, 1}) {
            const auto dir = (i == 0) ? -normal : normal;
            Ray ray(pos, dir, startOffset_, maxDist_);
            if (auto hit = traverser.traverse(ray, intersector)) {
                clearance[i] = static_cast<float>(hit->intersection.t);
            }
        }
        result_.at<cv::Vec2f>(static_cast<int>(y), static_cast<int>(x)) =
            clearance;
    }
    progressComplete();

    return result_;
}
