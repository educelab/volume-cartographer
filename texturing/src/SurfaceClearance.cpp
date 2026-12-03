#include "vc/texturing/SurfaceClearance.hpp"

#include <algorithm>
#include <atomic>
#include <limits>
#include <stdexcept>
#include <thread>
#include <utility>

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

namespace
{
// Pixels claimed by a worker thread at a time
constexpr std::size_t BLOCK_SIZE{4096};
}  // namespace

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

void SurfaceClearance::setThreads(std::size_t n) { threads_ = n; }

void SurfaceClearance::setExistingClearanceMap(cv::Mat m)
{
    existing_ = std::move(m);
}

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
    if (not existing_.empty() and
        (existing_.type() != CV_32FC2 or
         existing_.rows != static_cast<int>(ppm_->height()) or
         existing_.cols != static_cast<int>(ppm_->width()))) {
        throw std::invalid_argument(
            "Existing clearance map does not match the PerPixelMap");
    }

    // Build the BVH
    Bvh bvh;
    bvh::SweepSahBuilder<Bvh> builder(bvh);
    auto [bboxes, centers] = bvh::compute_bounding_boxes_and_centers(
        triangles.data(), triangles.size());
    auto bbox =
        bvh::compute_bounding_boxes_union(bboxes.get(), triangles.size());
    builder.build(bbox, bboxes.get(), centers.get(), triangles.size());

    // Setup output
    constexpr auto INF = std::numeric_limits<float>::infinity();
    const auto height = static_cast<int>(ppm_->height());
    const auto width = static_cast<int>(ppm_->width());
    result_ = cv::Mat(height, width, CV_32FC2, cv::Scalar::all(0));

    // Cast a ray in each normal direction. Workers claim blocks of pixels.
    const auto mappings = ppm_->getMappingCoords();
    std::atomic<std::size_t> next{0};
    const auto worker = [&](bool reportProgress) {
        Intersector intersector(bvh, triangles.data());
        Traverser traverser(bvh);
        while (true) {
            const auto begin = next.fetch_add(BLOCK_SIZE);
            if (begin >= mappings.size()) {
                break;
            }
            const auto end = std::min(begin + BLOCK_SIZE, mappings.size());
            for (auto idx = begin; idx < end; idx++) {
                const auto [y, x] = mappings[idx];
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
                result_.at<cv::Vec2f>(
                    static_cast<int>(y), static_cast<int>(x)) = clearance;
            }
            // Progress is only reported from the calling thread
            if (reportProgress) {
                progressUpdated(std::min(end, mappings.size()) - 1);
            }
        }
    };

    progressStarted();
    auto threadCount =
        threads_ > 0 ? threads_ : std::thread::hardware_concurrency();
    threadCount = std::max<std::size_t>(threadCount, 1);
    std::vector<std::thread> threads;
    for (std::size_t t = 1; t < threadCount; t++) {
        threads.emplace_back(worker, false);
    }
    worker(true);
    for (auto& t : threads) {
        t.join();
    }
    progressComplete();

    // Keep the nearest surface from this and any earlier run
    if (not existing_.empty()) {
        cv::min(result_, existing_, result_);
    }

    return result_;
}
