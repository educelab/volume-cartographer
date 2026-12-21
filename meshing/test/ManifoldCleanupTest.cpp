#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <spdlog/sinks/ostream_sink.h>

#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/types/Mesh.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/meshing/ManifoldCleanup.hpp"
#include "vc/meshing/NonManifold.hpp"
#include "vc/testing/ManifoldFixtures.hpp"

using namespace volcart;
using namespace volcart::meshing;
using namespace volcart::testing;

namespace
{
using Face = std::array<std::size_t, 3>;

auto GetFace(const Mesh::Pointer& mesh, std::size_t id) -> Face
{
    const auto& f = mesh->face(id);
    return {f[0], f[1], f[2]};
}

void FlipFace(const Mesh::Pointer& mesh, std::size_t id)
{
    auto& face = mesh->face(id);
    std::swap(face[1], face[2]);
}

void ExpectSameMesh(const Mesh::Pointer& a, const Mesh::Pointer& b)
{
    ASSERT_EQ(a->num_vertices(), b->num_vertices());
    ASSERT_EQ(a->num_faces(), b->num_faces());
    for (std::size_t i = 0; i < a->num_vertices(); ++i) {
        const auto& va = a->vertex(i);
        const auto& vb = b->vertex(i);
        EXPECT_EQ(va[0], vb[0]) << "vertex " << i;
        EXPECT_EQ(va[1], vb[1]) << "vertex " << i;
        EXPECT_EQ(va[2], vb[2]) << "vertex " << i;
        ASSERT_TRUE(va.normal);
        ASSERT_TRUE(vb.normal);
        EXPECT_EQ(*va.normal, *vb.normal) << "normal " << i;
    }
    for (std::size_t i = 0; i < a->num_faces(); ++i) {
        EXPECT_EQ(GetFace(a, i), GetFace(b, i)) << "face " << i;
    }
}

void ExpectSamePosition(const Mesh::Vertex& a, const Mesh::Vertex& b)
{
    EXPECT_EQ(a[0], b[0]);
    EXPECT_EQ(a[1], b[1]);
    EXPECT_EQ(a[2], b[2]);
}

auto WithZeroNormal(double x, double y, double z) -> Mesh::Vertex
{
    Mesh::Vertex v{x, y, z};
    v.normal = educelab::Vec<double, 3>{0., 0., 0.};
    return v;
}

/** Copies everything logged while in scope, as "level: message" lines */
class LogCapture
{
public:
    LogCapture()
        : sink_{std::make_shared<spdlog::sinks::ostream_sink_mt>(stream_)}
    {
        sink_->set_pattern("%l: %v");
        Logger()->sinks().push_back(sink_);
    }
    ~LogCapture()
    {
        auto& sinks = Logger()->sinks();
        sinks.erase(
            std::remove(sinks.begin(), sinks.end(), sink_), sinks.end());
    }
    LogCapture(const LogCapture&) = delete;
    auto operator=(const LogCapture&) -> LogCapture& = delete;

    [[nodiscard]] auto str() const -> std::string { return stream_.str(); }

private:
    std::ostringstream stream_;
    std::shared_ptr<spdlog::sinks::ostream_sink_mt> sink_;
};

/** A 242-face plane with a separate triangle, which has the highest IDs */
auto PlaneWithSpeck() -> Mesh::Pointer
{
    auto mesh = shapes::Plane(12, 12).mesh();
    const auto v = mesh->num_vertices();
    std::ignore = mesh->insert_vertex(WithZeroNormal(20, 0, 0));
    std::ignore = mesh->insert_vertex(WithZeroNormal(21, 0, 0));
    std::ignore = mesh->insert_vertex(WithZeroNormal(20, 0, 1));
    std::ignore = mesh->insert_face(v, v + 1, v + 2);
    return mesh;
}

/** Manifold, one component, consistently wound, and no unused vertices */
void ExpectClean(const Mesh::Pointer& mesh)
{
    EXPECT_TRUE(FindNonManifold(mesh).isManifold());

    // Neighbors wound the same way use their shared edge in opposite
    // directions, so no directed edge is repeated
    std::set<std::pair<std::size_t, std::size_t>> edges;
    std::vector<std::vector<std::size_t>> neighbors(mesh->num_vertices());
    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        const auto face = GetFace(mesh, f);
        for (std::size_t i = 0; i < 3; ++i) {
            const auto a = face[i];
            const auto b = face[(i + 1) % 3];
            ASSERT_LT(a, mesh->num_vertices());
            EXPECT_TRUE(edges.insert({a, b}).second) << a << "->" << b;
            neighbors[a].push_back(b);
            neighbors.at(b).push_back(a);
        }
    }

    // Every vertex can be reached from the first one
    ASSERT_FALSE(neighbors.empty());
    std::set<std::size_t> seen{0};
    std::vector<std::size_t> stack{0};
    while (not stack.empty()) {
        const auto v = stack.back();
        stack.pop_back();
        for (const auto n : neighbors[v]) {
            if (seen.insert(n).second) {
                stack.push_back(n);
            }
        }
    }
    EXPECT_EQ(seen.size(), mesh->num_vertices());
}
}  // namespace

TEST(ManifoldCleanupTest, ManifoldMeshUnchanged)
{
    for (const auto& mesh : {CleanDisk(), shapes::Arch().mesh()}) {
        ManifoldCleanup cleanup;
        cleanup.setInputMesh(mesh);
        const auto out = cleanup.compute();
        EXPECT_NE(out, mesh);
        EXPECT_EQ(out, cleanup.getOutputMesh());
        ExpectSameMesh(out, mesh);
        EXPECT_EQ(cleanup.removedFaces(), 0U);
        EXPECT_EQ(cleanup.removedComponents(), 0U);
    }
}

TEST(ManifoldCleanupTest, BowtieVertex)
{
    const auto mesh = BowtieDisk();
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    const auto out = cleanup.compute();
    ExpectClean(out);
    EXPECT_EQ(cleanup.removedFaces(), 2U);
    EXPECT_EQ(out->num_faces(), 29U);

    // Only the bowtie vertex is gone, and the rest keep their order
    ASSERT_EQ(out->num_vertices(), 24U);
    for (std::size_t i = 0; i < 24; ++i) {
        ExpectSamePosition(out->vertex(i), mesh->vertex(i < 2 ? i : i + 1));
    }

    // The input isn't modified
    ExpectSameMesh(mesh, BowtieDisk());
}

TEST(ManifoldCleanupTest, OverusedEdge)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(OverusedEdgeDisk());
    const auto out = cleanup.compute();
    ExpectClean(out);
    EXPECT_EQ(cleanup.removedFaces(), 3U);
    EXPECT_EQ(out->num_faces(), 30U);
    EXPECT_EQ(out->num_vertices(), 25U);
}

TEST(ManifoldCleanupTest, DegenerateFace)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(DegenerateFaceDisk());
    const auto out = cleanup.compute();
    ExpectSameMesh(out, CleanDisk());
    EXPECT_EQ(cleanup.removedFaces(), 1U);
}

TEST(ManifoldCleanupTest, OutOfRangeVertex)
{
    for (const std::size_t other : {1, 13}) {
        auto mesh = CleanDisk();
        std::ignore = mesh->insert_face(
            other - 1, other, std::numeric_limits<std::size_t>::max());
        ManifoldCleanup cleanup;
        cleanup.setInputMesh(mesh);
        ExpectSameMesh(cleanup.compute(), CleanDisk());
        EXPECT_EQ(cleanup.removedFaces(), 1U);
    }
}

TEST(ManifoldCleanupTest, KeepsLargestComponent)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(TwoComponents());
    const auto out = cleanup.compute();
    ExpectSameMesh(out, CleanDisk());
    EXPECT_EQ(cleanup.removedFaces(), 2U);
    EXPECT_EQ(cleanup.removedComponents(), 1U);
    EXPECT_EQ(cleanup.removedComponentFaces(), 2U);
}

// The bowtie faces aren't counted as part of a dropped piece
TEST(ManifoldCleanupTest, CountsCausesSeparately)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(BowtieDisk());
    LogCapture log;
    cleanup.compute();
    EXPECT_EQ(cleanup.removedFaces(), 2U);
    EXPECT_EQ(cleanup.removedComponents(), 0U);
    EXPECT_EQ(cleanup.removedComponentFaces(), 0U);
    EXPECT_EQ(
        log.str(),
        "info: Manifold cleanup: Removed 2 of 31 degenerate or non-manifold "
        "faces\n");
}

TEST(ManifoldCleanupTest, WarnsWhenDroppingLargePieces)
{
    // The square is 2 of 34 faces
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(TwoComponents());
    LogCapture log;
    cleanup.compute();
    EXPECT_EQ(
        log.str(),
        "warning: Manifold cleanup: Kept only the largest connected piece. "
        "Pieces dropped: 1, with 2 of 34 faces (5.9%)\n");
}

TEST(ManifoldCleanupTest, InfoWhenDroppingSmallPieces)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(PlaneWithSpeck());
    LogCapture log;
    const auto out = cleanup.compute();
    EXPECT_EQ(out->num_faces(), 242U);
    EXPECT_EQ(cleanup.removedComponentFaces(), 1U);
    EXPECT_EQ(
        log.str(),
        "info: Manifold cleanup: Kept only the largest connected piece. "
        "Pieces dropped: 1, with 1 of 243 faces (0.4%)\n");
}

TEST(ManifoldCleanupTest, LogsNothingWhenUnchanged)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(CleanDisk());
    LogCapture log;
    cleanup.compute();
    EXPECT_EQ(log.str(), "");
}

// Removing the faces around one bowtie can make another
TEST(ManifoldCleanupTest, RepeatsUntilStable)
{
    // With these holes, vertex 6 is a bowtie. Removing the faces around it
    // makes vertex 7 one too, and fixing that cuts off the corner face.
    const auto disk = CleanDisk();
    auto mesh = Mesh::New();
    for (std::size_t v = 0; v < disk->num_vertices(); ++v) {
        std::ignore = mesh->insert_vertex(disk->vertex(v));
    }
    for (std::size_t f = 0; f < disk->num_faces(); ++f) {
        if (f == 2 or f == 8 or f == 12) {
            continue;
        }
        std::ignore = mesh->insert_face(disk->face(f));
    }
    ASSERT_EQ(FindNonManifold(mesh).vertices, std::vector<std::size_t>{6});

    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    const auto out = cleanup.compute();
    ExpectClean(out);
    EXPECT_EQ(cleanup.removedFaces(), 8U);
    EXPECT_EQ(cleanup.removedComponents(), 1U);
    EXPECT_EQ(out->num_faces(), 21U);
}

TEST(ManifoldCleanupTest, OrientsConsistently)
{
    // Include face 0, so that the result can't just follow the first face
    auto mesh = CleanDisk();
    for (const std::size_t f : {0, 5, 6, 17, 31}) {
        FlipFace(mesh, f);
    }
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    const auto out = cleanup.compute();
    ExpectClean(out);
    EXPECT_EQ(cleanup.removedFaces(), 0U);

    // Most faces wind around +Z, so all of them should
    const auto expected = CleanDisk();
    for (std::size_t f = 0; f < expected->num_faces(); ++f) {
        auto a = GetFace(out, f);
        auto b = GetFace(expected, f);
        std::rotate(a.begin(), std::min_element(a.begin(), a.end()), a.end());
        std::rotate(b.begin(), std::min_element(b.begin(), b.end()), b.end());
        EXPECT_EQ(a, b) << "face " << f;
    }
    for (std::size_t i = 0; i < out->num_vertices(); ++i) {
        ASSERT_TRUE(out->vertex(i).normal);
        EXPECT_DOUBLE_EQ((*out->vertex(i).normal)[2], 1.0) << "normal " << i;
    }
}

TEST(ManifoldCleanupTest, DropsUnreferencedVertices)
{
    auto mesh = CleanDisk();
    std::ignore = mesh->insert_vertex(WithZeroNormal(0, 0, 0));
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    ExpectSameMesh(cleanup.compute(), CleanDisk());
    EXPECT_EQ(cleanup.removedFaces(), 0U);
}

TEST(ManifoldCleanupTest, CountsResetOnCompute)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(TwoComponents());
    cleanup.compute();
    cleanup.setInputMesh(CleanDisk());
    cleanup.compute();
    EXPECT_EQ(cleanup.removedFaces(), 0U);
    EXPECT_EQ(cleanup.removedComponents(), 0U);
    EXPECT_EQ(cleanup.removedComponentFaces(), 0U);
}
