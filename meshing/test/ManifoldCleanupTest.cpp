#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <spdlog/sinks/ostream_sink.h>

#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/types/ITKMesh.hpp"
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

auto GetFace(const ITKMesh::Pointer& mesh, std::size_t id) -> Face
{
    const auto* ids = mesh->GetCells()->ElementAt(id)->GetPointIds();
    return {ids[0], ids[1], ids[2]};
}

void SetFace(const ITKMesh::Pointer& mesh, std::size_t id, const Face& face)
{
    for (int i = 0; i < 3; ++i) {
        mesh->GetCells()->ElementAt(id)->SetPointId(i, face[i]);
    }
}

void FlipFace(const ITKMesh::Pointer& mesh, std::size_t id)
{
    auto face = GetFace(mesh, id);
    std::swap(face[1], face[2]);
    SetFace(mesh, id, face);
}

void ExpectSameMesh(const ITKMesh::Pointer& a, const ITKMesh::Pointer& b)
{
    ASSERT_EQ(a->GetNumberOfPoints(), b->GetNumberOfPoints());
    ASSERT_EQ(a->GetNumberOfCells(), b->GetNumberOfCells());
    for (std::size_t i = 0; i < a->GetNumberOfPoints(); ++i) {
        EXPECT_EQ(a->GetPoint(i), b->GetPoint(i)) << "point " << i;
        ITKPixel na;
        ITKPixel nb;
        ASSERT_TRUE(a->GetPointData(i, &na));
        ASSERT_TRUE(b->GetPointData(i, &nb));
        EXPECT_EQ(na, nb) << "normal " << i;
    }
    for (std::size_t i = 0; i < a->GetNumberOfCells(); ++i) {
        EXPECT_EQ(GetFace(a, i), GetFace(b, i)) << "face " << i;
    }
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
auto PlaneWithSpeck() -> ITKMesh::Pointer
{
    auto mesh = shapes::Plane(12, 12).itkMesh();
    const auto v = mesh->GetNumberOfPoints();
    for (const double x : {20.0, 21.0, 20.0}) {
        ITKPoint p;
        p[0] = x;
        p[1] = 0;
        p[2] = mesh->GetNumberOfPoints() == v + 2 ? 1 : 0;
        mesh->SetPoint(mesh->GetNumberOfPoints(), p);
        mesh->SetPointData(mesh->GetNumberOfPoints() - 1, ITKPixel());
    }
    ITKCell::CellAutoPointer cell;
    cell.TakeOwnership(new ITKTriangle);
    mesh->SetCell(mesh->GetNumberOfCells(), cell);
    SetFace(mesh, mesh->GetNumberOfCells() - 1, {v, v + 1, v + 2});
    return mesh;
}

/** Manifold, one component, consistently wound, and no unused vertices */
void ExpectClean(const ITKMesh::Pointer& mesh)
{
    EXPECT_TRUE(FindNonManifold(mesh).isManifold());

    // Neighbors wound the same way use their shared edge in opposite
    // directions, so no directed edge is repeated
    std::set<std::pair<std::size_t, std::size_t>> edges;
    std::vector<std::vector<std::size_t>> neighbors(mesh->GetNumberOfPoints());
    for (std::size_t f = 0; f < mesh->GetNumberOfCells(); ++f) {
        const auto face = GetFace(mesh, f);
        for (std::size_t i = 0; i < 3; ++i) {
            const auto a = face[i];
            const auto b = face[(i + 1) % 3];
            ASSERT_LT(a, mesh->GetNumberOfPoints());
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
    EXPECT_EQ(seen.size(), mesh->GetNumberOfPoints());
}
}  // namespace

TEST(ManifoldCleanupTest, ManifoldMeshUnchanged)
{
    for (const auto& mesh :
         {MeshToITKMesh(CleanDisk()), shapes::Arch().itkMesh()}) {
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
    const auto mesh = MeshToITKMesh(BowtieDisk());
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    const auto out = cleanup.compute();
    ExpectClean(out);
    EXPECT_EQ(cleanup.removedFaces(), 2U);
    EXPECT_EQ(out->GetNumberOfCells(), 29U);

    // Only the bowtie vertex is gone, and the rest keep their order
    ASSERT_EQ(out->GetNumberOfPoints(), 24U);
    for (std::size_t i = 0; i < 24; ++i) {
        EXPECT_EQ(out->GetPoint(i), mesh->GetPoint(i < 2 ? i : i + 1));
    }

    // The input isn't modified
    ExpectSameMesh(mesh, MeshToITKMesh(BowtieDisk()));
}

TEST(ManifoldCleanupTest, OverusedEdge)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(MeshToITKMesh(OverusedEdgeDisk()));
    const auto out = cleanup.compute();
    ExpectClean(out);
    EXPECT_EQ(cleanup.removedFaces(), 3U);
    EXPECT_EQ(out->GetNumberOfCells(), 30U);
    EXPECT_EQ(out->GetNumberOfPoints(), 25U);
}

TEST(ManifoldCleanupTest, DegenerateFace)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(MeshToITKMesh(DegenerateFaceDisk()));
    const auto out = cleanup.compute();
    ExpectSameMesh(out, MeshToITKMesh(CleanDisk()));
    EXPECT_EQ(cleanup.removedFaces(), 1U);
}

// An unset vertex ID is the largest possible one
TEST(ManifoldCleanupTest, MissingVertex)
{
    for (const std::size_t other : {1, 13}) {
        auto mesh = MeshToITKMesh(CleanDisk());
        ITKCell::CellAutoPointer cell;
        cell.TakeOwnership(new ITKTriangle);
        cell->SetPointId(0, other - 1);
        cell->SetPointId(1, other);
        mesh->SetCell(32, cell);
        ManifoldCleanup cleanup;
        cleanup.setInputMesh(mesh);
        ExpectSameMesh(cleanup.compute(), MeshToITKMesh(CleanDisk()));
        EXPECT_EQ(cleanup.removedFaces(), 1U);
    }
}

TEST(ManifoldCleanupTest, KeepsLargestComponent)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(MeshToITKMesh(TwoComponents()));
    const auto out = cleanup.compute();
    ExpectSameMesh(out, MeshToITKMesh(CleanDisk()));
    EXPECT_EQ(cleanup.removedFaces(), 2U);
    EXPECT_EQ(cleanup.removedComponents(), 1U);
    EXPECT_EQ(cleanup.removedComponentFaces(), 2U);
}

// The bowtie faces aren't counted as part of a dropped piece
TEST(ManifoldCleanupTest, CountsCausesSeparately)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(MeshToITKMesh(BowtieDisk()));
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
    cleanup.setInputMesh(MeshToITKMesh(TwoComponents()));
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
    EXPECT_EQ(out->GetNumberOfCells(), 242U);
    EXPECT_EQ(cleanup.removedComponentFaces(), 1U);
    EXPECT_EQ(
        log.str(),
        "info: Manifold cleanup: Kept only the largest connected piece. "
        "Pieces dropped: 1, with 1 of 243 faces (0.4%)\n");
}

TEST(ManifoldCleanupTest, LogsNothingWhenUnchanged)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(MeshToITKMesh(CleanDisk()));
    LogCapture log;
    cleanup.compute();
    EXPECT_EQ(log.str(), "");
}

// Removing the faces around one bowtie can make another
TEST(ManifoldCleanupTest, RepeatsUntilStable)
{
    // With these holes, vertex 6 is a bowtie. Removing the faces around it
    // makes vertex 7 one too, and fixing that cuts off the corner face.
    const auto disk = MeshToITKMesh(CleanDisk());
    const auto mesh = DeepCopy(disk, true, false);
    std::size_t id{0};
    for (std::size_t f = 0; f < disk->GetNumberOfCells(); ++f) {
        if (f == 2 or f == 8 or f == 12) {
            continue;
        }
        ITKCell::CellAutoPointer cell;
        cell.TakeOwnership(new ITKTriangle);
        mesh->SetCell(id, cell);
        SetFace(mesh, id++, GetFace(disk, f));
    }
    ASSERT_EQ(FindNonManifold(mesh).vertices, std::vector<std::size_t>{6});

    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    const auto out = cleanup.compute();
    ExpectClean(out);
    EXPECT_EQ(cleanup.removedFaces(), 8U);
    EXPECT_EQ(cleanup.removedComponents(), 1U);
    EXPECT_EQ(out->GetNumberOfCells(), 21U);
}

TEST(ManifoldCleanupTest, OrientsConsistently)
{
    // Include face 0, so that the result can't just follow the first face
    auto mesh = MeshToITKMesh(CleanDisk());
    for (const std::size_t f : {0, 5, 6, 17, 31}) {
        FlipFace(mesh, f);
    }
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    const auto out = cleanup.compute();
    ExpectClean(out);
    EXPECT_EQ(cleanup.removedFaces(), 0U);

    // Most faces wind around +Z, so all of them should
    const auto expected = MeshToITKMesh(CleanDisk());
    for (std::size_t f = 0; f < expected->GetNumberOfCells(); ++f) {
        auto a = GetFace(out, f);
        auto b = GetFace(expected, f);
        std::rotate(a.begin(), std::min_element(a.begin(), a.end()), a.end());
        std::rotate(b.begin(), std::min_element(b.begin(), b.end()), b.end());
        EXPECT_EQ(a, b) << "face " << f;
    }
    for (std::size_t i = 0; i < out->GetNumberOfPoints(); ++i) {
        ITKPixel n;
        ASSERT_TRUE(out->GetPointData(i, &n));
        EXPECT_DOUBLE_EQ(n[2], 1.0) << "normal " << i;
    }
}

TEST(ManifoldCleanupTest, DropsUnreferencedVertices)
{
    auto mesh = MeshToITKMesh(CleanDisk());
    mesh->SetPoint(25, ITKPoint());
    mesh->SetPointData(25, ITKPixel());
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    ExpectSameMesh(cleanup.compute(), MeshToITKMesh(CleanDisk()));
    EXPECT_EQ(cleanup.removedFaces(), 0U);
}

TEST(ManifoldCleanupTest, CountsResetOnCompute)
{
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(MeshToITKMesh(TwoComponents()));
    cleanup.compute();
    cleanup.setInputMesh(MeshToITKMesh(CleanDisk()));
    cleanup.compute();
    EXPECT_EQ(cleanup.removedFaces(), 0U);
    EXPECT_EQ(cleanup.removedComponents(), 0U);
    EXPECT_EQ(cleanup.removedComponentFaces(), 0U);
}
