#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/types/ITKMesh.hpp"
#include "vc/core/util/MeshMath.hpp"
#include "vc/meshing/ManifoldCleanup.hpp"
#include "vc/meshing/NonManifold.hpp"
#include "vc/testing/ManifoldFixtures.hpp"
#include "vc/texturing/AngleBasedFlattening.hpp"

using namespace volcart;
using volcart::meshing::FindNonManifold;
using volcart::meshing::ManifoldCleanup;
using volcart::texturing::AngleBasedFlattening;

namespace
{
/** Flatten a mesh that should be rejected, and return the error message */
auto FlattenError(const ITKMesh::Pointer& mesh, bool useABF = true)
    -> std::string
{
    AngleBasedFlattening abf(mesh);
    abf.setUseABF(useABF);
    try {
        abf.compute();
    } catch (const std::runtime_error& e) {
        return e.what();
    }
    return "no error";
}

void ExpectContains(const std::string& text, const std::string& part)
{
    EXPECT_NE(text.find(part), std::string::npos) << text;
}

/** Reverse a face, or start it from a different corner */
void RewindFace(
    const ITKMesh::Pointer& mesh, std::size_t id, int start, bool reverse)
{
    auto* cell = mesh->GetCells()->ElementAt(id);
    const auto* ids = cell->GetPointIds();
    std::array<std::size_t, 3> face{ids[0], ids[1], ids[2]};
    if (reverse) {
        std::reverse(face.begin(), face.end());
    }
    for (int i = 0; i < 3; ++i) {
        cell->SetPointId(i, face[(start + i) % 3]);
    }
}

/** A strip with a half twist, which is manifold but has only one side */
auto MoebiusStrip() -> ITKMesh::Pointer
{
    constexpr std::size_t steps{12};
    auto mesh = ITKMesh::New();
    for (std::size_t i = 0; i < steps; ++i) {
        const auto t = 2 * M_PI * static_cast<double>(i) / steps;
        for (const auto w : {-1.0, 1.0}) {
            const auto r = 5 + w * std::cos(t / 2);
            const double p[]{
                r * std::cos(t), r * std::sin(t), w * std::sin(t / 2)};
            mesh->SetPoint(mesh->GetNumberOfPoints(), p);
        }
    }
    const auto addFace = [&](std::size_t a, std::size_t b, std::size_t c) {
        ITKCell::CellAutoPointer cell;
        cell.TakeOwnership(new ITKTriangle);
        cell->SetPointId(0, a);
        cell->SetPointId(1, b);
        cell->SetPointId(2, c);
        mesh->SetCell(mesh->GetNumberOfCells(), cell);
    };
    for (std::size_t i = 0; i < steps; ++i) {
        const auto a = 2 * i;
        // The last pair of faces joins the strip's ends, swapping its sides
        const auto wrap = i + 1 == steps;
        const auto c = wrap ? 1 : a + 2;
        const auto d = wrap ? 0 : a + 3;
        addFace(a, c, a + 1);
        addFace(a + 1, c, d);
    }
    return mesh;
}

constexpr auto NOT_MANIFOLD = "Input mesh is not manifold.";
}  // namespace

TEST(ABFManifoldTest, RejectsBowtieVertex)
{
    for (const auto useABF : {true, false}) {
        const auto error =
            FlattenError(MeshToITKMesh(volcart::testing::BowtieDisk()), useABF);
        ExpectContains(error, NOT_MANIFOLD);
        ExpectContains(error, "bowtie vertices: 1 (first: 2)");
    }
}

TEST(ABFManifoldTest, RejectsOverusedEdge)
{
    const auto error =
        FlattenError(MeshToITKMesh(volcart::testing::OverusedEdgeDisk()));
    ExpectContains(error, NOT_MANIFOLD);
    ExpectContains(error, "overused edges: 1 (first: 12-13)");
}

TEST(ABFManifoldTest, RejectsDegenerateFace)
{
    const auto error =
        FlattenError(MeshToITKMesh(volcart::testing::DegenerateFaceDisk()));
    ExpectContains(error, NOT_MANIFOLD);
    ExpectContains(error, "degenerate faces: 1 (first: 32)");
}

// Passes the connectivity check, but can't be wound consistently. OpenABF
// crashed or threw depending on which corner each face started from.
TEST(ABFManifoldTest, RejectsOneSidedMesh)
{
    for (const int start : {0, 1, 2}) {
        const auto mesh = MoebiusStrip();
        for (std::size_t f = 0; f < mesh->GetNumberOfCells(); ++f) {
            RewindFace(mesh, f, start, false);
        }
        ASSERT_TRUE(FindNonManifold(ITKMeshToMesh(mesh)).isManifold());
        ExpectContains(FlattenError(mesh), NOT_MANIFOLD);

        ManifoldCleanup cleanup;
        cleanup.setInputMesh(ITKMeshToMesh(mesh));
        ExpectContains(
            FlattenError(MeshToITKMesh(cleanup.compute())), NOT_MANIFOLD);
    }
}

TEST(ABFManifoldTest, FlattensInconsistentWinding)
{
    const auto numFaces =
        MeshToITKMesh(volcart::testing::CleanDisk())->GetNumberOfCells();
    for (std::size_t f = 0; f < numFaces; ++f) {
        for (const int start : {0, 1, 2}) {
            const auto mesh = MeshToITKMesh(volcart::testing::CleanDisk());
            RewindFace(mesh, f, start, true);
            AngleBasedFlattening abf(mesh);
            ASSERT_NO_THROW(abf.compute()) << "face " << f;
            EXPECT_FALSE(abf.overlapReport().first.hasOverlap()) << f;
        }
    }
}

TEST(ABFManifoldTest, RejectsUnusedVertex)
{
    auto mesh = MeshToITKMesh(volcart::testing::CleanDisk());
    mesh->SetPoint(25, ITKPoint());
    ASSERT_TRUE(FindNonManifold(ITKMeshToMesh(mesh)).isManifold());
    for (const auto useABF : {true, false}) {
        ExpectContains(
            FlattenError(mesh, useABF),
            "vertices that no face uses: 1 (first: 25)");
    }
}

// Cleanup removes every face if they all touch a bowtie
TEST(ABFManifoldTest, RejectsMeshEmptiedByCleanup)
{
    auto mesh = ITKMesh::New();
    for (std::size_t i = 0; i < 5; ++i) {
        mesh->SetPoint(i, ITKPoint());
    }
    for (const std::size_t i : {0, 1}) {
        ITKCell::CellAutoPointer cell;
        cell.TakeOwnership(new ITKTriangle);
        cell->SetPointId(0, 0);
        cell->SetPointId(1, 2 * i + 1);
        cell->SetPointId(2, 2 * i + 2);
        mesh->SetCell(i, cell);
    }
    ManifoldCleanup cleanup;
    cleanup.setInputMesh(ITKMeshToMesh(mesh));
    const auto empty = MeshToITKMesh(cleanup.compute());
    EXPECT_EQ(cleanup.removedFaces(), 2U);
    EXPECT_EQ(empty->GetNumberOfCells(), 0U);
    ExpectContains(FlattenError(empty), "Input mesh has no faces.");
}

TEST(ABFManifoldTest, RejectsRawACVDMesh)
{
    const auto error =
        FlattenError(MeshToITKMesh(ReadMesh("ACVDBowtie.obj").mesh));
    ExpectContains(error, NOT_MANIFOLD);
    ExpectContains(error, "bowtie vertices: 1 (first: 64)");
}

// Part of a real ACVD result that ABF couldn't flatten (#151)
TEST(ABFManifoldTest, FlattensCleanedACVDMesh)
{
    const auto mesh = ReadMesh("ACVDBowtie.obj").mesh;
    ASSERT_EQ(FindNonManifold(mesh).vertices.size(), 1U);

    ManifoldCleanup cleanup;
    cleanup.setInputMesh(mesh);
    const auto clean = MeshToITKMesh(cleanup.compute());
    EXPECT_TRUE(FindNonManifold(ITKMeshToMesh(clean)).isManifold());
    EXPECT_GT(cleanup.removedFaces(), 0U);
    EXPECT_LT(cleanup.removedFaces(), 10U);
    EXPECT_EQ(cleanup.removedComponents(), 0U);

    AngleBasedFlattening abf(clean);
    const auto flat = abf.compute();
    EXPECT_FALSE(abf.overlapReport().first.hasOverlap());
    ASSERT_EQ(flat->GetNumberOfPoints(), clean->GetNumberOfPoints());
    for (std::size_t i = 0; i < flat->GetNumberOfPoints(); ++i) {
        const auto p = flat->GetPoint(i);
        EXPECT_TRUE(std::isfinite(p[0]) and std::isfinite(p[2])) << i;
    }
    const auto area = meshmath::SurfaceArea(ITKMeshToMesh(clean));
    EXPECT_NEAR(meshmath::SurfaceArea(ITKMeshToMesh(flat)), area, area * 1e-9);
}
