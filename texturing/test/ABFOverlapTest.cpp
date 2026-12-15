#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <OpenABF/OpenABF.hpp>
#include <spdlog/sinks/ostream_sink.h>

#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/ShapePrimitive.hpp"
#include "vc/core/types/ITKMesh.hpp"
#include "vc/core/types/SimpleMesh.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/core/util/MeshMath.hpp"
#include "vc/testing/ParsingHelpers.hpp"
#include "vc/testing/TestingUtils.hpp"
#include "vc/texturing/AngleBasedFlattening.hpp"

using namespace volcart;
using volcart::texturing::AngleBasedFlattening;

namespace
{
/**
 * Narrow, shallow helical strip that turns a little more than once. Its
 * conformal flattening is close to an annular sector of the same angle, so
 * the two ends of the layout lie on top of each other.
 */
class HelixStrip : public shapes::ShapePrimitive
{
public:
    explicit HelixStrip(
        double turnDegrees = 375.0,
        double radius = 10.0,
        double width = 2.0,
        double risePerTurn = 1.0,
        int thetaSteps = 150,
        int widthSteps = 4)
    {
        const auto maxTheta = turnDegrees * M_PI / 180.0;
        const auto rise = risePerTurn / (2.0 * M_PI);
        for (int i = 0; i <= thetaSteps; ++i) {
            const auto t = maxTheta * i / thetaSteps;
            for (int j = 0; j <= widthSteps; ++j) {
                const auto r = radius - width / 2 + width * j / widthSteps;
                addVertex_(r * std::cos(t), r * std::sin(t), rise * t);
            }
        }
        const auto cols = widthSteps + 1;
        for (int i = 0; i < thetaSteps; ++i) {
            for (int j = 0; j < widthSteps; ++j) {
                const auto a = i * cols + j;
                const auto b = a + 1;
                const auto c = a + cols;
                const auto d = c + 1;
                addCell_(a, c, b);
                addCell_(b, c, d);
            }
        }
    }
};

/** Check a flattened (XZ) output mesh for overlap, independently of ABF */
auto CheckLayout(const ITKMesh::Pointer& flat) -> OpenABF::InjectivityResult
{
    auto hem = OpenABF::HalfEdgeMesh<double>::New();
    for (auto pt = flat->GetPoints()->Begin(); pt != flat->GetPoints()->End();
         ++pt) {
        hem->insert_vertex(pt->Value()[0], pt->Value()[2], 0.0);
    }
    for (const auto cell : *flat->GetCells()) {
        hem->insert_face(cell->GetPointIdsContainer());
    }
    hem->update_boundary();
    return OpenABF::CheckInjectivity(hem);
}

auto Flatten(
    const ITKMesh::Pointer& mesh,
    bool useABF,
    bool useHLSCM = false,
    bool repair = false) -> AngleBasedFlattening
{
    AngleBasedFlattening abf(mesh);
    abf.setUseABF(useABF);
    abf.setUseHLSCM(useHLSCM);
    abf.setRepairOverlaps(repair);
    abf.compute();
    return abf;
}

void ExpectMatchesSaved(const ITKMesh::Pointer& out, const std::string& path)
{
    std::vector<SimpleMesh::Vertex> saved;
    std::vector<SimpleMesh::Cell> savedCells;
    volcart::testing::ParsingHelpers::ParseOBJFile(path, saved, savedCells);
    ASSERT_EQ(out->GetNumberOfPoints(), saved.size());
    for (std::size_t i = 0; i < saved.size(); ++i) {
        volcart::testing::SmallOrClose(out->GetPoint(i)[0], saved[i].x);
        volcart::testing::SmallOrClose(out->GetPoint(i)[1], saved[i].y);
        volcart::testing::SmallOrClose(out->GetPoint(i)[2], saved[i].z);
    }
}

/** Copies everything logged while in scope */
class LogCapture
{
public:
    LogCapture()
        : sink_{std::make_shared<spdlog::sinks::ostream_sink_mt>(stream_)}
    {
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

    [[nodiscard]] auto contains(const std::string& text) const -> bool
    {
        return stream_.str().find(text) != std::string::npos;
    }

private:
    std::ostringstream stream_;
    std::shared_ptr<spdlog::sinks::ostream_sink_mt> sink_;
};

/** Each flattening path, as {useABF, useHLSCM} */
constexpr std::array<std::pair<bool, bool>, 4> PATHS{
    {{true, false}, {false, false}, {true, true}, {false, true}}};
}  // namespace

// Guards the fixture: the rest of this file relies on the helix overlapping
TEST(ABFOverlapTest, HelixLayoutsCross)
{
    auto mesh = HelixStrip().itkMesh();
    for (const auto useABF : {true, false}) {
        auto abf = Flatten(mesh, useABF);
        EXPECT_FALSE(CheckLayout(abf.getMesh()).crossings.empty())
            << "useABF: " << useABF;
    }
}

TEST(ABFOverlapTest, HelixReportsOverlap)
{
    auto mesh = HelixStrip().itkMesh();
    for (const auto& [useABF, useHLSCM] : PATHS) {
        SCOPED_TRACE(
            "useABF: " + std::to_string(useABF) +
            ", useHLSCM: " + std::to_string(useHLSCM));
        LogCapture log;
        auto abf = Flatten(mesh, useABF, useHLSCM);
        const auto& [check, recheck] = abf.overlapReport();
        EXPECT_TRUE(check.hasOverlap());
        EXPECT_EQ(check.crossings, CheckLayout(abf.getMesh()).crossings.size());
        EXPECT_FALSE(recheck.has_value());
        EXPECT_TRUE(log.contains("overlaps itself"));
        EXPECT_TRUE(log.contains("overlap repair"));
    }
}

TEST(ABFOverlapTest, PlaneReportsNoOverlap)
{
    LogCapture log;
    auto abf = Flatten(shapes::Plane().itkMesh(), true);
    const auto& [check, recheck] = abf.overlapReport();
    EXPECT_FALSE(check.hasOverlap());
    EXPECT_EQ(check.crossings, 0);
    EXPECT_EQ(check.flippedFaces, 0);
    EXPECT_EQ(check.degenerateFaces, 0);
    EXPECT_EQ(check.invertedLoops, 0);
    EXPECT_FALSE(recheck.has_value());
    EXPECT_FALSE(log.contains("overlaps itself"));
    ExpectMatchesSaved(abf.getMesh(), "abf_Plane.obj");
}

TEST(ABFOverlapTest, ReportResetsOnCompute)
{
    AngleBasedFlattening abf(HelixStrip().itkMesh());
    abf.compute();
    ASSERT_TRUE(abf.overlapReport().first.hasOverlap());

    abf.setMesh(shapes::Plane().itkMesh());
    abf.compute();
    EXPECT_FALSE(abf.overlapReport().first.hasOverlap());
    EXPECT_FALSE(abf.overlapReport().second.has_value());
}

TEST(ABFOverlapTest, RepairDefaultsOff)
{
    EXPECT_FALSE(AngleBasedFlattening().repairOverlaps());
}

TEST(ABFOverlapTest, RepairRemovesHelixOverlap)
{
    auto mesh = HelixStrip().itkMesh();
    const auto inArea = meshmath::SurfaceArea(mesh);
    for (const auto useABF : {true, false}) {
        SCOPED_TRACE("useABF: " + std::to_string(useABF));
        LogCapture log;
        auto abf = Flatten(mesh, useABF, false, true);
        const auto& [check, recheck] = abf.overlapReport();
        EXPECT_TRUE(check.hasOverlap());
        ASSERT_TRUE(recheck.has_value());
        EXPECT_FALSE(recheck->hasOverlap());
        EXPECT_FALSE(log.contains("remain"));

        auto out = abf.getMesh();
        EXPECT_TRUE(CheckLayout(out).is_injective());
        ASSERT_EQ(out->GetNumberOfPoints(), mesh->GetNumberOfPoints());
        for (std::size_t i = 0; i < out->GetNumberOfPoints(); ++i) {
            const auto p = out->GetPoint(i);
            EXPECT_TRUE(std::isfinite(p[0])) << "point " << i;
            EXPECT_DOUBLE_EQ(p[1], 0.0) << "point " << i;
            EXPECT_TRUE(std::isfinite(p[2])) << "point " << i;
        }
        EXPECT_NEAR(meshmath::SurfaceArea(out), inArea, inArea * 1e-9);
    }
}

TEST(ABFOverlapTest, RepairLeavesPlaneUnchanged)
{
    for (const auto& [useABF, path] :
         {std::pair{true, "abf_Plane.obj"},
          std::pair{false, "abf_Plane_LSCMOnly.obj"}}) {
        SCOPED_TRACE(path);
        auto abf = Flatten(shapes::Plane().itkMesh(), useABF, false, true);
        EXPECT_FALSE(abf.overlapReport().first.hasOverlap());
        EXPECT_FALSE(abf.overlapReport().second.has_value());
        ExpectMatchesSaved(abf.getMesh(), path);
    }
}
