#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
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
    HelixStrip()
    {
        constexpr double turnDegrees{375};
        constexpr double radius{10};
        constexpr double width{2};
        constexpr double risePerTurn{1};
        constexpr int thetaSteps{150};
        constexpr int widthSteps{4};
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

/**
 * Small, very bumpy sheet with a flat edge. LSCM flips some of its faces, but
 * the boundary of the layout doesn't cross itself.
 */
class BumpySheet : public shapes::ShapePrimitive
{
public:
    BumpySheet()
    {
        constexpr int size{6};
        constexpr double height{20};
        for (int i = 0; i <= size; ++i) {
            for (int j = 0; j <= size; ++j) {
                const auto edge = i == 0 or i == size or j == 0 or j == size;
                const auto z = edge ? 0 : height * ((i * 7 + j * 13) % 5) / 4;
                addVertex_(i, j, z);
            }
        }
        for (int i = 0; i < size; ++i) {
            for (int j = 0; j < size; ++j) {
                const auto a = i * (size + 1) + j;
                const auto c = a + size + 1;
                addCell_(a, c, a + 1);
                addCell_(a + 1, c, c + 1);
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
        EXPECT_GT(check.crossings, 0U);
        EXPECT_EQ(check.crossings, CheckLayout(abf.getMesh()).crossings.size());
        EXPECT_FALSE(recheck.has_value());
        EXPECT_TRUE(log.contains("layout has defects"));
        EXPECT_TRUE(log.contains("overlap repair"));
    }
}

TEST(ABFOverlapTest, PlaneReportsNoOverlap)
{
    LogCapture log;
    auto abf = Flatten(shapes::Plane().itkMesh(), true);
    const auto& [check, recheck] = abf.overlapReport();
    EXPECT_FALSE(check.hasOverlap());
    EXPECT_FALSE(recheck.has_value());
    EXPECT_FALSE(log.contains("layout has defects"));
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
    const auto inArea = meshmath::SurfaceArea(ITKMeshToMesh(mesh));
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
        EXPECT_NEAR(
            meshmath::SurfaceArea(ITKMeshToMesh(out)), inArea, inArea * 1e-9);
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

// Repair can only separate crossing boundaries
TEST(ABFOverlapTest, RepairSkippedWithoutCrossings)
{
    auto mesh = BumpySheet().itkMesh();
    for (const auto repair : {false, true}) {
        SCOPED_TRACE("repair: " + std::to_string(repair));
        LogCapture log;
        auto abf = Flatten(mesh, false, false, repair);
        const auto& [check, recheck] = abf.overlapReport();
        ASSERT_EQ(check.crossings, 0U);
        EXPECT_GT(check.flippedFaces, 0U);
        EXPECT_FALSE(recheck.has_value());
        EXPECT_TRUE(log.contains("layout has defects"));
        EXPECT_FALSE(log.contains("Enable overlap repair"));
        EXPECT_FALSE(log.contains("Repairing layout overlap"));
        EXPECT_FALSE(log.contains("remain"));
        EXPECT_EQ(log.contains("Skipping overlap repair"), repair);
    }
}

TEST(ABFOverlapTest, SettingsDefaultsMatchOpenABF)
{
    const AngleBasedFlattening abf;
    const auto& s = abf.overlapRepairSettings();
    const OpenABF::OverlapRepair<double> repair;
    const OpenABF::BarrierRelaxation<double> relax;
    EXPECT_EQ(s.repairRings, repair.rings());
    EXPECT_EQ(s.repairMargin, repair.margin());
    EXPECT_EQ(s.repairWeight, repair.weight());
    EXPECT_EQ(s.repairSearchRadius, repair.search_radius());
    EXPECT_EQ(s.repairMaxIterations, repair.max_iterations());
    EXPECT_EQ(s.relaxRings, relax.rings());
    EXPECT_EQ(s.relaxBarrierWidth, relax.barrier_width());
    EXPECT_EQ(s.relaxBarrierStiffness, relax.barrier_stiffness());
    EXPECT_EQ(s.relaxEdgeFade, relax.edge_fade());
    EXPECT_EQ(s.relaxMaxIterations, relax.max_iterations());
    EXPECT_EQ(s.relaxStallIterations, relax.stall_iterations());
    EXPECT_EQ(s.relaxTolerance, relax.tolerance());
}

TEST(ABFOverlapTest, SettingsRejectInvalidValues)
{
    using Settings = texturing::OverlapRepairSettings;
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    const std::vector<std::pair<std::string, double Settings::*>> fields{
        {"repairMargin", &Settings::repairMargin},
        {"repairWeight", &Settings::repairWeight},
        {"repairSearchRadius", &Settings::repairSearchRadius},
        {"relaxBarrierWidth", &Settings::relaxBarrierWidth},
        {"relaxBarrierStiffness", &Settings::relaxBarrierStiffness}};

    AngleBasedFlattening abf;
    for (const auto& [name, field] : fields) {
        for (const auto bad : {0.0, -1.0, nan}) {
            SCOPED_TRACE(name + " = " + std::to_string(bad));
            Settings s;
            s.*field = bad;
            EXPECT_THROW(
                abf.setOverlapRepairSettings(s), std::invalid_argument);
            EXPECT_EQ(abf.overlapRepairSettings().*field, Settings{}.*field);
        }
    }

    // Upstream allows an edge fade of zero
    Settings s;
    s.relaxEdgeFade = -1.0;
    EXPECT_THROW(abf.setOverlapRepairSettings(s), std::invalid_argument);
    s.relaxEdgeFade = 0.0;
    EXPECT_NO_THROW(abf.setOverlapRepairSettings(s));
    EXPECT_EQ(abf.overlapRepairSettings().relaxEdgeFade, 0.0);
}

TEST(ABFOverlapTest, RepairFailureKeepsLSCMLayout)
{
    auto mesh = HelixStrip().itkMesh();
    auto expected = Flatten(mesh, true).getMesh();

    AngleBasedFlattening abf(mesh);
    texturing::OverlapRepairSettings s;
    s.repairMaxIterations = 1;
    abf.setOverlapRepairSettings(s);
    abf.setRepairOverlaps(true);

    LogCapture log;
    ITKMesh::Pointer out;
    ASSERT_NO_THROW(out = abf.compute());
    const auto& [check, recheck] = abf.overlapReport();
    EXPECT_TRUE(check.hasOverlap());
    ASSERT_TRUE(recheck.has_value());
    EXPECT_TRUE(recheck->hasOverlap());
    EXPECT_EQ(recheck->crossings, check.crossings);
    EXPECT_TRUE(log.contains("Overlap repair failed"));
    EXPECT_TRUE(log.contains("remain"));

    ASSERT_EQ(out->GetNumberOfPoints(), expected->GetNumberOfPoints());
    for (std::size_t i = 0; i < out->GetNumberOfPoints(); ++i) {
        EXPECT_EQ(out->GetPoint(i), expected->GetPoint(i)) << "point " << i;
    }
}
