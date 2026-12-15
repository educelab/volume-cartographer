#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

#include <OpenABF/OpenABF.hpp>

#include "vc/core/shapes/ShapePrimitive.hpp"
#include "vc/core/types/ITKMesh.hpp"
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

auto Flatten(const ITKMesh::Pointer& mesh, bool useABF) -> AngleBasedFlattening
{
    AngleBasedFlattening abf(mesh);
    abf.setUseABF(useABF);
    abf.compute();
    return abf;
}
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
