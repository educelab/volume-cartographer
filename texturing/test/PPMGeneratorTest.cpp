#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <vector>

#include "vc/core/shapes/Plane.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/texturing/PPMGenerator.hpp"

namespace vc = volcart;
namespace vct = volcart::texturing;

class PPMGeneratorTest : public testing::TestWithParam<int>
{
};

TEST(PPMGeneratorTest, RegressionTest)
{
    // Build Plane UVMap
    vc::shapes::Plane plane(5, 5);
    auto mesh = plane.mesh();
    std::vector<cv::Vec2d> uvs;
    for (const auto uv : vc::range2D(5, 5)) {
        auto u = double(uv.first) / 4.0;
        auto v = double(uv.second) / 4.0;
        uvs.emplace_back(u, v);
    }
    auto uvMap = vc::UVMap::New(vc::UVMap::FromVertexUVs(uvs, *mesh));

    // Setup PPM Generator
    vct::PPMGenerator ppmGenerator;
    ppmGenerator.setDimensions(100, 100);
    ppmGenerator.setMesh(mesh);
    ppmGenerator.setUVMap(uvMap);

    // Generate PPM
    auto ppm = ppmGenerator.compute();

    // Compare against existing PPM
    auto expected = vc::PerPixelMap::ReadPPM("PPMGenerator_100x100.ppm");

    // Compare mappings
    for (const auto [y, x] : vc::range2D(100, 100)) {
        EXPECT_EQ(ppm->hasMapping(y, x), expected.hasMapping(y, x));

        if (not ppm->hasMapping(y, x)) {
            continue;
        }

        EXPECT_EQ(ppm->getMapping(y, x), expected(y, x));
        EXPECT_EQ(
            ppm->cellMap().at<std::int32_t>(y, x),
            expected.cellMap().at<std::int32_t>(y, x));
    }
}

// A unit square in XZ whose two faces are laid out side by side in UV space.
// Vertices 0 and 2 are on the seam, with a different UV in each face, so each
// pixel's position is known exactly: (2u, 0, v) in face 0, (2u - 1, 0, v) in
// face 1.
TEST(PPMGeneratorTest, UsesEachCornersUV)
{
    auto mesh = vc::Mesh::New();
    std::ignore = mesh->insert_vertex(0, 0, 0);
    std::ignore = mesh->insert_vertex(1, 0, 0);
    std::ignore = mesh->insert_vertex(1, 0, 1);
    std::ignore = mesh->insert_vertex(0, 0, 1);
    std::ignore = mesh->insert_face(0, 1, 2);
    std::ignore = mesh->insert_face(0, 2, 3);

    auto uvMap = vc::UVMap::New();
    const std::array<std::array<double, 2>, 6> uvs{
        {{0, 0}, {0.5, 0}, {0.5, 1}, {0.5, 0}, {1, 1}, {0.5, 1}}};
    for (std::size_t i = 0; i < uvs.size(); ++i) {
        std::ignore = uvMap->insert(uvs[i][0], uvs[i][1]);
        uvMap->map(i / 3, i % 3, i);
    }

    constexpr std::size_t size{41};
    vct::PPMGenerator ppmGenerator;
    ppmGenerator.setDimensions(size, size);
    ppmGenerator.setMesh(mesh);
    ppmGenerator.setUVMap(uvMap);
    const auto ppm = ppmGenerator.compute();

    std::array<std::size_t, 2> hits{0, 0};
    for (const auto [y, x] : vc::range2D(size, size)) {
        if (not ppm->hasMapping(y, x)) {
            continue;
        }
        const auto face = ppm->cellMap().at<std::int32_t>(y, x);
        ASSERT_TRUE(face == 0 or face == 1) << y << ", " << x;
        ++hits[face];

        const auto u = static_cast<double>(x) / (size - 1);
        const auto v = static_cast<double>(y) / (size - 1);
        const auto& m = ppm->getMapping(y, x);
        EXPECT_NEAR(m[0], face == 0 ? 2 * u : 2 * u - 1, 1e-12)
            << y << ", " << x;
        EXPECT_NEAR(m[1], 0, 1e-12) << y << ", " << x;
        EXPECT_NEAR(m[2], v, 1e-12) << y << ", " << x;
        EXPECT_NEAR(std::abs(m[4]), 1, 1e-12) << y << ", " << x;
    }
    // Each face covers a quarter of UV space
    EXPECT_GT(hits[0], size * size / 5);
    EXPECT_GT(hits[1], size * size / 5);
}

TEST_P(PPMGeneratorTest, PerformanceTest)
{
    // Build Plane
    vc::shapes::Plane plane(GetParam(), GetParam());

    // Get the mesh
    auto mesh = plane.mesh();

    // Generate UV map
    std::vector<cv::Vec2d> uvs;
    for (int y = 0; y < GetParam(); y++) {
        auto v = double(y) / (GetParam() - 1);
        for (int x = 0; x < GetParam(); x++) {
            auto u = double(x) / (GetParam() - 1);
            uvs.emplace_back(u, v);
        }
    }
    auto uvMap = vc::UVMap::New(vc::UVMap::FromVertexUVs(uvs, *mesh));

    // Setup PPM Generator
    vct::PPMGenerator ppmGenerator;
    ppmGenerator.setDimensions(100, 100);
    ppmGenerator.setMesh(mesh);
    ppmGenerator.setUVMap(uvMap);

    // Generate PPM
    auto start = std::chrono::system_clock::now();
    ppmGenerator.compute();
    auto end = std::chrono::system_clock::now();
    std::chrono::duration<double> secs = end - start;
    std::cout << "size: " << GetParam() << " | elapsed: " << secs.count()
              << "s\n";
}

INSTANTIATE_TEST_SUITE_P(
    PerformanceTest,
    PPMGeneratorTest,
    testing::Values(2, 5, 10, 50, 100, 500, 1000));
