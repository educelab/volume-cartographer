#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <numeric>
#include <type_traits>
#include <vector>

#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/UVMap.hpp"

static constexpr auto PI =
    double(3.141592653589793238462643383279502884198716939937510582097164L);

using namespace volcart;

namespace
{
template <typename T, typename = void>
struct HasOrigin : std::false_type {};

template <typename T>
struct HasOrigin<T, std::void_t<typename T::Origin>> : std::true_type {};

// Two triangles sharing the edge between vertices 1 and 2
auto TwoTriangles() -> Mesh
{
    Mesh mesh;
    mesh.insert_vertex(0., 0., 0.);
    mesh.insert_vertex(1., 0., 0.);
    mesh.insert_vertex(0., 1., 0.);
    mesh.insert_vertex(1., 1., 0.);
    mesh.insert_face(0, 1, 2);
    mesh.insert_face(2, 1, 3);
    return mesh;
}

// A one-face map whose pool holds the given UVs in order
auto PoolOf(const std::vector<cv::Vec2d>& uvs) -> UVMap
{
    UVMap map;
    for (const auto& uv : uvs) {
        std::ignore = map.insert(uv[0], uv[1]);
    }
    return map;
}

auto AsVec(const UVMap::Coordinate& c) -> cv::Vec2d { return {c[0], c[1]}; }

auto Pearson(const std::vector<double>& x, const std::vector<double>& y)
    -> double
{
    const auto n = static_cast<double>(x.size());
    const auto sx = std::accumulate(x.begin(), x.end(), 0.);
    const auto sy = std::accumulate(y.begin(), y.end(), 0.);
    const auto sxy = std::inner_product(x.begin(), x.end(), y.begin(), 0.);
    const auto sxx = std::inner_product(x.begin(), x.end(), x.begin(), 0.);
    const auto syy = std::inner_product(y.begin(), y.end(), y.begin(), 0.);
    return (n * sxy - sx * sy) /
           std::sqrt((n * sxx - sx * sx) * (n * syy - sy * sy));
}
}  // namespace

TEST(UVMap, IsLibcorePerWedgeMapInDoublePrecision)
{
    using Base = educelab::UVMap<double, 2, educelab::traits::WithChart>;
    static_assert(std::is_base_of_v<Base, UVMap>);
    static_assert(educelab::traits::has_chart<UVMap>::value);
    static_assert(not HasOrigin<UVMap>::value);
    SUCCEED();
}

TEST(UVMap, InsertAndMapWedges)
{
    UVMap map;
    const auto a = map.insert(0.25, 0.5);
    const auto b = map.insert(0.75, 0.5);
    const auto c = map.insert(0.5, 1.0);
    map.map(0, 0, a);
    map.map(0, 1, b);
    map.map(0, 2, c);

    EXPECT_EQ(map.size(), 3);
    EXPECT_EQ(map.num_faces(), 1);
    EXPECT_EQ(map.face_corner_count(0), 3);
    EXPECT_EQ(map.get(0, 1), b);
    EXPECT_EQ(AsVec(map.get_coordinate(0, 0)), cv::Vec2d(0.25, 0.5));
    EXPECT_EQ(AsVec(map.get_coordinate(0, 2)), cv::Vec2d(0.5, 1.0));
    EXPECT_FALSE(map.has(1, 0));
}

TEST(UVMap, SparseFacesHaveNoCorners)
{
    UVMap map;
    map.map(2, 1, map.insert(0.5, 0.5));
    EXPECT_EQ(map.num_faces(), 3);
    EXPECT_EQ(map.face_corner_count(0), 0);
    EXPECT_EQ(map.face_corner_count(2), 2);
    EXPECT_EQ(map.face_corner_count(3), 0);
}

TEST(UVMap, SeamKeepsDifferentUVsPerFace)
{
    // Vertex 1 sits on a seam: it has one UV in face 0 and another in face 1
    UVMap map;
    const auto v0 = map.insert(0.0, 0.0);
    const auto v1Left = map.insert(0.4, 0.0);
    const auto v2 = map.insert(0.0, 1.0);
    const auto v1Right = map.insert(0.6, 0.0);
    const auto v3 = map.insert(1.0, 1.0);
    map.map(0, 0, v0);
    map.map(0, 1, v1Left);
    map.map(0, 2, v2);
    map.map(1, 0, v2);
    map.map(1, 1, v1Right);
    map.map(1, 2, v3);

    EXPECT_EQ(AsVec(map.get_coordinate(0, 1)), cv::Vec2d(0.4, 0.0));
    EXPECT_EQ(AsVec(map.get_coordinate(1, 1)), cv::Vec2d(0.6, 0.0));
    EXPECT_EQ(map.get(0, 2), map.get(1, 0));
    EXPECT_EQ(map.num_faces(), 2);
}

TEST(UVMap, FromVertexUVsSharesOnePoolEntryPerVertex)
{
    const auto mesh = TwoTriangles();
    const std::vector<cv::Vec2d> uvs{{0, 0}, {1, 0}, {0, 1}, {1, 1}};
    const auto map = UVMap::FromVertexUVs(uvs, mesh);

    ASSERT_EQ(map.size(), uvs.size());
    ASSERT_EQ(map.num_faces(), mesh.num_faces());
    for (std::size_t f = 0; f < mesh.num_faces(); ++f) {
        ASSERT_EQ(map.face_corner_count(f), 3);
        for (std::size_t c = 0; c < 3; ++c) {
            const auto vertex = mesh.face(f)[c];
            EXPECT_EQ(map.get(f, c), vertex);
            EXPECT_EQ(AsVec(map.get_coordinate(f, c)), uvs[vertex]);
        }
    }
}

TEST(UVMap, FromVertexUVsNeedsOneUVPerVertex)
{
    const auto mesh = TwoTriangles();
    const std::vector<cv::Vec2d> uvs{{0, 0}, {1, 0}, {0, 1}};
    EXPECT_THROW(UVMap::FromVertexUVs(uvs, mesh), std::invalid_argument);
}

TEST(UVMap, Ratio)
{
    UVMap map;
    map.ratio(10., 5.);
    EXPECT_EQ(map.ratio().width, 10.);
    EXPECT_EQ(map.ratio().height, 5.);
    EXPECT_EQ(map.ratio().aspect, 2.);

    map.ratio(3.);
    EXPECT_EQ(map.ratio().width, 10.);
    EXPECT_EQ(map.ratio().aspect, 3.);
}

TEST(UVMap, CopyKeepsRatioAndWedges)
{
    auto map =
        UVMap::FromVertexUVs({{0, 0}, {1, 0}, {0, 1}, {1, 1}}, TwoTriangles());
    map.ratio(4., 2.);

    auto copy = UVMap::New(map);
    EXPECT_EQ(copy->ratio().width, 4.);
    EXPECT_EQ(copy->ratio().height, 2.);
    EXPECT_EQ(copy->num_faces(), 2);
    EXPECT_EQ(copy->get(1, 2), 3);
}

TEST(UVMap, ClearRemovesUVsAndWedges)
{
    auto map =
        UVMap::FromVertexUVs({{0, 0}, {1, 0}, {0, 1}, {1, 1}}, TwoTriangles());
    map.clear();
    EXPECT_TRUE(map.empty());
    EXPECT_EQ(map.num_faces(), 0);
    EXPECT_FALSE(map.has(0, 0));
}

TEST(UVMap, Rotate45)
{
    auto uvMap = PoolOf({{0, 0}, {1, 0}, {0, 1}, {1, 1}, {0.5, 0.5}});
    uvMap.ratio(1., 1.);

    auto uv45 = uvMap;
    UVMap::Rotate(uv45, 45. * PI / 180.);
    EXPECT_EQ(uv45.size(), uvMap.size());
    EXPECT_FLOAT_EQ(uv45.ratio().width, std::sqrt(2.));
    EXPECT_FLOAT_EQ(uv45.ratio().height, std::sqrt(2.));
    EXPECT_FLOAT_EQ(uv45.ratio().aspect, 1.);
    EXPECT_FLOAT_EQ(uv45.at(0)[0], 0.);
    EXPECT_FLOAT_EQ(uv45.at(0)[1], 0.5);
    EXPECT_FLOAT_EQ(uv45.at(1)[0], 0.5);
    EXPECT_FLOAT_EQ(uv45.at(1)[1], 0.);
    EXPECT_FLOAT_EQ(uv45.at(2)[0], 0.5);
    EXPECT_FLOAT_EQ(uv45.at(2)[1], 1.);
    EXPECT_FLOAT_EQ(uv45.at(3)[0], 1.);
    EXPECT_FLOAT_EQ(uv45.at(3)[1], 0.5);
    EXPECT_FLOAT_EQ(uv45.at(4)[0], 0.5);
    EXPECT_FLOAT_EQ(uv45.at(4)[1], 0.5);
}

TEST(UVMap, RotateMultiplesOf90)
{
    auto uvMap = PoolOf({{0, 0}, {1, 0}, {0, 1}, {1, 1}, {0.5, 0.5}});
    uvMap.ratio(10., 5.);

    auto uv90 = uvMap;
    UVMap::Rotate(uv90, UVMap::Rotation::CW90);
    EXPECT_EQ(uv90.size(), uvMap.size());
    EXPECT_EQ(uv90.ratio().width, uvMap.ratio().height);
    EXPECT_EQ(uv90.ratio().height, uvMap.ratio().width);
    EXPECT_EQ(uv90.ratio().aspect, 1. / uvMap.ratio().aspect);
    EXPECT_EQ(AsVec(uv90.at(0)), cv::Vec2d(1, 0));
    EXPECT_EQ(AsVec(uv90.at(1)), cv::Vec2d(1, 1));
    EXPECT_EQ(AsVec(uv90.at(2)), cv::Vec2d(0, 0));
    EXPECT_EQ(AsVec(uv90.at(3)), cv::Vec2d(0, 1));
    EXPECT_EQ(AsVec(uv90.at(4)), cv::Vec2d(0.5, 0.5));

    auto uv180 = uvMap;
    UVMap::Rotate(uv180, UVMap::Rotation::CW180);
    EXPECT_EQ(uv180.ratio().width, uvMap.ratio().width);
    EXPECT_EQ(uv180.ratio().height, uvMap.ratio().height);
    EXPECT_EQ(uv180.ratio().aspect, uvMap.ratio().aspect);
    EXPECT_EQ(AsVec(uv180.at(0)), cv::Vec2d(1, 1));
    EXPECT_EQ(AsVec(uv180.at(1)), cv::Vec2d(0, 1));
    EXPECT_EQ(AsVec(uv180.at(2)), cv::Vec2d(1, 0));
    EXPECT_EQ(AsVec(uv180.at(3)), cv::Vec2d(0, 0));
    EXPECT_EQ(AsVec(uv180.at(4)), cv::Vec2d(0.5, 0.5));

    auto uv270 = uvMap;
    UVMap::Rotate(uv270, UVMap::Rotation::CCW90);
    EXPECT_EQ(uv270.ratio().width, uvMap.ratio().height);
    EXPECT_EQ(uv270.ratio().height, uvMap.ratio().width);
    EXPECT_EQ(uv270.ratio().aspect, 1. / uvMap.ratio().aspect);
    EXPECT_EQ(AsVec(uv270.at(0)), cv::Vec2d(0, 1));
    EXPECT_EQ(AsVec(uv270.at(1)), cv::Vec2d(0, 0));
    EXPECT_EQ(AsVec(uv270.at(2)), cv::Vec2d(1, 1));
    EXPECT_EQ(AsVec(uv270.at(3)), cv::Vec2d(1, 0));
    EXPECT_EQ(AsVec(uv270.at(4)), cv::Vec2d(0.5, 0.5));
}

TEST(UVMap, RotateKeepsWedges)
{
    auto map =
        UVMap::FromVertexUVs({{0, 0}, {1, 0}, {0, 1}, {1, 1}}, TwoTriangles());
    UVMap::Rotate(map, UVMap::Rotation::CW90);
    EXPECT_EQ(map.num_faces(), 2);
    EXPECT_EQ(map.get(1, 0), 2);
    EXPECT_EQ(AsVec(map.get_coordinate(1, 0)), cv::Vec2d(0, 0));
}

TEST(UVMap, Flip)
{
    const auto uvMap = PoolOf({{0.25, 0.75}});

    auto h = uvMap;
    UVMap::Flip(h, UVMap::FlipAxis::Horizontal);
    EXPECT_EQ(AsVec(h.at(0)), cv::Vec2d(0.75, 0.75));

    auto v = uvMap;
    UVMap::Flip(v, UVMap::FlipAxis::Vertical);
    EXPECT_EQ(AsVec(v.at(0)), cv::Vec2d(0.25, 0.25));

    auto both = uvMap;
    UVMap::Flip(both, UVMap::FlipAxis::Both);
    EXPECT_EQ(AsVec(both.at(0)), cv::Vec2d(0.75, 0.25));
}

TEST(UVMap, AlignToAxisPointsAxisUp)
{
    // A 5x5 grid in the XZ plane whose u follows +Z, so Z is not yet "up"
    Mesh mesh;
    std::vector<cv::Vec2d> uvs;
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j) {
            mesh.insert_vertex(double(i), 0., double(j));
            uvs.emplace_back(j / 4., i / 4.);
        }
    }
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            const auto a = i * 5 + j;
            mesh.insert_face(a, a + 1, a + 5);
            mesh.insert_face(a + 1, a + 6, a + 5);
        }
    }
    auto map = UVMap::FromVertexUVs(uvs, mesh);
    map.ratio(1., 1.);

    UVMap::AlignToAxis(map, mesh, UVMap::AlignmentAxis::ZPos);

    // +Z should now run up the image (decreasing v)
    std::vector<double> negV;
    std::vector<double> z;
    for (std::size_t i = 0; i < mesh.num_vertices(); ++i) {
        negV.push_back(-map.at(i)[1]);
        z.push_back(mesh.vertex(i)[2]);
    }
    EXPECT_GT(Pearson(negV, z), 0.99);
}

TEST(UVMap, PlotDrawsWedges)
{
    const auto mesh = TwoTriangles();
    const auto map =
        UVMap::FromVertexUVs({{0, 0}, {1, 0}, {0, 1}, {1, 1}}, mesh);

    const auto plot = UVMap::Plot(map, mesh, 64, 32);
    EXPECT_EQ(plot.cols, 64);
    EXPECT_EQ(plot.rows, 32);
    EXPECT_GT(cv::countNonZero(plot.reshape(1)), 0);
}
