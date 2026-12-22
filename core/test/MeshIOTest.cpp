#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "vc/core/filesystem.hpp"
#include "vc/core/io/ImageIO.hpp"
#include "vc/core/io/MeshIO.hpp"
#include "vc/core/shapes/Arch.hpp"
#include "vc/core/shapes/Cone.hpp"
#include "vc/core/shapes/Plane.hpp"
#include "vc/core/shapes/Sphere.hpp"
#include "vc/core/types/Exceptions.hpp"
#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/UVMap.hpp"

using namespace volcart;
namespace fs = volcart::filesystem;

namespace
{
// Two triangles sharing the edge between vertices 1 and 2, with normals
auto TwoTriangles() -> Mesh::Pointer
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_vertex(0., 1., 0.);
    mesh->insert_vertex(1., 1., 0.);
    for (std::size_t i = 0; i < 4; ++i) {
        mesh->vertex(i).normal = educelab::Vec<double, 3>{0., 0., 1.};
    }
    mesh->insert_face(0, 1, 2);
    mesh->insert_face(2, 1, 3);
    return mesh;
}

// Vertex 1 has one UV in face 0 and another in face 1
auto SeamUVs() -> UVMap::Pointer
{
    auto uv = UVMap::New();
    const auto v0 = uv->insert(0.0, 0.0);
    const auto v1Left = uv->insert(0.4, 0.0);
    const auto v2 = uv->insert(0.0, 1.0);
    const auto v1Right = uv->insert(0.6, 0.1);
    const auto v3 = uv->insert(1.0, 1.0);
    uv->map(0, 0, v0);
    uv->map(0, 1, v1Left);
    uv->map(0, 2, v2);
    uv->map(1, 0, v2);
    uv->map(1, 1, v1Right);
    uv->map(1, 2, v3);
    return uv;
}

// 16-bit gradient texture with a distinct value at each pixel
auto Gradient() -> cv::Mat
{
    cv::Mat img(8, 8, CV_16UC1);
    for (int y = 0; y < img.rows; ++y) {
        for (int x = 0; x < img.cols; ++x) {
            img.at<std::uint16_t>(y, x) =
                static_cast<std::uint16_t>((y * img.cols + x) * 1000);
        }
    }
    return img;
}

auto ReadLines(const fs::path& path) -> std::vector<std::string>
{
    std::ifstream in{path.string()};
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(in, line)) {
        lines.push_back(line);
    }
    return lines;
}

void ExpectSameGeometry(const Mesh& a, const Mesh& b, double tol)
{
    ASSERT_EQ(a.num_vertices(), b.num_vertices());
    ASSERT_EQ(a.num_faces(), b.num_faces());
    for (std::size_t i = 0; i < a.num_vertices(); ++i) {
        for (std::size_t d = 0; d < 3; ++d) {
            EXPECT_NEAR(a.vertex(i)[d], b.vertex(i)[d], tol);
        }
        ASSERT_EQ(
            a.vertex(i).normal.has_value(), b.vertex(i).normal.has_value());
        if (a.vertex(i).normal) {
            for (std::size_t d = 0; d < 3; ++d) {
                EXPECT_NEAR(
                    (*a.vertex(i).normal)[d], (*b.vertex(i).normal)[d], tol);
            }
        }
    }
    for (std::size_t f = 0; f < a.num_faces(); ++f) {
        EXPECT_EQ(a.face(f), b.face(f));
    }
}
}  // namespace

// Reading the existing OBJ fixtures

TEST(MeshIO, ReadOBJTexturedWithNormals)
{
    const auto r = ReadMesh("vc_core_OBJReader_TexturedWithNormals.obj");
    EXPECT_EQ(r.mesh->num_vertices(), 16);
    EXPECT_EQ(r.mesh->num_faces(), 18);
    ASSERT_TRUE(r.uv);
    EXPECT_FALSE(r.uv->empty());
    EXPECT_EQ(r.uv->num_faces(), 18);
    EXPECT_FALSE(r.texture.empty());
    EXPECT_TRUE(r.mesh->vertex(0).normal.has_value());
}

TEST(MeshIO, ReadOBJTextured)
{
    const auto r = ReadMesh("vc_core_OBJReader_Textured.obj");
    EXPECT_EQ(r.mesh->num_vertices(), 16);
    EXPECT_EQ(r.mesh->num_faces(), 18);
    ASSERT_TRUE(r.uv);
    EXPECT_FALSE(r.uv->empty());
    EXPECT_FALSE(r.texture.empty());
}

TEST(MeshIO, ReadOBJUntexturedWithNormals)
{
    const auto r = ReadMesh("vc_core_OBJReader_UntexturedWithNormals.obj");
    EXPECT_EQ(r.mesh->num_vertices(), 16);
    EXPECT_EQ(r.mesh->num_faces(), 18);
    EXPECT_FALSE(r.uv);
    EXPECT_TRUE(r.texture.empty());
}

TEST(MeshIO, ReadOBJVariableVertexInfo)
{
    const auto r = ReadMesh("vc_core_OBJReader_VariableVertInfo.obj");
    EXPECT_EQ(r.mesh->num_vertices(), 16);
    EXPECT_EQ(r.mesh->num_faces(), 18);
    ASSERT_TRUE(r.uv);
    EXPECT_FALSE(r.uv->empty());
    EXPECT_FALSE(r.texture.empty());
}

TEST(MeshIO, ReadOBJPointCloud)
{
    const auto r = ReadMesh("vc_core_OBJReader_PointCloud.obj");
    EXPECT_EQ(r.mesh->num_vertices(), 16);
    EXPECT_EQ(r.mesh->num_faces(), 0);
}

TEST(MeshIO, ReadInvalidOBJThrows)
{
    EXPECT_THROW(ReadMesh("vc_core_OBJReader_Invalid.obj"), IOException);
}

// Everything downstream assumes triangles
TEST(MeshIO, NonTriangularFacesThrow)
{
    std::ofstream{"MeshIO_Quad.obj"} << "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
                                        "f 1 2 3 4\n";
    EXPECT_THROW(ReadMesh("MeshIO_Quad.obj"), IOException);

    std::ofstream{"MeshIO_Quad.ply"}
        << "ply\nformat ascii 1.0\nelement vertex 4\n"
           "property float x\nproperty float y\nproperty float z\n"
           "element face 1\nproperty list uchar int vertex_indices\n"
           "end_header\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n4 0 1 2 3\n";
    EXPECT_THROW(ReadMesh("MeshIO_Quad.ply"), IOException);
}

TEST(MeshIO, NoVerticesThrows)
{
    std::ofstream{"MeshIO_Empty.obj"} << "# nothing here\n";
    EXPECT_THROW(ReadMesh("MeshIO_Empty.obj"), IOException);
}

TEST(MeshIO, UnsupportedExtensionThrows)
{
    EXPECT_THROW(ReadMesh("mesh.stl"), std::invalid_argument);
    EXPECT_THROW(
        WriteMesh("MeshIO_Unsupported.stl", TwoTriangles()),
        std::invalid_argument);
}

// OBJ round trips

TEST(MeshIO, OBJRoundTripKeepsVerticesFacesAndNormals)
{
    auto mesh = shapes::Arch(10, 10).mesh();
    WriteMesh("MeshIO_Arch.obj", mesh);
    const auto r = ReadMesh("MeshIO_Arch.obj");
    ExpectSameGeometry(*mesh, *r.mesh, 0.);
    EXPECT_FALSE(r.uv);
}

TEST(MeshIO, OBJRoundTripKeepsSeams)
{
    const auto mesh = TwoTriangles();
    const auto uv = SeamUVs();
    WriteMesh("MeshIO_Seam.obj", mesh, uv);
    const auto r = ReadMesh("MeshIO_Seam.obj");

    // libcore reads OBJ texture coordinates as float
    ASSERT_TRUE(r.uv);
    ASSERT_EQ(r.uv->num_faces(), 2);
    for (std::size_t f = 0; f < 2; ++f) {
        for (std::size_t c = 0; c < 3; ++c) {
            const auto& expected = uv->get_coordinate(f, c);
            const auto& actual = r.uv->get_coordinate(f, c);
            EXPECT_FLOAT_EQ(actual[0], expected[0]);
            EXPECT_FLOAT_EQ(actual[1], expected[1]);
        }
    }
    EXPECT_NE(r.uv->get(0, 1), r.uv->get(1, 1));
}

TEST(MeshIO, OBJFlipsV)
{
    auto uv = UVMap::New(
        UVMap::FromVertexUVs(
            {{0.25, 0.1}, {1, 0}, {0, 1}, {1, 1}}, *TwoTriangles()));
    WriteMesh("MeshIO_Flip.obj", TwoTriangles(), uv);

    // OBJ's v runs up from the bottom-left
    std::vector<double> firstVT;
    for (const auto& line : ReadLines("MeshIO_Flip.obj")) {
        if (line.rfind("vt ", 0) == 0) {
            std::istringstream ss{line.substr(3)};
            double u{0};
            double v{0};
            ss >> u >> v;
            firstVT = {u, v};
            break;
        }
    }
    ASSERT_EQ(firstVT.size(), 2);
    EXPECT_DOUBLE_EQ(firstVT[0], 0.25);
    EXPECT_DOUBLE_EQ(firstVT[1], 0.9);

    const auto r = ReadMesh("MeshIO_Flip.obj");
    ASSERT_TRUE(r.uv);
    EXPECT_FLOAT_EQ(r.uv->get_coordinate(0, 0)[1], 0.1);
}

TEST(MeshIO, OBJWritesTextureAndMTL)
{
    const auto texture = Gradient();
    auto uv = UVMap::New(
        UVMap::FromVertexUVs(
            {{0, 0}, {1, 0}, {0, 1}, {1, 1}}, *TwoTriangles()));
    WriteMesh("MeshIO_Textured.obj", TwoTriangles(), uv, texture);

    ASSERT_TRUE(fs::exists("MeshIO_Textured.mtl"));
    ASSERT_TRUE(fs::exists("MeshIO_Textured.tif"));
    bool hasMapKd{false};
    for (const auto& line : ReadLines("MeshIO_Textured.mtl")) {
        hasMapKd |= line == "map_Kd MeshIO_Textured.tif";
    }
    EXPECT_TRUE(hasMapKd);

    const auto r = ReadMesh("MeshIO_Textured.obj");
    ASSERT_FALSE(r.texture.empty());
    EXPECT_EQ(cv::norm(r.texture, texture, cv::NORM_INF), 0.);

    // The UV map's ratio comes from the texture
    EXPECT_EQ(r.uv->ratio().width, texture.cols);
    EXPECT_EQ(r.uv->ratio().height, texture.rows);
}

TEST(MeshIO, OBJTextureFormatOption)
{
    auto uv = UVMap::New(
        UVMap::FromVertexUVs(
            {{0, 0}, {1, 0}, {0, 1}, {1, 1}}, *TwoTriangles()));
    cv::Mat texture(8, 8, CV_8UC1, cv::Scalar(128));
    MeshWriterOpts opts;
    opts.imgFmt = "png";
    WriteMesh("MeshIO_PNG.obj", TwoTriangles(), uv, texture, opts);
    EXPECT_TRUE(fs::exists("MeshIO_PNG.png"));
}

// PLY

class MeshIOPLYRoundTrip
    : public ::testing::TestWithParam<std::shared_ptr<shapes::ShapePrimitive>>
{
};

TEST_P(MeshIOPLYRoundTrip, KeepsVerticesFacesAndNormals)
{
    auto mesh = GetParam()->mesh();
    WriteMesh("MeshIO_Shape.ply", mesh);
    const auto r = ReadMesh("MeshIO_Shape.ply");
    // PLY stores positions and normals as float
    ExpectSameGeometry(*mesh, *r.mesh, 1e-4);
}

INSTANTIATE_TEST_SUITE_P(
    Shapes,
    MeshIOPLYRoundTrip,
    ::testing::Values(
        std::make_shared<shapes::Plane>(),
        std::make_shared<shapes::Arch>(),
        std::make_shared<shapes::Cone>(),
        std::make_shared<shapes::Sphere>()));

TEST(MeshIO, TexturedPLYHasVertexColors)
{
    const auto mesh = TwoTriangles();
    const auto texture = Gradient();
    const std::vector<cv::Vec2d> uvs{{0, 0}, {1, 0}, {0, 1}, {0.5, 0.5}};
    auto uv = UVMap::New(UVMap::FromVertexUVs(uvs, *mesh));
    WriteMesh("MeshIO_Textured.ply", mesh, uv, texture);

    const auto lines = ReadLines("MeshIO_Textured.ply");
    std::size_t body{0};
    bool hasRed{false};
    for (std::size_t i = 0; i < lines.size(); ++i) {
        hasRed |= lines[i] == "property uchar red";
        if (lines[i] == "end_header") {
            body = i + 1;
            break;
        }
    }
    ASSERT_TRUE(hasRed);

    // x y z nx ny nz r g b, sampled at the nearest texel
    for (std::size_t v = 0; v < uvs.size(); ++v) {
        std::istringstream ss{lines.at(body + v)};
        std::vector<double> values;
        double val{0};
        while (ss >> val) {
            values.push_back(val);
        }
        ASSERT_EQ(values.size(), 9);
        const auto x = cvRound(uvs[v][0] * (texture.cols - 1));
        const auto y = cvRound(uvs[v][1] * (texture.rows - 1));
        const auto expected =
            cvRound(texture.at<std::uint16_t>(y, x) * 255.0 / 65535.0);
        EXPECT_EQ(values[6], expected);
        EXPECT_EQ(values[7], expected);
        EXPECT_EQ(values[8], expected);
    }
}

TEST(MeshIO, TexturedPLYAcceptsAnyTextureType)
{
    // Out-of-range UVs use the nearest edge texel
    const std::vector<cv::Vec2d> uvs{{0, 0}, {1, 0}, {0, 1}, {1.5, 1.5}};
    const auto uv = UVMap::New(UVMap::FromVertexUVs(uvs, *TwoTriangles()));

    cv::Mat gray(2, 2, CV_8UC1);
    gray.at<std::uint8_t>(0, 0) = 10;
    gray.at<std::uint8_t>(0, 1) = 20;
    gray.at<std::uint8_t>(1, 0) = 30;
    gray.at<std::uint8_t>(1, 1) = 40;
    cv::Mat bgr;
    cv::merge(std::vector<cv::Mat>{gray, gray, gray}, bgr);
    cv::Mat floating;
    gray.convertTo(floating, CV_32F, 1. / 255.);

    for (const auto& texture : {gray, bgr, floating}) {
        SCOPED_TRACE(texture.type());
        WriteMesh("MeshIO_TextureType.ply", TwoTriangles(), uv, texture);
        const auto lines = ReadLines("MeshIO_TextureType.ply");
        const auto header = std::find(lines.begin(), lines.end(), "end_header");
        const auto body = std::distance(lines.begin(), header) + 1;
        for (std::size_t v = 0; v < 4; ++v) {
            const auto expected = " " + std::to_string(10 * (v + 1));
            const auto rgb = expected + expected + expected;
            const auto& line = lines.at(body + v);
            ASSERT_GE(line.size(), rgb.size());
            EXPECT_EQ(line.substr(line.size() - rgb.size()), rgb);
        }
    }
}
