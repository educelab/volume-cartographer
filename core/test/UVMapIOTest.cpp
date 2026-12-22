#include <gtest/gtest.h>

#include <cstddef>
#include <fstream>
#include <iterator>
#include <map>
#include <string>

#include <opencv2/core.hpp>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/io/UVMapIO.hpp"
#include "vc/core/types/Exceptions.hpp"
#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/UVMap.hpp"

using namespace volcart;

namespace
{
constexpr auto V1_UVMAP = "vc_core_UVMapIO_V1.uvm";
constexpr auto V1_MESH = "vc_core_UVMapIO_V1_Mesh.obj";

struct V1Contents {
    double width{0};
    double height{0};
    std::map<std::size_t, cv::Vec2d> uvs;
};

// Parse a v1 file directly, so the reader is checked against the raw records
auto ParseV1(const std::string& path) -> V1Contents
{
    std::ifstream in{path, std::ios::binary};
    V1Contents out;
    std::size_t size{0};
    std::string line;
    while (std::getline(in, line) and line != "<>") {
        const auto colon = line.find(':');
        const auto key = line.substr(0, colon);
        const auto value = line.substr(colon + 1);
        if (key == "size") {
            size = std::stoul(value);
        } else if (key == "width") {
            out.width = std::stod(value);
        } else if (key == "height") {
            out.height = std::stod(value);
        }
    }
    for (std::size_t i = 0; i < size; ++i) {
        std::size_t id{0};
        cv::Vec2d uv;
        in.read(reinterpret_cast<char*>(&id), sizeof(id));
        in.read(reinterpret_cast<char*>(uv.val), 2 * sizeof(double));
        out.uvs[id] = uv;
    }
    return out;
}

auto ReadV1Mesh() -> Mesh::Pointer { return ReadMesh(V1_MESH).mesh; }

// A map with a seam, two charts, a quad and an unmapped corner
auto SampleMap() -> UVMap
{
    UVMap map;
    const auto a = map.insert(0.1, 1. / 3.);
    const auto b = map.insert(0.7, 0.2);
    const auto c = map.insert(0.3, 0.9);
    const auto d = map.insert(0.8, 0.85);
    map.at(d).chart = 1;
    map.map(0, 0, a);
    map.map(0, 1, b);
    map.map(0, 2, c);
    map.map(1, 0, c);
    map.map(1, 1, d);
    map.map(1, 3, a);
    map.ratio(293.58219871, 212.82533);
    return map;
}
}  // namespace

TEST(UVMapIO, WriteAndReadVersion2)
{
    const auto map = SampleMap();
    io::WriteUVMap("UVMapIO_V2.uvm", map);
    const auto read = io::ReadUVMap("UVMapIO_V2.uvm");

    EXPECT_EQ(read.ratio().width, map.ratio().width);
    EXPECT_EQ(read.ratio().height, map.ratio().height);
    EXPECT_EQ(read.ratio().aspect(), map.ratio().aspect());

    ASSERT_EQ(read.size(), map.size());
    for (std::size_t i = 0; i < map.size(); ++i) {
        EXPECT_EQ(read.at(i)[0], map.at(i)[0]);
        EXPECT_EQ(read.at(i)[1], map.at(i)[1]);
        EXPECT_EQ(read.at(i).chart, map.at(i).chart);
    }

    ASSERT_EQ(read.num_faces(), map.num_faces());
    for (std::size_t f = 0; f < map.num_faces(); ++f) {
        ASSERT_EQ(read.face_corner_count(f), map.face_corner_count(f));
        for (std::size_t c = 0; c < map.face_corner_count(f); ++c) {
            ASSERT_EQ(read.has(f, c), map.has(f, c));
            if (map.has(f, c)) {
                EXPECT_EQ(read.get(f, c), map.get(f, c));
            }
        }
    }
}

TEST(UVMapIO, WritesVersion2)
{
    io::WriteUVMap("UVMapIO_Header.uvm", SampleMap());
    std::ifstream in{"UVMapIO_Header.uvm"};
    std::string line;
    std::getline(in, line);
    EXPECT_EQ(line, "filetype: uvmap");
    std::getline(in, line);
    EXPECT_EQ(line, "version: 2");
    std::getline(in, line);
    EXPECT_EQ(line, "type: per-wedge");
}

TEST(UVMapIO, IgnoresUnknownHeaderFields)
{
    io::WriteUVMap("UVMapIO_Known.uvm", SampleMap());
    std::ifstream in{"UVMapIO_Known.uvm", std::ios::binary};
    std::string contents{std::istreambuf_iterator<char>{in}, {}};
    contents.insert(contents.find("<>"), "aspect: 3\n");
    std::ofstream{"UVMapIO_Unknown.uvm", std::ios::binary} << contents;

    const auto map = io::ReadUVMap("UVMapIO_Unknown.uvm");
    EXPECT_EQ(map.size(), SampleMap().size());
    EXPECT_EQ(map.ratio().aspect(), SampleMap().ratio().aspect());
}

TEST(UVMapIO, ReportsFileVersion)
{
    io::WriteUVMap("UVMapIO_Version.uvm", SampleMap());
    EXPECT_EQ(io::UVMapFileVersion("UVMapIO_Version.uvm"), 2);
    EXPECT_EQ(io::UVMapFileVersion(V1_UVMAP), 1);
    EXPECT_THROW(io::UVMapFileVersion("UVMapIO_Missing.uvm"), IOException);
}

TEST(UVMapIO, ReadingVersion1NeedsTheMesh)
{
    EXPECT_THROW(io::ReadUVMap(V1_UVMAP), IOException);
}

TEST(UVMapIO, Version1ConvertsExactly)
{
    const auto raw = ParseV1(V1_UVMAP);
    const auto mesh = ReadV1Mesh();
    const auto map = io::ReadUVMap(V1_UVMAP, *mesh);

    EXPECT_EQ(map.ratio().width, raw.width);
    EXPECT_EQ(map.ratio().height, raw.height);
    EXPECT_EQ(map.ratio().aspect(), raw.width / raw.height);

    // Each vertex keeps its own pool entry, so pool index is the vertex ID
    ASSERT_EQ(map.size(), raw.uvs.size());
    ASSERT_EQ(map.num_faces(), mesh->num_faces());
    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        ASSERT_EQ(map.face_corner_count(f), 3);
        for (std::size_t c = 0; c < 3; ++c) {
            const auto vertex = mesh->face(f)[c];
            const auto& expected = raw.uvs.at(vertex);
            ASSERT_EQ(map.get(f, c), vertex);
            EXPECT_EQ(map.get_coordinate(f, c)[0], expected[0]);
            EXPECT_EQ(map.get_coordinate(f, c)[1], expected[1]);
        }
    }
}

TEST(UVMapIO, Version1RoundTripsThroughVersion2)
{
    const auto mesh = ReadV1Mesh();
    const auto v1 = io::ReadUVMap(V1_UVMAP, *mesh);
    io::WriteUVMap("UVMapIO_V1toV2.uvm", v1);
    const auto v2 = io::ReadUVMap("UVMapIO_V1toV2.uvm", *mesh);

    ASSERT_EQ(v2.size(), v1.size());
    ASSERT_EQ(v2.num_faces(), v1.num_faces());
    EXPECT_EQ(v2.ratio().width, v1.ratio().width);
    for (std::size_t i = 0; i < v1.size(); ++i) {
        EXPECT_EQ(v2.at(i)[0], v1.at(i)[0]);
        EXPECT_EQ(v2.at(i)[1], v1.at(i)[1]);
    }
}
