#include "vc/core/io/UVMapIO.hpp"

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <string>
#include <tuple>
#include <unordered_map>

#include <educelab/core/utils/String.hpp>

#include "vc/core/types/Exceptions.hpp"

using namespace volcart;

namespace el = educelab;
namespace fs = volcart::filesystem;
namespace vio = volcart::io;

namespace
{
constexpr int VERSION{2};

struct Header {
    std::string fileType;
    int version{0};
    std::string type;
    std::size_t size{0};
    std::size_t uvs{0};
    std::size_t faces{0};
    double width{0};
    double height{0};
    double aspect{0};
};

template <typename T>
void WriteBinary(std::ofstream& out, const T& value)
{
    out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}

template <typename T>
auto ReadBinary(std::ifstream& in) -> T
{
    T value{};
    in.read(reinterpret_cast<char*>(&value), sizeof(T));
    return value;
}

auto ReadHeader(std::ifstream& in) -> Header
{
    Header h;
    std::string buffer;
    while (std::getline(in, buffer)) {
        const auto line = el::trim(buffer);
        if (line == "<>") {
            break;
        }
        if (line.empty() or line.front() == '#') {
            continue;
        }
        const auto [k, sep, v] = el::partition(line, ":");
        if (sep.empty()) {
            continue;
        }
        const auto key = el::trim(k);
        const auto value = el::trim(v);

        if (key == "filetype") {
            h.fileType = value;
        } else if (key == "version") {
            h.version = el::to_numeric<int>(value);
        } else if (key == "type") {
            h.type = value;
        } else if (key == "size") {
            h.size = el::to_numeric<std::size_t>(value);
        } else if (key == "uvs") {
            h.uvs = el::to_numeric<std::size_t>(value);
        } else if (key == "faces") {
            h.faces = el::to_numeric<std::size_t>(value);
        } else if (key == "width") {
            h.width = el::to_numeric<double>(value);
        } else if (key == "height") {
            h.height = el::to_numeric<double>(value);
        } else if (key == "aspect") {
            h.aspect = el::to_numeric<double>(value);
        }
    }

    if (h.fileType != "uvmap") {
        throw IOException("File is not a UVMap");
    }
    if (h.width == 0 or h.height == 0) {
        throw IOException("UVMap cannot have dimensions == 0");
    }
    return h;
}

auto ReadVersion2(std::ifstream& in, const Header& h) -> UVMap
{
    if (h.type != "per-wedge") {
        throw IOException("UVMap type not supported: " + h.type);
    }

    UVMap map;
    map.ratio(h.width, h.height);
    map.ratio(h.aspect);

    map.reserve_uvs(h.uvs);
    for (std::size_t i = 0; i < h.uvs; ++i) {
        const auto u = ReadBinary<double>(in);
        const auto v = ReadBinary<double>(in);
        const auto chart = ReadBinary<std::uint64_t>(in);
        const auto idx = map.insert(u, v);
        map.at(idx).chart = chart;
    }

    map.reserve_faces(h.faces);
    for (std::size_t f = 0; f < h.faces; ++f) {
        const auto corners = ReadBinary<std::uint64_t>(in);
        for (std::size_t c = 0; c < corners; ++c) {
            if (ReadBinary<std::uint8_t>(in) != 0) {
                map.map(f, c, ReadBinary<std::uint64_t>(in));
            }
        }
    }
    return map;
}

auto ReadVersion1(std::ifstream& in, const Header& h, const Mesh& mesh) -> UVMap
{
    if (h.type != "per-vertex") {
        throw IOException("UVMap type not supported: " + h.type);
    }

    // Values are stored relative to the top-left, whatever the origin field
    UVMap map;
    map.ratio(h.width, h.height);

    std::unordered_map<std::size_t, std::size_t> vertexToUV;
    map.reserve_uvs(h.size);
    for (std::size_t i = 0; i < h.size; ++i) {
        const auto id = ReadBinary<std::size_t>(in);
        const auto u = ReadBinary<double>(in);
        const auto v = ReadBinary<double>(in);
        vertexToUV[id] = map.insert(u, v);
    }

    map.reserve_faces(mesh.num_faces());
    for (std::size_t f = 0; f < mesh.num_faces(); ++f) {
        const auto& face = mesh.face(f);
        for (std::size_t c = 0; c < face.size(); ++c) {
            if (auto it = vertexToUV.find(face[c]); it != vertexToUV.end()) {
                map.map(f, c, it->second);
            }
        }
    }
    return map;
}

auto Open(const fs::path& path) -> std::ifstream
{
    std::ifstream in{path.string(), std::ios::binary};
    if (!in.is_open()) {
        throw IOException("could not open file '" + path.string() + "'");
    }
    return in;
}

void CheckRead(const std::ifstream& in, const fs::path& path)
{
    if (in.fail()) {
        throw IOException("UVMap file is truncated: '" + path.string() + "'");
    }
}

void CheckVersion(const Header& h)
{
    if (h.version != 1 and h.version != VERSION) {
        throw IOException(
            "Version mismatch. UVMap file version is " +
            std::to_string(h.version) + ", processing version is " +
            std::to_string(VERSION) + ".");
    }
}
}  // namespace

void vio::WriteUVMap(const fs::path& path, const UVMap& uvMap)
{
    std::ofstream out{path.string(), std::ios::binary};
    if (!out.is_open()) {
        auto msg = "could not open file '" + path.string() + "'";
        throw IOException(msg);
    }

    const auto ratio = uvMap.ratio();
    // to_string writes the shortest text that reads back exactly
    out << "filetype: uvmap\n";
    out << "version: " << VERSION << "\n";
    out << "type: per-wedge\n";
    out << "uvs: " << uvMap.size() << "\n";
    out << "faces: " << uvMap.num_faces() << "\n";
    out << "width: " << el::to_string(ratio.width) << "\n";
    out << "height: " << el::to_string(ratio.height) << "\n";
    out << "aspect: " << el::to_string(ratio.aspect) << "\n";
    out << "<>\n";

    for (std::size_t i = 0; i < uvMap.size(); ++i) {
        const auto& uv = uvMap.at(i);
        WriteBinary(out, uv[0]);
        WriteBinary(out, uv[1]);
        WriteBinary(out, static_cast<std::uint64_t>(uv.chart));
    }

    for (std::size_t f = 0; f < uvMap.num_faces(); ++f) {
        const auto corners = uvMap.face_corner_count(f);
        WriteBinary(out, static_cast<std::uint64_t>(corners));
        for (std::size_t c = 0; c < corners; ++c) {
            const auto mapped = uvMap.has(f, c);
            WriteBinary(out, static_cast<std::uint8_t>(mapped ? 1 : 0));
            if (mapped) {
                WriteBinary(out, static_cast<std::uint64_t>(uvMap.get(f, c)));
            }
        }
    }

    out.flush();
    out.close();
    if (out.fail()) {
        auto msg = "failure writing file '" + path.string() + "'";
        throw IOException(msg);
    }
}

auto vio::ReadUVMap(const fs::path& path) -> UVMap
{
    auto in = Open(path);
    const auto h = ReadHeader(in);
    CheckVersion(h);
    if (h.version == 1) {
        throw IOException(
            "UVMap file '" + path.string() +
            "' is version 1, which needs the mesh's faces to read");
    }
    auto map = ReadVersion2(in, h);
    CheckRead(in, path);
    return map;
}

auto vio::UVMapFileVersion(const fs::path& path) -> int
{
    auto in = Open(path);
    return ReadHeader(in).version;
}

auto vio::ReadUVMap(const fs::path& path, const Mesh& mesh) -> UVMap
{
    auto in = Open(path);
    const auto h = ReadHeader(in);
    CheckVersion(h);
    auto map = h.version == 1 ? ReadVersion1(in, h, mesh) : ReadVersion2(in, h);
    CheckRead(in, path);
    return map;
}
