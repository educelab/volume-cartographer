#include "vc/core/io/MeshIO.hpp"

#include <cstdint>
#include <exception>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <vector>

#include <educelab/core/io/MeshIO.hpp>

#include "vc/core/io/FileFilters.hpp"
#include "vc/core/io/ImageIO.hpp"
#include "vc/core/types/Exceptions.hpp"
#include "vc/core/util/Logging.hpp"

using namespace volcart;
namespace fs = volcart::filesystem;

namespace
{
// Mesh with vertex colours, for writing a textured PLY
struct ColorTraits : educelab::traits::WithNormal<double, 3>,
                     educelab::traits::WithColor {};
using ColorMesh = educelab::Mesh<double, 3, ColorTraits>;

// Swap top-left and bottom-left UVs. The transform is its own inverse.
auto FlipV(const UVMap& in) -> UVMap
{
    auto out = in;
    for (std::size_t i = 0; i < out.size(); ++i) {
        out.at(i)[1] = 1. - out.at(i)[1];
    }
    return out;
}

void CheckExtension(const fs::path& path)
{
    if (not IsFileType(path, {"obj", "ply"})) {
        throw std::invalid_argument(
            "Mesh file not of supported type: " + path.string());
    }
}

// Grey vertex colours sampled from a texture at each vertex's first UV
auto ColorFromTexture(const Mesh& mesh, const UVMap& uv, const cv::Mat& texture)
    -> ColorMesh
{
    std::vector<std::optional<std::size_t>> vertexUV(mesh.num_vertices());
    for (std::size_t f = 0; f < mesh.num_faces(); ++f) {
        const auto& face = mesh.face(f);
        for (std::size_t c = 0; c < face.size(); ++c) {
            if (not vertexUV[face[c]] and uv.has(f, c)) {
                vertexUV[face[c]] = uv.get(f, c);
            }
        }
    }

    ColorMesh out;
    for (std::size_t i = 0; i < mesh.num_vertices(); ++i) {
        const auto& v = mesh.vertex(i);
        ColorMesh::Vertex colored{v[0], v[1], v[2]};
        colored.normal = v.normal;

        // Vertices without a UV are black
        double intensity{0};
        if (const auto& idx = vertexUV[i]; idx) {
            const auto& c = uv.at(*idx);
            const auto x = cvRound(c[0] * (texture.cols - 1));
            const auto y = cvRound(c[1] * (texture.rows - 1));
            intensity =
                cvRound(texture.at<std::uint16_t>(y, x) * 255.0 / 65535.0);
        }
        colored.color = educelab::Color(static_cast<std::uint8_t>(intensity));
        std::ignore = out.insert_vertex(colored);
    }
    for (std::size_t f = 0; f < mesh.num_faces(); ++f) {
        std::ignore = out.insert_face(mesh.face(f));
    }
    return out;
}

void WriteOBJ(
    const fs::path& path,
    const Mesh& mesh,
    const UVMap::Pointer& uv,
    const cv::Mat& texture,
    const MeshWriterOpts& opts)
{
    if (not uv or uv->empty()) {
        educelab::write_mesh(path, mesh);
        return;
    }

    const auto flipped = FlipV(*uv);
    if (texture.empty()) {
        educelab::write_mesh(path, mesh, flipped);
        return;
    }

    auto texturePath = path;
    texturePath.replace_extension(opts.imgFmt);
    educelab::write_mesh(path, mesh, flipped, texturePath.filename());
    Logger()->debug("Writing texture image: {}", texturePath.string());
    WriteImage(texturePath, texture);
}

void WritePLY(
    const fs::path& path,
    const Mesh& mesh,
    const UVMap::Pointer& uv,
    const cv::Mat& texture)
{
    if (not uv or uv->empty()) {
        educelab::write_mesh(path, mesh);
    } else if (texture.empty()) {
        educelab::write_mesh(path, mesh, FlipV(*uv));
    } else {
        educelab::write_mesh(path, ColorFromTexture(mesh, *uv, texture));
    }
}
}  // namespace

auto volcart::ReadMesh(const fs::path& path) -> MeshReaderResult
{
    CheckExtension(path);
    Logger()->debug("Reading mesh: {}", path.string());

    MeshReaderResult result;
    result.mesh = Mesh::New();
    UVMap uv;
    std::vector<fs::path> texturePaths;
    try {
        educelab::read_mesh(path, *result.mesh, uv, texturePaths);
    } catch (const std::exception& e) {
        throw IOException(e.what());
    }

    if (not uv.empty()) {
        result.uv = UVMap::New(FlipV(uv));
    }

    for (const auto& rel : texturePaths) {
        if (rel.empty()) {
            continue;
        }
        const auto texturePath = path.parent_path() / rel;
        if (fs::exists(texturePath)) {
            result.texture = ReadImage(texturePath);
        } else {
            Logger()->warn(
                "Texture image file not found: {}", texturePath.string());
        }
        break;
    }

    if (result.uv and not result.texture.empty()) {
        result.uv->ratio(result.texture.cols, result.texture.rows);
    }
    return result;
}

void volcart::WriteMesh(
    const fs::path& path,
    const Mesh::Pointer& mesh,
    const UVMap::Pointer& uv,
    const cv::Mat& texture,
    const MeshWriterOpts& opts)
{
    CheckExtension(path);
    if (not mesh or mesh->num_vertices() == 0) {
        throw IOException("Mesh is empty or null");
    }
    Logger()->debug("Writing mesh: {}", path.string());

    try {
        if (IsFileType(path, {"obj"})) {
            WriteOBJ(path, *mesh, uv, texture, opts);
        } else {
            WritePLY(path, *mesh, uv, texture);
        }
    } catch (const IOException&) {
        throw;
    } catch (const std::exception& e) {
        throw IOException(e.what());
    }
}
