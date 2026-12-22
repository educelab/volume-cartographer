#include "vc/core/io/MeshIO.hpp"

#include <algorithm>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <tuple>
#include <vector>

#include <educelab/core/io/MeshIO.hpp>

#include "vc/core/io/FileFilters.hpp"
#include "vc/core/io/ImageIO.hpp"
#include "vc/core/types/Exceptions.hpp"
#include "vc/core/util/ImageConversion.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/core/util/Logging.hpp"

using namespace volcart;
namespace fs = volcart::filesystem;

namespace
{
// Mesh with vertex colours, for writing a textured PLY
struct ColorTraits : educelab::traits::WithNormal<double, 3>,
                     educelab::traits::WithColor {};
using ColorMesh = educelab::Mesh<double, 3, ColorTraits>;

void CheckExtension(const fs::path& path)
{
    if (not IsFileType(path, {"obj", "ply"})) {
        throw std::invalid_argument(
            "Mesh file not of supported type: " + path.string());
    }
}

// Grey vertex colours, sampled from a texture at each vertex's first UV.
// Vertices without a UV are left uncoloured, which PLY writes as black.
auto ColorFromTexture(const Mesh& mesh, const UVMap& uv, const cv::Mat& texture)
    -> ColorMesh
{
    const cv::Mat gray =
        QuantizeImage(ColorConvertImage(texture, 1), CV_8U, false);

    ColorMesh out;
    for (const auto i : range(mesh.num_vertices())) {
        const auto& v = mesh.vertex(i);
        ColorMesh::Vertex colored{v[0], v[1], v[2]};
        colored.normal = v.normal;
        std::ignore = out.insert_vertex(colored);
    }
    for (const auto f : range(mesh.num_faces())) {
        const auto& face = mesh.face(f);
        std::ignore = out.insert_face(face);
        for (const auto c : range(face.size())) {
            auto& color = out.vertex(face[c]).color;
            if (color.has_value() or not uv.has(f, c)) {
                continue;
            }
            const auto& pt = uv.get_coordinate(f, c);
            const auto x = cvRound(pt[0] * (gray.cols - 1));
            const auto y = cvRound(pt[1] * (gray.rows - 1));
            color = gray.at<std::uint8_t>(
                std::clamp(y, 0, gray.rows - 1),
                std::clamp(x, 0, gray.cols - 1));
        }
    }
    return out;
}
}  // namespace

auto volcart::ReadMesh(const fs::path& path) -> MeshReaderResult
{
    CheckExtension(path);
    Logger()->debug("Reading mesh: {}", path.string());

    MeshReaderResult result;
    result.mesh = Mesh::New();
    auto uv = UVMap::New();
    std::vector<fs::path> texturePaths;
    try {
        educelab::read_mesh(path, *result.mesh, *uv, texturePaths);
    } catch (const std::exception& e) {
        throw IOException(e.what());
    }

    if (result.mesh->num_vertices() == 0) {
        throw IOException("Mesh has no vertices: " + path.string());
    }
    for (const auto f : range(result.mesh->num_faces())) {
        if (result.mesh->face(f).size() != 3) {
            throw IOException("Mesh is not triangular: " + path.string());
        }
    }

    // Files store UVs relative to the bottom-left
    if (not uv->empty()) {
        UVMap::Flip(*uv, UVMap::FlipAxis::Vertical);
        result.uv = uv;
    }

    const auto rel = std::find_if(
        texturePaths.begin(), texturePaths.end(),
        [](const auto& p) { return not p.empty(); });
    if (rel != texturePaths.end()) {
        const auto texturePath = path.parent_path() / *rel;
        if (fs::exists(texturePath)) {
            result.texture = ReadImage(texturePath);
        } else {
            Logger()->warn(
                "Texture image file not found: {}", texturePath.string());
        }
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

    const auto hasUVs = uv and not uv->empty();
    if (not hasUVs and not texture.empty()) {
        Logger()->warn("Mesh has no UV map. Texture will not be written.");
    }

    try {
        if (not hasUVs) {
            educelab::write_mesh(path, *mesh);
            return;
        }
        if (not texture.empty() and IsFileType(path, {"ply"})) {
            educelab::write_mesh(path, ColorFromTexture(*mesh, *uv, texture));
            return;
        }

        // Files store UVs relative to the bottom-left
        auto flipped = *uv;
        UVMap::Flip(flipped, UVMap::FlipAxis::Vertical);
        if (texture.empty()) {
            educelab::write_mesh(path, *mesh, flipped);
            return;
        }

        auto texturePath = path;
        texturePath.replace_extension(opts.imgFmt);
        educelab::write_mesh(path, *mesh, flipped, texturePath.filename());
        Logger()->debug("Writing texture image: {}", texturePath.string());
        WriteImage(texturePath, texture);
    } catch (const std::exception& e) {
        throw IOException(e.what());
    }
}
