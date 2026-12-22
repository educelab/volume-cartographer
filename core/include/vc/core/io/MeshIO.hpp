#pragma once

#include <string>

#include <opencv2/core.hpp>

#include "vc/core/filesystem.hpp"
#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/UVMap.hpp"

namespace volcart
{

/** @brief Result for ReadMesh */
struct MeshReaderResult {
    /** Mesh */
    Mesh::Pointer mesh;
    /** UV map, if loaded a textured mesh. nullptr if not textured */
    UVMap::Pointer uv;
    /** Texture image, if loaded a textured mesh. Empty if not textured */
    cv::Mat texture;
};

/**
 * @brief Read an OBJ or PLY mesh
 *
 * UVs are returned relative to the top-left of texture space. For an OBJ, the
 * first texture image named in its MTL is also read.
 *
 * @throws std::invalid_argument if the extension isn't .obj or .ply
 * @throws volcart::IOException if the file can't be read, has no vertices or
 * has a face that isn't a triangle
 */
auto ReadMesh(const filesystem::path& path) -> MeshReaderResult;

/** @brief General options for WriteMesh */
struct MeshWriterOpts {
    /** Extension, and so format, of the texture image */
    std::string imgFmt{"tif"};
};

/**
 * @brief Write a mesh to a file
 *
 * For an OBJ with a UV map and texture, the texture image and an MTL that
 * refers to it are written beside the OBJ. For a PLY with a UV map and
 * texture, each vertex is coloured from the texture at its UV, and the UVs are
 * not written.
 *
 * @param path Output file path
 * @param mesh Mesh to write
 * @param uv UVMap for the provided mesh. Required to write a textured mesh.
 * @param texture Texture image mapped by the provided UV Map. Required to
 * write a textured mesh.
 * @param opts Writer options
 *
 * @throws std::invalid_argument if the extension isn't .obj or .ply
 * @throws volcart::IOException if the file can't be written
 */
void WriteMesh(
    const filesystem::path& path,
    const Mesh::Pointer& mesh,
    const UVMap::Pointer& uv = nullptr,
    const cv::Mat& texture = cv::Mat(),
    const MeshWriterOpts& opts = {});

}  // namespace volcart
