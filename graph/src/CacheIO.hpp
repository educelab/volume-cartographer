#pragma once

#include "vc/core/filesystem.hpp"
#include "vc/core/io/UVMapIO.hpp"
#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/UVMap.hpp"
#include "vc/core/util/Logging.hpp"

namespace volcart::graph::detail
{
/**
 * Read a node's cached UV map. A version 1 file needs the mesh's faces, so
 * without a mesh it's treated as missing and the node recomputes it.
 */
inline auto ReadCachedUVMap(
    const filesystem::path& path, const Mesh::Pointer& mesh = nullptr)
    -> UVMap::Pointer
{
    if (mesh) {
        return UVMap::New(io::ReadUVMap(path, *mesh));
    }
    if (io::UVMapFileVersion(path) == 1) {
        Logger()->info(
            "Ignoring version 1 UV map cache, which will be recomputed: {}",
            path.string());
        return nullptr;
    }
    return UVMap::New(io::ReadUVMap(path));
}

}  // namespace volcart::graph::detail
