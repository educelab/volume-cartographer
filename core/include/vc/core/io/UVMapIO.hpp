#pragma once

#include "vc/core/filesystem.hpp"
#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/UVMap.hpp"

namespace volcart::io
{
/**
 * @brief Write a UVMap in the custom .uvm archival format (version 2)
 *
 * @throws volcart::IOException
 */
void WriteUVMap(const filesystem::path& path, const UVMap& uvMap);

/**
 * @brief Read a UVMap from the custom .uvm archival format
 *
 * Reads version 2 files only. Version 1 files hold one UV per vertex and no
 * faces, so they need the mesh: use the overload that takes one.
 *
 * @throws volcart::IOException, including for a version 1 file
 */
auto ReadUVMap(const filesystem::path& path) -> UVMap;

/**
 * @brief Read a UVMap from the custom .uvm archival format
 *
 * A version 1 file is converted using the mesh's faces: each vertex's UV gets
 * one pool entry, in file order, and every corner of the vertex uses it. A
 * version 2 file is read as is and the mesh is not used.
 *
 * @throws volcart::IOException
 */
auto ReadUVMap(const filesystem::path& path, const Mesh& mesh) -> UVMap;
}  // namespace volcart::io
