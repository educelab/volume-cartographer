#pragma once

/** @file */

#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include "vc/core/types/Mesh.hpp"

namespace volcart::meshing
{
/**
 * @brief Convert a Mesh to VTK PolyData
 *
 * Copies vertices, faces and vertex normals. Vertex positions are stored as
 * float, VTK's default. The output has normals only if every vertex has one.
 *
 * @ingroup Meshing
 */
auto MeshToVTK(const Mesh::Pointer& input) -> vtkSmartPointer<vtkPolyData>;

/**
 * @brief Convert VTK PolyData to a Mesh
 *
 * Copies vertices, vertex normals and triangles. Cells that aren't triangles
 * are skipped.
 *
 * @ingroup Meshing
 */
auto VTKToMesh(const vtkSmartPointer<vtkPolyData>& input) -> Mesh::Pointer;
}  // namespace volcart::meshing
