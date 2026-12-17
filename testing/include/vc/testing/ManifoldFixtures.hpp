#pragma once

/** @file */

#include "vc/core/types/ITKMesh.hpp"

namespace volcart::testing
{

/**
 * @name Manifold test meshes
 *
 * Small meshes for testing code that is sensitive to mesh connectivity. All
 * are built from the mesh returned by CleanDisk().
 */
/**@{*/

/**
 * @brief Flat, manifold grid of 5x5 vertices and 32 faces in the XY plane
 *
 * All faces wind counter-clockwise around +Z. Vertices are in row-major order,
 * so vertex 2 is in the middle of an edge and vertex 12 is in the center.
 */
auto CleanDisk() -> ITKMesh::Pointer;

/**
 * @brief Disk with a one-face hole that touches the boundary at vertex 2
 *
 * Vertex 2 is a bowtie: it joins two otherwise unconnected fans of one face
 * each. This is the defect that ACVD makes at small boundary features.
 */
auto BowtieDisk() -> ITKMesh::Pointer;

/** @brief Disk with an extra face (id 32) standing on the edge {12, 13} */
auto OverusedEdgeDisk() -> ITKMesh::Pointer;

/** @brief Disk with an extra face (id 32) which repeats vertex 12 */
auto DegenerateFaceDisk() -> ITKMesh::Pointer;

/**
 * @brief Disk with a separate, two-face square
 *
 * The square has the lowest vertex and face IDs.
 */
auto TwoComponents() -> ITKMesh::Pointer;
/**@}*/

}  // namespace volcart::testing
