#pragma once

/** @file */

#include "vc/core/types/Mesh.hpp"

namespace volcart::meshing
{
/**
 * @author Abigail Coleman
 * @date June 2015
 *
 * @brief Smooth vertex normals within a specified radius.
 *
 * Each vertex's normal becomes the average of its own normal and the normals
 * of every vertex within the radius, itself included. Returns a copy of the
 * mesh with the smoothed normals.
 *
 * @ingroup Meshing
 *
 * @param radius Size of the spherical neighborhood
 */
auto SmoothNormals(const Mesh::Pointer& input, double radius) -> Mesh::Pointer;
}  // namespace volcart::meshing
