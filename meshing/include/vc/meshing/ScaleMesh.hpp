#pragma once

/** @file */

#include "vc/core/types/Mesh.hpp"

namespace volcart::meshing
{
/**
 * @author Seth Parker
 * @date 10/22/15
 *
 * @brief Scale a Mesh by a linear scale factor
 *
 * Returns a copy of the mesh with every vertex scaled uniformly about the
 * origin. The scale is linear, not an area scale.
 *
 * @ingroup Meshing
 */
auto ScaleMesh(const Mesh::Pointer& input, double scaleFactor) -> Mesh::Pointer;
}  // namespace volcart::meshing
