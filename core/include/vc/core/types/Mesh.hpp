#pragma once

/** @file Mesh.hpp @ingroup Types */

#include <educelab/core/types/Mesh.hpp>

namespace volcart
{

/**
 * @brief Triangle mesh with a normal at each vertex
 *
 * This is the canonical in-memory mesh type. A vertex's normal is unset until
 * something computes or reads one.
 *
 * @ingroup Types
 */
using Mesh =
    educelab::Mesh<double, 3, educelab::traits::WithNormal<double, 3>>;

}  // namespace volcart
