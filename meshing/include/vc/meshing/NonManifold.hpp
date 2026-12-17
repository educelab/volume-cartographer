#pragma once

/** @file */

#include <array>
#include <cstddef>
#include <vector>

#include "vc/core/types/ITKMesh.hpp"

namespace volcart::meshing
{

/** @brief The parts of a triangle mesh that keep it from being manifold */
struct NonManifoldReport {
    /** IDs of faces that repeat a vertex or use one that doesn't exist */
    std::vector<std::size_t> degenerateFaces;
    /** Edges used by more than two faces, as {low, high} vertex IDs */
    std::vector<std::array<std::size_t, 2>> edges;
    /**
     * IDs of bowtie vertices: those whose faces form two or more fans that
     * don't share an edge
     */
    std::vector<std::size_t> vertices;

    /** @brief Whether nothing was found */
    [[nodiscard]] auto isManifold() const -> bool;
};

/**
 * @brief Find degenerate faces, overused edges, and bowtie vertices
 *
 * Degenerate faces are only reported as such, and are otherwise ignored. Only
 * connectivity is checked. Winding order, the number of connected components,
 * and unreferenced vertices have no effect on the result.
 *
 * @ingroup Meshing
 */
auto FindNonManifold(const ITKMesh::Pointer& mesh) -> NonManifoldReport;

}  // namespace volcart::meshing
