#pragma once

/** @file Shared by the manifold check and cleanup. Not installed. */

#include <array>
#include <cstddef>
#include <vector>

#include "vc/core/types/ITKMesh.hpp"
#include "vc/meshing/NonManifold.hpp"

namespace volcart::meshing::detail
{
/** Vertex IDs of a triangle */
using Face = std::array<std::size_t, 3>;

/**
 * One face's use of an edge. Corner c is vertex (c % 3) of face (c / 3), and
 * corners are in the same order as the vertices in edge.
 */
struct EdgeUse {
    /** {low, high} vertex IDs */
    std::array<std::size_t, 2> edge;
    /** Face corners at each end of the edge */
    std::array<std::size_t, 2> corners;
};

/** Get all faces, in order of cell ID */
auto GetFaces(const ITKMesh::Pointer& mesh) -> std::vector<Face>;

/** Whether a face repeats a vertex or uses one that doesn't exist */
auto IsDegenerate(const Face& f, std::size_t numVertices) -> bool;

/** Get all edge uses, sorted so that uses of the same edge are adjacent */
auto SortedEdgeUses(const std::vector<Face>& faces) -> std::vector<EdgeUse>;

/** Find the representative of a disjoint set, shortening the path to it */
auto FindRoot(std::vector<std::size_t>& parents, std::size_t i) -> std::size_t;

/** Find overused edges and bowtie vertices. Faces can't be degenerate. */
auto FindNonManifold(const std::vector<Face>& faces) -> NonManifoldReport;

}  // namespace volcart::meshing::detail
