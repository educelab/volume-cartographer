#pragma once

/** @file */

#include <cstddef>

#include "vc/core/types/ITKMesh.hpp"

namespace volcart::meshing
{

/**
 * @brief Make a triangle mesh manifold by removing faces
 *
 * Removes degenerate faces, faces on edges used by more than two faces, and
 * faces that touch a bowtie vertex, then keeps the connected component with
 * the most faces. The remaining faces are wound consistently, in the direction
 * used by most of them, and unreferenced vertices are dropped.
 *
 * Vertices and faces keep their relative order, so a mesh with none of these
 * problems comes out unchanged. Vertex normals are kept unless faces had to be
 * flipped, in which case they're recalculated.
 *
 * @see FindNonManifold
 * @ingroup Meshing
 */
class ManifoldCleanup
{
public:
    /** @brief Set the input mesh. It is not modified. */
    void setInputMesh(const ITKMesh::Pointer& mesh);

    /** @brief Compute the cleaned mesh */
    auto compute() -> ITKMesh::Pointer;

    /** @brief Get the cleaned mesh */
    [[nodiscard]] auto getOutputMesh() const -> ITKMesh::Pointer;

    /** @brief Number of faces removed by the last call to compute() */
    [[nodiscard]] auto removedFaces() const -> std::size_t;

    /**
     * @brief Number of connected components dropped by the last call to
     * compute(). Their faces are included in removedFaces().
     */
    [[nodiscard]] auto removedComponents() const -> std::size_t;

    /**
     * @brief Number of faces in the connected components dropped by the last
     * call to compute(). They are included in removedFaces().
     */
    [[nodiscard]] auto removedComponentFaces() const -> std::size_t;

private:
    /** Input mesh */
    ITKMesh::Pointer input_;
    /** Output mesh */
    ITKMesh::Pointer output_;
    /** Number of removed faces */
    std::size_t removedFaces_{0};
    /** Number of removed components */
    std::size_t removedComponents_{0};
    /** Number of faces in removed components */
    std::size_t removedComponentFaces_{0};
};
}  // namespace volcart::meshing
