#pragma once

/** @file */

#include <vector>

#include <educelab/core/types/Vec.hpp>

#include "vc/core/types/Mesh.hpp"

namespace volcart::meshing
{
/**
 * @class CalculateNormals
 * @author Hannah Hatch
 * @date 7/26/16
 *
 * @brief Calculate vertex normals for a Mesh
 *
 * Given a mesh, generates a copy of that mesh with embedded vertex
 * normals. A vertex with no area around it gets a zero normal.
 *
 * @ingroup Meshing
 */
class CalculateNormals
{
public:
    //** @name Constructors */
    //@{
    CalculateNormals() = default;

    /**
     * @param mesh Input Mesh whose normals you want computed
     */
    explicit CalculateNormals(const Mesh::Pointer& mesh);
    //@}

    //** @name Input/Output */
    //@{
    /**
     * @brief Set the input mesh.
     * @param mesh The mesh for which normals will be calculated
     */
    void setMesh(const Mesh::Pointer& mesh);

    /**
     * @brief Get the output mesh with computed normals
     */
    Mesh::Pointer getMesh() const { return output_; }
    //@}

    /**
     * @brief Compute vertex normals for the mesh.
     */
    Mesh::Pointer compute();

private:
    /**
     * @brief Compute normals for each vertex.
     *
     * For each face, computes the normal to that face and adds the resulting
     * vector to a sum vector for each vertex in that face.
     */
    void compute_normals_();

    /**
     * @brief Assign the summed normals to the output mesh.
     *
     * Takes the summed normals for each vertex and assigns them to the
     * corresponding vertex in the output mesh.
     */
    void assign_to_mesh_();

    /** Mesh for which normals will be calculated. */
    Mesh::Pointer input_;

    /** Mesh with calculated normals. */
    Mesh::Pointer output_;

    /** Storage for summed normals, organized by vertex ID */
    std::vector<educelab::Vec<double, 3>> vertexNormals_;
};
}  // namespace volcart::meshing
