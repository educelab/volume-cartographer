#pragma once

/** @file */

#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/UVMap.hpp"

namespace volcart::meshing
{

/**
 * @brief Convert a UVMap to a mesh
 *
 * Combines the UV coordinates from a UVMap and the faces of a Mesh to produce
 * a flat mesh in the XZ plane. Each UV becomes a vertex, so seams split the
 * output.
 */
class UVMapToMesh
{
public:
    /** @brief Set the input mesh */
    void setMesh(const Mesh::Pointer& m);
    /** @brief Set the input UV Map */
    void setUVMap(UVMap::Pointer u);

    /**
     * @brief If true, scale the output mesh to the width/height stored in the
     * UVMap. Default: false
     */
    void setScaleToUVDimensions(bool b);

    /** @brief Compute the UV mesh */
    auto compute() -> Mesh::Pointer;

    /** @brief Get the computed UV mesh */
    [[nodiscard]] auto getUVMesh() const -> Mesh::Pointer;

private:
    /** Input mesh */
    Mesh::Pointer inputMesh_;
    /** UV map */
    UVMap::Pointer uvMap_;
    /** Do mesh scaling */
    bool scaleMesh_{false};
    /** Output mesh */
    Mesh::Pointer outputMesh_;
};

}  // namespace volcart::meshing