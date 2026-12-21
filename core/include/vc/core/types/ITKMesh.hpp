#pragma once

/** @file ITKMesh.hpp @ingroup Types */

#include <itkMesh.h>
#include <itkPointsLocator.h>
#include <itkTriangleCell.h>

#include "vc/core/types/Mesh.hpp"

namespace volcart
{

/** @name ITK Mesh */
/**@{*/
/** ITK Vertex/Pixel base properties */
using ITKPixel = itk::Vector<double, 3>;

/** ITK Mesh base properties */
using ITKMeshTraits =
    itk::DefaultStaticMeshTraits<ITKPixel, 3, 3, double, double, ITKPixel>;

/** ITK Mesh */
using ITKMesh = itk::Mesh<ITKPixel, 3, ITKMeshTraits>;

/** ITK Mesh Vertex */
using ITKPoint = ITKMesh::PointType;

/** ITK Mesh Generic Face */
using ITKCell = ITKMesh::CellType;

/** ITK Mesh Triangular Face */
using ITKTriangle = itk::TriangleCell<ITKCell>;

/** ITK Mesh Point Container */
using ITKPointsContainer = ITKMesh::PointsContainer;

/** ITK Mesh Point Locator */
using ITKPointsLocator = itk::PointsLocator<ITKPointsContainer>;

/** ITK Mesh Point Iterator */
using ITKPointIterator = ITKPointsContainer::ConstIterator;

/** ITK Mesh Cell Iterator */
using ITKCellIterator = ITKMesh::CellsContainer::Iterator;

/** ITK Mesh Vertex ID In Cell Iterator */
using ITKPointInCellIterator = ITKCell::PointIdIterator;
/**@}*/

/**
 * @brief Create exact copy of ITKMesh.
 *
 * Copy vertex and face information from the input mesh into the output mesh.
 * The resulting mesh is a unique (i.e. memory independent) copy of the
 * original.
 *
 * @warning Output parameter should point to an empty ITKMesh. This function
 * does not initialize a new ITKMesh::Pointer.
 *
 * @param copyVertices If `true,` copy vertices into the target mesh. Default:
 * `true`
 * @param copyFaces If `true,` copy faces into the target mesh. Default: `true`
 *
 * @ingroup Meshing
 */
void DeepCopy(
    const ITKMesh::Pointer& input,
    const ITKMesh::Pointer& output,
    bool copyVertices = true,
    bool copyFaces = true);

/**
 * @brief Create exact copy of ITKMesh.
 *
 * Copy vertex and face information from the input mesh into the output mesh.
 * The resulting mesh is a unique (i.e. memory independent) copy of the
 * original.
 */
auto DeepCopy(
    const ITKMesh::Pointer& input,
    bool copyVertices = true,
    bool copyFaces = true) -> ITKMesh::Pointer;

/**
 * @brief Convert an ITKMesh to a Mesh
 *
 * Temporary bridge while modules move from ITKMesh to Mesh. A vertex gets a
 * normal only if the ITKMesh has point data for it.
 */
auto ITKMeshToMesh(const ITKMesh::Pointer& input) -> Mesh::Pointer;

/**
 * @brief Convert a Mesh to an ITKMesh
 *
 * Temporary bridge while modules move from ITKMesh to Mesh. Vertices without
 * a normal get no point data.
 *
 * @throws std::invalid_argument if a face is not a triangle
 */
auto MeshToITKMesh(const Mesh::Pointer& input) -> ITKMesh::Pointer;
}  // namespace volcart
