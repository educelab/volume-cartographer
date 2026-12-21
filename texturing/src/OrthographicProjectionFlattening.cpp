#include "vc/texturing/OrthographicProjectionFlattening.hpp"

#include <array>
#include <memory>

#include <vtkOBBTree.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include "vc/meshing/MeshToVTK.hpp"

using namespace volcart;
using namespace texturing;
namespace vcm = volcart::meshing;

auto OrthographicProjectionFlattening::New()
    -> OrthographicProjectionFlattening::Pointer
{
    return std::make_shared<OrthographicProjectionFlattening>();
}

auto OrthographicProjectionFlattening::compute() -> Mesh::Pointer
{
    // Setup output
    output_ = std::make_shared<Mesh>(*mesh_);

    // convert input mesh to vtkMesh
    const auto vtkMesh = vcm::MeshToVTK(mesh_);
    cv::Vec3d origin, xAxis, yAxis, zAxis;

    // Computes the OBB and returns the 3 axes
    std::array<double, 3> size;
    auto obbTree = vtkSmartPointer<vtkOBBTree>::New();
    obbTree->ComputeOBB(
        vtkMesh, origin.val, xAxis.val, yAxis.val, zAxis.val, size.data());

    // Calculate UV positions
    // Largest two BB axes are the projection plane
    auto uLen = cv::norm(xAxis);
    auto vLen = cv::norm(yAxis);
    auto uVec = xAxis / uLen;
    auto vVec = yAxis / vLen;
    for (std::size_t i = 0; i < mesh_->num_vertices(); ++i) {
        // Get the original point
        const auto& oldPt = mesh_->vertex(i);
        const cv::Vec3d pt(oldPt[0], oldPt[1], oldPt[2]);

        // Project point onto bb plane and calculate relative position
        auto& newPt = output_->vertex(i);
        newPt[0] = (pt - origin).dot(uVec);
        newPt[1] = 0;
        newPt[2] = (pt - origin).dot(vVec);
    }

    return output_;
}
