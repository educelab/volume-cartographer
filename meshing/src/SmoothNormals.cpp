/** @file SmoothNormals.cpp*/

#include "vc/meshing/SmoothNormals.hpp"

#include <cstddef>
#include <memory>

#include <vtkIdList.h>
#include <vtkPointLocator.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

namespace volcart::meshing
{

namespace
{
using Normal = educelab::Vec<double, 3>;

// Relative tolerance on the squared radius
constexpr double RADIUS_TOLERANCE{1e-9};

// A vertex without a normal contributes nothing to its neighbours' averages
auto NormalOf(const Mesh::Vertex& v) -> Normal
{
    return v.normal ? *v.normal : Normal{0., 0., 0.};
}
}  // namespace

auto SmoothNormals(const Mesh::Pointer& input, double radius) -> Mesh::Pointer
{
    auto output = std::make_shared<Mesh>(*input);

    const auto numVerts = static_cast<vtkIdType>(input->num_vertices());
    auto points = vtkSmartPointer<vtkPoints>::New();
    points->SetDataTypeToDouble();
    points->SetNumberOfPoints(numVerts);
    for (vtkIdType i = 0; i < numVerts; ++i) {
        const auto& v = input->vertex(static_cast<std::size_t>(i));
        points->SetPoint(i, v[0], v[1], v[2]);
    }
    auto data = vtkSmartPointer<vtkPolyData>::New();
    data->SetPoints(points);
    auto locator = vtkSmartPointer<vtkPointLocator>::New();
    locator->SetDataSet(data);
    locator->BuildLocator();

    // VTK can miss points on the radius, so search a little wider and keep
    // every point within it, allowing for rounding. The search finds the
    // vertex itself, so its own normal counts twice.
    const auto radius2 = radius * radius * (1. + RADIUS_TOLERANCE);
    const auto searchRadius = radius * (1. + 1e-6) + 1e-12;
    auto neighbors = vtkSmartPointer<vtkIdList>::New();
    for (vtkIdType i = 0; i < numVerts; ++i) {
        const auto& v = input->vertex(static_cast<std::size_t>(i));
        auto sum = NormalOf(v);
        double count{1};

        const double pt[3]{v[0], v[1], v[2]};
        locator->FindPointsWithinRadius(searchRadius, pt, neighbors);
        for (vtkIdType n = 0; n < neighbors->GetNumberOfIds(); ++n) {
            const auto id = static_cast<std::size_t>(neighbors->GetId(n));
            const auto& nb = input->vertex(id);
            const auto dx = nb[0] - v[0];
            const auto dy = nb[1] - v[1];
            const auto dz = nb[2] - v[2];
            if (dx * dx + dy * dy + dz * dz > radius2) {
                continue;
            }
            sum += NormalOf(nb);
            ++count;
        }
        output->vertex(static_cast<std::size_t>(i)).normal = sum / count;
    }

    return output;
}
}  // namespace volcart::meshing
