#include "vc/meshing/NonManifold.hpp"

using namespace volcart;
using namespace volcart::meshing;

auto NonManifoldReport::isManifold() const -> bool
{
    return degenerateFaces.empty() and edges.empty() and vertices.empty();
}

auto meshing::FindNonManifold(const ITKMesh::Pointer& /*mesh*/)
    -> NonManifoldReport
{
    return {};
}
