#include "vc/meshing/ManifoldCleanup.hpp"

using namespace volcart;
using namespace volcart::meshing;

void ManifoldCleanup::setInputMesh(const ITKMesh::Pointer& mesh)
{
    input_ = mesh;
}

auto ManifoldCleanup::compute() -> ITKMesh::Pointer
{
    output_ = DeepCopy(input_);
    return output_;
}

auto ManifoldCleanup::getOutputMesh() const -> ITKMesh::Pointer
{
    return output_;
}

auto ManifoldCleanup::removedFaces() const -> std::size_t
{
    return removedFaces_;
}

auto ManifoldCleanup::removedComponents() const -> std::size_t
{
    return removedComponents_;
}
