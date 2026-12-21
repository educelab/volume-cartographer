#include "vc/meshing/ManifoldCleanup.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iterator>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

#include "FaceConnectivity.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/meshing/CalculateNormals.hpp"

using namespace volcart;
using namespace volcart::meshing;
using detail::EdgeUse;
using detail::Face;

namespace
{
// Dropping pieces with more of the mesh than this is logged as a warning
constexpr double LARGE_DROP_FRACTION{0.01};

/** Number of components and faces removed by KeepLargestComponent */
struct Removed {
    std::size_t components{0};
    std::size_t faces{0};
};

/** Remove the faces for which the predicate is true */
template <typename Predicate>
void RemoveFaces(std::vector<Face>& faces, Predicate predicate)
{
    faces.erase(
        std::remove_if(faces.begin(), faces.end(), predicate), faces.end());
}

/** Remove faces on overused edges and around bowties until none are left */
void RemoveNonManifoldFaces(std::vector<Face>& faces)
{
    // Each pass removes at least one face, so this always ends
    for (auto report = detail::FindNonManifold(faces); not report.isManifold();
         report = detail::FindNonManifold(faces)) {
        Logger()->debug(
            "Manifold cleanup: {} overused edges, {} bowtie vertices",
            report.edges.size(), report.vertices.size());
        const auto& [_, edges, vertices] = report;
        RemoveFaces(faces, [&edges = edges, &vertices = vertices](Face f) {
            std::sort(f.begin(), f.end());
            using Edge = std::array<std::size_t, 2>;
            const std::array<Edge, 3> faceEdges{
                Edge{f[0], f[1]}, Edge{f[1], f[2]}, Edge{f[0], f[2]}};
            return std::any_of(
                       f.begin(), f.end(),
                       [&](auto v) {
                           return std::binary_search(
                               vertices.begin(), vertices.end(), v);
                       }) or
                   std::any_of(
                       faceEdges.begin(), faceEdges.end(), [&](const auto& e) {
                           return std::binary_search(
                               edges.begin(), edges.end(), e);
                       });
        });
    }
}

/** Remove all but the component with the most faces */
auto KeepLargestComponent(std::vector<Face>& faces, std::size_t numVertices)
    -> Removed
{
    std::vector<std::size_t> parents(numVertices);
    std::iota(parents.begin(), parents.end(), 0);
    for (const auto& f : faces) {
        for (const auto v : {f[1], f[2]}) {
            parents[detail::FindRoot(parents, v)] =
                detail::FindRoot(parents, f[0]);
        }
    }

    std::vector<std::size_t> sizes(numVertices, 0);
    for (const auto& f : faces) {
        ++sizes[detail::FindRoot(parents, f[0])];
    }
    const auto components =
        sizes.size() - std::count(sizes.begin(), sizes.end(), 0);
    if (components < 2) {
        return {};
    }
    const std::size_t largest = std::distance(
        sizes.begin(), std::max_element(sizes.begin(), sizes.end()));
    const auto before = faces.size();
    RemoveFaces(faces, [&](const Face& f) {
        return detail::FindRoot(parents, f[0]) != largest;
    });
    return {static_cast<std::size_t>(components - 1), before - faces.size()};
}

/** Whether a face winds from the low vertex of an edge to the high one */
auto WindsForward(const EdgeUse& use) -> bool
{
    return use.corners[1] % 3 == (use.corners[0] + 1) % 3;
}

/**
 * Wind all faces of a manifold component the same way, flipping as few as
 * possible. Returns whether any were flipped.
 */
auto OrientFaces(std::vector<Face>& faces) -> bool
{
    if (faces.empty()) {
        return false;
    }

    // Each face has up to three neighbors
    constexpr auto NONE = std::numeric_limits<std::size_t>::max();
    struct Neighbor {
        std::size_t face{NONE};
        bool opposed{false};
    };
    std::vector<std::array<Neighbor, 3>> neighbors(faces.size());
    const auto uses = detail::SortedEdgeUses(faces);
    for (std::size_t i = 1; i < uses.size(); ++i) {
        const auto& a = uses[i - 1];
        const auto& b = uses[i];
        if (a.edge != b.edge) {
            continue;
        }
        // Faces that wind the same way traverse their shared edge in opposite
        // directions
        const auto opposed = WindsForward(a) == WindsForward(b);
        const auto link = [&](const EdgeUse& from, const EdgeUse& to) {
            const auto start = from.corners[WindsForward(from) ? 0 : 1];
            neighbors[start / 3][start % 3] = {to.corners[0] / 3, opposed};
        };
        link(a, b);
        link(b, a);
    }

    // Walk the faces, recording which are wound against the first one
    enum class State : std::uint8_t { Unseen, Keep, Flip };
    std::vector<State> states(faces.size(), State::Unseen);
    std::vector<std::size_t> queue{0};
    queue.reserve(faces.size());
    states[0] = State::Keep;
    auto orientable = true;
    for (std::size_t q = 0; q < queue.size(); ++q) {
        const auto f = queue[q];
        for (const auto& n : neighbors[f]) {
            if (n.face == NONE) {
                continue;
            }
            const auto flip = (states[f] == State::Flip) != n.opposed;
            const auto expected = flip ? State::Flip : State::Keep;
            if (states[n.face] == State::Unseen) {
                states[n.face] = expected;
                queue.push_back(n.face);
            } else if (states[n.face] != expected) {
                orientable = false;
            }
        }
    }
    if (not orientable) {
        Logger()->warn(
            "Manifold cleanup: mesh is one-sided, so its faces can't be wound "
            "consistently");
    }

    // The first face might be the one that's wrong
    const std::size_t numFlip =
        std::count(states.begin(), states.end(), State::Flip);
    const auto target =
        numFlip > faces.size() - numFlip ? State::Keep : State::Flip;
    bool flipped{false};
    for (std::size_t f = 0; f < faces.size(); ++f) {
        if (states[f] == target) {
            std::swap(faces[f][1], faces[f][2]);
            flipped = true;
        }
    }
    return flipped;
}

/** Build a mesh from the faces and the vertices that they use */
auto BuildMesh(const ITKMesh::Pointer& input, const std::vector<Face>& faces)
    -> ITKMesh::Pointer
{
    constexpr auto UNUSED = std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> newIds(input->GetNumberOfPoints(), UNUSED);
    for (const auto& f : faces) {
        for (const auto v : f) {
            newIds[v] = 0;
        }
    }

    auto output = ITKMesh::New();
    std::size_t next{0};
    for (std::size_t v = 0; v < newIds.size(); ++v) {
        if (newIds[v] == UNUSED) {
            continue;
        }
        newIds[v] = next++;
        output->SetPoint(newIds[v], input->GetPoint(v));
        ITKPixel normal;
        if (input->GetPointData(v, &normal)) {
            output->SetPointData(newIds[v], normal);
        }
    }
    for (std::size_t f = 0; f < faces.size(); ++f) {
        ITKCell::CellAutoPointer cell;
        cell.TakeOwnership(new ITKTriangle);
        for (int i = 0; i < 3; ++i) {
            cell->SetPointId(i, newIds[faces[f][i]]);
        }
        output->SetCell(f, cell);
    }
    return output;
}
}  // namespace

void ManifoldCleanup::setInputMesh(const ITKMesh::Pointer& mesh)
{
    input_ = mesh;
}

auto ManifoldCleanup::compute() -> ITKMesh::Pointer
{
    auto faces = detail::GetFaces(input_);
    const auto numInput = faces.size();
    const auto numVertices = input_->GetNumberOfPoints();

    RemoveFaces(faces, [numVertices](const Face& f) {
        return detail::IsDegenerate(f, numVertices);
    });
    RemoveNonManifoldFaces(faces);
    const auto nonManifold = numInput - faces.size();
    const auto [components, componentFaces] =
        KeepLargestComponent(faces, numVertices);
    removedComponents_ = components;
    removedComponentFaces_ = componentFaces;
    removedFaces_ = numInput - faces.size();

    if (nonManifold > 0) {
        Logger()->info(
            "Manifold cleanup: Removed {} of {} degenerate or non-manifold "
            "faces",
            nonManifold, numInput);
    }
    if (components > 0) {
        const auto fraction =
            static_cast<double>(componentFaces) / static_cast<double>(numInput);
        Logger()->log(
            fraction >= LARGE_DROP_FRACTION ? spdlog::level::warn
                                            : spdlog::level::info,
            "Manifold cleanup: Kept only the largest connected piece. Pieces "
            "dropped: {}, with {} of {} faces ({:.1f}%)",
            components, componentFaces, numInput, 100 * fraction);
    }

    const auto flipped = OrientFaces(faces);
    output_ = BuildMesh(input_, faces);
    if (flipped) {
        output_ =
            MeshToITKMesh(CalculateNormals(ITKMeshToMesh(output_)).compute());
    }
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

auto ManifoldCleanup::removedComponentFaces() const -> std::size_t
{
    return removedComponentFaces_;
}
