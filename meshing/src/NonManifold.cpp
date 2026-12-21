#include "vc/meshing/NonManifold.hpp"

#include <algorithm>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>

#include "FaceConnectivity.hpp"

using namespace volcart;
using namespace volcart::meshing;

auto NonManifoldReport::isManifold() const -> bool
{
    return degenerateFaces.empty() and edges.empty() and vertices.empty();
}

auto meshing::FindNonManifold(const Mesh::Pointer& mesh) -> NonManifoldReport
{
    // Set aside the degenerate faces
    const auto faces = detail::GetFaces(mesh);
    const auto numVertices = mesh->num_vertices();
    std::vector<std::size_t> degenerate;
    std::vector<detail::Face> valid;
    valid.reserve(faces.size());
    for (std::size_t f = 0; f < faces.size(); ++f) {
        if (detail::IsDegenerate(faces[f], numVertices)) {
            degenerate.push_back(f);
        } else {
            valid.push_back(faces[f]);
        }
    }

    auto report = detail::FindNonManifold(valid);
    report.degenerateFaces = std::move(degenerate);
    return report;
}

auto detail::GetFaces(const Mesh::Pointer& mesh) -> std::vector<Face>
{
    std::vector<Face> faces;
    faces.reserve(mesh->num_faces());
    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        const auto& face = mesh->face(f);
        if (face.size() != 3) {
            throw std::invalid_argument(
                "Face " + std::to_string(f) + " is not a triangle");
        }
        faces.push_back({face[0], face[1], face[2]});
    }
    return faces;
}

auto detail::IsDegenerate(const Face& f, std::size_t numVertices) -> bool
{
    return f[0] == f[1] or f[1] == f[2] or f[2] == f[0] or
           *std::max_element(f.begin(), f.end()) >= numVertices;
}

auto detail::SortedEdgeUses(const std::vector<Face>& faces)
    -> std::vector<EdgeUse>
{
    std::vector<EdgeUse> uses;
    uses.reserve(faces.size() * 3);
    for (std::size_t f = 0; f < faces.size(); ++f) {
        for (std::size_t i = 0; i < 3; ++i) {
            const auto j = (i + 1) % 3;
            EdgeUse use{{faces[f][i], faces[f][j]}, {3 * f + i, 3 * f + j}};
            if (use.edge[0] > use.edge[1]) {
                std::swap(use.edge[0], use.edge[1]);
                std::swap(use.corners[0], use.corners[1]);
            }
            uses.push_back(use);
        }
    }
    std::sort(uses.begin(), uses.end(), [](const auto& a, const auto& b) {
        return a.edge < b.edge;
    });
    return uses;
}

auto detail::FindRoot(std::vector<std::size_t>& parents, std::size_t i)
    -> std::size_t
{
    while (parents[i] != i) {
        parents[i] = parents[parents[i]];
        i = parents[i];
    }
    return i;
}

auto detail::FindNonManifold(const std::vector<Face>& faces)
    -> NonManifoldReport
{
    NonManifoldReport report;
    const auto uses = SortedEdgeUses(faces);

    // Find overused edges. Join the corners of faces that share an edge, so
    // that each set of joined corners is one fan around a vertex.
    std::vector<std::size_t> parents(faces.size() * 3);
    std::iota(parents.begin(), parents.end(), 0);
    for (std::size_t begin = 0; begin < uses.size();) {
        auto end = begin + 1;
        for (; end < uses.size() and uses[end].edge == uses[begin].edge;
             ++end) {
            for (std::size_t i = 0; i < 2; ++i) {
                parents[FindRoot(parents, uses[end].corners[i])] =
                    FindRoot(parents, uses[begin].corners[i]);
            }
        }
        if (end - begin > 2) {
            report.edges.push_back(uses[begin].edge);
        }
        begin = end;
    }

    // A vertex with more than one fan is a bowtie
    std::vector<std::size_t> fans;
    for (std::size_t c = 0; c < parents.size(); ++c) {
        if (parents[c] == c) {
            fans.push_back(faces[c / 3][c % 3]);
        }
    }
    std::sort(fans.begin(), fans.end());
    for (std::size_t i = 1; i < fans.size(); ++i) {
        const auto v = fans[i];
        if (v == fans[i - 1] and
            (report.vertices.empty() or report.vertices.back() != v)) {
            report.vertices.push_back(v);
        }
    }
    return report;
}
