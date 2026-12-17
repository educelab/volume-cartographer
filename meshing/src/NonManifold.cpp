#include "vc/meshing/NonManifold.hpp"

#include <algorithm>
#include <numeric>
#include <utility>

using namespace volcart;
using namespace volcart::meshing;

namespace
{
using Face = std::array<std::size_t, 3>;

/** One face's use of an edge, with the face corners at each end */
struct EdgeUse {
    std::array<std::size_t, 2> edge;
    std::array<std::size_t, 2> corners;
};

auto IsDegenerate(const Face& f) -> bool
{
    return f[0] == f[1] or f[1] == f[2] or f[2] == f[0];
}

auto FindRoot(std::vector<std::size_t>& parents, std::size_t i) -> std::size_t
{
    while (parents[i] != i) {
        parents[i] = parents[parents[i]];
        i = parents[i];
    }
    return i;
}
}  // namespace

auto NonManifoldReport::isManifold() const -> bool
{
    return degenerateFaces.empty() and edges.empty() and vertices.empty();
}

auto meshing::FindNonManifold(const ITKMesh::Pointer& mesh) -> NonManifoldReport
{
    NonManifoldReport report;
    const auto* cells = mesh->GetCells();
    if (cells == nullptr) {
        return report;
    }

    // Collect the valid faces
    std::vector<Face> faces;
    faces.reserve(cells->Size());
    for (auto it = cells->Begin(); it != cells->End(); ++it) {
        const auto* ids = it->Value()->GetPointIds();
        const Face face{ids[0], ids[1], ids[2]};
        if (IsDegenerate(face)) {
            report.degenerateFaces.push_back(it->Index());
        } else {
            faces.push_back(face);
        }
    }

    // Sort edge uses so that faces which share an edge are adjacent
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
