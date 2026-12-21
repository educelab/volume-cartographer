#include "vc/texturing/AngleBasedFlattening.hpp"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/IterativeLinearSolvers>
#include <OpenABF/OpenABF.hpp>

#include "vc/core/util/Logging.hpp"
#include "vc/core/util/MeshMath.hpp"
#include "vc/meshing/NonManifold.hpp"
#include "vc/meshing/ScaleMesh.hpp"

using namespace volcart;
using namespace volcart::meshmath;
using namespace volcart::meshing;
using namespace volcart::texturing;

using MatrixType = Eigen::SparseMatrix<double>;
using HalfEdgeMesh = OpenABF::detail::ABF::Mesh<double>;

// SparseLU
using ABF = OpenABF::ABFPlusPlus<double>;
using LSCM = OpenABF::AngleBasedLSCM<double, HalfEdgeMesh>;
// ConjugateGradient
using CG = Eigen::ConjugateGradient<MatrixType, Eigen::Lower | Eigen::Upper>;
using ABF_CG = OpenABF::ABFPlusPlus<double, HalfEdgeMesh, CG>;
using LSCM_CG = OpenABF::AngleBasedLSCM<double, HalfEdgeMesh, CG>;
// HierarchicalLSCM (uses ConjugateGradient for warm-started hierarchy)
using HLSCM = OpenABF::HierarchicalLSCM<double, HalfEdgeMesh, CG>;
// Overlap repair (always SimplicialLDLT)
using Repair = OpenABF::OverlapRepair<double, HalfEdgeMesh>;
using Relax = OpenABF::BarrierRelaxation<double, HalfEdgeMesh>;

namespace
{
auto CheckOverlap(const HalfEdgeMesh::Pointer& hem) -> OverlapReport
{
    const auto result = OpenABF::CheckInjectivity(hem);
    OverlapReport report;
    report.crossings = result.crossings.size();
    report.flippedFaces = result.flipped_faces.size();
    report.degenerateFaces = result.degenerate_faces.size();
    report.invertedLoops = result.inverted_loops.size();
    return report;
}

// Setters throw std::invalid_argument for values OpenABF rejects
auto MakeRepair(const OverlapRepairSettings& s) -> Repair
{
    Repair repair;
    repair.set_rings(s.repairRings);
    repair.set_margin(s.repairMargin);
    repair.set_weight(s.repairWeight);
    repair.set_search_radius(s.repairSearchRadius);
    repair.set_max_iterations(s.repairMaxIterations);
    return repair;
}

auto MakeRelax(const OverlapRepairSettings& s) -> Relax
{
    Relax relax;
    relax.set_rings(s.relaxRings);
    relax.set_barrier_width(s.relaxBarrierWidth);
    relax.set_barrier_stiffness(s.relaxBarrierStiffness);
    relax.set_edge_fade(s.relaxEdgeFade);
    relax.set_max_iterations(s.relaxMaxIterations);
    relax.set_stall_iterations(s.relaxStallIterations);
    relax.set_tolerance(s.relaxTolerance);
    return relax;
}

// Throws if the mesh has degenerate faces, overused edges, or bowties
void RequireManifold(const ITKMesh::Pointer& mesh)
{
    const auto report = FindNonManifold(ITKMeshToMesh(mesh));
    if (report.isManifold()) {
        return;
    }

    std::string found;
    const auto add = [&found](auto name, auto count, const auto& first) {
        found += fmt::format(
            "{}{}: {} (first: {})", found.empty() ? "" : ", ", name, count,
            first);
    };
    if (not report.vertices.empty()) {
        add("bowtie vertices", report.vertices.size(), report.vertices[0]);
    }
    if (not report.edges.empty()) {
        const auto& [a, b] = report.edges[0];
        add("overused edges", report.edges.size(), fmt::format("{}-{}", a, b));
    }
    if (not report.degenerateFaces.empty()) {
        add("degenerate faces", report.degenerateFaces.size(),
            report.degenerateFaces[0]);
    }
    throw std::runtime_error("Input mesh is not manifold. Found " + found);
}

// Throws if a vertex isn't part of any face. All vertex IDs must be valid.
void RequireUsedVertices(const ITKMesh::Pointer& mesh)
{
    std::vector<bool> used(mesh->GetNumberOfPoints(), false);
    for (const auto cell : *mesh->GetCells()) {
        for (const auto id : cell->GetPointIdsContainer()) {
            used[id] = true;
        }
    }
    const auto count = std::count(used.begin(), used.end(), false);
    if (count > 0) {
        const auto first = std::find(used.begin(), used.end(), false);
        throw std::runtime_error(
            fmt::format(
                "Input mesh has vertices that no face uses: {} (first: {})",
                count, std::distance(used.begin(), first)));
    }
}

// Insert a face, reversing it if it's wound against its neighbors. OpenABF
// does this too, but can crash if the face's first edge isn't in conflict.
void InsertFace(
    const HalfEdgeMesh::Pointer& hem,
    ITKCell::PointIdentifierContainerType ids,
    std::size_t faceId)
{
    const auto conflicts = [&hem, &ids]() {
        for (std::size_t i = 0; i < 3; ++i) {
            const auto edge = hem->edge(ids[i], ids[(i + 1) % 3]);
            if (edge and edge->face) {
                return true;
            }
        }
        return false;
    };
    if (conflicts()) {
        std::reverse(ids.begin(), ids.end());
        if (conflicts()) {
            throw std::runtime_error(
                fmt::format(
                    "Input mesh is not manifold. Face {} can't be wound the "
                    "same way as its neighbors.",
                    faceId));
        }
    }
    hem->insert_face(std::move(ids));
}

auto Describe(const OverlapReport& r) -> std::string
{
    return fmt::format(
        "{} boundary crossings, {} flipped faces, {} degenerate faces, {} "
        "inverted boundary loops",
        r.crossings, r.flippedFaces, r.degenerateFaces, r.invertedLoops);
}

// Repair the layout in place. Failures keep the last valid layout.
void RepairLayout(
    const HalfEdgeMesh::Pointer& hem, const OverlapRepairSettings& settings)
{
    const auto repair = MakeRepair(settings);
    const auto relax = MakeRelax(settings);

    // Same steps as OpenABF::RepairOverlaps, run separately so that warnings
    // can say which one failed
    Logger()->info("Repairing layout overlap");
    const auto reference =
        OpenABF::detail::distortion::CaptureLayoutShapes(hem);
    OpenABF::RepairResult repaired;
    try {
        repaired = repair.compute(hem, reference);
    } catch (const OpenABF::SolverException& e) {
        Logger()->warn(
            "Overlap repair failed with a solver error. Keeping the unrepaired "
            "layout.");
        Logger()->debug("SolverException: {}", e.what());
        return;
    }
    Logger()->debug(
        "Overlap repair: success: {}, iterations: {}, crossings: {}, flipped "
        "faces: {}, moved vertices: {}",
        repaired.success, repaired.iterations, repaired.crossings,
        repaired.flipped_faces, repaired.moved_vertices.size());
    if (not repaired.success) {
        Logger()->warn(
            "Overlap repair failed after {} iterations. Keeping the unrepaired "
            "layout.",
            repaired.iterations);
        return;
    }
    if (repaired.moved_vertices.empty()) {
        return;
    }

    Logger()->info("Relaxing repaired region");
    try {
        const auto relaxed =
            relax.compute(hem, reference, repaired.moved_vertices);
        Logger()->debug(
            "Relaxation: iterations: {}, energy: {:.5g} -> {:.5g}",
            relaxed.iterations, relaxed.initial_energy, relaxed.final_energy);
    } catch (const OpenABF::SolverException& e) {
        Logger()->warn(
            "Relaxation after overlap repair failed with a solver error. "
            "Keeping the repaired, unrelaxed layout.");
        Logger()->debug("SolverException: {}", e.what());
    }
}
}  // namespace

AngleBasedFlattening::AngleBasedFlattening(const ITKMesh::Pointer& m)
    : FlatteningAlgorithm(m)
{
}

void AngleBasedFlattening::setUseABF(bool a) { useABF_ = a; }

void AngleBasedFlattening::setABFMaxIterations(std::size_t i)
{
    maxABFIterations_ = i;
}

///// Process //////
auto AngleBasedFlattening::compute() -> ITKMesh::Pointer
{
    overlapReport_ = {};

    if (mesh_->GetNumberOfCells() == 0) {
        throw std::runtime_error("Input mesh has no faces.");
    }

    // OpenABF can crash on these meshes, so check before building one
    Logger()->debug("Checking that input mesh is manifold");
    RequireManifold(mesh_);
    RequireUsedVertices(mesh_);

    // Construct HEM
    auto hem = HalfEdgeMesh::New();

    // Copy the points
    Logger()->debug("Inserting vertices into half-edge mesh");
    OpenABF::Vec3d p;
    for (auto pt = mesh_->GetPoints()->Begin(); pt != mesh_->GetPoints()->End();
         ++pt) {
        p[0] = pt->Value()[0];
        p[1] = pt->Value()[1];
        p[2] = pt->Value()[2];
        hem->insert_vertex(p);
    }

    // Copy the faces
    Logger()->debug("Inserting faces into half-edge mesh");
    try {
        std::size_t faceId{0};
        for (const auto cell : *mesh_->GetCells()) {
            InsertFace(hem, cell->GetPointIdsContainer(), faceId++);
        }
        hem->update_boundary();
    } catch (const OpenABF::MeshException& e) {
        throw std::runtime_error(
            std::string("Input mesh is not manifold. ") + e.what());
    }

    // Sanity check
    Logger()->debug("Checking that half-edge mesh is manifold");
    if (not OpenABF::IsManifold(hem)) {
        throw std::runtime_error("Input mesh is not manifold.");
    }

    // ABF
    if (useABF_) {
        Logger()->info("Solving ABF++");
        std::size_t iters{0};
        double grad{0};
        try {
            if (solver_ == Solver::SparseLU) {
                ABF::Compute(hem, iters, grad, maxABFIterations_);
            } else if (solver_ == Solver::ConjugateGradient) {
                ABF_CG::Compute(hem, iters, grad, maxABFIterations_);
            }
        } catch (const OpenABF::SolverException& e) {
            Logger()->warn("Failed to solve ABF++. Falling back to LSCM.");
            Logger()->debug("SolverException: {}", e.what());
        }
        Logger()->info(
            "ABF++ Iterations: {} || Final norm: {:.5g}", iters, grad);
    }

    // LSCM
    Logger()->info("Solving {}", useHLSCM_ ? "HierarchicalLSCM" : "LSCM");
    if (useHLSCM_) {
        HLSCM::Compute(hem);
    } else if (solver_ == Solver::SparseLU) {
        LSCM::Compute(hem);
    } else if (solver_ == Solver::ConjugateGradient) {
        LSCM_CG::Compute(hem);
    }

    // Overlap check
    Logger()->debug("Checking flattened layout for overlap");
    auto& [check, recheck] = overlapReport_;
    check = CheckOverlap(hem);
    if (check.hasOverlap()) {
        // OpenABF can only repair boundary crossings
        const auto repairable = check.crossings > 0;
        std::string advice;
        if (repairable and not repairOverlaps_) {
            advice =
                " Enable overlap repair to separate the overlapping "
                "boundaries.";
        } else if (repairOverlaps_ and not repairable) {
            advice =
                " Skipping overlap repair, which can only separate crossing "
                "boundaries.";
        }
        Logger()->warn(
            "Flattened layout has defects: {}.{}", Describe(check), advice);

        if (repairable and repairOverlaps_) {
            RepairLayout(hem, repairSettings_);
            recheck = CheckOverlap(hem);
            if (recheck->hasOverlap()) {
                Logger()->warn(
                    "Layout defects remain after overlap repair: {}",
                    Describe(*recheck));
            }
        }
    }

    // Fill output
    // OpenABF flattens to XY, but we want it on XZ
    Logger()->debug("Converting half-edge mesh to output mesh");
    auto flatMesh = DeepCopy(mesh_);
    ITKPoint pt;
    const cv::Vec3d norm{0.0, 1.0, 0.0};
    for (const auto& v : hem->vertices()) {
        pt[0] = v->pos[0];
        pt[1] = 0.0;
        pt[2] = v->pos[1];
        flatMesh->SetPoint(v->idx, pt);
        flatMesh->SetPointData(v->idx, norm.val);
    }

    // Scale mesh surface area to same as original
    auto scale = std::sqrt(
        SurfaceArea(ITKMeshToMesh(mesh_)) /
        SurfaceArea(ITKMeshToMesh(flatMesh)));
    Logger()->debug("Scaling output mesh by scale factor {:.5g}", scale);
    output_ = MeshToITKMesh(ScaleMesh(ITKMeshToMesh(flatMesh), scale));

    return output_;
}

auto AngleBasedFlattening::useABF() const -> bool { return useABF_; }

auto AngleBasedFlattening::abfMaxIterations() const -> std::size_t
{
    return maxABFIterations_;
}

void AngleBasedFlattening::setUseHLSCM(bool h) { useHLSCM_ = h; }

auto AngleBasedFlattening::useHLSCM() const -> bool { return useHLSCM_; }

void AngleBasedFlattening::setSolver(const Solver solver) { solver_ = solver; }

auto AngleBasedFlattening::solver() const -> Solver { return solver_; }

void AngleBasedFlattening::setRepairOverlaps(bool r) { repairOverlaps_ = r; }

auto AngleBasedFlattening::repairOverlaps() const -> bool
{
    return repairOverlaps_;
}

void AngleBasedFlattening::setOverlapRepairSettings(
    const OverlapRepairSettings& s)
{
    MakeRepair(s);
    MakeRelax(s);
    repairSettings_ = s;
}

auto AngleBasedFlattening::overlapRepairSettings() const
    -> const OverlapRepairSettings&
{
    return repairSettings_;
}

auto AngleBasedFlattening::overlapReport() const
    -> const std::pair<OverlapReport, std::optional<OverlapReport>>&
{
    return overlapReport_;
}
