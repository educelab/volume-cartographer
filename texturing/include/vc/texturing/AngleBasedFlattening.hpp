#pragma once

/** @file */

#include <cstddef>
#include <memory>
#include <optional>
#include <utility>

#include <opencv2/core.hpp>

#include "vc/core/types/ITKMesh.hpp"
#include "vc/core/types/UVMap.hpp"
#include "vc/texturing/FlatteningAlgorithm.hpp"

namespace volcart::texturing
{
/**
 * @brief Defects found when checking a flattened layout for overlap
 *
 * A layout can overlap itself even when every face is wound correctly, most
 * often where the two sides of a crack lie on top of each other. That case
 * only shows up as boundary crossings.
 */
struct OverlapReport {
    /** Pairs of boundary edges that cross */
    std::size_t crossings{0};
    /** Faces wound against the rest of the layout */
    std::size_t flippedFaces{0};
    /** Faces with zero area or non-finite coordinates */
    std::size_t degenerateFaces{0};
    /** Boundary loops wound like an outer boundary but which aren't one */
    std::size_t invertedLoops{0};

    /** @brief Whether the layout has any of the defects above */
    [[nodiscard]] auto hasOverlap() const -> bool
    {
        return crossings > 0 or flippedFaces > 0 or degenerateFaces > 0 or
               invertedLoops > 0;
    }
};

/**
 * @brief Tuning for overlap repair
 *
 * Repair runs in two steps: OpenABF's OverlapRepair pulls the overlapping
 * boundaries apart, then BarrierRelaxation relaxes the repaired region back
 * toward its original triangle shapes. Margin, search radius, and barrier
 * width are multiples of the layout's mean boundary edge length. Defaults
 * match OpenABF's.
 */
struct OverlapRepairSettings {
    /** Repair: size of the region that may move, in edges from the overlap */
    std::size_t repairRings{40};
    /** Repair: gap to open between overlapping sides. Must be positive. */
    double repairMargin{0.5};
    /**
     * Repair: strength of the separation relative to shape preservation.
     * Higher values repair in fewer iterations but distort more. Must be
     * positive.
     */
    double repairWeight{10};
    /**
     * Repair: how far to look for the facing side of an overlap. Must be
     * positive. Set it larger than the deepest overlap, or repair may fail.
     */
    double repairSearchRadius{10};
    /** Repair: maximum number of iterations */
    std::size_t repairMaxIterations{300};
    /**
     * Relaxation: size of the region that may move, in edges from the
     * repaired vertices
     */
    std::size_t relaxRings{60};
    /**
     * Relaxation: distance at which the boundary starts to repel itself.
     * Must be positive.
     */
    double relaxBarrierWidth{0.25};
    /**
     * Relaxation: weight of the barrier relative to distortion. Must be
     * positive.
     */
    double relaxBarrierStiffness{1};
    /**
     * Relaxation: how strongly the region stiffens toward its edge, which
     * hides the seam where relaxation stops. Must not be negative.
     */
    double relaxEdgeFade{1};
    /** Relaxation: maximum number of descent steps */
    std::size_t relaxMaxIterations{3000};
    /** Relaxation: number of low-progress steps in a row that ends the run */
    std::size_t relaxStallIterations{20};
    /**
     * Relaxation: relative energy decrease below which a step counts as low
     * progress
     */
    double relaxTolerance{1e-7};
};

/**
 * @brief Parameterize a mesh using ABF++
 *
 * Optionally uses ABF++ to calculate optimal interior angles, then flattens
 * the mesh using either AngleBasedLSCM (default) or HierarchicalLSCM.
 *
 * Implementation provided by the
 * [OpenABF library](https://github.com/educelab/OpenABF).
 *
 * @ingroup UV
 */
class AngleBasedFlattening : public FlatteningAlgorithm
{
public:
    /** Solver implementation */
    enum class Solver { SparseLU = 0, ConjugateGradient = 1 };

    /** Default maximum number of ABF iterations */
    static constexpr std::size_t DEFAULT_ITERATIONS{10};

    /** Pointer */
    using Pointer = std::shared_ptr<AngleBasedFlattening>;

    /**@{*/
    /** @brief Default constructor */
    AngleBasedFlattening() = default;

    /** @brief Construct and set the input mesh */
    explicit AngleBasedFlattening(const ITKMesh::Pointer& m);

    /** Make a new shared instance */
    template <typename... Args>
    static auto New(Args... args) -> Pointer
    {
        return std::make_shared<AngleBasedFlattening>(
            std::forward<Args>(args)...);
    }

    /** Default destructor */
    ~AngleBasedFlattening() override = default;
    /**@}*/

    /**@{*/
    /**
     * @brief Whether to perform Angle-based flattening computation
     *
     * If `false`, the mesh is flattened using only the LSCM algorithm
     * (standard or hierarchical, depending on @ref useHLSCM()).
     */
    void setUseABF(bool a);

    /** @brief Whether Angle-based flattening is performed */
    [[nodiscard]] auto useABF() const -> bool;

    /** @brief The max number of ABF minimization iterations */
    void setABFMaxIterations(std::size_t i);

    /** @copydoc setABFMaxIterations(std::size_t) */
    [[nodiscard]] auto abfMaxIterations() const -> std::size_t;
    /**@}*/

    /**@{*/
    /**
     * @brief Whether to use HierarchicalLSCM for parameterization
     *
     * When `true`, uses HierarchicalLSCM with ConjugateGradient for the
     * LSCM step. The @ref solver() setting is ignored for this path.
     * When `false` (default), uses AngleBasedLSCM with the configured
     * @ref solver().
     */
    void setUseHLSCM(bool h);

    /** @brief Whether HierarchicalLSCM is used */
    [[nodiscard]] auto useHLSCM() const -> bool;
    /**@}*/

    /**@{*/
    /**
     * @brief The numerical solver method
     *
     * Used for ABF and LSCM only. Overlap repair always uses Eigen's
     * SimplicialLDLT.
     *
     * @note When compiled with OpenMP support, certain Eigen solvers (e.g.
     * ConjugateGradient) are multithreaded. The number of threads used is
     * controlled globally through the OpenMP and/or Eigen interfaces. See
     * [Eigen and
     * multi-threading](https://libeigen.gitlab.io/eigen/docs-nightly/TopicMultiThreading.html)
     * for more information.
     */
    void setSolver(Solver solver);

    /** @copydoc setSolver(Solver) */
    [[nodiscard]] auto solver() const -> Solver;
    /**@}*/

    /**@{*/
    /**
     * @brief Whether to repair overlap found after LSCM
     *
     * Separates boundaries that cross each other, and is skipped if none do.
     * Does not fix flipped faces, degenerate faces, or inverted loops that
     * cross nothing. If repair fails, the unrepaired layout is kept and a
     * warning is logged. Default: `false`.
     */
    void setRepairOverlaps(bool r);

    /** @copydoc setRepairOverlaps(bool) */
    [[nodiscard]] auto repairOverlaps() const -> bool;

    /**
     * @brief Tuning for overlap repair
     *
     * @throws std::invalid_argument if OpenABF rejects a value. The current
     * settings are kept.
     */
    void setOverlapRepairSettings(const OverlapRepairSettings& s);

    /** @brief Current overlap repair settings */
    [[nodiscard]] auto overlapRepairSettings() const
        -> const OverlapRepairSettings&;
    /**@}*/

    /**@{*/
    /**
     * @brief Compute the parameterization
     *
     * The layout is always checked for overlap after LSCM, and a warning is
     * logged if any is found. See @ref overlapReport().
     *
     * @throws std::runtime_error If the input mesh has no faces, is not
     * manifold, can't be wound consistently, or has vertices that no face
     * uses. meshing::ManifoldCleanup fixes these where possible.
     */
    auto compute() -> ITKMesh::Pointer override;
    /**@}*/

    /**@{*/
    /**
     * @brief Overlap found by the last @ref compute()
     *
     * `first` is the check made after LSCM. `second` is the check made after
     * overlap repair, and is empty if repair didn't run.
     */
    [[nodiscard]] auto overlapReport() const
        -> const std::pair<OverlapReport, std::optional<OverlapReport>>&;
    /**@}*/

private:
    /** Whether to use ABF minimization */
    bool useABF_{true};
    /** Whether to use HierarchicalLSCM instead of AngleBasedLSCM */
    bool useHLSCM_{false};
    /** Solver method (only used when useHLSCM_ is false) */
    Solver solver_{Solver::SparseLU};
    /** Maximum number of ABF minimization iterations */
    std::size_t maxABFIterations_{DEFAULT_ITERATIONS};
    /** Whether to repair overlap after LSCM */
    bool repairOverlaps_{false};
    /** Overlap repair tuning */
    OverlapRepairSettings repairSettings_;
    /** Overlap checks from the last compute() */
    std::pair<OverlapReport, std::optional<OverlapReport>> overlapReport_;
};
}  // namespace volcart::texturing
