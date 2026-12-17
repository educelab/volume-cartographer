# Flattening

[TOC]

## Flattening algorithms

Volume Cartographer provides several mesh parameterization (flattening)
algorithms through the volcart::texturing::AngleBasedFlattening class. All
methods are implemented by the [OpenABF](https://github.com/educelab/OpenABF)
library.

The flattening pipeline has two independent stages:

1. **Angle optimization (optional):** ABF++ \cite sheffer2005abf computes
   optimal interior angles that minimize distortion. This is recommended for
   most use cases.
2. **Parameterization:** Maps the 3D mesh to 2D using either AngleBasedLSCM or
   HierarchicalLSCM \cite ray2003hierarchical.

The flattened layout is then checked for overlap, which can optionally be
repaired. See *Overlap check and repair* below.

### Available methods

| Method | CLI name | Description |
|--------|----------|-------------|
| ABF + LSCM (SparseLU) | `ABF` | **Default.** Fastest option. Uses a direct solver for the LSCM system. May run out of memory on very large meshes. |
| ABF + LSCM (CG) | `ABF` with `--solver CG` | Uses an iterative conjugate gradient solver. Lower memory than LU but generally slower than HLSCM. |
| ABF + HLSCM | `ABF-HLSCM` | Uses a cascadic multigrid LSCM solver. Slower than LU but significantly lower memory usage. **Preferred over LSCM (CG) when memory is a concern.** |
| LSCM (SparseLU) | `LSCM` | LSCM without ABF++ pre-optimization. |
| LSCM (CG) | `LSCM` with `--solver CG` | LSCM (CG) without ABF++ pre-optimization. |
| HLSCM | `HLSCM` | HierarchicalLSCM without ABF++ pre-optimization. |

@note The `--solver` option (`--uv-solver` in `vc_render`) controls the solver
for both the ABF and standard LSCM steps. When using HierarchicalLSCM, the LSCM
step always uses ConjugateGradient internally, but `--solver` still affects the
ABF step if ABF is enabled.

### Choosing a method

For most use cases, the default **ABF + LSCM (SparseLU)** is the best choice.
It produces high-quality results and is the fastest option. However, the direct
solver requires memory proportional to the mesh size, which can be a problem for
very large meshes.

When memory is limited, **ABF + HLSCM** is the recommended alternative. It uses
a cascadic multigrid approach that solves the LSCM system on a coarsened mesh
hierarchy, warm-starting each level from the previous solution. This
dramatically reduces peak memory usage compared to SparseLU while being faster
than the standard CG solver.

**ABF + LSCM (CG)** is available as a fallback but is generally slower than
HLSCM for comparable memory savings. Prefer HLSCM over LSCM (CG) unless you
have a specific reason to use the standard iterative solver.

Omitting ABF++ (i.e. using LSCM, HLSCM, or LSCM-CG alone) is faster but
produces lower quality results. This may be acceptable for previews or when
the input mesh is already well-conditioned.

@note When compiled with OpenMP support, the ConjugateGradient solver (used by
both LSCM-CG and HLSCM) is multithreaded. Thread count can be controlled
through the `--threads` option in `vc_flatten_mesh` and `vc_render` when the
project is built with OpenMP support. See
[Eigen and multi-threading](https://libeigen.gitlab.io/eigen/docs-nightly/TopicMultiThreading.html)
for more details.

### CLI usage

Flattening is available through `vc_flatten_mesh`, `vc_render`, and
`vc_generate_ppm`:

```{.unparsed}
# Default: ABF + LSCM with SparseLU
$ vc_flatten_mesh -i input.obj -o output.obj

# ABF + HLSCM (lower memory)
$ vc_flatten_mesh -i input.obj -o output.obj --method ABF-HLSCM

# HLSCM only (no ABF pre-optimization)
$ vc_flatten_mesh -i input.obj -o output.obj --method HLSCM

# ABF + LSCM with ConjugateGradient
$ vc_flatten_mesh -i input.obj -o output.obj --solver CG

# ABF + HLSCM with 4 threads
$ vc_flatten_mesh -i input.obj -o output.obj --method ABF-HLSCM --threads 4
```

In `vc_render`, the algorithm is selected with `--uv-algorithm` and the solver
with `--uv-solver` (integer values):

```{.unparsed}
# Default: ABF + LSCM (algorithm 0)
$ vc_render ... --uv-algorithm 0

# LSCM only (algorithm 1)
$ vc_render ... --uv-algorithm 1

# Orthographic Projection (algorithm 2)
$ vc_render ... --uv-algorithm 2

# ABF + HLSCM (algorithm 3)
$ vc_render ... --uv-algorithm 3

# HLSCM only (algorithm 4)
$ vc_render ... --uv-algorithm 4

# ABF + LSCM with ConjugateGradient solver
$ vc_render ... --uv-algorithm 0 --uv-solver 1
```

### C++ usage

```{.cpp}
#include <vc/texturing/AngleBasedFlattening.hpp>

using namespace volcart::texturing;

AngleBasedFlattening abf(mesh);

// Default: ABF + LSCM with SparseLU
auto result = abf.compute();

// ABF + HLSCM
abf.setUseHLSCM(true);
result = abf.compute();

// HLSCM only (no ABF)
abf.setUseABF(false);
abf.setUseHLSCM(true);
result = abf.compute();

// ABF + LSCM with ConjugateGradient
abf.setUseABF(true);
abf.setUseHLSCM(false);
abf.setSolver(AngleBasedFlattening::Solver::ConjugateGradient);
result = abf.compute();
```

## Non-manifold meshes

ABF and LSCM need a manifold mesh: no edge can be used by more than two faces,
and the faces around each vertex must form a single fan. If the input mesh
isn't manifold, flattening stops with an error that counts the problems and
gives the ID of the first of each kind (IDs start at 0):

```{.unparsed}
Input mesh is not manifold. Found bowtie vertices: 3 (first: 3092)
```

Flattening also stops if the mesh is one-sided, like a Moebius strip, or if it
has vertices that no face uses.

A *bowtie* is a vertex where two parts of the surface touch at a single point.
Mesh resampling can make these where the input has a small hole, a narrow slit,
or a thin neck, even if the input mesh is manifold. For this reason,
`vc_render` cleans up the mesh after resampling it. It removes the faces around
each problem, keeps only the largest connected piece of the mesh, and reports
how many faces it removed for each reason. If the dropped pieces have 1% or
more of the mesh's faces, this is logged as a warning, because they are likely
real surface. Meshes without problems aren't changed.

Dropped pieces aren't textured. They're also not considered by
`--adaptive-neighborhood` and `--unmix-neighborhood`, which only look for the
textured mesh and any surfaces given with `--clearance-mesh`. If a dropped piece
is real surface next to the textured one, pass a mesh of it with
`--clearance-mesh`.

To keep the resampled mesh as is, use `--mesh-resample-no-cleanup`. The cleanup
is also skipped for Orthographic Projection (`--uv-algorithm 2`), which can
flatten non-manifold meshes and meshes with several pieces. In both cases, the
mesh saved by `--intermediate-mesh` may not be manifold.

`vc_flatten_mesh` and `vc_generate_ppm` don't clean up their input. In C++, use
`volcart::meshing::ManifoldCleanup`:

```{.cpp}
#include <vc/meshing/ManifoldCleanup.hpp>

volcart::meshing::ManifoldCleanup cleanup;
cleanup.setInputMesh(mesh);
auto clean = cleanup.compute();
```

## Overlap check and repair

A flattened layout can overlap itself even when every triangle faces the right
way. This most often happens where the two sides of a crack in the surface land
on top of each other. Where a layout overlaps, two parts of the surface share
the same texture pixels.

### The overlap check

Every ABF and LSCM flattening is checked after LSCM. If the check finds any
defects, a warning like this is logged:

```{.unparsed}
Flattened layout has defects: 24 boundary crossings, 0 flipped faces, 0 degenerate faces, 0 inverted boundary loops. Enable overlap repair to separate the overlapping boundaries.
```

The counts mean:

| Count | Meaning |
|-------|---------|
| Boundary crossings | Pairs of boundary edges that pass through each other |
| Flipped faces | Faces wound against the rest of the layout |
| Degenerate faces | Faces with zero area or coordinates that aren't finite |
| Inverted boundary loops | Holes that turned inside out in the layout |

The warning suggests repair only when there are boundary crossings, the only
defect repair can fix.

@note Orthographic projection (`--uv-algorithm 2` in `vc_render`) and UV maps
loaded with `--uv-reuse` are neither checked nor repaired. The repair flags are
ignored with a warning.

### Repairing overlap

Overlap repair is off by default because it's new and changes the layout. Turn
it on with these flags:

| Tool | Flag |
|------|------|
| `vc_render` | `--uv-repair-overlaps` |
| `vc_generate_ppm` | `--uv-repair-overlaps` |
| `vc_flatten_mesh` | `--repair-overlaps` |

```{.unparsed}
$ vc_flatten_mesh -i input.obj -o output.obj --repair-overlaps
```

Repair runs only if the check finds boundary crossings. If it finds only other
defects, the warning says that repair was skipped.

Repair has two steps, both from OpenABF: `OverlapRepair` pushes the overlapping
boundaries apart, then `BarrierRelaxation` relaxes the repaired region back
toward its original triangle shapes. Only the region around the overlap moves.

The layout is checked again afterwards, and a warning is logged if any defects
remain. The first warning is still logged, because it describes the layout
before repair. If no other warning follows, the repair worked.

### When repair can't help

Repair isn't guaranteed to work. It's meant for narrow overlaps, such as the two
sides of a crack, and can fail on wider ones. It also doesn't fix flipped faces,
degenerate faces, or inverted loops that cross nothing. Fix these defects with
other tools.

If repair fails, flattening still finishes. A warning is logged and the
unrepaired layout is kept. If only the relaxation step fails, the repaired but
unrelaxed layout is kept.

### Overlap repair in C++

```{.cpp}
AngleBasedFlattening abf(mesh);
abf.setRepairOverlaps(true);
auto result = abf.compute();

// The check after LSCM, and the check after repair if it ran
const auto& [check, recheck] = abf.overlapReport();
if (check.hasOverlap()) {
    std::cout << "Boundary crossings: " << check.crossings << "\n";
}
if (recheck and recheck->hasOverlap()) {
    std::cout << "Overlap remains after repair\n";
}
```

Repair can be tuned with volcart::texturing::OverlapRepairSettings. The
defaults match OpenABF's. `repairMargin`, `repairSearchRadius`, and
`relaxBarrierWidth` are multiples of the layout's mean boundary edge length.
Values OpenABF rejects make `setOverlapRepairSettings()` throw
`std::invalid_argument`.

```{.cpp}
OverlapRepairSettings settings;
settings.repairMargin = 1.0;        // Open a wider gap
settings.repairMaxIterations = 500;
abf.setOverlapRepairSettings(settings);
```

| Setting | Default | Description |
|---------|---------|-------------|
| `repairRings` | 40 | Size of the region repair may move, in edges from the overlap |
| `repairMargin` | 0.5 | Gap to open between overlapping sides. Must be positive. |
| `repairWeight` | 10 | Strength of the separation relative to shape preservation. Higher values repair in fewer iterations but distort more. Must be positive. |
| `repairSearchRadius` | 10 | How far to look for the facing side of an overlap. Must be positive. Set it larger than the deepest overlap, or repair may fail. |
| `repairMaxIterations` | 300 | Maximum repair iterations |
| `relaxRings` | 60 | Size of the region relaxation may move, in edges from the repaired vertices |
| `relaxBarrierWidth` | 0.25 | Distance at which the boundary starts to repel itself. Must be positive. |
| `relaxBarrierStiffness` | 1 | Strength of the barrier relative to distortion. Must be positive. |
| `relaxEdgeFade` | 1 | How strongly the relaxed region stiffens toward its edge, which hides the seam where relaxation stops. Must not be negative. |
| `relaxMaxIterations` | 3000 | Maximum relaxation steps |
| `relaxStallIterations` | 20 | Number of low-progress steps in a row that ends relaxation |
| `relaxTolerance` | 1e-7 | Relative energy decrease below which a step counts as low progress |

@note Repair always uses Eigen's SimplicialLDLT solver. The solver set with
`setSolver()` applies only to ABF and LSCM.

In a render graph, volcart::ABFNode has a `repairOverlaps` input port. The
individual settings have no ports. They're saved in the node's metadata under
`"overlapRepair"`.

## Measuring flattening error

A common way to measure flattening error is to observe the L2 and LInf stretch 
metrics introduced by Sander et al. \cite sander2001texture . Volume 
Cartographer provides a method for calculating these metrics in the Texturing
module. Once calculated, these metrics can also be plotted to an image:

```{.cpp}
#include <iostream>

#include <vc/texturing/FlatteningError.hpp> // LStretch
#include <vc/texturing/PPMGenerator.hpp> // GenerateCellMap

using namespace volcart;
using namespace volcart::texturing;

// Calculate error metrics
auto metrics = LStretch(mesh3D, mesh2D);

// Report the inverted global metrics (see note below)
metrics = InvertLStretchMetrics(metrics);
std::cout << "Global L2 stretch: " << metrics.l2 << "\n";
std::cout << "Global LInf stretch: " << metrics.lInf << "\n";

// Plot the per-face error
auto cellMap = GenerateCellMap(mesh2D, uvMap, height, width);
auto plots = PlotLStretchError(metrics, cellMap, ColorMap::Plasma);
```

Flattening error can also be plotted when running `vc_render`:

```{.unparsed}
$ vc_render ... --uv-plot-error error_plots.png
```

This will generate two images, `error_plots_l2.png` and `error_plots_lInf.png`, 
plotting the per-face L2 and LInf metrics respectively.

@note The L2 and LInf stretch metrics represent the stretch **from the 2D domain
to the 3D domain**. Thus, an LInf value of 0.5 indicates a flattening where
a 3D unit vector is **half** the length of its corresponding 2D unit vector. 
This is the inverse of how stretch is generally considered in most of Volume 
Cartographer, where we are interested in the stretch introduced relative to the 
3D domain. The VC applications dealing with these metrics will often invert the
returned values to make reporting more intuitive.