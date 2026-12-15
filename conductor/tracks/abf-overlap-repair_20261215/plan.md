# Implementation Plan: ABF UV Overlap Detection and Repair

**Track ID:** abf-overlap-repair_20261215
**Spec:** [spec.md](./spec.md)
**Created:** 2026-12-15
**Status:** [~] In Progress

## Overview

Bump OpenABF, then build up `AngleBasedFlattening` in two steps, each with tests written first: an overlap check that always runs, then the opt-in repair. Finish by wiring the option into the three CLIs and `ABFNode`. Build and test in the `vc-dev` Docker container. One PR on `feat/abf-overlap-repair_20261215/overlap-repair`, with the pin bump as its own commit.

## Phase 1: OpenABF Bump

The new version also changes existing behavior (ABF solver memory reuse, `HalfEdgeMesh` traversal fix), so confirm nothing shifts before building on it.

### Tasks

- [x] Task 1.1: Rename the working branch to `feat/abf-overlap-repair_20261215/overlap-repair`. Commit the `GIT_TAG` change (`chore(texturing): pin OpenABF to develop for overlap repair`).
- [x] Task 1.2: Reconfigure and build in `vc-dev` with `VC_BUILD_TESTS=ON`
- [x] Task 1.3: Run the texturing tests. `ABFTest` must still match its saved points. `PPMGeneratorTest.RegressionTest` already fails in this container and isn't a regression.

### Verification

- [x] Build is clean; texturing tests pass except the known `PPMGeneratorTest.RegressionTest` failure

## Phase 2: Overlap Detection and Report

### Tasks

- [x] Task 2.1: Add `texturing/test/ABFOverlapTest.cpp` (binary `vc_texturing_ABFOverlapTest`) with a helical-strip mesh builder. Confirm that ABF and LSCM-only layouts of it have boundary crossings (switch to the cone-like strip if they don't).
- [x] Task 2.2: Write failing tests:
  - the helix reports overlap in `overlapReport().first`, and `.second` is empty
  - the plane fixture reports none and still matches its saved points
  - the report is reset on each `compute()`
- [x] Task 2.3: Add `OverlapReport` (`crossings`, `flippedFaces`, `degenerateFaces`, `invertedLoops`, `hasOverlap()`) and `overlapReport()` to `AngleBasedFlattening.hpp`, keeping OpenABF out of the header
- [x] Task 2.4: Run `CheckInjectivity` on the half-edge mesh after LSCM, fill in the report, and log the warning. Suggest repair only when there are crossings or inverted loops.

### Verification

- [x] `vc_texturing_ABFOverlapTest` and `vc_texturing_ABFTest` pass
- [x] The warning appears for the helix and not for the plane

## Phase 3: Opt-In Repair and Settings

### Tasks

- [x] Task 3.1: Write failing tests:
  - with repair on, the helix's `overlapReport().second` has no overlap, for both ABF and LSCM-only
  - the output stays in the XZ plane with finite values, and its surface area matches the input
  - the plane fixture with repair on matches its saved points
- [x] Task 3.2: Write failing tests for the settings:
  - a default-constructed `OverlapRepairSettings` equals the defaults of a default-constructed OpenABF `OverlapRepair` / `BarrierRelaxation` (the test links OpenABF directly)
  - a non-positive margin, weight, search radius, barrier width, barrier stiffness or edge fade throws `std::invalid_argument` from the setter
- [x] Task 3.3: Write a failing test that repair failure doesn't throw: with `repairMaxIterations = 1` on the helix, `compute()` returns, the layout matches the run without repair, and `.second` still reports overlap
- [x] Task 3.4: Add `OverlapRepairSettings` (12 fields, upstream default values), `setRepairOverlaps` / `repairOverlaps`, and `setOverlapRepairSettings` / `overlapRepairSettings`, validating through throwaway OpenABF objects
- [x] Task 3.5: In `compute()`, when repair is on, run `RepairOverlaps` with the configured objects, then check again. Handle failure (keep the LSCM layout), `SolverException` from the repair (keep the LSCM layout) and `SolverException` from relaxation (keep the repaired layout), each with a warning. Log repair and relaxation statistics at debug level.
- [x] Task 3.6: Note in the `setSolver` docs that repair always uses `SimplicialLDLT`

### Verification

- [x] All `vc_texturing_ABFOverlapTest` tests pass; `vc_texturing_ABFTest` is unchanged

## Phase 4: CLI, Graph and Docs

### Tasks

- [x] Task 4.1: `vc_render`: add `--uv-repair-overlaps` to the flattening options and pass it to `ABFNode`. Warn and ignore it with `--uv-algorithm 2`.
- [x] Task 4.2: `vc_generate_ppm`: `--uv-repair-overlaps`; `vc_flatten_mesh`: `--repair-overlaps`
- [x] Task 4.3: `ABFNode`: add a `repairOverlaps` port. Save `repairOverlaps` and an `"overlapRepair"` settings object in `serialize_`, and restore both behind `meta.contains(...)` in `deserialize_`.
- [x] Task 4.4: Add an overlap check and repair section to `docs/pages/flattening.md`
- [x] Task 4.5: Manual check in `vc-dev`:
  - write the helix mesh to OBJ
  - `vc_flatten_mesh` with and without `--repair-overlaps` shows the warning and repairs the layout
  - a `vc_render` graph saved with `--uv-repair-overlaps` contains `"overlapRepair"`
  - a graph saved before this change still loads

### Verification

- [x] Manual checks pass; `--help` shows the new flags

## Final Verification

- [x] All acceptance criteria met
- [x] `ctest` passing (apart from the known `PPMGeneratorTest.RegressionTest` failure)
- [x] `git clang-format develop --diff` clean
- [x] Documentation updated
- [x] PR opened against `develop`: #156 (to be squash-merged, so commits are per task)

---

_Generated by Conductor. Tasks will be marked [~] in progress and [x] complete._
