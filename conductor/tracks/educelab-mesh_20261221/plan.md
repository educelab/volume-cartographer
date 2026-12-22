# Implementation Plan: Adopt educelab::Mesh as the Canonical Mesh Type

**Track ID:** educelab-mesh_20261221
**Spec:** [spec.md](./spec.md)
**Created:** 2026-12-21
**Status:** [x] Complete

## Overview

Swap `ITKMesh` for `volcart::Mesh` (`educelab::Mesh<double,3,WithNormal>`)
from the bottom of the module chain up: core, meshing, texturing, then
graph/apps/utils. A temporary `ITKMesh`↔`Mesh` converter at the edge of each
unported module keeps every phase building and passing tests. It exists only
on the feature branch and is deleted in the last phase. A `vc_render` baseline
captured before any change is the end-to-end check.

## Phase 1: Baseline, Dependencies and Domain Docs

### Tasks

- [x] Task 1.1: On current `develop`, run `vc_render` on a copy of `Testing.volpkg` (`-s local-reslice-particle-sim`). Keep the OBJ, TIF, PPM and the render cache, including its v1 `.uvm` files, outside the repo. Record the location and the TIF/PPM SHA-256s in this plan
  - Location: `~/temp/vc-educelab-mesh-baseline/` (built from `e74cda61` in the `vc-dev` arm64 container, RelWithDebInfo). Command: `vc_render -v Testing.volpkg -s local-reslice-particle-sim -o out.obj --output-ppm out.ppm`. The cache is `Testing.volpkg/renders/20261221180528/`. Two runs gave identical files
  - `out.tif`: `0e5cae1899ea6e55cb3006249e00111b9f5689348eda9daa78da361f74eb5329`
  - `out.ppm`: `a138bd4611182b9da2879c3b7cddcbf2d35f939444b64ca4b2f23ea96a3aabba`
  - `out.obj`: `805435b5eb80299336720afb870a41fefb77623cc675efe994c64c49528a82b1`
- [x] Task 1.2: Bump the libcore pin from v0.3.0-rc.1 to rc.3 in the CI workflows and the Dockerfile
- [x] Task 1.3: Commit `CONTEXT.md`. Write ADR 0001 (`educelab::Mesh` is canonical, `ITKMesh` removed, area-weighted normals kept) and ADR 0002 (`volcart::UVMap` subclasses libcore's per-wedge `UVMap` in double precision; `.uvm` v2). Add `docs/adr` to `DOXYGEN_EXCLUDE`

### Verification

- [x] Baseline recorded; CI is green on rc.3; the `docs` target builds without the ADRs
  - Approved 2026-12-21. CI run 50867837018 passed: Linux on rc.3, macOS on rc.2 until educelab/homebrew-code#23 publishes rc.3

## Phase 2: Core Types and Mesh I/O

### Tasks

- [x] Task 2.1: Write failing tests for `volcart::Mesh` and the temporary converter: an `ITKMesh` → `Mesh` → `ITKMesh` round trip keeps vertices, faces, winding and normals
- [x] Task 2.2: Add `vc/core/types/Mesh.hpp` (the alias) and the temporary converter
- [x] Task 2.3: Port `UVMapTest` to per-wedge UVs and write failing tests for seams (one vertex, different UVs per face), a preserved `Ratio`, and no `Origin`
- [x] Task 2.4: Make `volcart::UVMap` subclass `educelab::UVMap<double,2,WithChart>`. Port `UVMap::Plot` and `AlignToAxis` to `Mesh`
  - Tasks 2.3–2.6 landed as one commit: `UVMapIO` can't compile against the old map, and every per-vertex caller (PPMGenerator, flattening, UVMapToITKMesh, graph, examples) had to move to face/corner lookups to keep the tree building
- [x] Task 2.5: Write failing `.uvm` tests: a v2 round trip, plus loading a v1 fixture that converts exactly (taken from the Task 1.1 cache)
- [x] Task 2.6: Implement `.uvm` v2 writing and v1 conversion on load
- [x] Task 2.7: Port the OBJ/PLY reader and writer tests to `MeshIO` and write failing tests for: OBJ seam round trip, the v-flip, normals, writing the texture image and MTL, and textured PLY written as per-vertex colours
- [x] Task 2.8: Turn `MeshIO::ReadMesh`/`WriteMesh` into wrappers over libcore's `read_mesh`/`write_mesh` and delete volume-cartographer's own OBJ/PLY readers and writers. Port `TexturedMesh`, `ApplyTransform`, `MeshMath`, `ShapePrimitive::mesh()` and the `ManifoldFixtures`
  - Tasks 2.7–2.8 landed as one commit: the new tests need the `Mesh`-based `MeshIO`
  - libcore reads OBJ `vt` values as `float`, so UVs read back from an OBJ match to float precision. The OBJ writer now prints full precision, and the MTL is libcore's two-line `newmtl material0`/`map_Kd`
  - `ReadMesh` sets the UV map's ratio from the texture, as `OBJReader` did. A test covers it

### Verification

- [x] Core tests pass; the whole tree builds and every test passes with the converter in place
  - Recorded 2026-12-21 while the user was away; awaiting their review. The whole tree builds with examples on. ctest: 52/53 pass; the only failure is `PPMGeneratorTest.RegressionTest`, which also fails on `develop` in the arm64 container
  - `vc_render` on a copy of `Testing.volpkg`: `out.tif`, `out.ppm`, `out_cellmap.tif` and `out_mask.png` match the baseline byte for byte. `out.obj` has the same 4595 vertices, UVs and normals to the old 6 significant digits (max differences 5e-4, 5e-7, 5e-7) and identical face lines
  - Smoke-tested `vc_flatten_mesh`, `vc_retexture_mesh`, `vc_uv2mesh` and `vc_convert_pointset` (PLY with colours, and back)

## Phase 3: Meshing

### Tasks

- [x] Task 3.1: Port the meshing tests to `Mesh`: normals, smoothing, scaling, resampling, the manifold and non-manifold checks, the ordered mesher and orient normals
  - Done with Tasks 3.2–3.5: each task's commit ports the tests for the code it moves
- [x] Task 3.2: Rename `ITK2VTK`/`VTK2ITK` to `MeshToVTK`/`VTKToMesh`, along with their tests and golden files, then port them
  - VTK points keep VTK's default `float` storage, as `ITK2VTK` did, so ACVD and the VTK smoothers see the same input and `vc_render` output doesn't change
  - Also fixed `vc_surface_area` (`SurfArea.cpp`), where a structured binding shadowed the loaded mesh
- [x] Task 3.3: Port `CalculateNormals` (area weighting unchanged), `OrientNormals`, `ScaleMesh`, `LaplacianSmooth`, `OrderedPointSetMesher` and `OrderedResampling`
  - `LaplacianSmooth` had no test; `LaplacianSmoothTest` is new
- [x] Task 3.4: Port `SmoothNormals`: replace `ITKPointsLocator`'s radius search with a VTK point locator and check that the neighbour sets match the old ones (neighbour order may differ, so compare normals within a tolerance)
  - The neighbour sets don't all match. ITK's k-d tree dropped some vertices lying exactly on the radius, and `vtkPointLocator` misses others. The port searches slightly wider and keeps every vertex within the radius, allowing for rounding, so on-radius neighbours always count. A brute-force test pins this
  - Old and new normals are identical for the Plane, Cube and Sphere shapes. Arch (7 of 100 vertices, up to 0.006) and Cone (22 of 50, up to 0.023) change, so their golden files were regenerated. Nothing outside the example and its test calls `SmoothNormals`
- [x] Task 3.5: Port `ACVD` (through `MeshToVTK`), `ManifoldCleanup`, `NonManifold` and `FaceConnectivity`. Rename `UVMapToITKMesh` to `UVMapToMesh`
  - `ManifoldCleanupTest.MissingVertex` is now `OutOfRangeVertex`: a `Mesh` face can't have an unset corner. `GetFaces` throws on a face that isn't a triangle

### Verification

- [x] Meshing tests pass; the whole tree builds and every test passes
  - Recorded 2026-12-21 while the user was away; awaiting their review. Nothing in `meshing/` uses `ITKMesh` any more. The whole tree builds, including the Qt GUIs and examples. ctest: 53/54 pass; the only failure is the known `PPMGeneratorTest.RegressionTest`
  - `vc_render` on a copy of `Testing.volpkg` (which runs ACVD and the manifold cleanup): `out.tif`, `out.ppm`, `out_cellmap.tif` and `out_mask.png` match the baseline byte for byte, and `out.obj` matches as in Phase 2

## Phase 4: Texturing

### Tasks

- [x] Task 4.1: Port the texturing tests: ABF, ABFOverlap, ABFManifold, SurfaceClearance, FlatteningError and PPMGenerator
  - Done with Tasks 4.2–4.3: each commit ports the tests for the code it moves
- [x] Task 4.2: Port `AngleBasedFlattening`: convert between `Mesh` and OpenABF and write per-wedge UVs. Port `OrthographicProjectionFlattening` and `FlatteningError`
  - The flattened mesh keeps the input's vertices and faces, so `getUVMap()` still builds the per-wedge map from vertex positions
- [x] Task 4.3: Port `PPMGenerator` and `ProjectMesh` (`Mesh` to bvh, per-corner UV lookup), `AlignmentMarkerGenerator` and `SurfaceClearance`
  - `AlignmentMarkerGenerator` already took `Mesh` through `TexturedMesh` (Task 2.8) and `UVMapToMesh` (Task 3.5)
  - `ProjectMesh` still reads triangle positions and normals back from its VTK copy, which stores `float` points. That's unchanged, to keep its output the same

### Verification

- [x] Texturing tests pass; the whole tree builds and every test passes
  - Recorded 2026-12-21 while the user was away; awaiting their review. Nothing in `texturing/` uses `ITKMesh` any more. The whole tree builds, GUIs and examples included. ctest: 53/54 pass; the only failure is the known `PPMGeneratorTest.RegressionTest`
  - `vc_render` on a copy of `Testing.volpkg`: `out.tif`, `out.ppm`, `out_cellmap.tif` and `out_mask.png` match the baseline byte for byte
  - Smoke-tested orthographic flattening (`vc_render --uv-algorithm 2`), `vc_flatten_mesh`, `vc_generate_ppm`, `vc_project_mesh` and `vc_render_from_ppm --clearance-mesh`

## Phase 5: Graph, Apps, Utils and Examples

### Tasks

- [x] Task 5.1: Move graph ports to `Mesh::Pointer` without changing node class names, port names or serialized keys. Fix the flattening nodes' `mesh`/`uvMesh` cache key so it still reads the old key
  - Old caches only ever wrote `mesh`, so the nodes now read `mesh`, before the UV map, so that a v1 map converts with its faces. The Rotate, Flip and Align nodes leave a v1 cache unloaded (ADR 0002); the new `io::UVMapFileVersion()` tells a v1 file from a damaged one
- [x] Task 5.2: Port the apps (Render, GeneratePPM, Mesher, RenderFromPPM, ProjectMesh, Canny, Projection, VC), the 10 utils and the examples
  - Most callers moved with the code they call, in Phases 2–4. This task ported `vc_transform_mesh`, which now applies its ITK transform per vertex (normals unchanged, as before), and the last example
- [x] Task 5.3: End to end: compare `vc_render` output with the Task 1.1 baseline (identical TIF and PPM; OBJ equal to its printed precision). Reload the old render cache and re-render it
  - `out.tif`, `out.ppm`, `out_cellmap.tif` and `out_mask.png` match byte for byte. `out.obj` has the same faces, and every position, UV and normal is within 5e-6 relative of the baseline's 6-digit values
  - The baseline's render cache (written by `develop`) loads: the ABF node restores its flat mesh (the cache-key fix) and converts its v1 UV map with it, and the Align node skips its v1 map. Re-running Align from its restored inputs and generating the PPM gives a PPM identical to the one `develop` builds from the same cache. Neither matches the original render exactly, because `develop` cached meshes with 6 significant digits. Saving the graph again rewrites the UV map as v2. The programs are in `~/temp/vc-educelab-mesh-pending/verification/`
- [x] Task 5.4: Update `docs/pages/` wherever user-visible behaviour or tool output changed
  - `apps-list.md`: OBJ precision, the MTL and UV seams. `graphs.md`: how old render caches load

### Verification

- [x] Baseline comparison passes; the old cache reloads; the whole tree builds and every test passes
  - Recorded 2026-12-21 while the user was away; awaiting their review. ctest: 53/54 pass; the only failure is the known `PPMGeneratorTest.RegressionTest`. No app, util, example or graph node uses `ITKMesh`

## Phase 6: Removal and ITK Audit

### Tasks

- [x] Task 6.1: Delete `ITKMesh.hpp`/`.cpp`, `QuadEdgeMesh.hpp`, `DeepCopy` and the temporary converter
  - `ShapePrimitive::itkMesh()` and the `ITKMesh` overload of `ApplyTransform` went too
- [x] Task 6.2: In CMake, drop the `ITKMesh` and `ITKQuadEdgeMesh` components, link ITK only from targets that use ITK transforms, and remove `vc_meshing`'s `ITKTransform` link. Update `VCConfig.cmake.in` and the ITK row in `tech-stack.md`
  - `vc_core` and `vc_meshing` no longer link ITK. `vc_texturing` links `ITKTransform` publicly, because `ProjectMesh.hpp` exposes ITK transform types, so its users still get ITK
- [x] Task 6.3: Audit the remaining ITK uses and file a follow-up issue that links #139. It lists the transforms with file and line, plus angle-weighted normals, the float question and RT#21 charts
  - Filed as #172. The audit also fixed two stale comments
- [x] Task 6.4: Run `git clang-format develop` and the full `ctest`
  - Checking the spec found no tests for ACVD and `ProjectMesh`, or for `PPMGenerator` reading each corner's UV. They are added here. ACVD's test compares with `develop`'s output for the same input. Its anisotropic mode crashes on `develop` as well as here, so only isotropic is tested

### Verification

- [x] No `ITKMesh` or `itk::Mesh` references remain; build and tests pass; follow-up issue filed
  - Recorded 2026-12-21 while the user was away; awaiting their review. No `ITKMesh`, `itk::Mesh`, `QuadEdgeMesh` or `DeepCopy` remains outside the docs that describe the change. ctest: 55/56 pass; the only failure is the known `PPMGeneratorTest.RegressionTest`. The follow-up issue is #172

## Final Verification

- [x] All acceptance criteria met
  - All met; the follow-up issue is #172
- [x] Tests passing
  - Everything except `PPMGeneratorTest.RegressionTest`, which also fails on `develop` in the arm64 CI container
- [x] Documentation updated (if applicable)
  - `docs/pages/apps-list.md`, `docs/pages/graphs.md`, `CLAUDE.md`, `conductor/tech-stack.md`, `CONTEXT.md` and ADRs 0001–0002
- [x] Ready for review
  - Phases 2–6 were done while the user was away. Their verifications are recorded above and await the user's review
- [x] PR opened against `develop`: #171
  - Changes from review: `graph/src/CacheIO.hpp` is gone (the version 1 check is private to `graph/src/core.cpp`), and `PPMGenerator`'s unreachable missing-normal check is removed. The cache reload check gives the same PPM as before
  - The ACVD test compares with `develop`'s saved mesh, except on libc++, where `std::shuffle` differs (educelab/acvd#4). The property checks run everywhere
  - `VCConfig.cmake.in` no longer includes `VTK_USE_FILE`, so `find_package(VC)` works again for installed builds. The anisotropic ACVD crash is #173

---

_Generated by Conductor. Tasks will be marked [~] in progress and [x] complete._
