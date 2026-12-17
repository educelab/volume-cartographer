# Specification: Manifold-Safe ACVD Resampling

**Track ID:** acvd-manifold_20261202
**Type:** Bug
**Created:** 2026-12-02
**Status:** Draft
**GitHub Issue:** #151

## Summary

`vc_render --enable-mesh-resampling` can turn a manifold input mesh into a non-manifold one, and ABF then throws or segfaults. Add a manifold cleanup after resampling and make flattening fail with a clear error instead of crashing.

## Context

Came out of rendering fitted surface meshes from an external segmentation tool. The workaround today is done outside VC: render once to dump `--intermediate-mesh`, manifoldise in Python, render again. That costs a throwaway texturing pass (about 20 min on the full-roll mesh). The input meshes are clean: one component, edge- and vertex-manifold. The fix belongs in VC.

## Problem Description

ACVD clusters collapse boundary features about one cluster wide (a small hole, a thin neck, the tip of a narrow slit) into **bowtie vertices**: two fans of faces meeting only at that vertex. The full-roll mesh also has 6 edges used by more than two faces. No winding flips have been seen.

| mesh | ACVD output | bowties |
|---|---|---|
| crop, factor 50 | 51,869 verts | 3 |
| crop, factor 200 | 207,545 verts | 0 |
| full roll, factor 200 | 2,715,687 verts | 113 |

A higher `--mesh-resample-factor` helps but doesn't guarantee anything.

ABF then fails in one of three ways:
- `OpenABF::MeshException: Cannot update mesh boundary along edge [a, b] ...` (from `hem->update_boundary()`)
- `Winding order cannot be fixed for face with vids=[...]`
- SIGSEGV inside `OpenABF::HalfEdgeMesh::insert_face_` (full-roll mesh, factor 50)

`AngleBasedFlattening::compute()` checks `OpenABF::IsManifold(hem)` only after `insert_face` / `update_boundary`, so the check never fires. `vc_flatten_mesh` doesn't catch the exception at all.

### Repro (no volume needed)

```
vc_flatten_mesh -i crop_acvd.obj -o flat.obj
#  -> uncaught OpenABF::MeshException ... edge [3090, 3092]
vc_flatten_mesh -i crop_clean.obj -o flat.obj
#  -> OK (same mesh after cleanup: 8 faces removed)
```

`crop_acvd.obj` is vc_render's own ACVD output (factor 50, saved with `--intermediate-mesh`) from a crop mesh which is manifold going in. These meshes are not in the repository yet: a small bowtie fixture needs to be added with the regression test. For the full pipeline, render the input mesh with `--enable-mesh-resampling --save-graph 0`.

## Acceptance Criteria

- [x] A `meshing::` cleanup class removes degenerate faces, faces on edges used by more than 2 faces, and faces touching a non-manifold vertex (repeated until stable), keeps the largest connected component, re-orients consistently, and drops unreferenced vertices
- [x] The cleanup reports how many faces it removed
- [x] A graph node wraps it, and `vc_render` runs it after resampling and post-smoothing, before the intermediate-mesh writer, on by default with an opt-out flag (skipped for orthographic projection, which doesn't need it)
- [x] `vc_render --enable-mesh-resampling` on the crop mesh (factor 50) flattens without a second pass
- [x] `AngleBasedFlattening::compute()` reports a non-manifold input as the existing "Input mesh is not manifold." error (naming the offending vertex where possible) and never segfaults on bowtie input
- [x] `vc_flatten_mesh` catches and reports the error instead of terminating on an uncaught exception
- [x] A manifold mesh passes through the cleanup unchanged

## Dependencies

None.

## Reference Implementation

The external Python cleanup, which has worked on every mesh so far (a pymeshlab version of the same idea also exists):

1. Drop degenerate faces (repeated vertex ids).
2. Repeat until stable: drop faces on edges used by more than 2 faces, and faces touching a non-manifold vertex. Usually one pass. On the full roll it removed 1,466 of 5,367,368 faces.
3. Keep the largest connected component, since ABF wants one disk.
4. Re-orient consistently (BFS over the face adjacency), then drop unreferenced vertices.

## Out of Scope

- Input-side tidying (opening boundaries, small-hole inpainting) in the tool that produces the meshes: it reduces bowties but can't remove them
- A `--resample-only` mode for `vc_render` (skip flatten/texture). With `--uv-algorithm 2` plus `--intermediate-mesh` there is no way to stop after writing the mesh, which would have made the workaround cheap. Unnecessary once the cleanup exists
- Fixing ACVD itself

## Technical Notes

- Suggested shape: a `meshing::` class (e.g. `RemoveNonManifold` or `ManifoldCleanup`) plus a graph node
- Default behavior: on whenever resampling runs, with an opt-out flag. The alternative considered was an opt-in flag such as `--mesh-resample-cleanup`, a smaller behavior change
- Insert the node in `Render.cpp`'s `///// Resample and smooth the mesh /////` block so `--intermediate-mesh` saves what actually gets flattened
- The `insert_face_` segfault doesn't throw first, so the clean failure needs a pre-check on the ITK mesh (bowtie vertices, edge use count) before the half-edge mesh is built
- Build and test in Docker (`ghcr.io/educelab/ci-docker:static.13.0`)

---

_Generated by Conductor. Review and edit as needed._
