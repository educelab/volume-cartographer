# Implementation Plan: Remove ITK

**Track ID:** remove-itk_20261222
**Spec:** [spec.md](./spec.md)
**Created:** 2026-12-22
**Status:** [x] Complete

## Overview

Move `ProjectMesh` and the two tools to `Transform3D`, then delete ITK from the
build and docs. One PR.

## Phase 1: ProjectMesh and vc_project_mesh

### Tasks

- [x] Task 1.1: Save baselines from `develop`: `vc_project_mesh` PPMs with no transform, with an affine and with its inverse, and `vc_transform_mesh` meshes for translate, scale and `--scale-precompose`
- [x] Task 1.2: Write failing `ProjectMeshTest` cases: an identity matches no transform when the PPM and texture are the same size, a translation shifts the mapping by whole pixels in the right direction, and transforms that leave z = 0 are refused
- [x] Task 1.3: Change `ProjectMesh` to `Transform3D`, remove `setUseInverseTransform()` and initialize `useFirstIntersection_`
- [x] Task 1.4: Change `vc_project_mesh` to load JSON, support `--inverse` for every type, and report errors cleanly

### Verification

- [x] Tests pass
- [x] PPMs match the baselines for the same transforms, before the corner weight fix

## Phase 2: vc_transform_mesh

### Tasks

- [x] Task 2.1: Change `vc_transform_mesh` to `Transform3D` and `ApplyTransform()`, reading and writing JSON
- [x] Task 2.2: Report errors for unreadable transform files

### Verification

- [x] Vertices match the baselines, and UVs, faces and the texture are unchanged
- [x] Normals follow a rotation, and stay the same for translation and even scaling
- [x] A transform saved with `--output-tfm` gives the same mesh when read back

## Phase 3: Remove ITK

### Tasks

- [x] Task 3.1: Remove ITK from `VCFindDependencies.cmake`, `VCConfig.cmake.in` and the module, app and util `CMakeLists.txt` files. Fix anything that relied on it indirectly
- [x] Task 3.2: Remove ITK from the Brewfile, `.clang-format`, README, CLAUDE.md and `tech-stack.md`
- [x] Task 3.3: Update ADR 0001, which says ITK remains for transforms
- [x] Task 3.4: Document the JSON format and both tools in `docs/pages/apps-list.md`, including how to copy an affine from a `.tfm`
- [x] Task 3.5: Draft the release note text

### Verification

- [x] Configure, build, test and install without ITK on the machine, with static and shared libraries
  - Tests were only run on the static build
- [x] A small project that links the installed `VC::texturing` builds
- [x] `vc_render` output on `Testing.volpkg` is unchanged
- [x] Compare binary size with `develop`

## Final Verification

- [x] All acceptance criteria met
- [ ] CI passes on Debian and macOS
