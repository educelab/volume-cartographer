# Specification: Adopt educelab::Mesh as the Canonical Mesh Type

**Track ID:** educelab-mesh_20261221
**Type:** Refactor
**Created:** 2026-12-21
**Status:** Draft
**GitHub Issue:** #139

## Summary

Make libcore's `educelab::Mesh` volume-cartographer's canonical mesh type,
replacing `ITKMesh` across the libraries, graph nodes, apps and utils. Convert
to VTK, OpenABF, ACVD or bvh types only where an algorithm needs them,
following registration-toolkit#14.

## Context

volume-cartographer uses ITK almost entirely for its mesh class. Apart from
that, it uses only `itk::Vector` math and a few transforms. `itk::Mesh` is heavy
to link and awkward to extend, and every mesh crossing into VTK, OpenABF, ACVD
or bvh goes through hand-written converters. libcore's `Mesh` is small, already
a required dependency, and maintained by EduceLab, so it can change to fit what
we need. It also brings OBJ and PLY I/O and a per-wedge `UVMap`. Using it here
matches registration-toolkit (RT#14), so meshes can move between the two
toolkits without converting. After this track, the only ITK left is the
transform code, which a follow-up issue covers.

## Acceptance Criteria

- [ ] `volcart::Mesh` (= `educelab::Mesh<double,3,WithNormal>`) is the only
      in-memory mesh type. `ITKMesh.hpp`, the unused `QuadEdgeMesh.hpp`,
      `DeepCopy` and every `ITK*` mesh typedef are deleted.
- [ ] `volcart::UVMap` publicly inherits `educelab::UVMap<double,2,WithChart>`
      and keeps the existing `Ratio`. UVs are top-left in memory, and the
      `Origin` enum is removed, with the OBJ v-flip done at I/O. An OBJ whose
      vertices carry different `vt` values in different faces keeps those seams
      when read and written back.
- [ ] `.uvm` files are written as version 2. Version-1 files are per-vertex,
      so reading one requires the mesh's faces, and converts exactly with them.
      The Rotate, Flip and Align UV-map graph nodes have no mesh when loading,
      so they treat a v1 cache as missing and recompute it (ADR 0002).
- [ ] Vertex normals stay area-weighted: `CalculateNormals` keeps its current
      maths.
- [ ] `vc_render` on a copy of `Testing.volpkg` matches a baseline captured
      before any change. The TIF and PPM match exactly. The OBJ has the same
      vertices, faces, UVs and normals, to its printed precision.
- [ ] A render graph cached by the current code (OBJ files and v1 `.uvm`)
      reloads and re-renders with the new code.
- [ ] The graph cache bug is fixed: flattening nodes serialize `meta["mesh"]`
      but deserialize `meta["uvMesh"]`. After the fix, a flattened mesh is
      restored from the cache.
- [ ] Every existing mesh test is ported and passes. New tests cover libcore
      OBJ/PLY round trips through `MeshIO`, the `.uvm` v1→v2 conversion, and the
      VTK, OpenABF, bvh and ACVD converters.
- [ ] ITK is linked only by targets that use ITK transforms. The `ITKMesh` and
      `ITKQuadEdgeMesh` components are dropped from `find_package`, along with
      the unused `ITKTransform` link from `vc_meshing`.
- [ ] `CONTEXT.md` and ADRs exist under `docs/adr/`, and `docs/adr` is in
      `DOXYGEN_EXCLUDE`.
- [ ] A follow-up GitHub issue lists the remaining ITK uses with file and line,
      and links #139.

## Dependencies

- libcore v0.3.0-rc.3. CI workflows and the Dockerfile currently pin rc.1 and
  are bumped to rc.3. A final v0.3.0 release isn't required for this track.
- No conductor track dependencies.

## Out of Scope

- Removing ITK transforms (`vc_transform_mesh`, `vc_project_mesh`,
  `ProjectMesh::setTransform`). They go on the follow-up issue.
- Angle-weighted vertex normals. Follow-up issue, decided on a measured
  comparison.
- Switching from double to float. A library-wide question.
- One texture per chart (RT#21). The `WithChart` trait leaves room for it later.
- Replacing `SimpleMesh` (it isn't an ITK type).
- Python bindings: they don't expose meshes, so no change is needed.
- A volpkg format version bump: meshes stay OBJ, and `.uvm` versions itself.

## Technical Notes

- Phases each compile and pass tests. A temporary `ITKMesh`↔`Mesh` converter at
  the edge of each unported module lives only on the feature branch, and the
  last phase deletes it. One PR.
- Phase order: baseline capture and core types/I/O; meshing; texturing;
  graph/apps/utils/examples; deletion and ITK audit.
- `MeshIO::ReadMesh`/`WriteMesh` wrap libcore's `read_mesh`/`write_mesh` and
  also handle the v-flip and texture image writing, as RT does.
  volume-cartographer's own OBJ/PLY readers and writers are deleted. Textured
  PLY output keeps today's behaviour of sampling the texture into per-vertex
  colours.
- Renames: `ITK2VTK`/`VTK2ITK` become `MeshToVTK`/`VTKToMesh`, `UVMapToITKMesh`
  becomes `UVMapToMesh`, and `ShapePrimitive::itkMesh()` becomes `mesh()`. The
  golden test files are renamed to match.
- smgl node class names, port names and serialized keys **don't change**, so
  graphs saved in existing volpkgs still load. The one exception is the cache
  key fix above, and the code still reads the old key.
- ADRs (mirroring RT): 0001, `educelab::Mesh` is canonical, `ITKMesh` removed,
  area-weighted normals kept; 0002, `volcart::UVMap` subclasses libcore's
  per-wedge `UVMap` in double precision, with `.uvm` v2.
- Release: v2.29.

---

_Generated by Conductor. Review and edit as needed._
