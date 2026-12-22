---
status: accepted
---

# educelab::Mesh is the canonical mesh type; ITKMesh is removed

volume-cartographer used `itk::Mesh` (`volcart::ITKMesh`) as its in-memory mesh
everywhere. Apart from that class, it uses ITK only for `itk::Vector` maths and
a few transforms. We adopt libcore's mesh as the single canonical type:

```cpp
using volcart::Mesh = educelab::Mesh<double, 3, educelab::traits::WithNormal>;
```

`ITKMesh.hpp`, the unused `QuadEdgeMesh.hpp`, `DeepCopy` and every `ITK*` mesh
typedef are deleted. VTK, OpenABF, ACVD and bvh types appear only inside the
algorithms that need them, behind converters such as `MeshToVTK` and
`VTKToMesh`.

`itk::Mesh` is heavy to link and awkward to extend, and every mesh crossing into
VTK, OpenABF, ACVD or bvh went through a hand-written converter. libcore is
already a required dependency, is maintained by EduceLab so it can change to fit
our needs, and brings OBJ and PLY I/O and a per-wedge `UVMap` (see ADR 0002).
registration-toolkit made the same move (registration-toolkit#14), so meshes now
pass between the two toolkits without conversion.

## Considered Options

- **Full migration to `educelab::Mesh` (chosen).**
- **Keep `ITKMesh` and adapt it to libcore's I/O.** Rejected: keeps a heavy
  dependency for a container type, and two mesh types to maintain.
- **`float` coordinates, as libcore's `Mesh3f`.** Rejected for now: `ITKMesh`
  is double precision, and a switch would change every output. Whether the
  library should move to `float` is a separate question.

## Consequences

- Vertex normals stay **area-weighted**. `CalculateNormals` keeps its current
  maths instead of using libcore's angle-weighted `vertex_normal()`, which
  registration-toolkit adopted. Changing the weighting would shift textures on
  irregular triangulations, so it waits for a measured comparison.
- `vc_render` output on `Testing.volpkg` stays identical to that of the ITK
  version, which is how the migration is checked end to end.
- smgl node class names, port names and serialized keys don't change, so render
  graphs saved in existing volume packages still load.
- The public library API no longer exposes `ITKMesh`, so code built against
  `VC::core`, `VC::meshing` or `VC::texturing` must be updated.
- ITK remains only for transforms (`vc_transform_mesh`, `vc_project_mesh` and
  `ProjectMesh::setTransform`), which a follow-up issue covers.
