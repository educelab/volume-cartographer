# Volume Cartographer

Tools for virtual unwrapping: turning CT scans of damaged scrolls and documents
into flat, readable texture images. Surfaces are segmented from a volume, meshed,
flattened into texture space and textured from the volume.

## Language

### Surfaces

**Mesh**:
A triangulated 3D surface with a normal at each vertex. There is one canonical
mesh representation; other representations exist only at the boundary of an
algorithm that requires them.

### Texture space

**UV Map**:
A per-corner (per-wedge) mapping from a mesh face's vertices into 2D texture
space. A single vertex may carry different UV coordinates in adjacent faces
(a UV seam).
_Avoid_: per-vertex UVs, texture coordinates

**UV origin**:
The corner of texture space that UV coordinate `(0,0)` refers to. In memory it
is always the top-left corner, so `v` increases downward with image rows. File
formats that use another corner, such as OBJ's bottom-left, are converted when
read or written.
_Avoid_: storage origin

**Chart**:
A contiguous region of a UV Map backed by a single texture image. A multi-chart
mesh partitions its faces across several texture images.
