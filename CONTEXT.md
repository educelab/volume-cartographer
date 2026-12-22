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

### Segmentation

**Chain segmentation**:
Segmentation that moves a curve through the volume one step at a time, computing
each slice from the one before it. Other kinds, such as region growing, don't
follow the rules for runs below.

**Supervised end**:
An end of a chain segmentation run whose curve is given as input, so the result
is guaranteed to meet it. An unsupervised end is wherever the run stops.

**One-ended run**:
A chain segmentation run from one supervised curve to a target slice, in either
direction. See ADR 0003 for what happens to existing slices.
_Avoid_: new segmentation

**Two-ended run**:
A chain segmentation run between two supervised curves. The optical flow API
calls this re-segmentation.
_Avoid_: re-segmentation, outside of that API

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
