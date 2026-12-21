---
status: accepted
---

# volcart::UVMap subclasses libcore's per-wedge UVMap

`volcart::UVMap` publicly inherits
`educelab::UVMap<double, 2, educelab::traits::WithChart>` and adds the existing
`Ratio` (the width, height and aspect of texture space), which sizes the images
generated from the map.

The old `volcart::UVMap` stored one UV per vertex, so a vertex could not carry
different UVs in different faces, and an OBJ with UV seams lost them on reading.
libcore's map stores a pool of UVs plus a pool index for each face corner
(wedge), which keeps seams. libcore's mesh I/O takes the map as a template
reference, so the subclass passes through `read_mesh` and `write_mesh` unchanged.

## Considered Options

- **Public inheritance plus `Ratio` (chosen).** Mirrors registration-toolkit's
  `rt::UVMap`. libcore's map has no per-map metadata, so `Ratio` has no other
  home.
- **Composition.** Rejected: every libcore I/O call would need to unwrap the
  map, and every method would need forwarding.
- **`float` UVs, as in registration-toolkit.** Rejected: PPMs generated from the
  map would change. Precision follows the mesh (ADR 0001).

## Consequences

- UVs are top-left in memory, with `v` increasing down the image rows. The
  `Origin` enum is removed, and `MeshIO` flips `v` when reading and writing OBJ.
- Copying a `volcart::UVMap` into an `educelab::UVMap` by value drops `Ratio`.
  libcore only takes maps by template reference, so this can happen only in our
  own code. The base destructor isn't virtual, which is safe because nothing
  deletes through a base pointer.
- The `.uvm` graph-cache format is rewritten as version 2: the UV pool, the
  wedge table, each UV's chart and `Ratio`.

## Reading version-1 `.uvm` files

Version-1 files are per-vertex and hold no faces, so building wedges from one
needs the mesh's faces. Reading a v1 file therefore requires the faces, and
converts exactly when given them. The flattening graph nodes cache their mesh
beside the map, so their caches convert exactly. The Rotate, Flip and Align
UV-map nodes have no mesh when they load their cache, and their ports don't
change, so they treat a v1 cache as missing and recompute it from their inputs.
That is cheap and deterministic.

We rejected two alternatives:

- **Load the pool now and fill wedges later.** Every consumer that pairs a map
  with a mesh would have to handle a map with no wedges yet.
- **Upgrade caches offline only.** Old caches would fail to load until
  upgraded.
