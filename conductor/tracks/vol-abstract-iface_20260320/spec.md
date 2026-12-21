# Specification: Volume Abstract Interface

**Track ID:** vol-abstract-iface_20260320
**Type:** Refactor
**Created:** 2026-03-20
**Status:** Draft

## Summary

Extract a pure virtual `Volume` base class from the current monolithic concrete `Volume` (TIFF-backed) implementation, and rename the TIFF-specific class to `TIFFVolume`. All existing call sites adopt the base class pointer type.

## Context

The current `Volume` class in `core/include/vc/core/types/Volume.hpp` is simultaneously the public API and the TIFF-slice-stack implementation. Every algorithm, app, and test that samples the volume is coupled to this single backend. Introducing alternative backends (Zarr, HDF5, in-memory) requires a clean interface separation first. This track is the foundation for `vol-zarr-backend_20260320`, `vol-cache-parallel_20260320`, and `texturing-parallel_20260320`.

## Acceptance Criteria

- [ ] A pure virtual `Volume` base class exists in `core/` exposing all public sampling and metadata methods
- [ ] `TIFFVolume` is a concrete subclass of `Volume` containing all existing TIFF/LRU/mmap implementation
- [ ] All existing call sites (apps, texturing, segmentation, graph, utils) use `Volume::Pointer` (base type)
- [ ] `VolumePkg` creates and returns `TIFFVolume` instances as `Volume::Pointer`
- [ ] Sampling (`intensityAt()`, `interpolateAt(p, Interpolation)`) is implemented once, non-virtually, on the base, on top of a virtual block read that each backend implements (a slice for TIFF, a chunk for Zarr). The kernels stay in `Interpolate()` (`vc/core/types/Interpolation.hpp`)
- [ ] Blocks are refcounted handles that own their data or memory mapping, so evicting a block never invalidates one a reader still holds
- [ ] `NeighborhoodGenerator::compute()` is `const`, so one generator can be shared by all threads
- [ ] A multi-threaded sampling benchmark records the cost of each sample through the shared cache, for `vol-cache-parallel_20260320` to choose how to make that cost smaller
- [ ] All existing unit tests pass without modification
- [ ] No behavior change: this is a pure refactor

## Dependencies

- None — this is the root dependency for the parallelism tracks

## Out of Scope

- Adding new Volume backends (see `vol-zarr-backend_20260320`)
- Changing cache behavior or thread-safety semantics (see `vol-cache-parallel_20260320`)
- Parallelizing any algorithm (see `texturing-parallel_20260320`)
- Changing the `.volpkg` on-disk format

## Technical Notes

The current `Volume` public interface to preserve in the abstract base:
- Metadata: `sliceWidth()`, `sliceHeight()`, `numSlices()`, `voxelSize()`, `bounds()`
- Sampling: `getSliceData(int)`, `getSliceDataCopy(int)`, `intensityAt(x,y,z)`, `interpolateAt(x,y,z)`, `reslice(...)`
- Cache control: `setCacheSize()`, `setCacheMemoryInBytes()` — consider whether these belong on the base or only on `TIFFVolume`

**Sampling design** (from #164, which added `Interpolation` and `Interpolate()`):

- The kernels (nearest, trilinear, quadratic and cubic B-spline) live in `Interpolate(p, i, size, getSlice)` in `vc/core/types/Interpolation.hpp`, independent of where voxels come from. `Volume::interpolateAt()` calls it with its slice cache. A Zarr chunk isn't a slice, so the block read will need `Interpolate()` to take blocks instead of whole slices. Change only how it gets voxels, not the kernels.
- Blocks need to be refcounted. Today `OnEvict` refuses to evict a slice that is still referenced only when the slice was read into memory. Memory-mapped slices (the default for uncompressed TIFFs) wrap the mapping without a refcount, so eviction can unmap a slice a reader still holds. That's why `Interpolate()` releases each slice before fetching the next. A handle that owns the mapping fixes this for every reader: eviction drops only the cache's reference.
- Each sample goes through the shared cache once per slice it touches: once for nearest, twice for trilinear, 3 times for quadratic and 4 times for cubic. In #164, a prototype that let each thread keep its last 4 slices made single-threaded texturing 2.5–3× faster, so the lookups, not the kernels, are most of the cost. There are two ways to cut it. `vol-cache-parallel_20260320` decides between them using this track's benchmark:
  1. **Make shared-cache hits cheap.** Hits take an exclusive lock today, to move the slice to the front of the LRU list. An eviction policy whose "touch" is a relaxed atomic store (CLOCK or second chance) lets hits run under a shared lock. Every lookup still costs a hash lookup and atomic updates to the lock and the block's refcount, and threads working on the same slices contend on those.
  2. **Add a per-thread `VolumeAccessor`** that keeps the last few blocks it used, so most samples skip the shared cache. This only helps if each thread's work stays within a few blocks at a time (see `texturing-parallel_20260320`). Otherwise it thrashes and adds overhead. A pinned block can outlive its eviction from the shared cache, so memory can exceed the cache limit by threads × pins × block size. With full slices of a large scan (an 8000×8000 16-bit slice is 128 MB), that is too much unless pins are few (2–4 covers a B-spline's reach in z), count against the cache capacity, or blocks are smaller than a slice.
- Jitter (`NeighborhoodGenerator::setSamplingJitter()`) stays on the generator: it decides where samples go, not how one is computed. It's a pure hash of seed, center and sample index, so it's already thread-safe and independent of the order pixels are computed in.

`Volume::Pointer` is likely already `std::shared_ptr<Volume>` via an ITK-style `using Pointer = std::shared_ptr<Volume>` — verify and preserve this pattern on the base class.

---

_Generated by Conductor. Review and edit as needed._
