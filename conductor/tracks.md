# Tracks Registry

| Status | Track ID | Title | Created | Updated |
| ------ | -------- | ----- | ------- | ------- |
| [ ] | vol-abstract-iface_20260320 | Volume Abstract Interface | 2026-03-20 | 2026-03-20 |
| [ ] | vol-cache-parallel_20260320 | Volume Cache Parallel Read-Path | 2026-03-20 | 2026-03-20 |
| [ ] | vol-zarr-backend_20260320 | Zarr Volume Backend | 2026-03-20 | 2026-03-20 |
| [ ] | texturing-parallel_20260320 | Parallel PPM Generation & Texturing | 2026-03-20 | 2026-03-20 |
| [x] | acvd-manifold_20261202 | Manifold-Safe ACVD Resampling | 2026-12-02 | 2026-12-17 |
| [x] | abf-overlap-repair_20261215 | ABF UV Overlap Detection and Repair | 2026-12-15 | 2026-12-15 |
| [x] | educelab-mesh_20261221 | Adopt educelab::Mesh as the Canonical Mesh Type | 2026-12-21 | 2026-12-21 |
| [x] | remove-itk_20261222 | Remove ITK | 2026-12-22 | 2026-12-22 |

## Dependency Order

```
vol-abstract-iface_20260320          (no deps — start here)
    ├── vol-cache-parallel_20260320  (depends on abstract iface)
    │       └── texturing-parallel_20260320  (depends on both above)
    └── vol-zarr-backend_20260320    (depends on abstract iface; prefetch phase also needs cache track)

acvd-manifold_20261202               (no deps)
abf-overlap-repair_20261215          (no deps)
educelab-mesh_20261221               (no deps)
remove-itk_20261222                  (no deps)
```
