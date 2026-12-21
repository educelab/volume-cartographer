# Tech Stack — Volume Cartographer

## Primary Languages

- **C++17** — Core library, all algorithm modules, CLI tools, Qt6 GUI
- **Python 3** — Optional bindings via pybind11 (`VC_BUILD_PYTHON_BINDINGS=ON`)

## Build System

- **CMake** (minimum version per `CMakeLists.txt`) with **Ninja** recommended for development
- In-source dependencies fetched via `FetchContent` (see below)

## GUI

- **Qt6** — Desktop application (`VC.app`, `apps/VC/`)

## Core Dependencies

| Library | Role |
|---------|------|
| ITK | Transforms (`ProjectMesh`, `vc_project_mesh`, `vc_transform_mesh`) |
| VTK | Mesh processing, rendering pipeline |
| OpenCV | Image processing utilities |
| Boost | General utilities |
| Eigen | Linear algebra |
| spdlog | Logging |
| pybind11 | Python bindings |
| smgl | Node-graph pipeline abstraction |
| libcore | Supporting core utilities |

These must be installed before configuring (pybind11 only when building the bindings). smgl and libcore come from the `educelab/code` Homebrew tap or a source build.

## In-Source Dependencies (FetchContent)

| Library | Role |
|---------|------|
| OpenABF | ABF++/LSCM UV flattening |
| bvh | Bounding volume hierarchy |
| ACVD | Anisotropic mesh remeshing |
| indicators | CLI progress bars |
| googletest | Unit testing framework |

## Storage Format

- **`.volpkg`** — Custom directory-based container: JSON metadata (`config.json`) + TIFF slice stacks for volumes, point cloud files for segmentations, PPM files for per-pixel maps.

## Distribution

- **Built from source** via CMake (primary)
- **Homebrew** tap + **GitHub Releases** for macOS prebuilt packages
- **Docker-based CI** (GitHub Actions) producing prebuilt binaries for releases

## CI/CD

- GitHub Actions for build, test, and release workflows
- clang-format is required on all PRs but not checked by GitHub Actions; run `git clang-format develop` locally
