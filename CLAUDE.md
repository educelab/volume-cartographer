# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

Volume Cartographer is a C++17 toolkit for virtual unwrapping: it turns CT scans of damaged scrolls and documents into flat, readable texture images. It is a stack of libraries (namespace `volcart`) with CLI tools and Qt6 GUIs on top.

## Build and test

```shell
# Configure with tests (off by default), then build
cmake -S . -B build/ -GNinja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DVC_BUILD_TESTS=ON
cmake --build build/

# All tests, or one test binary by name
ctest -V --test-dir build/
ctest -V --test-dir build/ -R vc_core_UVMapTest

# One test case. Run from build/bin: fixtures are opened by relative path
cd build/bin && ./vc_segmentation_LocalResliceParticleSimTest --gtest_filter='*DefaultSegmentationTest'

# Format the branch's changes before a PR
git clang-format develop
```

- `-DVC_BUILD_GUI=OFF` drops the Qt6 requirement along with the GUI apps and `vc_volume_server`/`vc_volume_client`. Other options are at the top of `CMakeLists.txt`.
- On macOS, `brew bundle` installs the dependencies. `opencv@4` is keg-only, so also pass `-DCMAKE_PREFIX_PATH="$(brew --prefix opencv@4)"`.
- ITK, VTK 9, OpenCV, smgl and libcore must already be installed. If they aren't, build in the CI image, `ghcr.io/educelab/ci-docker:static.13.0`. It lacks smgl and libcore, so first run the "Install smgl and libcore" step from `.github/workflows/unit_tests.yml`.
- OpenABF, ACVD, bvh, indicators and googletest are fetched at configure time. All but googletest are pinned in `cmake/Build*.cmake`.

## Repository layout

| Path | Contents |
|------|----------|
| `core/`, `meshing/`, `segmentation/`, `texturing/`, `graph/` | The libraries, each built as `VC::<module>` |
| `testing/` | `VC::testing` helper library **and the shared test data**, including `Testing.volpkg` |
| `app_support/` | Shared CLI code (`VC::app_support`) and Qt code (`VC::gui_support`) |
| `apps/` | Main programs. CLI sources are in `apps/src/`; GUIs are in `apps/VC`, `apps/Canny` and `apps/Projection` |
| `utils/src/` | Smaller CLI tools, such as `vc_flatten_mesh` and `vc_ppm_tool` |
| `utils/scripts/` | Python and shell developer scripts |
| `examples/` | Small programs showing library use (`-DVC_BUILD_EXAMPLES=ON`) |
| `python/`, `core/python/` | pybind11 bindings |
| `docs/pages/` | User docs. `apps-list.md` describes each program; `flattening.md` covers the flattening options |
| `conductor/` | Specs, plans and workflow for tracked features |
| `vc-deps/` | Optional submodule for building dependencies; usually empty |

Inside a library, headers are in `<module>/include/vc/<module>/` (included as `"vc/core/types/Volume.hpp"`), sources in `<module>/src/`, and tests in `<module>/test/` with their data in `<module>/test/res/`.

Source and test files are listed by hand in each `CMakeLists.txt`, so add new files there. Executable names differ from their source names (`vc_render` is `apps/src/Render.cpp`); the mapping is in `apps/CMakeLists.txt` and `utils/CMakeLists.txt`.

## Test data: `Testing.volpkg`

`testing/test/res/Testing.volpkg` is a small, complete volume package. Use it whenever you need real input for a test or want to run a CLI tool end to end.

| Item | ID | Notes |
|------|----|-------|
| Volume | `20170511164226` | 300×21×183 voxels, 16-bit, 40 µm; a synthetic page of "Lorem ipsum" text |
| Segmentation | `starting-path` | One-row seed curve, the input for segmentation tests |
| Segmentation | `local-reslice-particle-sim` | Full 135×182 surface; expected output of the LRPS test |
| Segmentation | `structure-tensor-particle-sim` | Full 135×181 surface, plus an old textured OBJ |
| Segmentation | `empty` | Has metadata but no point set |
| Transforms | `affine-transform`, `composite-transform`, `identity-transform` | All are identity maps between volumes that aren't in the package |

The `ignored` directories have no `meta.json` on purpose, to exercise the loader. The warnings about them are expected.

To try the full pipeline, work on a copy, because `vc_render` saves its render graph into the volpkg by default:

```shell
tmp=$(mktemp -d) && cp -r testing/test/res/Testing.volpkg "$tmp"
build/bin/vc_volpkg_explorer -v "$tmp/Testing.volpkg"
build/bin/vc_render -v "$tmp/Testing.volpkg" -s local-reslice-particle-sim -o "$tmp/out.obj"
```

This takes about a second. `out.tif` should show legible text, upside down with default settings.

How tests use data:

- Each `<Name>Test.cpp` becomes its own binary, `vc_<module>_<Name>Test`, which runs in `build/bin/`.
- Fixtures are copied to `build/bin/` at **configure** time. After changing one, rerun `cmake -S . -B build/`. New files in `test/res/` must be added to the resource list in that module's `CMakeLists.txt`.
- Tests write into `build/bin/`, including new segmentations in its copy of `Testing.volpkg`. Don't assert on its segmentation count, and delete the copy and reconfigure if you need a clean one.
- For synthetic geometry, use the shapes in `vc/core/shapes/` (`Plane`, `Arch`, `Cone`, ...). `vc/testing/` has tolerance checks and OBJ/PLY parsers.
- `graph/` and the CLI tools have no automated tests. Check changes to them by running the tools on a copy of `Testing.volpkg`.

## Architecture

Dependencies run `core` → `meshing`, `segmentation` → `texturing` (which also uses `meshing`) → `graph` → `apps`/`utils`.

**Data on disk.** A `.volpkg` is a directory, opened through `VolumePkg`:

- `config.json`: package metadata, including the format version and material thickness
- `volumes/<id>/`: TIFF slices and `meta.json`, loaded as a `Volume` with an LRU slice cache
- `paths/<id>/`: segmentations, each an ordered point set (`pointset.vcps`)
- `renders/<id>/`: saved render graphs and their cached results
- `transforms/*.json`: volume-to-volume transforms

The format version is `VOLPKG_VERSION_LATEST`. Changing the format means adding a migration in `VolumePkg.cpp`, which `vc_volpkg_upgrade` runs.

**Pipeline.** Volume → segmentation (ordered point set) → triangle mesh (`ITKMesh`) → resampled mesh → `UVMap` (flattening) → `PerPixelMap` → texture image. The PPM maps each output pixel to a 3D position and normal, so one PPM can be textured many ways (`vc_render_from_ppm`, `vc_layers_from_ppm`).

`vc_render` runs everything after segmentation itself. `vc_mesher`, `vc_flatten_mesh` and `vc_generate_ppm` run individual stages.

**Algorithm base classes.** New algorithms derive from one of these:

- Segmentation: `ChainSegmentationAlgorithm` (LRPS, STPS, optical flow) or `RegionGrowingSegmentationAlgorithmBaseClass` (thinned flood fill)
- Flattening: `FlatteningAlgorithm`
- Texturing: `TexturingAlgorithm`

**Adding an algorithm or option.** `vc_render` doesn't call the algorithm classes directly. It builds a graph of `smgl` nodes that wrap them, while the single-stage tools call the classes themselves. To expose a new setting everywhere:

1. Add it to the algorithm class, with tests.
2. Add a port to its node in `graph/`, and handle it in both `serialize_` and `deserialize_`. Treat new keys as optional when reading, since saved graphs in existing volpkgs won't have them.
3. Register any new node class in `graph/src/graph.cpp`.
4. Add the flag to `apps/src/Render.cpp` and to each single-stage tool that uses the algorithm.
5. Update `docs/pages/`.

## Workflow

- Branch from `develop` and open PRs against it.
- Use Conventional Commits with the module as the scope, such as `feat(texturing): ...`. Commits for a conductor track end the subject with the track ID in parentheses.
- Before starting or continuing a tracked feature, read `conductor/workflow.md` and the track's `spec.md` and `plan.md` in `conductor/tracks/<track-id>/`. Tracks are developed test-first.
- `.clang-format` handles formatting. Naming and other C++ conventions are in `conductor/code_styleguides/cpp.md`.
