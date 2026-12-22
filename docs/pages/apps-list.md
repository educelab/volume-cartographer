# Volume Cartographer Apps and Utilities

An exhaustive list of the applications and utilities provided by Volume 
Cartographer. Most programs can be run with `--help` for more usage details.

## VC
The primary GUI interface for performing segmentation with Volume Cartographer.

To extend a segmentation, go to a slice that has a curve, click `Segmentation 
Tool`, and set the ending slice. If it's below the starting slice, the run goes 
backward. As with [`vc_segment`](#vc_segment), every existing slice past the 
start in the direction of the run is removed. Nothing is written to the volume 
package until you save.

**Installation note:**
On macOS, this program is compiled into `VC.app` and can be run by 
double-clicking the app bundle. When installing with Homebrew, `VC.app` is 
placed in `/Applications/`. On all other platforms, the `VC` executable is 
installed to the system prefix and can be launched from the command line.

## CannySegment
A segmentation tool which uses [canny edge detection](https://en.wikipedia.org/wiki/Canny_edge_detector)
to identify surface points. More details on working with `CannySegment` are 
available [here](https://github.com/educelab/ink-id/blob/develop/docs/data-processing-workflow.md#exposed-layers).

**Installation note:**
This program is primarily a command line tool, but is compiled into 
`CannySegment.app` on macOS because it contains optional GUI components. It can 
be launched by running the packaged executable:
```shell
./CannySegment.app/Contents/MacOS/CannySegment
```

When installing [via Homebrew](../../README.md#using-homebrew), the packaged
executable is symlinked to `$(brew --prefix)/bin/vc_canny_segment` and can be 
run directly. If installing from source, you can create your own symlink into 
the system search path:

```shell
# Installing from source on macOS only
# ln -s ./CannySegment.app/Contents/MacOS/CannySegment /usr/local/bin/vc_canny_segment
vc_canny_segment
```

## MeshProject
Visualization tool that draws the intersection of a mesh/meshes on the slices 
of a volume.

**Installation note:**
This program is primarily a command line tool, but is compiled into
`MeshProject.app` on macOS because it contains optional GUI components. It can
be launched by running the packaged executable:
```shell
./MeshProject.app/Contents/MacOS/MeshProject
```

When installing [via Homebrew](../../README.md#using-homebrew), the packaged
executable is symlinked to `$(brew --prefix)/bin/vc_projection` and can be run
directly. If installing from source, you can create your own symlink into
the system search path:

```shell
# Installing from source on macOS only
# ln -s ./MeshProject.app/Contents/MacOS/MeshProject /usr/local/bin/vc_projection
vc_projection
```

##  vc_packager
Program for creating and adding volumes to a Volume Package (`.volpkg`) 
directory. Volume packages can be thought of as a project directory for the 
Volume Cartographer suite.

```shell
# Make a new .volpkg
vc_packager -v my-project.volpkg -s path/to/first-volume/ --material-thickness 600

# Add a volume to an existing .volpkg
vc_packager -v my-project.volpkg -s path/to/second-volume/
```

## vc_volpkg_explorer
Displays the contents of a Volume Package (`.volpkg`).

```shell
$ vc_volpkg_explorer -v my-project.volpkg 

 --- VolumePkg ---
Name: My unwrapping project
Material Thickness: 1000um

 --- Volumes ---
[20230315130124] Campfire Scroll, 560x560x477, 104um/voxel

 --- Segmentations ---
[20230315130225] 20230315130225, associated volume: 20230315130124

 --- Renders ---
```

## vc_render
The primary tool for rendering (meshing + flattening + texturing) a 
virtually unwrapped result from a segmentation.

```shell
# Use vc_volpkg_explorer to get the segmentation ID for -s
vc_render -v my-project.volpkg -s 20230315130225 -o first-result.obj
```

An OBJ output is written with its texture image and a short MTL file that 
points to it. Vertex positions, normals and UVs are written at full precision. 
OBJ files are read with their UV seams intact, so a vertex can have different 
UVs in different faces.

Textures made with the max or min filter can show a moiré-like pattern: 
contour rings that follow the surface's depth, and fine stripes. It isn't 
classic moiré from two overlapping patterns. It's aliasing between the 
surface's sample positions and the volume's voxel grid: a sample's value 
depends on where it lands between voxel centers, so as the surface drifts 
through the grid, brightness rises and falls with it. Two effects tie the 
value to that position:

- **Noise.** Trilinear interpolation averages more voxels between centers than 
  on them, which smooths away more noise, so the max is lower there.
- **Thin layers.** A layer less than about a voxel thick reads dimmer when it 
  lies between voxel centers than on one. This comes from the scan's voxel 
  grid, so sampling can reduce it but not remove it.

To reduce the pattern:

- `--interpolation 2` (quadratic B-spline) or `--interpolation 3` (cubic 
  B-spline) smooth by nearly the same amount everywhere. They remove the noise 
  part and most of the thin-layer part. Both blur slightly, lower thin peaks a 
  little, and are slower than trilinear. Quadratic is the lighter touch.
- `--jitter 0.5` moves each sample by up to half a voxel along each axis. This 
  removes the noise part and breaks the thin-layer part up into fine grain. 
  The offsets are reproducible: the same `--jitter-seed` always gives the same 
  image.
- `--interpolation 1` samples the nearest voxel. This removes only the noise 
  part and loses subvoxel detail.

These options are also available in `vc_render_from_ppm` and 
`vc_layers_from_ppm`.

![Moiré from noise](moire-before-after.png)

Max-filtered renders of a noisy volume with an inked layer. Trilinear sampling 
shows rings from noise; each option removes them.

![Moiré from a thin layer](moire-thin-layer.png)

Max-filtered renders of a noise-free volume with a thin inked layer, all shown 
with the same contrast. The rings come from the layer's position between voxel 
centers. The B-splines reduce them, jitter turns them into grain, and nearest 
neighbor doesn't help.

## vc_render_from_ppm, vc_layers_from_ppm
Special version of `vc_render` which use a pre-generated per-pixel map 
(PPM) rather than meshing and flattening a segmentation. Saves time when 
you want to compare renders generated using different texturing parameters.

```shell
# Generate the PPM
vc_render -v my-project.volpkg -s 20230315130225 -o params-1.tif --output-ppm seg-map.ppm

# Reuse the PPM to generate a new texture with different parameters
vc_render_from_ppm -v my-project.volpkg -p seg-map.ppm -o params-2.tif --filter 3
```

### Layer positions
Samples are taken on the surface and at every `--interval` from it, up to 
`--radius`. If the radius isn't a multiple of the interval, sampling stops at the 
last interval inside it: a radius of 1.5 with an interval of 1 samples at -1, 0, 
and 1. The tools log this effective radius when it isn't the one you set.

To find the volume position of a pixel in a layer image, you need the PPM and the 
interval:

```python
# Index of the layer on the surface
surface_idx = num_layers // 2    # --direction 0 (default)
# surface_idx = 0                # --direction 1
# surface_idx = num_layers - 1   # --direction -1

pt = ppm[y, x, :3]
n = ppm[y, x, 3:6]
pos = pt + (layer_idx - surface_idx) * interval * n
```

With `--jitter`, each sample is moved from this position by up to the jitter 
distance along each volume axis.

Volume Cartographer 2.28 and earlier started at `-radius` instead, so layers made 
with a radius that isn't a multiple of the interval have different positions: 
`pos = pt + (layer_idx * interval - radius) * n`, for `--direction` 0 and -1.

## vc_segment
A command line tool for running segmentation algorithms. To get started, start 
a new segmentation in the main `VC` GUI, then use this tool to propagate the 
result to new slices. Includes the Thinned Flood Fill algorithm, which is not 
yet available in the GUI.

Choose the algorithm with `--method`:
- `LRPS`: Local Reslice Particle Simulation
- `OFS`: Optical Flow Segmentation
- `TFF`: Thinned Flood Fill. Only segments forward, and writes its result to 
  `pointset.vcps` in the current directory instead of the segmentation.

```shell
# Forward from the last segmented slice to slice 200
vc_segment -v my-project.volpkg -s my-segmentation -m LRPS --end-index 200

# Backward from slice 100 to slice 50. Backward runs need a start index.
vc_segment -v my-project.volpkg -s my-segmentation -m LRPS --start-index 100 --end-index 50
```

An LRPS or OFS run only lines up with the existing segmentation at the start index. 
Every existing slice past the start, in the direction of the run, is removed, 
including slices beyond the end index. In the backward example above, slices 
below 50 are removed and slices above 100 are kept.

## vc_convert_pointset
Convert a Volume Cartographer point cloud file (`.vcps`) to a mesh file 
(PLY/OBJ). Does not perform triangulation.

## vc_mesher
Triangulate (i.e. mesh) a Volume Cartographer point cloud file (`.vcps`). The 
input point cloud should be *ordered* (i.e. stored as a 2D matrix), the default 
type created by `VC`.

## vc_retexture_mesh
Given a textured mesh, replace its texture with in an alternate texture image. 
Useful if you used `vc_render_from_ppm` to generate a texture that you want 
to visualize on a 3D mesh.

## vc_flatten_mesh
Flattens a triangulated mesh using one of our parameterization algorithms. The 
input mesh should have a surface boundary, be manifold, and have consistent 
winding order.

## vc_color_map
Apply a color map to an image file, usually a texture image. Useful when looking
for content that may be difficult to see in grayscale.

## vc_merge_pointset
Merge multiple point cloud (`.vcps`) files into a single point cloud. Useful 
when combining multiple segmentations into a single surface.

## vc_visualize_graph
The processing done by `vc_render` is executed by our 
[smgl](https://github.com/educelab/smgl) graph processing library. This utility 
allows you to visualize the render graph.

```shell
# Create a render in the volpkg by rendering a segmentation
# The Render ID is reported on the command line
vc_render -v my-project.volpkg -s 20230315130225
# [volcart] [info] Created new Render graph in VolPkg: 20230316104344

# Save render graph to a graphviz dot file
vc_visualize_graph -v my-project.volpkg -r 20230316104344 -o graph.gv

# Render image with graphviz
dot -Tpng graph.gv > graph.png
```

## vc_area
Calculates the surface area of a segmentation in physical units.

## vc_transform_uv
Rotates and/or flips a mesh's UV map and texture image. Useful if text or
content in the texture image appears rotated or flipped with respect to the
image axes.

## vc_transform_mesh
Apply various linear transforms to a mesh. Primarily useful for visualization
purposes. Normals are transformed along with the vertices.

```shell
# Scale by 2, then move along x, and save the transform
vc_transform_mesh -i mesh.obj -o moved.obj -s 2 -x 10 --scale-precompose --output-tfm tfm.json

# Apply the same transform to another mesh
vc_transform_mesh -i other.obj -o other-moved.obj --input-tfm tfm.json
```

### Transform files
Transforms are JSON files, the same as in a volume package's `transforms`
directory:

```json
{
  "type": "Transform3D",
  "transform-type": "AffineTransform",
  "params": [[2.0, 0.0, 0.0, 10.0],
             [0.0, 2.0, 0.0, 0.0],
             [0.0, 0.0, 2.0, 0.0],
             [0.0, 0.0, 0.0, 1.0]]
}
```

Volume Cartographer 2.28 and earlier used ITK transform files (`.tfm`) in
`vc_transform_mesh` and `vc_project_mesh`. These no longer load, but you can copy
an affine transform by hand. For a 3D affine, `Parameters` lists the 3x3 matrix
row by row, then the translation. `FixedParameters` is the center of rotation. If
it's all zeros, the translation is the last column of `params`. Otherwise, use
`translation + center - matrix * center`.

`vc_project_mesh --tfm` maps pixels in the target image to pixels in the texture
image, so its transform must be flat. For a 2D affine, put the 2x2 matrix in the
top left of `params` and the translation in the first two rows of the last column,
and use 1 for the other diagonal values. B-spline transforms can't be converted.

## vc_volpkg_upgrade
We occasionally upgrade the Volume Package (`.volpkg`) file format to support 
new features. This tool upgrades existing volume packages to the new format.

## vc_repair_pointsets
A [bug](https://github.com/educelab/volume-cartographer/issues/24) in certain
versions of VC resulted in ordered `.vcps` files where the z-values of points 
were off by a few slices. This utility repairs these files by assigning new 
z-indices to all points relative to the z-index of the first row:

| row | old z | new z |
|-----|-------|-------|
| 0   | 400   | 400   |
| 1   | 400   | 401   |
| 2   | 401   | 402   |
| ... | ...   | ...   |
| 9   | 408   | 409   |
| 10  | 410   | 410   |
| 11  | 410   | 411   |

The utility can be run from the command line:
```shell
# See what will be modified
vc_repair_pointsets -i pointset.vcps --verbose

# Repair the pointset and save the result to a new file
vc_repair_pointsets -i pointset.vcps -o repaired.vcps

# Backup and repair the pointset
cp pointset.vcps pointset.vcps.orig
vc_repair_pointsets -i pointset.vcps -o pointset.vcps
```

If the point set was segmented with a step size above 1, pass the same value
with `--step-size`.

The utility stops without saving if the rows don't match the step size, or if
slices seem to be missing. It can't restore missing slices. Segment those slices
again instead.

## vc_visualize_ppm
This file generates visualizations of the positions and normals saved in PPM 
files. Files are saved as 32-bit, RGB TIFs:
```shell
# Generate surface_maps_normal.tif and surface_maps_pos.tif
vc_visualize_ppm --volpkg my-project.volpkg --ppm surface.ppm -o surface_maps_
```

## Other utilities
These are extra utilities available in the Volume Cartographer build directory 
when building from source. They are largely developer tools.

```
vc_add_alignment_markers
vc_cmap_bar
vc_convert_mask
vc_flip_mesh
vc_generate_ppm
vc_image_stats
vc_invert_cloud
vc_metaedit
vc_ppm_tool
vc_project_mesh
vc_seg_to_pointmask
vc_uv2mesh
vc_volume_bump
vc_volume_client
vc_volume_server
```
