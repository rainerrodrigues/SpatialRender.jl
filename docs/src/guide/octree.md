# Large surveys (out-of-core)

Point clouds that don't fit in memory, or that would be too slow to draw in
full, are converted once into an octree on disk and then streamed:

```julia
build_octree("county.las", "county_octree")    # once; streams the file, bounded RAM
scene = Scene()
load!(scene, "county_octree"; point_budget = 4_000_000)
open_viewer(scene)
```

## Converting

[`build_octree`](@ref) reads the LAS file through a memory map in slices of
`chunk` points, so files larger than RAM convert. Its peak memory is set by
`bucket_points` (about 24 bytes per bucket point plus write buffers), not by
the file size. Nodes split only along their long axes, so a flat survey
becomes a quadtree rather than a deep, mostly empty octree.

A 3M-point file converts in about 5 s. The coarse levels add about 10%
storage over the raw points. Clean the cloud first (see
[point cloud cleanup](loading.md#Point-cloud-cleanup)), so stray returns
don't end up in every view or stretch the height coloring; `build_octree`
also accepts a [`PointCloud`](@ref) directly.

## Viewing

An [`OctreeCloud`](@ref) (what [`load!`](@ref) creates for an octree
directory) loads only the nodes the current view needs, on a background
thread, and keeps at most `point_budget` points on the GPU, evicting the
least recently used nodes. Nodes are refined while their projected size
exceeds `min_node_pixels`.

With `adaptive_size = true` (the default) each node's points are drawn at a
size matching that node's point spacing, so coarse regions still read as
continuous surfaces rather than sparse dots.

The octree's coordinates are relative to its own `OffsetFrame`; loading it
into a scene that already has an `OffsetFrame` (for example from a LAS file)
aligns the two automatically.

## Reference

[Large point clouds](../api.md#Large-point-clouds) in the API reference.
