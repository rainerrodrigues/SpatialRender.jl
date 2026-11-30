# Loading data and local frames

Every loader puts its data into a local Cartesian frame (meters, Z up) near the
origin, so that Float32 GPU coordinates keep millimeter precision. [`load!`](@ref)
picks the frame from the first georeferenced file and reuses it for the rest.

The snippets on this page use placeholder file names; the
[tutorials](../tutorials/point_clouds.md) show the same steps on data they
generate, and run on every documentation build.

## Supported formats

| Data | Loader | Notes |
|:--- |:--- |:--- |
| STL (binary or ASCII) | [`load_stl`](@ref), [`save_stl`](@ref) | `scale = 1e-3` for millimeter CAD, `up = :y` for Y-up models, `smooth = true` to weld vertices |
| OBJ | [`load_obj`](@ref) | polygons are fan-triangulated; missing normals are computed |
| Other meshes (PLY, OFF, 3MF, …) | [`load_mesh`](@ref) | through FileIO / MeshIO once `GeometryBasics` is loaded |
| LAS 1.0–1.4, point formats 0–10 | [`load_las`](@ref), [`save_las`](@ref) | memory-mapped, threaded; `stride`, `classes` and `gps_time` options; [`read_las_header`](@ref) reads only the header |
| LAZ | [`load_laz`](@ref) | decompressed with `laszip` from LAStools_jll (installed with the package) |
| GeoJSON | [`load_geojson`](@ref) | lines and polygon rings become a [`LineLayer`](@ref), points become markers |
| Shapefile, GeoPackage, any OGR source | [`gis_layer`](@ref) | through the GeoInterface extension (e.g. with GeoDataFrames) |
| Trajectories | [`trajectory`](@ref) | positions or `(lon, lat, h)` fixes, colored by time, broken at gaps |
| Octree directories | [`load!`](@ref), [`OctreeCloud`](@ref) | written by [`build_octree`](@ref); see [Large surveys](octree.md) |

[`load!`](@ref) dispatches on the file extension, so most scripts only need it:

```julia
scene = Scene()
load!(scene, "survey.las")           # sets an OffsetFrame at the survey center
load!(scene, "parcels_utm.geojson")  # same projection as the survey: same frame
add!(scene, load_stl("bracket.stl"; scale = 1e-3))   # CAD part in its own local coordinates
```

Later files are read through the scene's frame, so they must use the same
kind of coordinates as the file that set it: projected coordinates after a
LAS file, lon/lat after a GeoJSON file. CAD parts are usually in their own
local coordinates: add them with [`add!`](@ref) and place them with
[`set_pose!`](@ref) rather than loading them through the survey's frame.

## Frames

A frame maps source coordinates to the scene's local coordinates in Float64,
before anything is reduced to Float32 for the GPU:

- [`OffsetFrame`](@ref) for projected data (UTM, state plane, most LAS
  files): it subtracts an origin. [`load_las`](@ref) creates one at the
  center of the file's bounding box.
- [`ENUFrame`](@ref) for geodetic data (GeoJSON, GNSS): a local East-North-Up
  tangent plane at a latitude, longitude and height. Input is
  `(lon, lat[, h])`, the order GeoJSON uses.
- [`IdentityFrame`](@ref) for data that is already local (CAD parts,
  simulations). A new `Scene()` starts with it.

[`to_local`](@ref) and [`to_world`](@ref) convert single points, for example
to place a query point or a label given in survey coordinates. There is no
map-projection library in SpatialRender, so a projected layer and a lon/lat
layer can't share a frame automatically: reproject one of them first (the
GeoInterface extension with GeoDataFrames can do this while loading). The
[maps and frames tutorial](../tutorials/maps_and_frames.md) works through an
example.

## Point cloud cleanup

Filters compute a keep-mask and return a new cloud, so the original is never
modified. They compose with `|>` into a [`FilterPipeline`](@ref) that runs
them in order:

```julia
pc, frame = load_las("flight.las"; gps_time = true)
clean = pc |> (GroundPlaneFilter(mode = :classify) |>
               StatisticalOutlierFilter(k = 8, nsigma = 2.0) |>
               VoxelDownsample(0.05))

using KaosCleaner                                      # enables the extension
clean = AttributeOutlierFilter(attributes = [:intensity], method = "hampel")(clean)
```

| Filter | Removes |
|:--- |:--- |
| [`StatisticalOutlierFilter`](@ref) | isolated returns (dust, rain, birds, multipath) |
| [`RadiusOutlierFilter`](@ref) | points with too few neighbors within a radius |
| [`VoxelDownsample`](@ref) | all but one point per voxel (keeps real sensor values, not averages) |
| [`GroundPlaneFilter`](@ref) | the ground plane, or everything else, or nothing (`mode = :classify` marks it as class 2) |
| [`CropBox`](@ref) | points inside or outside a box (e.g. the vehicle itself) |
| [`AttributeOutlierFilter`](@ref) | outliers in one attribute such as intensity (needs KaosCleaner) |

A custom filter is a subtype of [`PointFilter`](@ref) with one
[`keep_mask`](@ref) method.

## Package extensions

| Load | Enables |
|:--- |:--- |
| `KaosCleaner` | `AttributeOutlierFilter` (per-attribute 1-D outlier statistics; Hampel windows follow GPS time) |
| `GeometryBasics` + `FileIO` (+ `MeshIO`) | `TriMesh(::GeometryBasics.Mesh)`; `load_mesh` falls back to FileIO for PLY, OFF, … |
| `GeoInterface` (e.g. via `GeoDataFrames`) | `gis_layer(df.geometry; frame = scene.frame)` for shapefiles, GeoPackage, any OGR source |

`GeometryBasics` also exports `Vec3f`; qualify it (`SpatialRender.Vec3f`)
when using both.

## Reference

[Loading and saving](../api.md#Loading-and-saving),
[Coordinate frames](../api.md#Coordinate-frames),
[Point cloud filters](../api.md#Point-cloud-filters) in the API reference.
