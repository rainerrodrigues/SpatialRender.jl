# API reference

Every exported name, grouped by topic. The [guides](guide/loading.md) explain
how the pieces fit together; this page is the detailed reference.

```@contents
Pages = ["api.md"]
Depth = 2:2
```

## Index

```@index
Pages = ["api.md"]
```

## Module

```@docs
SpatialRender
```

## Scenes and layers

```@docs
Scene
add!
layers
bounds
world_bounds
PointCloud
TriMesh
compute_normals!
LineLayer
Polyline
ColorMode
COLOR_HEIGHT
COLOR_INTENSITY
COLOR_CLASSIFICATION
COLOR_RGB
COLOR_AGE
PointVertex
intensity
MeshVertex
LineVertex
```

## Geometry types

```@docs
Vec3f
Vec3d
Vec2f
Vec4f
Mat4f
AABB
contains_point
```

## Loading and saving

```@docs
load!
load_mesh
load_stl
save_stl
load_obj
load_las
load_laz
save_las
read_las_header
LASHeader
load_geojson
gis_layer
trajectory
turbo
```

## Coordinate frames

```@docs
LocalFrame
ENUFrame
OffsetFrame
IdentityFrame
to_local
to_world
geodetic_to_ecef
ecef_to_geodetic
ecef_to_enu
enu_to_ecef
```

## Point cloud filters

```@docs
PointFilter
apply_filter
keep_mask
FilterPipeline
StatisticalOutlierFilter
RadiusOutlierFilter
VoxelDownsample
GroundPlaneFilter
CropBox
AttributeOutlierFilter
subset
statistical_outlier_mask
radius_outlier_mask
voxel_downsample
fit_ground_plane
ground_mask
```

## Spatial indexing and picking

```@docs
PointIndex
build_point_index
nearest_points
points_in_radius
BVH
build_bvh
Ray
RayHit
ishit
raycast
pick_point
Frustum
frustum_from_matrix
intersects
cull!
VisibleRanges
DrawRange
```

## Poses and live data

```@docs
set_pose!
pose
pose_matrix
touch!
with_update_lock
StreamingPointCloud
push_scan!
```

## Large point clouds

```@docs
build_octree
OctreeCloud
```

## Annotations

```@docs
Annotations
Label
annotate!
measure!
undo!
```

## Camera

```@docs
Camera
Quat
look_at!
orbit!
pan!
dolly!
fly_move!
fly_look!
frame!
screen_ray
view_matrix
projection_matrix
view_projection
CameraController
InputState
OrbitMode
FlyMode
set_pivot!
```

## Viewer and rendering

```@docs
open_viewer
Viewer
run!
step!
pick!
measure_click!
RenderSettings
snapshot
Snapshot
render_offscreen
screenshot
write_png
Renderer
render_frame!
configure_gpu!
gl_info
validate_shaders
ShaderSource
compile_cache_stats
```

## ROS 2 bags

### Replay

```@docs
open_bag
replay
BagPlayer
play!
pause!
seek!
tick!
current_time
```

### MCAP files

```@docs
open_mcap
MCAPFile
topics
time_range
message_data
MCAPWriter
add_schema!
add_channel!
write_message!
```

### Transforms

```@docs
FrameTree
add_transform!
lookup_transform
StampedTransform
Rigid
slerp
```

### Message encoding and decoding

```@docs
decode_pointcloud2
decode_tf
decode_odometry
decode_pose_stamped
decode_path
decode_navsatfix
encode_pointcloud2
encode_tf
encode_odometry
encode_pose_stamped
encode_path
encode_navsatfix
```
