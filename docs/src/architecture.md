# How it works

SpatialRender is split in two. A **GPU-free core** loads data, moves it into
a local frame, filters and indexes it, and holds the scene; it runs and is
tested without a GPU. A thin **OpenGL backend** in `src/render/` turns the
scene into pixels. Nothing in the core depends on the backend, so another
backend could replace it.

![Data flows from sources through ingestion into a local frame, filters, the scene and spatial indexes on the CPU; the OpenGL backend then uploads changed layers, culls chunks with level of detail, draws meshes and points, composes eye-dome lighting, lines and labels, and outputs to a window or an image](assets/architecture.svg)

## Precision: local frames

GPUs work in Float32, which has about seven significant digits: a UTM
easting of 500 000 m only resolves to about 3 cm, and Earth-centered
coordinates to about half a meter. Every loader therefore converts source
coordinates into a **local frame** near the data in Float64 on the CPU, and
only the small local offsets are stored as Float32. An
[`OffsetFrame`](@ref) subtracts an origin from projected coordinates; an
[`ENUFrame`](@ref) maps longitude, latitude and height through ECEF into a
local East-North-Up plane. Layers loaded into the same scene share its frame,
so they line up. See [Loading data and local frames](guide/loading.md).

## Layers and GPU layouts

A [`Scene`](@ref) is a list of layers: [`PointCloud`](@ref),
[`TriMesh`](@ref), [`LineLayer`](@ref), [`StreamingPointCloud`](@ref),
[`OctreeCloud`](@ref) and [`Annotations`](@ref). Each stores its vertices in
an `isbits` struct whose memory layout is exactly what the shaders read: a
[`PointVertex`](@ref) is 20 bytes (position, RGBA, 16-bit intensity, class,
flags), a [`MeshVertex`](@ref) 32 bytes. A `Vector{PointVertex}` is uploaded
straight from Julia's memory, with no repacking or copy. Every attribute is
4-byte aligned, because D3D12-backed drivers (WSL2) otherwise convert vertex
buffers on the CPU for every draw; a test guards the layouts.

Every layer also has a **pose**, a 4×4 transform into the scene frame.
Moving a layer changes only its pose, so a vehicle or a sensor frame moves
for the cost of one uniform update.

## Indexing

When a point cloud is first drawn, [`build_point_index`](@ref) reorders its
points in place into contiguous chunks of a k-d tree. The index stores one
entry per chunk, not per point, and the same chunks answer nearest-neighbor
and radius queries ([`nearest_points`](@ref), [`points_in_radius`](@ref)) and
picking. Inside each chunk the points are shuffled, so the first `n` points
of a chunk are a uniform subsample of it. Meshes get a binned-SAH
bounding-volume hierarchy ([`build_bvh`](@ref)) for allocation-free ray casts.

## One frame

Each frame the renderer:

1. **Uploads changes.** Only layers that changed since the last frame are
   uploaded: new layers, layers marked with [`touch!`](@ref), and streaming
   clouds, which upload only the range that new scans overwrote.
2. **Culls and picks a level of detail.** The camera's view frustum is tested
   against each chunk's bounds; each visible chunk gets a point count from its
   size on screen. The result is two pre-allocated `Int32` arrays (`first`,
   `count`) that go straight to one `glMultiDrawArrays` call. Because chunks
   are shuffled, drawing a prefix gives an even subsample. Culling 5M points
   takes about 8 µs and allocates nothing.
3. **Draws** meshes (Blinn-Phong with a headlight, optional wireframe), then
   points (round splats colored by height, intensity, class, RGB or age).
4. **Composes** eye-dome lighting, a screen-space pass that darkens pixels
   whose neighbors are nearer, so shapes read clearly even in uncolored
   point clouds. Then anti-aliased line ribbons and the grid, and finally
   labels and the status overlay on top.

The same frame function drives the interactive window ([`open_viewer`](@ref))
and offscreen rendering ([`snapshot`](@ref), [`render_offscreen`](@ref)).
Shader programs are compiled once per OpenGL context and cached by source
hash; [`validate_shaders`](@ref) checks every stage in CI without a GPU.

## Threads

Layer updates ([`set_pose!`](@ref), [`push_scan!`](@ref), [`touch!`](@ref))
and the render pass take one lock, so data can arrive from any thread or task
while the viewer runs. The window loop yields to other tasks between frames.
LAS decoding, outlier filters and octree streaming use Julia's threads; start
Julia with `-t auto`.

## Out-of-core point clouds

[`build_octree`](@ref) converts a survey into an octree on disk in streaming
passes with bounded memory. An [`OctreeCloud`](@ref) loads, on a background
thread, only the nodes whose size on screen is large enough, keeps at most a
point budget on the GPU, and evicts the least recently used nodes. See
[Large surveys](guide/octree.md).

## Bag replay

The ROS 2 support is native Julia: an MCAP reader (uncompressed, zstd and lz4
chunks), a CDR decoder for the common message types, a TF frame tree with
interpolation, and a player that places each scan through TF at its own time
stamp. No ROS installation is needed. See
[Replaying ROS 2 bags](guide/replay.md).
