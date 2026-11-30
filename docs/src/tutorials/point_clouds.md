# Point clouds

This tutorial follows a typical LiDAR workflow: load a LAS file, clean it,
classify the ground, query it, and render it. At the end it shows how to view
surveys too large for memory.

To keep the tutorial self-contained we first write a small synthetic survey
(terrain, two buildings and some stray returns) as a LAS file, the way a real
one arrives: in projected coordinates (here UTM-like eastings and northings).

```@example pc
using SpatialRender, Random
rng = Xoshiro(7)
terrain(x, y) = 0.4sin(x / 15) * cos(y / 20)
pts = Vec3f[]; cls = Int[]
for _ in 1:150_000                                     # ground
    x, y = 120rand(rng) - 60, 120rand(rng) - 60
    push!(pts, Vec3f(x, y, terrain(x, y) + 0.03randn(rng))); push!(cls, 1)
end
for (cx, cy, h) in ((15, 10, 9), (-20, -15, 6)), _ in 1:20_000   # two buildings
    x, y = cx + 14(rand(rng) - 0.5), cy + 14(rand(rng) - 0.5)
    push!(pts, Vec3f(x, y, terrain(cx, cy) + (rand(rng) < 0.6 ? h : h * rand(rng)))); push!(cls, 1)
end
for _ in 1:300                                          # stray returns (birds, dust)
    push!(pts, Vec3f(120rand(rng) - 60, 120rand(rng) - 60, 15 + 25rand(rng))); push!(cls, 1)
end
survey = PointCloud(pts; intensity = rand(rng, length(pts)), classification = cls)
utm = OffsetFrame(612_000.0, 5_123_000.0, 300.0)      # where the survey really is
save_las("survey.las", survey; frame = utm)
nothing # hide
```

## Loading a LAS file

[`load_las`](@ref) reads LAS 1.0–1.4 (point formats 0–10) through a memory map.
It returns the cloud and the local frame it used: coordinates are stored
relative to the file's center, so they stay precise as 32-bit floats.

```@example pc
cloud, frame = load_las("survey.las")
println(length(cloud), " points; local origin ", Tuple(round.(Int, frame.origin)))
```

Useful options: `stride = 10` keeps every tenth point (quick previews of huge
files), `classes = [2, 6]` keeps only ground and buildings, and `gps_time =
true` also reads per-point GPS time.

## Removing stray returns

Filters compute a keep-mask, so they never modify the original cloud and
can be chained with `|>`. [`StatisticalOutlierFilter`](@ref) drops points
whose nearest neighbors are unusually far away (the birds and dust):

```@example pc
clean = StatisticalOutlierFilter(k = 8, nsigma = 2.5)(cloud)
println(length(cloud) - length(clean), " stray points removed")
```

## Classifying the ground

[`GroundPlaneFilter`](@ref) fits the dominant near-horizontal plane with
RANSAC. With `mode = :classify` it keeps every point and marks the ground as
ASPRS class 2, so coloring by class separates ground from everything else.
It assumes the ground is roughly one plane, which suits a site or a street;
for hilly terrain, crop the area into tiles first.

```@example pc
classified = GroundPlaneFilter(threshold = 0.3, mode = :classify)(clean)
classified.color_mode = Int32(COLOR_CLASSIFICATION)
scene = Scene(frame = frame)
add!(scene, classified)
camera = Camera(position = Vec3d(-70, -80, 55), target = Vec3d(0, 0, 0))
img = snapshot(scene; width = 900, height = 500, camera)
write_png("pc-1.png", img.pixels) # hide
nothing # hide
```

![A synthetic survey colored by class: terrain points in brown; the two buildings and a few patches of uneven ground in gray](pc-1.png)

*Ground (brown) and everything else, colored by class*

Other filters: [`VoxelDownsample`](@ref) (one point per voxel),
[`RadiusOutlierFilter`](@ref), and [`CropBox`](@ref) (e.g. to cut the vehicle
itself out of a scan). A pipeline runs them in order:

```@example pc
pipeline = StatisticalOutlierFilter() |> VoxelDownsample(0.25)
thin = pipeline(cloud)
println(length(cloud), " → ", length(thin), " points")
```

## Coloring

`color_mode` selects how points are colored: `COLOR_HEIGHT` (the default),
`COLOR_INTENSITY`, `COLOR_CLASSIFICATION`, `COLOR_RGB` (when the file has
color) or `COLOR_AGE` (for streamed scans). Eye-dome lighting, on by default,
shades depth edges so shapes read well even without color:

```@example pc
classified.color_mode = Int32(COLOR_HEIGHT)
img = snapshot(scene; width = 900, height = 500, camera)
write_png("pc-2.png", img.pixels) # hide
nothing # hide
```

![The same survey colored by height: terrain in dark blue, the lower building in yellow and the taller building in red](pc-2.png)

*The same cloud colored by height*

## Queries

[`build_point_index`](@ref) sorts a cloud into spatial chunks (the renderer
does this automatically when it first draws a cloud). The same index answers
neighbor queries. Query points must be in the cloud's local frame: here we
take the center of the taller roof in survey coordinates and convert it
with [`to_world`](@ref) and [`to_local`](@ref).

```@example pc
index = build_point_index(classified)
roof = Vec3f(to_local(frame, to_world(utm, Vec3d(15, 10, terrain(15, 10) + 9))))
idx, dist = nearest_points(index, roof, 5)
println("5 nearest points to the roof center: ", join(round.(dist, digits = 2), ", "), " m")
println(length(points_in_radius(index, roof, 2.0)), " points within 2 m of it")
```

Rays can be cast into the scene too, which is how the viewer picks points when
you double-click: see [`raycast`](@ref) and [`pick_point`](@ref).

## Surveys larger than memory

[`build_octree`](@ref) converts a LAS file into an out-of-core octree in a
few streaming passes; its memory use is set by `bucket_points`, not by the
file size. [`OctreeCloud`](@ref) (or [`load!`](@ref) on the directory) then
streams only the parts the current view needs.

A good habit is to clean once and convert the cleaned file, so stray returns
don't end up in every view (or stretch the height coloring):

```@example pc
save_las("survey_clean.las", clean; frame)
build_octree("survey_clean.las", "survey_octree"; node_capacity = 20_000)
big = Scene()
load!(big, "survey_octree"; point_budget = 100_000)   # draw at most 100k points
octree = big.layers[1]
println(length(octree), " points in ", length(octree.nodes), " nodes")
img = snapshot(big; width = 900, height = 500,
                 camera = Camera(position = Vec3d(-70, -80, 55), target = Vec3d(0, 0, 0)))
write_png("pc-3.png", img.pixels) # hide
nothing # hide
```

![The survey drawn from its octree within a 100k point budget, still reading as a continuous surface with the two buildings](pc-3.png)

*The octree drawn within a 100k point budget*

Even with a tight budget the surface looks continuous: each node's points are
drawn at a size that matches its point spacing.

**Next:** [Maps and coordinate frames](maps_and_frames.md).

```@example pc
rm("survey.las"); rm("survey_clean.las"); rm("survey_octree"; recursive = true) # hide
nothing # hide
```
