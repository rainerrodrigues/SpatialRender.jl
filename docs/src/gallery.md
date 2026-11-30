# Gallery

Screenshots from the programs in the repository's `examples/` folder. Each
caption gives the command that reproduces it from a clone of the repository
(run `julia --project=. -e "using Pkg; Pkg.instantiate()"` once first). The
[tutorials](tutorials/getting_started.md) have more images, generated from
their code on every documentation build.

## Survey site

![A survey scene: a terrain point cloud colored by height, two buildings outlined in yellow, a lawnmower-pattern UAV flight path shaded from blue to red, a small CAD disc, and labels with a distance measurement](assets/demo.png)

A cycloidal-drive disc (CAD), 480k LiDAR points after outlier removal, GIS
parcels reprojected from lon/lat into a local ENU frame, and a UAV survey
trajectory colored by time, with labels and a measurement.

```bash
julia -t auto --project=. examples/demo.jl            # interactive window
julia -t auto --project=. examples/demo.jl shot.png   # or save this image
```

## Live robot

![A rover in a field of posts, surrounded by LiDAR scans that fade with age, with its circular path drawn in white](assets/live.png)

A rover streaming a simulated 16-beam LiDAR at 10 Hz into a
[`StreamingPointCloud`](@ref); points are colored by scan age, so the newest
scan stands out. See [Live data and poses](guide/live.md).

```bash
julia -t auto --project=. examples/live.jl
```

## Bag replay

![A rover's LiDAR scans around a curved odometry trail shaded by time, with pink GNSS fixes along it and a green planned path](assets/replay.png)

A recorded rover bag at t = 12 s. LiDAR scans are placed through the TF chain
map → odom → base_link → lidar at their own timestamps; the odometry trail is
colored by time, the GNSS fixes (pink) are anchored to it, and the green line
is the current plan. See [Replaying ROS 2 bags](guide/replay.md).

```bash
julia -t auto --project=. examples/replay.jl            # records and replays a demo bag
julia -t auto --project=. examples/replay.jl my_bag/    # or your own recording
```

## Large surveys

`examples/octree.jl` converts a LAS file into an out-of-core octree and opens
it with a fixed point budget. See [Large surveys](guide/octree.md).

```bash
julia -t auto --project=. examples/octree.jl big.las
```
