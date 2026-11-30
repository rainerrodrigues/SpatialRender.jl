# Live data and poses

A diagnostic view of a running system needs two things: layers that move
(a vehicle, sensor frames, a manipulator) and data that keeps arriving (LiDAR
scans). Both can be updated from any thread or task while the viewer is open.
The [live robot tutorial](../tutorials/live_robot.md) builds a complete
example step by step.

```julia
scene = Scene()
rover = add!(scene, load_stl("rover.stl"))
lidar = add!(scene, StreamingPointCloud(2_000_000; max_age = 100))   # newest 2M points
v = open_viewer(scene; block = false)

Threads.@spawn for msg in sensor_feed           # any thread: updates are locked
    set_pose!(rover, msg.position, msg.orientation)
    push_scan!(lidar, msg.points; pose = (msg.sensor_position, msg.orientation))
end
run!(v)
```

`examples/live.jl` simulates this with a ray-cast 16-beam LiDAR at 10 Hz.

## Poses

Every layer has a pose, the transform from its own coordinates into the
scene frame. [`set_pose!`](@ref) takes a position and a [`Quat`](@ref)
orientation (and optionally a scale), or a 4×4 matrix. Only the pose changes,
not the vertex data, so moving a layer costs one uniform update per frame
however large it is. Culling, level of detail and picking all run in the
layer's own frame, so a moved point cloud needs no re-indexing.

[`pose`](@ref) returns the current pose and [`pose_matrix`](@ref) builds the
matrix from a position and orientation, for example to compose a sensor
mounting with a vehicle pose.

## Streaming point clouds

A [`StreamingPointCloud`](@ref) is a ring buffer of the most recent
`capacity` points. [`push_scan!`](@ref) appends one scan given in the
**sensor's** frame plus the sensor's pose when the scan was taken, so each
scan lands where it was measured even while the vehicle moves. When the
buffer is full the oldest points are overwritten, so memory stays bounded.

Only the newly written range is uploaded to the GPU (`glBufferSubData`), and
nothing is re-indexed. The default `COLOR_AGE` coloring shades points by how
many scans ago they arrived: the newest scan is bright and scans `max_age` or
more ago are dark, which separates what the robot sees now from what it saw
earlier.

## Threads and consistency

[`set_pose!`](@ref), [`push_scan!`](@ref) and [`touch!`](@ref) are
thread-safe and take effect on the next frame. To change several fields of a
layer at once (say its color mode and visibility) without the renderer seeing
a half-updated state, wrap the changes in [`with_update_lock`](@ref).

After editing a layer's vertices in place, call [`touch!`](@ref) so the next
frame uploads them.

## Reference

[Poses and live data](../api.md#Poses-and-live-data) in the API reference.
