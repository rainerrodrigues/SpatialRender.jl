# Simulation playback controls

A `SimControlState` is a playback clock for your own simulation: play, pause,
single steps, seeking and a speed multiplier. Pass it to the viewer as
`player` to get the same keys and status line as bag replay:

```julia
using SpatialRender

scene = Scene()
robot = add!(scene, load_stl("robot.stl"))
ctrl = SimControlState(0.0, 60.0; step_dt = 0.05,
                       on_time = t -> set_pose!(robot, robot_position(t)))

v = open_viewer(scene; block = false, player = ctrl)
while step!(v)          # the viewer advances ctrl by frame time × ctrl.rate
end
```

`on_time(t)` runs whenever the time changes: while playing, on a step, a seek
or a restart. Update the scene from there, or read `current_time(ctrl)` in your
own loop. Reaching the end pauses playback; `loop = true` wraps to the start
instead.

| Key | Action |
|---|---|
| `Space` | play / pause |
| `,` `.` | step back / forward by `step_dt` (pauses) |
| `←` `→` | seek 1 s (shift: 10 s) |
| `[` `]` | half / double speed |
| `Home` | back to the start |

The same functions work from code: `play!`, `pause!`, `toggle!`,
`step_frame!(ctrl, n)`, `seek!`, `restart!`, `playback_span`. A `BagPlayer` from
`open_bag` supports them too, so everything here also applies to bag replay.

## Control panel (CImGui)

With [CImGui.jl](https://github.com/Gnimuc/CImGui.jl) loaded, `panel = true`
adds a clickable panel: restart, step back, play/pause and step forward
buttons, a timeline you can drag to scrub, and a speed slider.

```julia
using SpatialRender, CImGui
open_viewer(scene; player = ctrl, panel = true)
```

`control_panel!(viewer)` adds the panel to a viewer that is already open.
While the pointer is over the panel, clicks and scrolling go to the panel and
not the camera.

CImGui is an optional dependency (a package extension): SpatialRender doesn't
install it, and without it `panel = true` raises an error that says to load it.
