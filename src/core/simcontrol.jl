# Playback clock for simulations, with the same interface as BagPlayer, so the
# viewer's playback keys, status line and control panel work for both.
#
# A "player" is anything with a `rate` field and methods for
#   play!, pause!, toggle!, seek!(p, t::Float64), tick!(p, dt), current_time,
#   playback_span, step_frame!, restart!, status
# `open_viewer(scene; player)` ticks it every frame.

"""
    SimControlState(t_min, t_max; step_dt=0.05, rate=1.0, loop=false, on_time=nothing)

Play / pause / step / seek / speed control for a simulation, in the style of
Gazebo or PyBullet. Time `t` runs from `t_min` to `t_max` seconds.

Pass it to the viewer as its player, `open_viewer(scene; player=ctrl)`, and the
viewer advances it every frame and maps the playback keys: `Space` play / pause,
`←` `→` seek 1 s (shift: 10 s), `,` `.` step one `step_dt` back / forward,
`[` `]` half / double speed, `Home` restart. The status line shows in the
overlay (`I`), and `control_panel!` adds clickable controls (needs CImGui).

`on_time(t)` is called whenever the time changes (playing, stepping, seeking or
restarting), which is where the simulation updates the scene, for example with
[`set_pose!`](@ref). A restart is a jump back to `t_min`. Without a callback,
read [`current_time`](@ref) from your own loop.

```julia
traj = [...]                                  # robot poses over 0–20 s
ctrl = SimControlState(0, 20; step_dt=0.1,
                       on_time = t -> set_pose!(robot, pose_at(traj, t)))
open_viewer(scene; player=ctrl, panel=true)   # panel=true needs `using CImGui`
```
"""
mutable struct SimControlState
    playing::Bool
    t::Float64
    t_min::Float64
    t_max::Float64
    rate::Float64             # simulated seconds per wall-clock second
    step_dt::Float64          # size of one step_frame!
    loop::Bool                # wrap to t_min at the end instead of stopping
    on_time::Any              # f(t), or nothing
end

const MIN_RATE, MAX_RATE = 1 / 64, 64.0

function SimControlState(t_min::Real, t_max::Real; step_dt::Real=0.05, rate::Real=1.0,
                         loop::Bool=false, on_time=nothing)
    isfinite(t_min) && isfinite(t_max) && t_max > t_min ||
        throw(ArgumentError("need finite t_min < t_max, got $t_min and $t_max"))
    step_dt > 0 || throw(ArgumentError("step_dt must be positive, got $step_dt"))
    MIN_RATE <= rate <= MAX_RATE || throw(ArgumentError("rate must be in [1/64, 64], got $rate"))
    return SimControlState(false, Float64(t_min), Float64(t_min), Float64(t_max), Float64(rate),
                           Float64(step_dt), loop, on_time)
end

function Base.show(io::IO, c::SimControlState)
    print(io, "SimControlState(", status(c), ")")
end

# Move to time t (already clamped) and tell the simulation if it changed.
function _set_time!(c::SimControlState, t::Float64)
    changed = t != c.t
    c.t = t
    changed && c.on_time !== nothing && c.on_time(t)
    return c
end

"""
    play!(ctrl::SimControlState) -> ctrl

Start or resume; restarts from `t_min` when at the end.
"""
play!(c::SimControlState) = (c.t >= c.t_max && restart!(c); c.playing = true; c)
pause!(c::SimControlState) = (c.playing = false; c)
toggle!(c::SimControlState) = c.playing ? pause!(c) : play!(c)

"""
    seek!(ctrl::SimControlState, t) -> ctrl

Jump to time `t` (seconds), clamped to `[t_min, t_max]`. Keeps playing if it was.
"""
seek!(c::SimControlState, t::Real) = _set_time!(c, clamp(Float64(t), c.t_min, c.t_max))

"""
    tick!(ctrl::SimControlState, dt) -> ctrl

Advance by `dt` wall-clock seconds × `rate` while playing (the viewer calls this
every frame). Stops at `t_max`, or wraps to `t_min` when `loop` is set.
"""
function tick!(c::SimControlState, dt::Real)
    c.playing || return c
    t = c.t + dt * c.rate
    if t >= c.t_max
        c.loop && return _set_time!(c, c.t_min)
        c.playing = false
        t = c.t_max
    end
    return _set_time!(c, t)
end

current_time(c::SimControlState) = c.t

"""
    playback_span(player) -> (start, stop)

The time range of a player, in the units of [`current_time`](@ref) and
`seek!(player, t)`: `(t_min, t_max)` for a [`SimControlState`](@ref), and
`(0, duration)` seconds for a [`BagPlayer`](@ref).
"""
playback_span(c::SimControlState) = (c.t_min, c.t_max)

"""
    step_frame!(player, n=1) -> player

Pause, then move `n` steps (negative: back). A step is `step_dt` for a
[`SimControlState`](@ref) and 0.1 s for a [`BagPlayer`](@ref). The viewer
maps `.` and `,` to one step forward and back.
"""
step_frame!(c::SimControlState, n::Integer=1) = (pause!(c); seek!(c, c.t + n * c.step_dt))

"""
    restart!(player) -> player

Jump back to the start, keeping the play / pause state (`Home` in the viewer).
"""
restart!(c::SimControlState) = seek!(c, c.t_min)

"One-line status for the HUD."
status(c::SimControlState) = @sprintf("%s %.2f / %.2f s   x%g   step %g s%s",
                                      c.playing ? "PLAY " : "PAUSE", c.t, c.t_max, c.rate, c.step_dt,
                                      c.loop ? "   loop" : "")
