# Clickable playback controls drawn with Dear ImGui (CImGui.jl) on top of the
# scene: restart / step / play-pause / step buttons, a timeline scrubber, a speed
# slider and the player's status. Loaded by `using CImGui`.
#
# CImGui's own `render` runs its own window loop. The viewer already owns the
# loop and the input callbacks, so the panel uses the ImGui GLFW / OpenGL 3
# backends directly: one ImGui frame per viewer frame, drawn after the scene.
module SpatialRenderCImGuiExt

using SpatialRender
using SpatialRender: Viewer, PANEL_BACKEND, MIN_RATE, MAX_RATE, add_overlay!, status, toggle!,
                     step_frame!, restart!, playback_span, current_time, seek!
import SpatialRender: overlay_draw!, overlay_wants_mouse, overlay_wants_keyboard, overlay_close!
import CImGui as ig
import CImGui.lib as lib

"""
Playback control panel of one viewer (see `control_panel!`). `rects` holds the
screen rectangle `(x0, y0, x1, y1)` of each widget from the last frame, in window
coordinates, for scripted clicks and tests.
"""
mutable struct ControlPanel
    ctx::Ptr{lib.ImGuiContext}
    io::Ptr{lib.ImGuiIO}
    open::Bool
    rects::Dict{Symbol, NTuple{4, Float32}}
    time::Base.RefValue{Cfloat}       # slider buffers
    rate::Base.RefValue{Cfloat}
end

function control_panel(v::Viewer)
    prev = ig.GetCurrentContext()
    ctx = ig.CreateContext()
    ig.SetCurrentContext(ctx)
    io = ig.GetIO()
    io.IniFilename = C_NULL                 # don't write imgui.ini into the working directory
    ig.StyleColorsDark()
    SpatialRender._make_current_if_needed(v)
    # `true`: ImGui installs its GLFW callbacks and chains to the viewer's, so
    # both see every event; the viewer skips what the panel claims.
    ok = lib.ImGui_ImplGlfw_InitForOpenGL(Ptr{lib.GLFWwindow}(v.window.handle), true) &&
         lib.ImGui_ImplOpenGL3_Init("#version 410")
    if !ok
        ig.DestroyContext(ctx)
        prev == C_NULL || ig.SetCurrentContext(prev)
        error("control_panel!: could not initialise the ImGui GLFW / OpenGL 3 backends")
    end
    return add_overlay!(v, ControlPanel(ctx, io, true, Dict{Symbol, NTuple{4, Float32}}(),
                                        Ref{Cfloat}(0), Ref{Cfloat}(1)))
end

function _rect!(pn::ControlPanel, name::Symbol)
    a, b = ig.GetItemRectMin(), ig.GetItemRectMax()
    pn.rects[name] = (a.x, a.y, b.x, b.y)
    return nothing
end

function _button(pn::ControlPanel, label, name::Symbol)
    clicked = ig.Button(label)
    _rect!(pn, name)
    return clicked
end

function _widgets!(pn::ControlPanel, p)
    _button(pn, "|<", :restart) && restart!(p)
    ig.SameLine()
    _button(pn, "<", :step_back) && step_frame!(p, -1)
    ig.SameLine()
    _button(pn, (p.playing ? "Pause" : "Play") * "###playpause", :play) && toggle!(p)
    ig.SameLine()
    _button(pn, ">", :step_forward) && step_frame!(p, 1)

    t0, t1 = playback_span(p)
    pn.time[] = current_time(p)
    ig.SameLine()
    ig.SetNextItemWidth(320)
    ig.SliderFloat("##time", pn.time, t0, t1, "%.2f s") && seek!(p, Float64(pn.time[]))
    _rect!(pn, :time)

    pn.rate[] = p.rate
    ig.SameLine()
    ig.SetNextItemWidth(110)
    ig.SliderFloat("speed", pn.rate, MIN_RATE, MAX_RATE, "x%.3g", ig.ImGuiSliderFlags_Logarithmic) &&
        (p.rate = clamp(Float64(pn.rate[]), MIN_RATE, MAX_RATE))
    _rect!(pn, :rate)

    ig.TextUnformatted(status(p))
    return nothing
end

function overlay_draw!(pn::ControlPanel, v::Viewer)
    pn.open || return
    p = v.player
    p === nothing && return
    ig.SetCurrentContext(pn.ctx)
    lib.ImGui_ImplOpenGL3_NewFrame()
    lib.ImGui_ImplGlfw_NewFrame()
    ig.NewFrame()
    vp = unsafe_load(ig.GetMainViewport())
    # bottom centre the first time; the user can drag it elsewhere
    ig.SetNextWindowPos((vp.WorkPos.x + vp.WorkSize.x / 2, vp.WorkPos.y + vp.WorkSize.y - 12),
                        ig.ImGuiCond_FirstUseEver, (0.5, 1.0))
    ig.SetNextWindowBgAlpha(0.85)
    flags = ig.ImGuiWindowFlags_AlwaysAutoResize | ig.ImGuiWindowFlags_NoCollapse
    ig.Begin("Playback", C_NULL, flags) && _widgets!(pn, p)
    ig.End()
    ig.Render()
    lib.ImGui_ImplOpenGL3_RenderDrawData(Ptr{Cint}(ig.GetDrawData()))
    return nothing
end

overlay_wants_mouse(pn::ControlPanel) = pn.open && unsafe_load(pn.io.WantCaptureMouse)
overlay_wants_keyboard(pn::ControlPanel) = pn.open && unsafe_load(pn.io.WantCaptureKeyboard)

function overlay_close!(pn::ControlPanel, v::Viewer)
    pn.open || return
    pn.open = false
    ig.SetCurrentContext(pn.ctx)
    lib.ImGui_ImplOpenGL3_Shutdown()
    lib.ImGui_ImplGlfw_Shutdown()          # restores the viewer's GLFW callbacks
    ig.DestroyContext(pn.ctx)
    return nothing
end

function __init__()
    PANEL_BACKEND[] = control_panel
end

end
