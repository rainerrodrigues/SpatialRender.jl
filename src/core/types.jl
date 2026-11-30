# Geometry primitives and the GPU-ready vertex layouts.
#
# Every vertex type is an `isbits` struct whose memory layout is exactly the
# interleaved layout the shaders read, so a `Vector{PointVertex}` (etc.) is
# uploaded to the GPU straight from its own memory: no repacking, no copy.

"`Vec2f = SVector{2, Float32}`: a 2-vector (texture coordinates, screen positions)."
const Vec2f = SVector{2, Float32}
"""
    Vec3f(x, y, z)

`SVector{3, Float32}`: a point or direction in a layer's local frame, as
stored on the GPU. Use [`Vec3d`](@ref) for world coordinates and poses.
"""
const Vec3f = SVector{3, Float32}
"`Vec4f = SVector{4, Float32}`: an RGBA color with components in 0–1, e.g. `Vec4f(1, 0.5, 0, 1)`."
const Vec4f = SVector{4, Float32}
"""
    Vec3d(x, y, z)

`SVector{3, Float64}`: positions in full precision (world coordinates,
poses, camera positions) before they are reduced to local Float32 offsets.
"""
const Vec3d = SVector{3, Float64}
const Mat3f = SMatrix{3, 3, Float32, 9}
"`Mat4f = SMatrix{4, 4, Float32, 16}`: a 4×4 column-major transform (poses, view and projection matrices)."
const Mat4f = SMatrix{4, 4, Float32, 16}
const RGBA8 = NTuple{4, UInt8}
const IDENTITY4 = Mat4f(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)

"""
    AABB(lo, hi)

Axis-aligned bounding box. `AABB()` is the empty box (`lo = +Inf`, `hi = -Inf`),
the identity of `union`.
"""
struct AABB
    lo::Vec3f
    hi::Vec3f
end
AABB() = AABB(Vec3f(Inf32, Inf32, Inf32), Vec3f(-Inf32, -Inf32, -Inf32))
Base.union(a::AABB, b::AABB) = AABB(min.(a.lo, b.lo), max.(a.hi, b.hi))
Base.union(a::AABB, p::Vec3f) = AABB(min.(a.lo, p), max.(a.hi, p))
Base.isempty(a::AABB) = any(a.lo .> a.hi)
center(a::AABB) = (a.lo + a.hi) / 2
extent(a::AABB) = a.hi - a.lo
radius(a::AABB) = isempty(a) ? 0.0f0 : norm(extent(a)) / 2
"""
    contains_point(box::AABB, p) -> Bool

Whether `p` lies inside `box` (boundary included).
"""
contains_point(a::AABB, p) = all(a.lo .<= p) && all(p .<= a.hi)
surface_area(a::AABB) = (e = max.(extent(a), 0f0); 2f0 * (e[1]*e[2] + e[2]*e[3] + e[3]*e[1]))

function bounds_of(ps)
    b = AABB()
    for p in ps
        b = union(b, p)
    end
    return b
end

# ---------------------------------------------------------------------------
# Vertex layouts (std430-compatible, tightly interleaved)

"""
    PointVertex(position, intensity=0, rgba=white, classification=0)

20-byte interleaved point record (no padding; every GPU attribute offset is a
multiple of 4, which D3D12-backed drivers need):

| offset | field          | type                            |
|-------:|----------------|---------------------------------|
| 0      | position       | 3 × Float32                     |
| 12     | rgba           | 4 × UInt8                       |
| 16     | intensity      | UInt16 (0–65535, as in LAS)     |
| 18     | classification | UInt8 (ASPRS)                   |
| 19     | flags          | UInt8 (streaming: scan number)  |

The convenience constructor takes intensity as a 0–1 float; read it back as
0–1 with [`intensity`](@ref).
"""
struct PointVertex
    position::Vec3f
    rgba::RGBA8
    intensity::UInt16
    classification::UInt8
    flags::UInt8
end
PointVertex(p, intensity::Real=0f0, rgba::RGBA8=(0xff, 0xff, 0xff, 0xff), class::Integer=0) =
    PointVertex(Vec3f(p), rgba, _u16(intensity), UInt8(class), 0x00)
_u16(x::AbstractFloat) = round(UInt16, clamp(x, 0, 1) * 65535)
_u16(x::Real) = _u16(Float64(x))

"""
    intensity(v::PointVertex) -> Float32

Intensity of a point in 0–1 (stored as a 16-bit value on the GPU).

```julia
pc, _ = load_las("survey.las")
mean_intensity = sum(intensity, pc.vertices) / length(pc)
```
"""
intensity(v::PointVertex) = v.intensity / 65535f0
with_position(v::PointVertex, p) = PointVertex(Vec3f(p), v.rgba, v.intensity, v.classification, v.flags)
with_class(v::PointVertex, c::Integer) = PointVertex(v.position, v.rgba, v.intensity, UInt8(c), v.flags)
with_flags(v::PointVertex, f::Integer) = PointVertex(v.position, v.rgba, v.intensity, v.classification, UInt8(f))

"32-byte interleaved mesh vertex: position, normal, uv."
struct MeshVertex
    position::Vec3f
    normal::Vec3f
    uv::Vec2f
end
MeshVertex(p, n) = MeshVertex(Vec3f(p), Vec3f(n), Vec2f(0, 0))

"Per-segment instance record for screen-space lines: endpoints and an RGBA color (40 bytes)."
struct LineVertex
    a::Vec3f
    b::Vec3f
    color::Vec4f
end

@assert sizeof(PointVertex) == 20
# GPU attributes start at position, rgba and intensity (class and flags ride in the
# intensity attribute): those offsets must be multiples of 4 (see point_layout!)
@assert all(fieldoffset(PointVertex, Base.fieldindex(PointVertex, f)) % 4 == 0 for f in (:position, :rgba, :intensity))
@assert sizeof(MeshVertex) == 32
@assert sizeof(LineVertex) == 40

# ---------------------------------------------------------------------------
# Layers

abstract type Layer end

"""
    PointCloud(vertices; name="points", point_size=2, color_mode=COLOR_HEIGHT)

A point cloud in the scene's local frame. `vertices` is the interleaved
`Vector{PointVertex}` that goes to the GPU as is.
"""
mutable struct PointCloud <: Layer
    name::String
    vertices::Vector{PointVertex}
    point_size::Float32
    color_mode::Int32
    visible::Bool
    gps_time::Vector{Float64}   # optional, empty when absent
    model::Mat4f                # pose: layer → scene frame (see set_pose!)
    rev::Int                    # content revision (see touch!)
end
PointCloud(name, vertices, point_size, color_mode, visible, gps_time) =
    PointCloud(name, vertices, point_size, color_mode, visible, gps_time, IDENTITY4, 0)

@enum ColorMode::Int32 COLOR_HEIGHT = 0 COLOR_INTENSITY = 1 COLOR_CLASSIFICATION = 2 COLOR_RGB = 3 COLOR_AGE = 4

"""
    ColorMode

How a point cloud's points are colored; set it with
`cloud.color_mode = Int32(mode)` or the `color_mode` keyword of the
constructors. The viewer's `1`–`5` keys switch between them.

| Mode | Color |
|:--- |:--- |
| [`COLOR_HEIGHT`](@ref) | height (z), Turbo color map (the default) |
| [`COLOR_INTENSITY`](@ref) | return intensity, gray scale |
| [`COLOR_CLASSIFICATION`](@ref) | ASPRS class (ground brown, vegetation green, buildings red, …) |
| [`COLOR_RGB`](@ref) | the per-point RGB color from the file |
| [`COLOR_AGE`](@ref) | time since the point's scan arrived ([`StreamingPointCloud`](@ref)) |
"""
ColorMode
"Color points by height with the Turbo color map. See [`ColorMode`](@ref)."
COLOR_HEIGHT
"Color points by return intensity. See [`ColorMode`](@ref)."
COLOR_INTENSITY
"Color points by ASPRS classification code. See [`ColorMode`](@ref)."
COLOR_CLASSIFICATION
"Use each point's own RGB color. See [`ColorMode`](@ref)."
COLOR_RGB
"Color streamed points by scan age, newest brightest. See [`ColorMode`](@ref)."
COLOR_AGE

function PointCloud(vertices::Vector{PointVertex}; name="points", point_size=2.0,
                    color_mode=COLOR_HEIGHT, gps_time=Float64[])
    PointCloud(String(name), vertices, Float32(point_size), Int32(color_mode), true, gps_time)
end

"""
    PointCloud(positions; intensity=nothing, rgb=nothing, classification=nothing,
               name="points", point_size=2, color_mode, gps_time=Float64[])

Point cloud from a vector of points or a 3×N (or N×3) matrix, with optional
per-point attributes: `intensity` in 0–1, `rgb` colors (`(r, g, b)` as
`UInt8` or 0–1 floats), ASPRS `classification` codes and `gps_time`.
`color_mode` defaults to `COLOR_RGB` when `rgb` is given, else `COLOR_HEIGHT`.

```julia
pts = [Vec3f(randn(), randn(), 0.1randn()) for _ in 1:10_000]
pc = PointCloud(pts; intensity = rand(length(pts)), name = "ground")
```
"""
function PointCloud(positions::AbstractVector; intensity=nothing, rgb=nothing,
                    classification=nothing, kwargs...)
    n = length(positions)
    v = Vector{PointVertex}(undef, n)
    @inbounds for i in 1:n
        it = intensity === nothing ? 0f0 : Float32(intensity[i])
        c = rgb === nothing ? (0xff, 0xff, 0xff, 0xff) : _rgba8(rgb[i])
        cl = classification === nothing ? 0 : classification[i]
        v[i] = PointVertex(positions[i], it, c, cl)
    end
    hasrgb = rgb !== nothing
    PointCloud(v; color_mode = get(kwargs, :color_mode, hasrgb ? COLOR_RGB : COLOR_HEIGHT),
               (k => val for (k, val) in kwargs if k != :color_mode)...)
end
function PointCloud(m::AbstractMatrix{<:Real}; kwargs...)
    size(m, 1) == 3 || size(m, 2) == 3 || throw(ArgumentError("expected a 3×N or N×3 matrix, got $(size(m))"))
    pts = size(m, 1) == 3 ? [Vec3f(m[1, i], m[2, i], m[3, i]) for i in axes(m, 2)] :
                            [Vec3f(m[i, 1], m[i, 2], m[i, 3]) for i in axes(m, 1)]
    PointCloud(pts; kwargs...)
end

_rgba8(c::RGBA8) = c
_rgba8(c::NTuple{3, UInt8}) = (c..., 0xff)
_rgba8(c) = length(c) == 3 ?
    (_u8(c[1]), _u8(c[2]), _u8(c[3]), 0xff) : (_u8(c[1]), _u8(c[2]), _u8(c[3]), _u8(c[4]))
_u8(x::UInt8) = x
_u8(x::AbstractFloat) = round(UInt8, clamp(x, 0, 1) * 255)
_u8(x::Integer) = UInt8(clamp(x, 0, 255))

Base.length(pc::PointCloud) = length(pc.vertices)
positions(pc::PointCloud) = (v.position for v in pc.vertices)
bounds(pc::PointCloud) = bounds_of(positions(pc))

"""
    TriMesh(vertices, indices; name, color, wireframe)

Indexed triangle mesh. `indices` holds 0-based `UInt32` vertex indices, three
per triangle, exactly as `glDrawElements` reads them.
"""
mutable struct TriMesh <: Layer
    name::String
    vertices::Vector{MeshVertex}
    indices::Vector{UInt32}
    color::Vec4f
    wireframe::Bool
    visible::Bool
    model::Mat4f
    rev::Int
end
TriMesh(vertices, indices; name="mesh", color=Vec4f(0.72, 0.74, 0.78, 1), wireframe=false) =
    TriMesh(String(name), vertices, indices, Vec4f(color), wireframe, true, IDENTITY4, 0)

ntriangles(m::TriMesh) = length(m.indices) ÷ 3
bounds(m::TriMesh) = bounds_of(v.position for v in m.vertices)
@inline function triangle(m::TriMesh, t::Integer)
    i = 3 * (t - 1)
    @inbounds (m.vertices[m.indices[i+1]+1].position,
               m.vertices[m.indices[i+2]+1].position,
               m.vertices[m.indices[i+3]+1].position)
end

"Compute smooth per-vertex normals (area weighted) in place."
function compute_normals!(m::TriMesh)
    acc = zeros(Vec3f, length(m.vertices))
    for t in 1:ntriangles(m)
        i = 3 * (t - 1)
        a, b, c = m.indices[i+1] + 1, m.indices[i+2] + 1, m.indices[i+3] + 1
        n = cross(m.vertices[b].position - m.vertices[a].position,
                  m.vertices[c].position - m.vertices[a].position)
        acc[a] += n; acc[b] += n; acc[c] += n
    end
    for i in eachindex(m.vertices)
        v = m.vertices[i]
        l = norm(acc[i])
        m.vertices[i] = MeshVertex(v.position, l > 0 ? acc[i] / l : Vec3f(0, 0, 1), v.uv)
    end
    return m
end

"""
    Polyline(points::Vector{Vec3f}, color::Vec4f)

A connected line through `points` (in the local frame) in one RGBA `color`.
A [`LineLayer`](@ref) draws a vector of them.

```julia
square = Polyline(Vec3f[(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 0)], Vec4f(1, 0.8, 0.2, 1))
add!(scene, LineLayer([square]; width = 3, name = "square"))
```
"""
struct Polyline
    points::Vector{Vec3f}
    color::Vec4f
end

"""
    LineLayer(polylines; name, width)

Polylines (GIS boundaries, roads, trajectories) drawn as screen-space,
anti-aliased ribbons `width` pixels wide.
"""
mutable struct LineLayer <: Layer
    name::String
    polylines::Vector{Polyline}
    width::Float32
    visible::Bool
    model::Mat4f
    rev::Int
end
LineLayer(polylines::Vector{Polyline}; name="lines", width=2.0) =
    LineLayer(String(name), polylines, Float32(width), true, IDENTITY4, 0)

bounds(l::LineLayer) = reduce(union, (bounds_of(p.points) for p in l.polylines); init=AABB())

"Flatten polylines into per-segment instance records for the GPU."
function segments(l::LineLayer)
    n = sum((max(length(p.points) - 1, 0) for p in l.polylines); init=0)
    out = Vector{LineVertex}(undef, n)
    k = 0
    for p in l.polylines, i in 1:length(p.points)-1
        out[k += 1] = LineVertex(p.points[i], p.points[i+1], p.color)
    end
    return out
end
