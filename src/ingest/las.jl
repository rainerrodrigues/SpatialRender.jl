# ASPRS LAS 1.0–1.4, point data record formats 0–10, read through Mmap.
#
# LAZ is the same format compressed with LASzip; it is decompressed with the
# `laszip` executable that LAStools_jll ships, then read as LAS.

"""
    LASHeader

Fields of a LAS public header block that the reader needs, as returned by
[`read_las_header`](@ref): `version`, `point_format`, `record_length`,
`offset_to_points`, `npoints`, `scale` and `offset` (file coordinates are
`raw * scale + offset`), the bounds `lo` / `hi`, and `compressed` (LAZ).
"""
struct LASHeader
    version::VersionNumber
    point_format::Int
    record_length::Int
    offset_to_points::Int
    npoints::Int
    scale::Vec3d
    offset::Vec3d
    lo::Vec3d
    hi::Vec3d
    compressed::Bool
end

@inline _rd(::Type{T}, data::Vector{UInt8}, off::Integer) where {T} =
    GC.@preserve data unsafe_load(Ptr{T}(pointer(data) + off))

"""
    read_las_header(path) -> LASHeader

Read only the public header block of a LAS file: version, point format,
point count, scale, offset and bounds. This is cheap even for huge files, so
use it to inspect a survey (or choose a `stride`) before loading the points.

```julia
h = read_las_header("survey.las")
h.npoints, h.point_format, h.hi - h.lo      # count, format, extent in file units
```
"""
read_las_header(path::AbstractString) = open(io -> read_las_header(read(io, 375)), path)

function read_las_header(d::Vector{UInt8})
    length(d) >= 227 && d[1:4] == b"LASF" || error("not a LAS file (missing LASF signature)")
    major, minor = Int(d[25]), Int(d[26])
    rawfmt = Int(d[105])
    fmt = rawfmt & 0x3f
    n = Int(_rd(UInt32, d, 107))
    if (major, minor) >= (1, 4) && length(d) >= 255
        n64 = Int(_rd(UInt64, d, 247))
        n64 > 0 && (n = n64)
    end
    v3(o) = Vec3d(_rd(Float64, d, o), _rd(Float64, d, o + 8), _rd(Float64, d, o + 16))
    LASHeader(VersionNumber(major, minor), fmt, Int(_rd(UInt16, d, 105)),
              Int(_rd(UInt32, d, 96)), n, v3(131), v3(155),
              Vec3d(_rd(Float64, d, 187), _rd(Float64, d, 203), _rd(Float64, d, 219)),
              Vec3d(_rd(Float64, d, 179), _rd(Float64, d, 195), _rd(Float64, d, 211)),
              rawfmt & 0xc0 != 0)
end

"Center of the header bounding box: a good local origin for this file."
las_center(h::LASHeader) = (h.lo + h.hi) / 2

# Local origin: the header box center, unless the header box is wrong (some
# writers leave zeros or stale values) and the data lies elsewhere; then the
# first point, so local Float32 coordinates stay small and precise.
function _las_origin(data, h::LASHeader, npts, path)
    npts == 0 && return las_center(h)
    o = h.offset_to_points
    first = Vec3d(_rd(Int32, data, o) * h.scale[1] + h.offset[1], _rd(Int32, data, o + 4) * h.scale[2] + h.offset[2],
                  _rd(Int32, data, o + 8) * h.scale[3] + h.offset[3])
    tol = 1 .+ 0.01 .* abs.(h.hi - h.lo)
    all(h.lo - tol .<= first .<= h.hi + tol) && return las_center(h)
    @warn "$(basename(path)): the header bounding box does not contain the points; using the first point as the local origin"
    return round.(first)
end

# Byte offsets inside a point record: (classification, rgb, gps_time); -1 = absent.
function _las_layout(fmt::Int)
    0 <= fmt <= 10 || error("unsupported LAS point format $fmt")
    cls = fmt <= 5 ? 15 : 16
    gps = fmt in (1, 3, 4, 5) ? 20 : fmt >= 6 ? 22 : -1
    rgb = fmt == 2 ? 20 : fmt in (3, 5) ? 28 : fmt in (7, 8, 10) ? 30 : -1
    return cls, rgb, gps
end

"""
    load_las(path; frame=nothing, name=basename(path), gps_time=false, stride=1,
             classes=nothing) -> (PointCloud, frame)

Read a LAS file through a memory map.

- `frame`: local frame for the points. When `nothing`, an `OffsetFrame` at
  the center of the file's bounding box is used. The frame is returned too,
  so other layers can be loaded into the same coordinates.
- `stride`: keep every `stride`-th point (quick previews of huge files).
- `classes`: keep only these ASPRS classes, e.g. `classes=[2, 6]`.
- `gps_time`: also read per-point GPS time (formats 1, 3–10).

Intensity is normalized to 0–1 by the largest value in the file; 16-bit
RGB is reduced to 8 bits.
"""
function load_las(path::AbstractString; frame::Union{Nothing, LocalFrame}=nothing,
                  name=basename(path), gps_time::Bool=false, stride::Integer=1,
                  classes=nothing, kwargs...)
    endswith(lowercase(path), ".laz") && return load_laz(path; frame, name, gps_time, stride, classes, kwargs...)
    data = Mmap.mmap(path)
    h = read_las_header(data)
    h.compressed && error("$path is LAZ-compressed; use load_laz")
    cls_off, rgb_off, gps_off = _las_layout(h.point_format)
    gps_time && gps_off < 0 && @warn "LAS point format $(h.point_format) has no GPS time"
    rl = h.record_length
    base = h.offset_to_points
    rl > 0 && base >= 0 || error("$path: invalid LAS header (record length $rl, point offset $base)")
    # Truncated files (interrupted downloads, broken writers): read the complete
    # records that are there, like PDAL and LAStools, instead of refusing.
    npts = h.npoints
    avail = max(length(data) - base, 0) ÷ rl
    if avail < npts
        @warn "$(basename(path)): header promises $npts points but the file holds $avail complete records; reading those"
        npts = avail
    end
    fr = something(frame, OffsetFrame(_las_origin(data, h, npts, path)))

    sel = 1:stride:npts                      # lazy range: no per-point index array
    if classes !== nothing
        cset = Set{UInt8}(UInt8.(classes))
        mask = cls_off == 15 ?
            [(data[base+(i-1)*rl+cls_off+1] & 0x1f) in cset for i in sel] :
            [data[base+(i-1)*rl+cls_off+1] in cset for i in sel]
        sel = Int32[i for (i, keep) in zip(sel, mask) if keep]
    end
    n = length(sel)

    # Precision: integer record → Float64 world → local Float64 → Float32.
    # For an OffsetFrame this is exact up to the final Float32 rounding.
    imax = 1
    @inbounds for i in sel
        imax = max(imax, Int(_rd(UInt16, data, base + (i - 1) * rl + 12)))
    end
    rgbmax = 0
    if rgb_off >= 0
        @inbounds for i in sel, c in 0:2
            rgbmax = max(rgbmax, Int(_rd(UInt16, data, base + (i - 1) * rl + rgb_off + 2c)))
        end
    end
    rgbshift = rgbmax > 255 ? 8 : 0

    verts = Vector{PointVertex}(undef, n)
    times = gps_time && gps_off >= 0 ? Vector{Float64}(undef, n) : Float64[]
    _las_decode!(verts, times, data, sel, h, fr, base, rl, cls_off, rgb_off, gps_off, imax, rgbshift)
    mode = get(kwargs, :color_mode, rgb_off >= 0 && rgbmax > 0 ? COLOR_RGB : COLOR_HEIGHT)
    pc = PointCloud(verts; name, gps_time=times, color_mode=mode,
                    (k => v for (k, v) in kwargs if k != :color_mode)...)
    return pc, fr
end

# Function barrier: every argument is concretely typed inside the threaded loop.
function _las_decode!(verts, times, data, sel, h, frame, base, rl, cls_off, rgb_off, gps_off, imax, rgbshift)
    n = length(sel)
    Threads.@threads for j in 1:n
        @inbounds begin
            o = base + (sel[j] - 1) * rl
            X = _rd(Int32, data, o); Y = _rd(Int32, data, o + 4); Z = _rd(Int32, data, o + 8)
            w = Vec3d(X * h.scale[1] + h.offset[1], Y * h.scale[2] + h.offset[2], Z * h.scale[3] + h.offset[3])
            it = Float32(_rd(UInt16, data, o + 12) / imax)
            cl = cls_off == 15 ? data[o+cls_off+1] & 0x1f : data[o+cls_off+1]
            rgba = if rgb_off >= 0
                (UInt8(min(255, _rd(UInt16, data, o + rgb_off) >> rgbshift)),
                 UInt8(min(255, _rd(UInt16, data, o + rgb_off + 2) >> rgbshift)),
                 UInt8(min(255, _rd(UInt16, data, o + rgb_off + 4) >> rgbshift)), 0xff)
            else
                (0xff, 0xff, 0xff, 0xff)
            end
            verts[j] = PointVertex(to_local32(frame, w), it, rgba, cl)
            isempty(times) || (times[j] = _rd(Float64, data, o + gps_off))
        end
    end
    return verts
end

"""
    load_laz(path; kwargs...) -> (PointCloud, frame)

Decompress a LAZ file into a temporary LAS file with the `laszip` executable
from LAStools_jll (installed with SpatialRender) and read it with
[`load_las`](@ref). On a platform without a LAStools_jll build, a `laszip` or
`pdal` on `PATH` is used instead.
"""
function load_laz(path::AbstractString; kwargs...)
    isfile(path) || throw(SystemError("opening LAZ file $(repr(path))", 2))
    tmp = tempname() * ".las"
    try
        run(pipeline(_laz_command(path, tmp); stdout=devnull, stderr=devnull))
        kw = Dict{Symbol, Any}(kwargs)
        get!(kw, :name, basename(path))
        return load_las(tmp; kw...)
    finally
        rm(tmp; force=true)
    end
end

function _laz_command(src, dst)
    LAStools_jll.is_available() && return `$(LAStools_jll.laszip()) -i $src -o $dst`
    for exe in ("laszip", "laszip64")
        Sys.which(exe) === nothing || return `$exe -i $src -o $dst`
    end
    Sys.which("pdal") === nothing || return `pdal translate $src $dst`
    error("reading LAZ needs `laszip`: LAStools_jll has no build for this platform, ",
          "and neither `laszip` nor `pdal` is on PATH; or convert the file to LAS first")
end

"""
    save_las(path, pc; frame=IdentityFrame(), scale=0.001)

Write a LAS 1.2 file: point format 0, with GPS time 1, with color 2, with
both 3 (color is written only when some point isn't plain white).
Positions are mapped back to world coordinates through `frame` and
quantized to `scale` meters.
"""
function save_las(path::AbstractString, pc::PointCloud; frame::LocalFrame=IdentityFrame(),
                  scale::Real=0.001)
    # color only when the cloud has some (writing white makes every reader
    # believe the file is colored); GPS time only when present
    has_rgb = any(v -> v.rgba != (0xff, 0xff, 0xff, 0xff), pc.vertices)
    has_gps = !isempty(pc.gps_time)
    fmt = has_rgb ? (has_gps ? 3 : 2) : (has_gps ? 1 : 0)
    rl = (20, 28, 26, 34)[fmt+1]
    n = length(pc)
    world = [to_world(frame, Vec3d(v.position)) for v in pc.vertices]
    lo = n == 0 ? Vec3d(0, 0, 0) : reduce((a, b) -> min.(a, b), world)
    hi = n == 0 ? Vec3d(0, 0, 0) : reduce((a, b) -> max.(a, b), world)
    off = round.(lo)
    s = Float64(scale)
    open(path, "w") do io
        write(io, b"LASF", UInt16(0), UInt16(0), zeros(UInt8, 16), UInt8(1), UInt8(2))
        write(io, rpad("SpatialRender.jl", 32)[1:32], rpad("SpatialRender.jl", 32)[1:32])
        write(io, UInt16(1), UInt16(2026), UInt16(227), UInt32(227), UInt32(0),
              UInt8(fmt), UInt16(rl), UInt32(n), UInt32(n), zeros(UInt32, 4))
        write(io, s, s, s, off[1], off[2], off[3])
        write(io, hi[1], lo[1], hi[2], lo[2], hi[3], lo[3])
        for (i, v) in enumerate(pc.vertices)
            q = round.(Int32, (world[i] - off) / s)
            write(io, q[1], q[2], q[3], v.intensity,
                  UInt8(0b00001001), v.classification & 0x1f, Int8(0), UInt8(0), UInt16(0))
            has_gps && write(io, pc.gps_time[i])
            has_rgb && write(io, UInt16(v.rgba[1]) << 8, UInt16(v.rgba[2]) << 8, UInt16(v.rgba[3]) << 8)
        end
    end
    return path
end
