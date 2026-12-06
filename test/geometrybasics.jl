# GeometryBasics/FileIO extension. Runs on its own as well
# (`julia --project=<env> test/geometrybasics.jl`), which is how CI checks it
# against GeometryBasics 0.4 as well as the latest release.
using SpatialRender, Test
import GeometryBasics, FileIO, MeshIO
using GeometryBasics: Rect3f, uv_normal_mesh, normal_mesh

@testset "GeometryBasics $(pkgversion(GeometryBasics)) extension" begin
    box = Rect3f(GeometryBasics.Vec3f(0, 0, 0), GeometryBasics.Vec3f(1, 2, 3))

    # normals and uvs are carried over; faces become 0-based GL triangle indices
    m = TriMesh(uv_normal_mesh(box))
    @test length(m.indices) == 3 * 12
    @test extrema(m.indices) == (0, length(m.vertices) - 1)
    @test all(v -> 0 <= v.position[1] <= 1 && 0 <= v.position[2] <= 2 && 0 <= v.position[3] <= 3, m.vertices)
    @test all(v -> v.normal in (SpatialRender.Vec3f(s * (i == 1), s * (i == 2), s * (i == 3))
                                for i in 1:3, s in (-1, 1)), m.vertices)
    @test any(v -> v.uv != SpatialRender.Vec2f(0, 0), m.vertices)

    # without stored normals they are computed (unit length, not the (0,0,1) placeholder)
    plain = GeometryBasics.mesh(box)
    mp = TriMesh(plain; name = "plain")
    @test mp.name == "plain"
    @test all(v -> isapprox(sum(abs2, v.normal), 1; atol = 1e-4), mp.vertices)
    @test any(v -> v.normal != SpatialRender.Vec3f(0, 0, 1), mp.vertices)

    # scale is applied before the frame
    m2 = TriMesh(normal_mesh(box); scale = 2)
    @test maximum(v -> v.position[3], m2.vertices) ≈ 6

    # load_mesh falls back to FileIO/MeshIO for formats without a native reader
    path = joinpath(mktempdir(), "tri.off")
    write(path, "OFF\n4 2 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n3 0 1 2\n3 0 2 3\n")
    lm = load_mesh(path)
    @test lm.name == "tri.off"
    @test length(lm.vertices) >= 4 && length(lm.indices) == 6
    @test all(v -> v.normal ≈ SpatialRender.Vec3f(0, 0, 1), lm.vertices)
end
