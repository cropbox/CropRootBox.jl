using Cropbox
using CropRootBox
import CairoMakie
using Test

@testset "rhizobox tilt" begin
    B, P = CropRootBox.Rhizobox, CropRootBox.Point3f
    dims = (; l = 10, w = 4, h = 20)
    upright = instance(B; config = B => dims)
    tilted = instance(B; config = B => (; dims..., tilt_x = 90, tilt_y = 90))

    @test upright.dist'(P(0, 0, -16)) < 0 < tilted.dist'(P(0, 0, -16))
    @test tilted.dist'(P(-16, 0, 0)) < 0 < upright.dist'(P(-16, 0, 0))
    @test any(p -> p ≈ P(-20, 5, 2), CropRootBox.GeometryBasics.coordinates(CropRootBox.mesh(tilted)))
end

root_maize = @config(
    :RootArchitecture => :maxB => 5,
    :BaseRoot => :T => [
        # P F S    T
          0 1 0 #= 0 =#; # P
          0 0 1 #= 0 =#; # F
          0 0 0 #= 0 =#; # S
       #= 0 0 0    0   ; # T =#
    ],
    :PrimaryRoot => (;
        lb = 0.1 ± 0.01,
        la = 18.0 ± 1.8,
        ln = 0.6 ± 0.06,
        lmax = 89.7 ± 7.4,
        r = 6.0 ± 0.6,
        Δx = 0.5,
        σ = 10,
        θ = 80 ± 8,
        N = 1.5,
        a = 0.04 ± 0.004,
        color = CropRootBox.RGBA(1, 0, 0, 1),
    ),
    :FirstOrderLateralRoot => (;
        lb = 0.2 ± 0.04,
        la = 0.4 ± 0.04,
        ln = 0.4 ± 0.03,
        lmax = 0.6 ± 1.6,
        r = 2.0 ± 0.2,
        Δx = 0.1,
        σ = 20,
        θ = 70 ± 15,
        N = 1,
        a = 0.03 ± 0.003,
        color = CropRootBox.RGBA(0, 1, 0, 1),
    ),
    :SecondOrderLateralRoot => (;
        lb = 0,
        la = 0.4 ± 0.02,
        ln = 0,
        lmax = 0.4,
        r = 2.0 ± 0.2,
        Δx = 0.1,
        σ = 20,
        θ = 70 ± 10,
        N = 2,
        a = 0.02 ± 0.002,
        color = CropRootBox.RGBA(0, 0, 1, 1),
    )
)

@testset "root" begin
    b = instance(CropRootBox.Pot)
    geometry = CropRootBox.GeometryBasics
    m = CropRootBox.mesh(b)
    P = geometry.coordinates(m)
    @test !isempty(geometry.faces(m))
    for (i, bounds) in enumerate(((-10, 10), (-10, 10), (-30, 0)))
        @test all(isapprox.(extrema(p[i] for p in P), bounds; atol=1))
    end

    s = instance(CropRootBox.RootArchitecture; config = root_maize, options = (; box = b), seed = 0)
    r = simulate!(s, stop = 100u"d")
    @test r.time[end] == 100u"d"
    # using GLMakie
    # scn = CropRootBox.render(s)
    # GLMakie.save("root_maize.png", scn)
    CropRootBox.writevtk(tempname(), s)
    # CropRootBox.writepvd(tempname(), CropRootBox.RootArchitecture, config = root_maize, stop = 50)
    CropRootBox.writestl(tempname(), s)

    root = first(s.roots')
    m = CropRootBox.mesh(root)
    @test m.color == fill(root.color', length(geometry.coordinates(m)))
    parts = gather!(s, CropRootBox.Rendering; store = geometry.Mesh[], callback = CropRootBox.render!)
    @test CropRootBox.mesh(s) == merge(parts)
    @test geometry.faces(m) !== geometry.faces(first(parts))

    mktempdir() do dir
        for (name, soilcore) in (("root", nothing), ("soilcore", instance(CropRootBox.SoilCore)))
            path = joinpath(dir, "$name.png")
            CairoMakie.save(path, CropRootBox.render(s; soilcore, size=(200, 200)))
            @test filesize(path) > 0
        end
    end
end
