using Cropbox
using CropRootBox
import CairoMakie
using Test

@system CustomRoot <: CropRootBox.PrimaryRoot begin
    id => true ~ flag
    S ~ produce
    B ~ produce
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
    simulate!(s; stop = 10u"d")
    root = first(s.roots')
    @test root.id' && !root.subtree_done
    n = length(gather!(s, CropRootBox.BaseRoot; callback = CropRootBox.gatherbaseroot!))
    r = simulate!(s; stop = 90u"d")
    @test r.time[end] == 100u"d"
    @test all(r -> r.subtree_done, s.roots')
    @test length(gather!(s, CropRootBox.BaseRoot; callback = CropRootBox.gatherbaseroot!)) > n

    custom = CustomRoot(; context = s.context)
    Cropbox.update!(custom, Cropbox.PostStage())
    clock = instance(Controller).context.clock
    Cropbox.produce!(custom.S, clock)
    for _ in 1:2
        Cropbox.update!(custom, Cropbox.MainStage())
    end
    @test clock.time' > 0u"hr"
    # using GLMakie
    # scn = CropRootBox.render(s)
    # GLMakie.save("root_maize.png", scn)
    CropRootBox.writevtk(tempname(), s)
    # CropRootBox.writepvd(tempname(), CropRootBox.RootArchitecture, config = root_maize, stop = 50)
    CropRootBox.writestl(tempname(), s)

    m = CropRootBox.mesh(root)
    @test m.color == fill(root.color', length(geometry.coordinates(m)))

    mktempdir() do dir
        for (name, soilcore) in (("root", nothing), ("soilcore", instance(CropRootBox.SoilCore)))
            path = joinpath(dir, "$name.png")
            CairoMakie.save(path, CropRootBox.render(s; soilcore, size=(200, 200)))
            @test filesize(path) > 0
        end
    end
end
