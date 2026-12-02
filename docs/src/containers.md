# Containers and soil samples

A growth container changes the directions available to a growing root. A sampling region instead asks which parts of an **already grown** root system you would observe. The same set of roots can be sampled repeatedly without another simulation.

## Choose the growth container

The top is centered at `(0, 0, 0)`, with `x` and `y` horizontal and negative `z` below the surface. `Pot` takes top and bottom **radii** and a height; `Rhizobox` takes the full length along `x`, width along `y` and height along `z`.

```@example sample
using Cropbox
import CropRootBox as CRB
import CairoMakie

B = CRB.Rhizobox
box = instance(B; config = B => (; l = 8u"cm", w = 4u"cm", h = 8u"cm"))
config = (
    CRB.RootArchitecture => :maxB => 3,
    CRB.BaseRoot => (; T = [0 1 0; 0 0 1; 0 0 0], color = CRB.RGBA(0.18, 0.36, 0.48, 1)),
)
s = instance(CRB.RootArchitecture; config, options = (; box), seed = 0)
simulate!(s; stop = 7u"d")
; # hide
```

## Sample without growing new roots

For a vertical cylindrical core, `d` is its **diameter**, `l` its depth from the surface, and `x0` and `y0` locate its center on the surface. Here the core is 1 cm off center. Passing it to `render` overlays it on the full root system; it does not filter what you see.

```@example sample
C = CRB.SoilCore
core = instance(C; config = C => (; d = 3u"cm", l = 4u"cm", x0 = 1u"cm"))
fig = CRB.render(s; soilcore = core, size = (440, 360))
CairoMakie.save("core.png", fig) # hide
; # hide
```

![A cylindrical soil core overlaid on roots in a rectangular rhizobox](core.png)

To extract geometry, pass the core to `mesh` instead. Use `SoilLayer` in the same way to take a horizontal slice: `d` is the depth of its top and `t` its thickness. The example layer spans 1 to 3 cm below the surface.

```@example sample
L = CRB.SoilLayer
layer = instance(L; config = L => (; d = 1u"cm", t = 2u"cm"))
coremesh = CRB.mesh(s; container = core)
layermesh = CRB.mesh(s; container = layer)
(core_has_segments = !isnothing(coremesh), layer_has_segments = !isnothing(layermesh))
```

```@setup sample
include(joinpath(pkgdir(CRB), "docs", "src", "assets", "rootfigures.jl"))
CairoMakie.save("sampled-roots.png", samplefigure(s, coremesh, layermesh))
```

![The selected segment surfaces for the off-center core and the 1–3 cm layer, shown over faint centerlines of the same plant](sampled-roots.png)

Orange shows the selected segment surfaces; gray centerlines show the rest of the plant for orientation. Both panels use the same snapshot and coordinates.

The filter includes a **whole segment if its tip is in the region** (boundary included); it does not cut a segment at the boundary. No selected geometry yields `nothing`. To save a nonempty sample as a surface, use `CRB.writestl("core.stl", coremesh)`.

## What a container or tropism supplies

A container answers a point query: a point is accepted when `dist'(p) ≤ 0`. Geometry coordinates are in cm; do not interpret the result as the shortest distance to a wall. A segment's `ii'` applies that test to its **current tip**. You can query either the growth box or a sampling region:

```@example sample
r = first(s.roots')
@assert r.ii'(core) == (core.dist'(r.cp') <= 0) # hide
(in_box = r.ii'(box), in_core = r.ii'(core), in_layer = r.ii'(layer))
```

Growth uses that interface differently from sampling. The **tropism** scores trial directions with `to'(α, β)`: a lower score is preferred. The built-in maize roots use gravitropism, which favors a lower tip. The **growth container** checks the proposed tip with `dist'`; a nonnegative result makes the segment try alternative angles. A **sampling region** only tests the finished tip and never steers it. See [how the segment decides whether to extend or branch](structure.md).
