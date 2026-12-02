# Grow and save a root system

Start with a small pot so you can see the roots against its walls. The container is a model of its own: configure the `Pot` first, then pass that instance as the `box` in which the roots will grow.

```@example seedling
using Cropbox
import CropRootBox as CRB

pot = instance(CRB.Pot; config = CRB.Pot => (; r1 = 3u"cm", r2 = 2u"cm", h = 6u"cm"))
; # hide
```

Start three primary roots and let each order branch into the next. The [maize example](branching.md) explains the transition matrix `T`. Keep `seed` fixed to compare runs with the same starting random sequence.

```@example seedling
config = (
    CRB.RootArchitecture => :maxB => 3,
    CRB.BaseRoot => (; T = [0 1 0; 0 0 1; 0 0 0], color = CRB.RGBA(0.18, 0.36, 0.48, 1)),
)
s = instance(CRB.RootArchitecture; config, options = (; box = pot), seed = 0)
result = simulate!(s; stop = 7u"d")
(elapsed = result.time[end], primary_roots = length(s.roots'))
```

`simulate!` advances `s` and returns a table of recorded values. Use the same `s` to inspect or render the final geometry; `s.roots'` contains the primary roots, not a flat list of every segment.

## Make a figure

```@example seedling
import CairoMakie
fig = CRB.render(s; size = (440, 360))
CairoMakie.save("seedling.png", fig)
; # hide
```

![Three primary roots and their laterals in a small pot after seven days](seedling.png)

In a notebook, finish the cell with `fig` to display it. You only need `save` if you also want an image file.

## Export geometry instead of pixels

Use STL for a triangle surface, or VTK if you need the root centerlines and their per-point `radius` and `timestamp` fields. Both commands below export the **existing** state; neither grows the roots again.

The two geometries are not interchangeable: VTK writes the segment parameter `a` as `radius` in cm, while the surface used by `render` and STL has a square cross-section of **width** `a`. A tube drawn around the VTK line with radius `a` will therefore look thicker than the modeled surface.

```@example seedling
CRB.writestl("seedling.stl", s)
CRB.writevtk("seedling", s)
; # hide
```

For an animation in ParaView, start a **new simulation** with `writepvd`. Give it the model type and the same settings, not the completed instance. Here `stop` sets the run length and `snap` selects the daily snapshots.

```@example seedling
CRB.writepvd("growth", CRB.RootArchitecture; config, options = (; box = pot),
    seed = 0, stop = 2u"d", snap = 1u"d")
; # hide
```

Open [seedling.vtu](seedling.vtu) for the final centerlines, or `growth.pvd` for the series. Keep the accompanying `growth-pvd/` directory next to the collection. For a surface viewer, download [seedling.stl](seedling.stl).
