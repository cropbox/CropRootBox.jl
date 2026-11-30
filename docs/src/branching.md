# Configure maize branching

This worked example grows five primary roots and two orders of laterals. The colors identify root order: red for primary roots, green for first-order laterals and blue for second-order laterals.

```@example maize
using Cropbox
import CropRootBox as CRB
import CairoMakie
```

```@setup maize
include(joinpath(pkgdir(CRB), "docs", "src", "assets", "rootfigures.jl"))
```

## Which roots can branch?

`BaseRoot` supplies parameters shared by the three orders. For the transition matrix `T`, read **across the row for the parent**. Both rows and columns are ordered as primary, first-order lateral, second-order lateral. When a branch forms, row 1 selects a first-order lateral; row 2 selects a second-order lateral. The zero last row makes no further branches. `T` does not set the number of primary roots; `maxB` does.

```@example maize
T = [0 1 0; 0 0 1; 0 0 0]
```

## How fast and how far do they grow?

| Setting | Meaning |
|:--------|:--------|
| `lb`, `la` | Lengths of the basal and apical zones, where no laterals form (cm) |
| `ln`, `lmax` | Spacing between laterals and maximum length of the root axis (cm) |
| `r`, `Δx` | Maximum elongation rate (cm/day) and axial segment length (cm) |
| `θ`, `σ` | Insertion angle and angular variability (degrees) |
| `N` | Number of candidate directions to try for tropism |
| `a` | Root thickness parameter (cm) |

Give each order its own values. A value written as `6.0 ± 0.6` is sampled from a normal distribution with that mean and standard deviation; it is not a minimum–maximum interval. To inspect the available parameter names and aliases yourself, run `parameters(CRB.BaseRoot; alias = true)`.

```@example maize
config = @config(
    CRB.RootArchitecture => :maxB => 5,
    CRB.BaseRoot => :T => T,
    CRB.PrimaryRoot => (;
        lb = 0.1 ± 0.01, la = 18.0 ± 1.8, ln = 0.6 ± 0.06, lmax = 89.7 ± 7.4,
        r = 6.0 ± 0.6, Δx = 0.5, σ = 10, θ = 80 ± 8, N = 1.5,
        a = 0.04 ± 0.004, color = CRB.RGBA(1, 0, 0, 1),
    ),
    CRB.FirstOrderLateralRoot => (;
        lb = 0.2 ± 0.04, la = 0.4 ± 0.04, ln = 0.4 ± 0.03, lmax = 0.6 ± 1.6,
        r = 2.0 ± 0.2, Δx = 0.1, σ = 20, θ = 70 ± 15, N = 1,
        a = 0.03 ± 0.003, color = CRB.RGBA(0, 1, 0, 1),
    ),
    CRB.SecondOrderLateralRoot => (;
        lb = 0, la = 0.4 ± 0.02, ln = 0, lmax = 0.4,
        r = 2.0 ± 0.2, Δx = 0.1, σ = 20, θ = 70 ± 10, N = 2,
        a = 0.02 ± 0.002, color = CRB.RGBA(0, 0, 1, 1),
    ),
)
; # hide
```

## Follow the same plant over time

Record centerlines at three ages during **one** simulation. `snap` chooses when to record; it does not change the growth time step. The [structure guide](structure.md) explains why `gathergeom!` returns one line per root axis.

```@example maize
pot = instance(CRB.Pot)
s = instance(CRB.RootArchitecture; config, options = (; box = pot), seed = 0)
days = (3, 10, 100) .* u"d"
frames = []
simulate!(s; stop = last(days), snap = p -> p.context.clock.time' in days) do _, p
    push!(frames, gather!(p, CRB.BaseRoot; callback = CRB.gathergeom!))
end
CairoMakie.save("maize-growth.png", growthfigure(days, frames, pot)) # hide
; # hide
```

![Centerlines of the same maize plant at days 3, 10 and 100 in identical 3D coordinates](maize-growth.png)

All panels use the same pot, camera and scale. A fixed line width keeps young axes visible; it does **not** represent root thickness. To see the modeled surfaces colored by root order, render the final state instead:

```@example maize
fig = CRB.render(s; size = (480, 480))
CairoMakie.save("maize.png", fig) # hide
; # hide
```

![Simulated maize roots and two orders of laterals inside the pot at day 100](maize.png)

Try changing `ln` on `PrimaryRoot` while keeping the other inputs and the seed fixed. Create a fresh instance for each run: changing `ln` affects where first-order laterals can form, whereas changing `maxB` changes how many primary roots start.
