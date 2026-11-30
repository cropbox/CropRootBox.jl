# From a root system to a measurement

There are two different trees to read. The **type diagram** says which rules a model can use. The **living plant** has one node for every segment it has actually grown. Use the first to find the code for a trait and the second to measure an individual plant.

## What each model contributes

```@example structure
using Cropbox
import CropRootBox as CRB

g = visualize(CRB.RootArchitecture; kind = :hierarchy)
Cropbox.writeimage("root-types.svg", g) # hide
; # hide
```

![Type diagram of RootArchitecture, its declared component types and their mixins](root-types.svg)

Read this diagram **toward the system using a type**. Dashed links are mixed-in rules; solid links are typed fields. A self-loop means a segment can produce another segment of the same type, not that a plant contains a cycle. The diagram shows `Container`, not a particular `Pot` or `Rhizobox`: the actual container is supplied when the plant is created.

| Where to look | What happens there |
|:--------------|:-------------------|
| `RootArchitecture` | Holds the growth container (`box`) and produces primary roots into `roots`. Its `maxB` sets how many start. |
| `RootSegment` and `BaseRoot` | A segment elongates, checks candidate directions against the container and decides whether to extend or branch. `BaseRoot` adds the transition matrix `T`. |
| `PrimaryRoot`, `FirstOrderLateralRoot`, `SecondOrderLateralRoot` | The built-in maize example combines the common segment rules with gravitropism. Each order can have its own parameters. |
| `Container` and `Rendering` | The **instance** supplied as `box` provides the wall-distance calculation. The `Rendering` mixin lets the mesh collector recognize drawable systems; it is not a biological root order. |

## How one plant is put together

Grow one primary root for three days. A 65° insertion angle and zero angular spread make the forks easier to see in this illustration. A prime (`'`) reads a Cropbox variable's current value. For example, `s.roots'` contains the **first segments of the primary axes**. It does not contain every lateral or every segment.

```@example structure
pot = instance(CRB.Pot)
T = [0 1 0; 0 0 1; 0 0 0]
config = CRB.BaseRoot => (; T, θ = 65u"°", σ = 0u"°")
s = instance(CRB.RootArchitecture; config, options = (; box = pot), seed = 0)
simulate!(s; stop = 3u"d")
segments = gather!(s, CRB.BaseRoot; callback = CRB.gatherbaseroot!)
(primary_starts = length(s.roots'), axes = count(r -> r.zi' == 0, segments), segments = length(segments))
```

```@setup structure
include(joinpath(pkgdir(CRB), "docs", "src", "assets", "rootfigures.jl"))
CairoMakie.save("live-tree.png", treefigure(s, segments))
```

![The same three-day plant as a 3D surface with segment tips and as its actual tree of continuations and laterals](live-tree.png)

Each dot on the left is a segment tip. Each node on the right is one of the same segments, colored by root order. A **solid** link (`S`) continues the same axis; a **dashed** link (`B`) starts a lateral. Vertical spacing in the tree is for readability, not depth.

The number in a node is `zi`, its index **within that axis**. Following `S` increments `zi` without changing root order (`ro`). Following `B` increases `ro` and resets `zi` to zero. A child that has not formed is `nothing`. Thus the four zeros in this example mean four axes—not four primary roots. The [figure code](assets/rootfigures.jl) follows the actual `S` and `B` children; it does not infer connections from positions.

Extension and branching are separate decisions. A segment produces `S` when it reaches its target length and there is room left along the axis. It can produce `B` in the lateral zone once the spacing threshold is met; `T` selects the branch type. Both children are created by Cropbox's `produce` behavior.

For a segment `r`, `RT0` is the parent frame and `RT1` adds the segment's rotation and elongation. `r.pp'` is the starting position stored at creation and `r.cp'` is its current tip in world coordinates (cm). To measure the plant's total root length, sum **segment lengths** (`r.l'`); summing `r.lt'` would count the upstream part of each axis repeatedly.

## What `gather!` collects

`gather!` walks the model **as it is now**; it neither advances the clock nor starts a new simulation. Its type argument selects the callback tag, not the output. The default callback just traverses: it stores nothing. These are the callbacks provided by CropRootBox today:

| Question | Callback for `gather!(s, CRB.BaseRoot; callback = …)` | One result per… |
|:---------|:-----------------------------------------------------|:----------------|
| How much root length is there? | `CRB.gatherbaseroot!` | Segment, including continuations |
| Which segments are primary or lateral? | `CRB.make_gather_root(CRB.FirstOrderLateralRoot)`, for example | Segment of the selected type; still traverses the other orders |
| What does the VTK centerline follow? | `CRB.gathergeom!` | Axis: a named tuple of `point`, `radius` (cm) and `timestamp` (segment creation time, hours) |

Keep `CRB.BaseRoot` as the traversal target with these callbacks, even when collecting only one root type: their matching methods expect the `Val{:BaseRoot}` tag.

```@example structure
curves = gather!(s, CRB.BaseRoot; callback = CRB.gathergeom!)
@assert length(curves) == count(r -> r.zi' == 0, segments) # hide
(axes = length(curves), points_on_first_axis = length(first(curves).point), total_length = sum(r.l' for r in segments))
```

`mesh(s)` uses a different traversal target (`Rendering`) to merge segment **surfaces** for drawing or STL. `writevtk` uses the centerlines instead. A gathered segment is a live model object; for a record that must survive later updates, store its measured value or its geometry at the snapshot.

### Collect just the quantity you need

![Callback flow: inspect the type tag, store a measurement when it matches, and continue visiting children on both paths](assets/gather.svg)

For example, collect lengths of first-order lateral segments **without** saving the segment objects. Cropbox supplies the `Gather` object, the value being visited and a type tag. `push!` writes to the supplied `store`; `visit!` continues to the children. Keep the fallback: the requested laterals lie below a primary root that is not itself selected.

```@example structure
function lengths!(g::Gather, r::CRB.BaseRoot, ::Val{:BaseRoot}; order)
    r.ro' == order && push!(g, r.l')
    visit!(g, r; order)
end
lengths!(g::Gather, value, tag; order) = visit!(g, value; order)

L = typeof(1.0u"cm")[]
gather!(s, CRB.BaseRoot; store = L, callback = lengths!, kwargs = (; order = 2))
@assert sum(L) ≈ sum(r.l' for r in segments if r.ro' == 2) # hide
sum(L)
```

Here `order = 2` selects first-order laterals because the primary root is order 1. `kwargs` supplies that keyword to the callback; forwarding it in `visit!` keeps the same selection deeper in the tree. For the generic traversal contract, see [Dynamic hierarchies in Cropbox](https://cropbox.github.io/Cropbox.jl/stable/reference/hierarchy/). If you just need an image or a file, use [the rendering and export functions](basics.md) rather than writing a callback.
