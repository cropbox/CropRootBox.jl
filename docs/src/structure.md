# From a root system to a measurement

The diagrams answer different questions. The **type diagram** shows which rules a model can use; the **segment tree** shows what one plant actually grew. The **dependency and update diagrams** explain why a new segment appears. Finally, a collector can read that same tree as individual segments, a single root order or complete axes.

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
CairoMakie.save(joinpath("assets", "live-tree.png"), treefigure(s, segments))
```

![The same three-day plant as a 3D surface with segment tips and as its actual tree of continuations and laterals](assets/live-tree.png)

Each dot on the left is a segment tip. Each node on the right is one of the same segments, colored by root order. A **solid** link (`S`) continues the same axis; a **dashed** link (`B`) starts a lateral. Vertical spacing in the tree is for readability, not depth.

The number in a node is `zi`, its index **within that axis**. Following `S` increments `zi` without changing root order (`ro`). Following `B` increases `ro` and resets `zi` to zero. A child that has not formed is `nothing`. Thus the four zeros in this example mean four axes—not four primary roots. The [figure code](assets/rootfigures.jl) follows the actual `S` and `B` children; it does not infer connections from positions.

For a segment `r`, `RT0` is the parent frame and `RT1` adds the segment's rotation and elongation. `r.pp'` is the starting position stored at creation and `r.cp'` is its current tip in world coordinates (cm). To measure the plant's total root length, sum **segment lengths** (`r.l'`); summing `r.lt'` would count the upstream part of each axis repeatedly.

## Why did a segment extend or branch?

Start with the **inputs** to the two decisions. Extension (`ms`) needs a full segment (`l ≥ Δl`) and room left along the axis (`lt < lmax`). Branching (`mb`) needs the lateral zone (`zt`) and enough distance from the last branch (`li ≥ ln`). Changing lateral spacing therefore affects branching, not the test for extending the same axis.

```@example structure
g = visualize(CRB.PrimaryRoot, [:ms, :mb]; direction = :up)
Cropbox.writeimage("segment-inputs.svg", g) # hide
; # hide
```

![Direct inputs to the may-segment and may-branch flags of a primary root](segment-inputs.svg)

Then switch from **what depends on what** to **what runs in one update**. Follow just the lateral: `mb` gates the `produce` variable `B`, which calls `nb()` to select a lateral type from `T`. A true flag permits production; it is not itself a child. The rows below come from the model's generated update, not from an observed timeline of the plant.

```@example structure
g = visualize(CRB.PrimaryRoot, [:mb, :B]; kind = :flow, depth = 0)
Cropbox.writeimage("segment-update.svg", g) # hide
; # hide
```

![Update stages for the branch flag and the lateral producer it gates](segment-update.svg)

```@setup structure
Cropbox.writeimage("primary-dependency.svg", visualize(CRB.PrimaryRoot))
Cropbox.writeimage("primary-flow.svg", visualize(CRB.PrimaryRoot; kind = :flow))
```

To follow a different trait, change the selector: `visualize(CRB.PrimaryRoot, :ln => :B)` shows the paths from lateral spacing to branch production. Omit the selector for the whole primary-root model: [open the full dependency graph](primary-dependency.svg) or [open the full update flow](primary-flow.svg). The full-size SVGs can be zoomed without losing the labels.

## What `gather!` collects

`gather!` walks the model **as it is now**; it neither advances the clock nor starts a new simulation. Its type argument selects the callback tag, not the output. The default callback just traverses: it stores nothing. These are the callbacks provided by CropRootBox today:

| Question | Callback for `gather!(s, CRB.BaseRoot; callback = …)` | One result per… |
|:---------|:-----------------------------------------------------|:----------------|
| How much root length is there? | `CRB.gatherbaseroot!` | Segment, including continuations |
| Which segments are primary or lateral? | `CRB.make_gather_root(CRB.FirstOrderLateralRoot)`, for example | Segment of the selected type; still traverses the other orders |
| What does the VTK centerline follow? | `CRB.gathergeom!` | Axis: a named tuple of `point`, `radius` (cm) and `timestamp` (segment creation time, hours) |

Keep `CRB.BaseRoot` as the traversal target with these callbacks, even when collecting only one root type: their matching methods expect the `Val{:BaseRoot}` tag.

```@example structure
laterals = gather!(s, CRB.BaseRoot; callback = CRB.make_gather_root(CRB.FirstOrderLateralRoot))
curves = gather!(s, CRB.BaseRoot; callback = CRB.gathergeom!)
@assert length(curves) == count(r -> r.zi' == 0, segments) # hide
(segments = length(segments), first_order_segments = length(laterals), axes = length(curves))
```

```@setup structure
CairoMakie.save("gather-outputs.png", gatherfigure(s, segments, laterals, curves))
```

![Three collectors applied to the same plant: all segment tips, first-order lateral tips only, and one centerline per axis](gather-outputs.png)

Each dot represents **one stored segment**, even when two tips coincide. The middle collector still passes through the primary root to reach its laterals. On the right, one stored record is an **entire axis**, not a dot: `first(curves).point` holds its ordered 3D vertices, and `radius` and `timestamp` have one value per vertex. For total length, use `sum(r.l' for r in segments)` instead.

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
