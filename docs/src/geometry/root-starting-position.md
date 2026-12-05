# Choose where roots start

All primary roots start at `(0, 0, 0)` by default. Set `x0`, `y0` or `z0` on `RootArchitecture` to move their common origin without moving the container. These are world coordinates in centimeters: negative `z` is below the surface. Choose a point inside the container.

```@example origin
using Cropbox
import CropRootBox as CRB

S = CRB.RootArchitecture
pot = instance(CRB.Pot)
config = (CRB.BaseRoot => :T => [0 1 0; 0 0 1; 0 0 0], S => (; x0 = 4u"cm", z0 = -2u"cm"))
s = instance(S; config, options = (; box = pot), seed = 0)
update!(s)
Tuple(first(s.roots').pp')
```

The first update creates the primary roots; `pp` is the start of a segment. To place a **soil core** instead, set `x0` and `y0` on `SoilCore`. Moving the sampling region does not move the plant.

![Side views of maize roots grown from centered and offset starting points in the same pot](../assets/root-starting-position.png)

Both plants grew for seven days with seed 0 in the same pot. Only the planting position changes: the orange dot moves 4 cm across and 2 cm down.
