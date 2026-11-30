# Tilt a rhizobox

A rhizobox is upright by default. `tilt_x` and `tilt_y` rotate it about the center of its top face. Positive angles follow the right-hand rule. When both are set, the box rotates about the y axis first, then the x axis. This moves the **growth boundary**; the direction of gravity, the starting point of the roots and the camera do not rotate with it.

```@example tilt
using Cropbox
import CropRootBox as CRB

B = CRB.Rhizobox
box = instance(B; config = B => (; l = 8u"cm", w = 4u"cm", h = 18u"cm", tilt_y = 25u"°"))
box.tilt_y'
```

Use this `box` in `options = (; box)` when you create the root system, just as in the [simulation guide](../index.md). Recreate the plant after changing the box; tilting a drawing of an existing plant would not change the walls it encountered.

![Side views of the same maize configuration in an upright and a tilted rhizobox](../assets/rhizobox-tilt.png)

Both plants grew for seven days with seed 0 in an 8 × 4 × 18 cm box. Only the y tilt changes, from 0° to 25°. The orange dot marks the common starting point.
