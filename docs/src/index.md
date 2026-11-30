# CropRootBox.jl

CropRootBox grows a three-dimensional root system one segment at a time. It implements the root architecture algorithm of [CRootBox](https://plant-root-soil-interactions-modelling.github.io/CRootBox/) in [Cropbox](https://cropbox.github.io/Cropbox.jl/stable/). You can follow a primary root and its laterals, grow them against a container wall, or take a virtual soil core from the resulting structure.

## Installation

In the Julia package manager, install the model and the packages used in this guide:

```julia
using Pkg
Pkg.add(["CropRootBox", "Cropbox", "CairoMakie"])
```

CairoMakie is for displaying and saving figures. You do not need to select a graphics backend to run the model or export its geometry.

## Where to start

1. [Grow and save your first root system](basics.md): run a seven-day simulation, inspect the roots and choose between a figure, a surface and a time series.
2. [Configure maize branching](branching.md): see how the transition matrix, growth rates and spacing produce three root orders in a 100-day example.
3. [Choose a container or take a sample](containers.md): distinguish the boundary used during growth from a core or layer selected after growth.
