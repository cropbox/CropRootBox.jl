using CairoMakie
using Cropbox
import CropRootBox as CRB

const GB = CRB.GeometryBasics

paintmesh!(ax, m, color) = mesh!(ax, GB.coordinates(m), GB.faces(m); color, shading = NoShading)

function rootview(cell, title, bounds)
    ax = Axis3(cell; title, aspect = :data, perspectiveness = 0, azimuth = 1.15, elevation = 0.28,
        xlabel = "x (cm)", ylabel = "y (cm)", zlabel = "z (cm)", titlesize = 15,
        xticklabelsize = 10, yticklabelsize = 10, zticklabelsize = 10,
        xlabeloffset = 25, ylabeloffset = 25, zlabeloffset = 32)
    limits!(ax, bounds...)
    ax
end

function rootbounds(m)
    points = GB.coordinates(m)
    map(1:3) do dim
        lo, hi = extrema(p -> p[dim], points)
        pad = 0.06 * max(hi - lo, 1)
        (lo - pad, hi + pad)
    end
end

function centerlines!(ax, axes; color, linewidth = 1.2)
    points = Point3f[]
    for axis in axes
        append!(points, axis.point)
        push!(points, Point3f(NaN))
    end
    lines!(ax, points; color, linewidth)
end

function growthfigure(days, frames, pot)
    fig = Figure(size = (820, 315), fontsize = 12)
    wall = CRB.mesh(pot)
    bounds = rootbounds(wall)
    for (i, day) in enumerate(days)
        ax = rootview(fig[1, i], "Day $(Int(Cropbox.deunitfy(day, u"d")))", bounds)
        mesh!(ax, wall; color = (:slategray, 0.05), shading = NoShading, transparency = true)
        centerlines!(ax, frames[i]; color = "#23627b")
    end
    fig
end

function samplefigure(s, coremesh, layermesh)
    fig = Figure(size = (610, 310), fontsize = 12)
    axes = gather!(s, CRB.BaseRoot; callback = CRB.gathergeom!)
    bounds = rootbounds(CRB.mesh(s.box))
    for (i, (title, m)) in enumerate((("Inside the core", coremesh), ("Inside the layer", layermesh)))
        ax = rootview(fig[1, i], title, bounds)
        centerlines!(ax, axes; color = :gray75, linewidth = 1)
        isnothing(m) || paintmesh!(ax, m, "#ad5129")
    end
    fig
end

function treefigure(s, segments)
    palette = ["#245b7a", "#ad5129", "#167056"]
    fig = Figure(size = (720, 345), fontsize = 12)
    space = rootview(fig[1, 1], "Where each segment grew", rootbounds(CRB.mesh(s)))
    tree = Axis(fig[1, 2]; title = "How the segments are linked", titlesize = 15,
        xautolimitmargin = (0.12, 0.12), yautolimitmargin = (0.14, 0.14))
    hidedecorations!(tree)
    hidespines!(tree)

    for r in segments
        m = CRB.mesh(r)
        isnothing(m) || paintmesh!(space, m, palette[r.ro'])
    end
    scatter!(space, Point3f[r.cp' for r in segments]; color = :white, markersize = 8,
        strokecolor = [palette[r.ro'] for r in segments], strokewidth = 1.4)

    lane = 1
    function node(r, x, y)
        for (child, sameaxis) in ((r.S', true), (r.B', false))
            isnothing(child) && continue
            cy = sameaxis ? y : -(lane += 1)
            lines!(tree, [Point2f(x, y), Point2f(x + 1, cy)];
                color = :slategray, linestyle = sameaxis ? :solid : :dash, linewidth = 2)
            node(child, x + 1, cy)
        end
        scatter!(tree, x, y; color = palette[r.ro'], markersize = 27)
        text!(tree, x, y; text = string(r.zi'), align = (:center, :center), color = :white, fontsize = 14)
    end
    node(only(s.roots'), 0, -1)
    Legend(fig[2, 1:2], [MarkerElement(color = c, marker = :circle, markersize = 11) for c in palette],
        ["Primary", "First-order lateral", "Second-order lateral"]; orientation = :horizontal, framevisible = false)
    fig
end

function gatherfigure(s, segments, laterals, curves)
    fig = Figure(size = (780, 280), fontsize = 12)
    bounds = rootbounds(CRB.mesh(s))
    for (i, (label, roots)) in enumerate((("All segments", segments), ("First-order laterals", laterals)))
        ax = rootview(fig[1, i], "$label ($(length(roots)))", bounds)
        centerlines!(ax, curves; color = :gray75)
        scatter!(ax, Point3f[r.cp' for r in roots]; color = "#ad5129", markersize = 8)
    end
    ax = rootview(fig[1, 3], "Whole axes ($(length(curves)))", bounds)
    for c in curves
        lines!(ax, c.point; linewidth = 3)
    end
    fig
end
