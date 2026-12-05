using Documenter
using Cropbox

makedocs(
    format = Documenter.HTML(
        prettyurls = get(ENV, "GITHUB_EVENT_NAME", "") == "push",
        canonical = "https://cropbox.github.io/CropRootBox.jl/stable/",
        edit_link = "main",
        assets = ["assets/favicon.ico"],
        analytics = "UA-192782823-1",
    ),
    sitename = "CropRootBox.jl",
)

deploydocs(
    repo = "github.com/cropbox/CropRootBox.jl.git",
    devbranch = "main",
)
