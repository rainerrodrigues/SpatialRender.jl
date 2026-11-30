using Documenter
using SpatialRender

# DOCS_DRAFT=true skips running the @example blocks (quick text-only builds).
# The tutorial images are written by those blocks, so in a draft build their
# links can't resolve: report that as a warning instead of failing.
const DRAFT = get(ENV, "DOCS_DRAFT", "false") == "true"

makedocs(
    sitename = "SpatialRender.jl",
    modules = [SpatialRender],
    authors = "Rainer Rodrigues",
    draft = DRAFT,
    # docs/src/assets/logo.svg and favicon.ico are picked up automatically
    format = Documenter.HTML(prettyurls = get(ENV, "CI", nothing) == "true",
                             canonical = "https://rainerrodrigues.github.io/SpatialRender.jl/stable/",
                             edit_link = "main",
                             assets = String[], size_threshold = 400 * 1024, size_threshold_warn = 300 * 1024),
    checkdocs = :exports,
    # check external links on CI; a site that is briefly down only warns, so it can't block a deploy
    linkcheck = get(ENV, "CI", nothing) == "true",
    linkcheck_timeout = 20,
    warnonly = DRAFT ? [:linkcheck, :cross_references] : [:linkcheck],
    pages = [
        "Home" => "index.md",
        "Tutorials" => [
            "tutorials/getting_started.md",
            "tutorials/point_clouds.md",
            "tutorials/maps_and_frames.md",
            "tutorials/live_robot.md",
            "tutorials/replay_bags.md",
        ],
        "Guides" => [
            "guide/loading.md",
            "guide/viewer.md",
            "guide/live.md",
            "guide/replay.md",
            "guide/octree.md",
            "guide/performance.md",
        ],
        "How it works" => "architecture.md",
        "Gallery" => "gallery.md",
        "API reference" => "api.md",
    ],
)

deploydocs(repo = "github.com/rainerrodrigues/SpatialRender.jl.git", devbranch = "main")
