project = "PX4 Offboard Flight Simulation"
author = "CAMS Lab"
html_show_copyright = False

extensions = ["myst_parser"]
myst_enable_extensions = ["colon_fence", "deflist"]
myst_heading_anchors = 3

source_suffix = {".md": "markdown"}
exclude_patterns = ["_build", "requirements.txt"]

html_theme = "sphinx_rtd_theme"
html_title = "PX4 Offboard Flight Simulation"
html_theme_options = {
    "navigation_depth": 3,
    "collapse_navigation": False,
}
html_context = {
    "display_github": True,
    "github_user": "tchoopojcharoen",
    "github_repo": "px4_offboard_control_flight_simulation",
    "github_version": "main",
    "conf_py_path": "/docs/",
}
