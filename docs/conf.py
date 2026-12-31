"""Sphinx configuration for pybox2d documentation."""

import re
from pathlib import Path

_pyproject = Path(__file__).resolve().parent.parent / "pyproject.toml"
_match = re.search(
    r'^version\s*=\s*"([^"]+)"', _pyproject.read_text(encoding="utf-8"), re.MULTILINE
)

project = "pybox2d"
author = "Algaves"
copyright = "2026, Algaves"
release = _match.group(1) if _match else "v2026a0"
version = release

extensions = ["myst_parser"]
myst_enable_extensions = ["colon_fence", "deflist", "tasklist"]
myst_heading_anchors = 3
source_suffix = {".md": "markdown"}
exclude_patterns = ["_build", "Thumbs.db", ".DS_Store"]

html_theme = "sphinx_rtd_theme"
html_theme_options = {
    "navigation_depth": 4,
    "collapse_navigation": False,
    "titles_only": False,
}
