"""One look for every chart, still and video frame: dark engineering surface, the validated
colour-blind-safe categorical order (blue, orange, aqua; never more than three hues in a
chart), DejaVu Sans from matplotlib's own font directory (pinned with matplotlib)."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib as mpl  # noqa: E402
from matplotlib import font_manager  # noqa: E402

W, H = 1920, 1080  # every PNG, still and video frame
FPS = 30

SURFACE = "#16191e"
PANEL = "#1e232a"
GRID = "#2c323b"
AXIS = "#5a626e"
TEXT = "#efefef"
TEXT2 = "#a3a3a3"
# Categorical slots 1-3 of the validated dark palette (dataviz reference palette): they pass
# the colour-vision-deficiency checks as an all-pairs set on the dark surface.
BLUE = "#338ced"
ORANGE = "#e76624"
AQUA = "#00a888"
# Neutral marks (gates, references): never a hue.
GATE = "#d9d9d9"
MUTED = "#6b7380"

FONT_DIR = Path(mpl.get_data_path()) / "fonts" / "ttf"
FONT = str(FONT_DIR / "DejaVuSans.ttf")
FONT_BOLD = str(FONT_DIR / "DejaVuSans-Bold.ttf")
FONT_MONO = str(FONT_DIR / "DejaVuSansMono.ttf")
FONT_MONO_BOLD = str(FONT_DIR / "DejaVuSansMono-Bold.ttf")

REPO_URL = "github.com/SungHyunC/hoverslam"


def apply() -> None:
    font_manager.fontManager.addfont(FONT)
    mpl.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 22,
        "figure.facecolor": SURFACE,
        "axes.facecolor": SURFACE,
        "savefig.facecolor": SURFACE,
        "axes.edgecolor": AXIS,
        "axes.labelcolor": TEXT,
        "axes.titlecolor": TEXT,
        "axes.titlesize": 30,
        "axes.titleweight": "bold",
        "axes.titlelocation": "left",
        "axes.titlepad": 18,
        "axes.labelsize": 22,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": 1.0,
        "axes.axisbelow": True,
        "xtick.color": TEXT2,
        "ytick.color": TEXT2,
        "xtick.labelsize": 19,
        "ytick.labelsize": 19,
        "legend.frameon": False,
        "legend.fontsize": 19,
        "legend.labelcolor": TEXT,
        "text.color": TEXT,
        "lines.linewidth": 2.5,
        "svg.fonttype": "path",  # the SVG renders the same without the font installed
        "svg.hashsalt": "hoverslam-media",  # deterministic SVG ids
        "path.simplify": True,
    })
