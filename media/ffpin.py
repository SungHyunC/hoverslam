"""The one ffmpeg every media step uses: the build bundled with imageio-ffmpeg as pinned in
media/requirements.txt (imageio-ffmpeg==0.5.1, ffmpeg 4.2.2-static). The overview's scene-by-scene
encode and join, and the guard's exact comparison, were validated with that build; another one
would silently give other files. So exe() refuses when the version differs, or when
IMAGEIO_FFMPEG_EXE points imageio-ffmpeg at another binary, and version() goes into guard.json and
every .stamp.json."""

from __future__ import annotations

import os

PINNED = "4.2.2-static"


class WrongFfmpeg(SystemExit):
    pass


def version() -> str:
    import imageio_ffmpeg

    return imageio_ffmpeg.get_ffmpeg_version()


def exe() -> str:
    """The pinned ffmpeg's path; WrongFfmpeg (exit) when it is overridden or another version."""
    import imageio_ffmpeg

    if os.environ.get("IMAGEIO_FFMPEG_EXE"):
        raise WrongFfmpeg("ffpin: IMAGEIO_FFMPEG_EXE is set; the media pipeline uses only imageio-ffmpeg's own "
                          f"ffmpeg {PINNED} (unset it)")
    v = version()
    if v != PINNED:
        raise WrongFfmpeg(f"ffpin: ffmpeg {v}, not the pinned {PINNED} (pip install -r media/requirements.txt)")
    return imageio_ffmpeg.get_ffmpeg_exe()
