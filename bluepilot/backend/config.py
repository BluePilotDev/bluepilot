"""Paths and tools the Companion backend shares."""

import os
import shutil
import logging
from pathlib import Path

logger = logging.getLogger(__name__)

ROUTES_DIR = "/data/media/0/realdata" if os.path.exists("/data/media/0/realdata") else os.path.expanduser("~/comma_data/media/0/realdata")

# Per-route caches. Drive place names (route_places.py) live in metrics_cache; thumbs_cache holds older drives' previews.
DATA_ROOT = "/data/bluepilot/routes" if os.path.exists("/data") else os.path.expanduser("~/comma_data/bluepilot/routes")
THUMBNAIL_CACHE = os.path.join(DATA_ROOT, "thumbs_cache")
METRICS_CACHE = os.path.join(DATA_ROOT, "metrics_cache")

CAMERA_FILES = {
    'front': 'fcamera.hevc',
    'wide': 'ecamera.hevc',
    'driver': 'dcamera.hevc',
    'lq': 'qcamera.ts'
}


def _find_media_tool(name):
    if executable := shutil.which(name):
        return executable

    # The parked Companion runs with a system PATH. Its Python environment
    # still includes the CLI binaries from comma-deps-ffmpeg.
    try:
        from ffmpeg import BIN_DIR
    except ImportError:
        BIN_DIR = None

    candidates = [f"/usr/bin/{name}", f"/usr/local/bin/{name}", f"/opt/homebrew/bin/{name}"]
    if BIN_DIR is not None:
        candidates.insert(0, str(Path(BIN_DIR) / name))
    if name == "ffmpeg":
        candidates.append("/data/openpilot/third_party/ffmpeg")

    for path in candidates:
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return path

    logger.warning("%s is unavailable in PATH or the project dependencies", name)
    return None


FFMPEG_BINARY = _find_media_tool("ffmpeg")
FFPROBE_BINARY = _find_media_tool("ffprobe")
