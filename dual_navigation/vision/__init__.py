"""Image-only instance segmentation. See vision/README.md for training and SAM setup."""

import os
from pathlib import Path

import numpy as np

from . import local


def detect(rgb, prompt, model=None):
    """Return a boolean H×W mask of a unique match, or all False.

    rgb: nonempty H×W×3 uint8 array. model: 'local' (default), an exported
    local JSON path, 'sam3', or 'sam3.1'. VISION_BACKEND selects the default.
    Local vocabulary: 'blue box'. SAM accepts free text.
    """
    if (not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8
            or rgb.ndim != 3 or rgb.shape[-1] != 3 or rgb.size == 0):
        raise ValueError("rgb must be a nonempty uint8 HxWx3 RGB array")
    if not isinstance(prompt, str):
        raise ValueError("prompt must be text")
    prompt = " ".join(prompt.lower().split())
    backend = os.environ.get("VISION_BACKEND", "local") if model is None else str(model)
    if not prompt:
        return np.zeros(rgb.shape[:2], dtype=bool)
    if backend in ("sam3", "sam3.1"):
        from .sam import segment
        return segment(rgb, prompt, backend)
    if backend != "local" and Path(backend).suffix != ".json":
        raise ValueError("model must be local, a .json export, sam3 or sam3.1")
    if prompt != "blue box":
        return np.zeros(rgb.shape[:2], dtype=bool)
    return local.predict(rgb, local.load(local.WEIGHTS if backend == "local" else backend))
