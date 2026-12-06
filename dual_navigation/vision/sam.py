"""Opt-in adapters for locally provisioned official Meta checkpoints."""

import os
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np


@lru_cache(maxsize=2)
def load(path, backend, device):
    if backend == "sam3":
        from sam3.model.sam3_image_processor import Sam3Processor
        from sam3.model_builder import build_sam3_image_model
        model = build_sam3_image_model(device=device, checkpoint_path=path, load_from_HF=False)
        return Sam3Processor(model, device=device, confidence_threshold=.65)
    if device != "cuda":
        raise ValueError("the upstream SAM 3.1 predictor requires CUDA")
    from sam3.model_builder import build_sam3_predictor
    return build_sam3_predictor(version="sam3.1", checkpoint_path=path, use_fa3=False,
                                default_output_prob_thresh=.65)


def segment(rgb, prompt, backend):
    checkpoint = os.environ.get("VISION_SAM_CHECKPOINT", "")
    if not checkpoint or not Path(checkpoint).is_file():
        raise FileNotFoundError("set VISION_SAM_CHECKPOINT to an authorized local Meta .pt checkpoint")
    import torch
    from PIL import Image
    device = os.environ.get("VISION_SAM_DEVICE", "cuda" if torch.cuda.is_available() else "cpu")
    predictor = load(str(Path(checkpoint).resolve()), backend, device)
    image = Image.fromarray(rgb)
    with torch.inference_mode():
        if backend == "sam3":
            state = predictor.set_image(image)
            masks = predictor.set_text_prompt(state=state, prompt=prompt)["masks"].detach().cpu().numpy()
        else:
            staging = Path(os.environ.get("VISION_TEMP_DIR", ".runtime/vision"))
            staging.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=staging) as directory:
                image.save(Path(directory) / "00000.jpg", quality=98)
                session = predictor.handle_request({"type": "start_session", "resource_path": directory})["session_id"]
                try:
                    result = predictor.handle_request({"type": "add_prompt", "session_id": session,
                                                       "frame_index": 0, "text": prompt})
                    masks = np.asarray(result["outputs"]["out_binary_masks"])
                finally:
                    predictor.handle_request({"type": "close_session", "session_id": session})
    if len(masks) != 1:
        return np.zeros(rgb.shape[:2], dtype=bool)
    return masks.reshape(rgb.shape[:2]).astype(bool, copy=False)
