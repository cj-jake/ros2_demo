import importlib.util
import os
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np


class TabletopVisionTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec("vision"))
        from vision import detect
        self.detect = detect
        self.rgb = np.full((90, 140, 3), 88, np.uint8)
        self.rgb[20:42, 36:62] = (15, 45, 210)

    def test_default_finds_a_single_box(self):
        expected = np.zeros(self.rgb.shape[:2], bool)
        expected[20:42, 36:62] = True
        with patch.dict(os.environ, VISION_BACKEND="local"):
            actual = self.detect(self.rgb, "blue box")
        self.assertEqual(actual.dtype, bool)
        np.testing.assert_array_equal(actual, expected)

    def test_rejects_two_boxes_even_of_different_sizes(self):
        self.rgb[58:73, 82:97] = (18, 38, 195)
        self.assertFalse(self.detect(self.rgb, "blue box", "local").any())

    def test_rejects_unknown_prompt_and_non_targets(self):
        self.assertFalse(self.detect(self.rgb, "red box", "local").any())
        self.rgb[20:42, 36:62] = (220, 28, 20)
        yy, xx = np.ogrid[:90, :140]
        self.rgb[(yy - 54)**2 + (xx - 90)**2 < 18**2] = (15, 45, 210)
        self.assertFalse(self.detect(self.rgb, "blue box", "local").any())

    def test_fixture_replays_held_out_scene_metrics(self):
        from vision.evaluate import FIXTURE, evaluate
        with np.load(FIXTURE, allow_pickle=False) as f:
            metrics = evaluate(f["rgb"], f["mask"], "local")
        self.assertGreaterEqual(metrics["mean_positive_iou"], 0.85)
        self.assertGreaterEqual(metrics["negative_rejection_rate"], 0.93)
        self.assertGreater(metrics["negative_frames"], 0)

    def test_rgb_contract(self):
        for invalid in (self.rgb.astype(float), self.rgb[:, :, 0], self.rgb[:0]):
            with self.assertRaises(ValueError):
                self.detect(invalid, "blue box", "local")

    def test_missing_sam_weights_reports_actionable_error(self):
        for backend in ("sam3", "sam3.1"):
            with patch.dict(os.environ, VISION_BACKEND=backend,
                            VISION_SAM_CHECKPOINT="/does-not-exist/sam.pt"):
                with self.assertRaisesRegex(FileNotFoundError, "VISION_SAM_CHECKPOINT"):
                    self.detect(self.rgb, "blue box")

    def test_scene_split_separates_every_view_of_a_scene(self):
        from vision.train import split_scenes
        train, test = split_scenes(72, 123)
        self.assertFalse(set(train) & set(test))
        self.assertEqual(sorted([*train, *test]), list(range(72)))
        self.assertGreater(len(test), 0)
