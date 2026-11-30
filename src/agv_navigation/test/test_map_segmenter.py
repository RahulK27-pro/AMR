"""Unit, runtime-parity, and held-out map tests for Model 1 (Tiny U-Net MapSegmenterRuntime)."""

import json
import os
import sys

import numpy as np
import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PKG_SRC not in sys.path:
    sys.path.insert(0, PKG_SRC)

from agv_navigation.ml_perception.map_segmenter_runtime import (  # noqa: E402
    CLASS_CORRIDOR,
    CLASS_DOORWAY,
    CLASS_NAMES,
    CLASS_NON_TRAVERSABLE,
    CLASS_OPEN_ROOM,
    EXPECTED_WEIGHT_KEYS,
    MapSegmenterRuntime,
    extract_map_features,
)


def _model_path() -> str:
    return os.path.join(PKG_SRC, "models", "map_segmenter.npz")


def _synthetic_room_corridor_door() -> np.ndarray:
    """Create a 96x109 occupancy grid (non-mult-of-4) with a corridor, doorway, and open room."""
    img = np.full((96, 109), 205, dtype=np.uint8)
    # Outer walls
    img[6:90, 6:103] = 0
    # Open room on left: 80x50 px (4.0m x 2.5m)
    img[10:86, 10:60] = 254
    # Dividing wall at x=60..63
    # Corridor on right: 24 px high (1.2m), 35 px long
    img[36:60, 63:99] = 254
    # Doorway opening 16 px high (0.80m) through wall
    img[40:56, 60:63] = 254
    return img


def test_feature_extraction_contract():
    img = _synthetic_room_corridor_door()
    feats = extract_map_features(img, resolution=0.05)
    assert feats.shape == (3, 96, 109)
    assert feats.dtype == np.float32
    assert np.all((feats[0] == 0.0) | (feats[0] == 1.0))
    assert np.all((feats[1] == 0.0) | (feats[1] == 1.0))
    assert np.all((feats[2] >= 0.0) & (feats[2] <= 1.0))
    # Non-free cells must have EDT == 0
    assert np.all(feats[2][feats[0] < 0.5] == 0.0)
    # Room center has higher EDT than corridor center
    assert feats[2, 48, 35] > feats[2, 48, 80]


def test_heuristic_fallback_without_weights():
    rt = MapSegmenterRuntime(model_path=None)
    assert not rt.loaded
    assert rt.model_type == "heuristic"

    img = _synthetic_room_corridor_door()
    mask, probs = rt.predict(img, resolution=0.05)
    assert mask.shape == img.shape and mask.dtype == np.uint8
    assert probs.shape == (4, *img.shape) and probs.dtype == np.float32
    assert np.allclose(probs.sum(axis=0), 1.0, atol=1e-5)
    assert mask[48, 35] == CLASS_OPEN_ROOM
    assert mask[48, 80] == CLASS_CORRIDOR
    assert mask[48, 61] == CLASS_DOORWAY
    assert mask[0, 0] == CLASS_NON_TRAVERSABLE


def test_trained_model_weights_and_inference():
    mp = _model_path()
    if not os.path.exists(mp):
        pytest.skip("map_segmenter.npz not yet exported")

    data = np.load(mp)
    for k in EXPECTED_WEIGHT_KEYS + ("class_names",):
        assert k in data, f"Missing key {k}"
    assert tuple(data["class_names"].tolist()) == CLASS_NAMES

    rt = MapSegmenterRuntime(mp)
    assert rt.loaded
    assert rt.model_type == "tiny_unet"

    img = _synthetic_room_corridor_door()
    mask, probs = rt.predict(img, resolution=0.05)
    assert mask.shape == img.shape and mask.dtype == np.uint8
    assert probs.shape == (4, *img.shape) and probs.dtype == np.float32
    assert np.allclose(probs.sum(axis=0), 1.0, atol=1e-5)
    assert mask[0, 0] == CLASS_NON_TRAVERSABLE
    assert mask[48, 35] == CLASS_OPEN_ROOM
    assert np.any(mask == CLASS_CORRIDOR)
    assert np.any(mask == CLASS_DOORWAY)


def test_metrics_json_and_parity_recorded():
    metrics_path = os.path.join(PKG_SRC, "models", "map_segmenter_metrics.json")
    if not os.path.exists(metrics_path):
        pytest.skip("map_segmenter_metrics.json not yet written")
    with open(metrics_path, "r", encoding="utf-8") as f:
        metrics = json.load(f)
    assert metrics["runtime_parity"]["parity_passed_lt_1e_4"] is True
    assert metrics["benchmarks"]["TinyUNet"]["macro_f1"] > metrics["benchmarks"]["SimpleFlatCNN"]["macro_f1"]
    assert "hospital_map.pgm" in metrics["held_out_real_maps"]
    assert "hardware_map.pgm" in metrics["held_out_real_maps"]
