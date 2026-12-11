"""ORB extraction: FAST score, detections on a synthetic texture, empty results."""

import cv2
import numpy as np

from localizacion.features import OrbExtractor


def texture(seed, width=640, height=360, shapes=300):
    """Deterministic textured grayscale image: random gray circles and rectangles."""
    rng = np.random.default_rng(seed)
    img = np.full((height, width), 128, np.uint8)
    for _ in range(shapes):
        x, y = int(rng.integers(width)), int(rng.integers(height))
        gray = int(rng.integers(256))
        if rng.random() < 0.5:
            cv2.circle(img, (x, y), int(rng.integers(4, 25)), gray, -1)
        else:
            w, h = rng.integers(5, 40, size=2)
            cv2.rectangle(img, (x, y), (x + int(w), y + int(h)), gray, -1)
    return img


def test_uses_fast_score():
    assert OrbExtractor().orb.getScoreType() == cv2.ORB_FAST_SCORE


def test_detects_on_texture():
    img = texture(0)
    points, descriptors = OrbExtractor(n_features=500).detect(img)
    assert 100 < len(points) <= 550  # ORB may slightly exceed n_features
    assert points.shape == (len(points), 2) and points.dtype == np.float64
    assert descriptors.shape == (len(points), 32) and descriptors.dtype == np.uint8
    assert np.all(points >= 0)
    assert np.all(points[:, 0] < img.shape[1]) and np.all(points[:, 1] < img.shape[0])


def test_blank_image_is_empty():
    points, descriptors = OrbExtractor().detect(np.full((360, 640), 128, np.uint8))
    assert points.shape == (0, 2)
    assert descriptors.shape == (0, 32) and descriptors.dtype == np.uint8
