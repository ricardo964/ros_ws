"""Bag of words: binary distances, training, KD-tree lookup, TF-IDF, retrieval, save/load."""

import cv2
import numpy as np
import pytest

from localizacion.features import OrbExtractor
from localizacion.vocabulary import (KeyframeDatabase, Vocabulary, bow_score, hamming_matrix,
                                     unpack_bits)

N_IMAGES = 10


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


def perturbed(img, seed=0):
    """Another view of img: small scale + translation and some pixel noise."""
    m = np.array([[1.04, 0.0, 10.0], [0.0, 1.04, -6.0]])
    out = cv2.warpAffine(img, m, (img.shape[1], img.shape[0]), borderValue=128)
    noise = np.random.default_rng(seed).normal(0.0, 4.0, img.shape)
    return np.clip(out + noise, 0, 255).astype(np.uint8)


@pytest.fixture(scope='module')
def data():
    extractor = OrbExtractor()
    images = [texture(seed) for seed in range(N_IMAGES)]
    descriptors = [extractor.detect(img)[1] for img in images]
    vocabulary = Vocabulary.train(descriptors, size=200, seed=0)
    return extractor, images, descriptors, vocabulary


def test_unpacked_l2_is_hamming():
    rng = np.random.default_rng(1)
    a = rng.integers(0, 256, (20, 32), dtype=np.uint8)
    b = rng.integers(0, 256, (15, 32), dtype=np.uint8)
    ua, ub = unpack_bits(a), unpack_bits(b)
    assert ua.shape == (20, 256) and ua.dtype == np.float32
    l2 = ((ua[:, None, :] - ub[None, :, :]) ** 2).sum(axis=2)
    assert np.array_equal(l2.astype(int), hamming_matrix(a, b))
    assert hamming_matrix(a[:1], a[:1])[0, 0] == 0


def test_training(data):
    _, _, descriptors, vocabulary = data
    assert vocabulary.size == 200
    assert vocabulary.words.shape == (200, 32) and vocabulary.words.dtype == np.uint8
    assert np.all(vocabulary.idf >= 0) and np.all(vocabulary.idf <= np.log(N_IMAGES) + 1e-12)
    # size is capped by the number of descriptors
    small = Vocabulary.train([descriptors[0][:30]], size=500)
    assert small.size == 30


def test_kdtree_close_to_brute_force(data):
    extractor, images, _, vocabulary = data
    query = extractor.detect(perturbed(images[0]))[1]
    words = vocabulary.words_of(query)
    distances = hamming_matrix(query, vocabulary.words)
    exact = distances.argmin(axis=1)
    rows = np.arange(len(query))
    assert np.mean(words == exact) >= 0.6
    assert np.mean(distances[rows, words] - distances[rows, exact]) < 4.0


def test_bow_normalized_and_self_score(data):
    _, _, descriptors, vocabulary = data
    v = vocabulary.bow(descriptors[0])
    assert v and sum(v.values()) == pytest.approx(1.0)
    assert all(w > 0 for w in v.values())
    assert bow_score(v, v) == pytest.approx(1.0)
    assert bow_score(v, {}) == 0.0 and bow_score({}, {}) == 0.0
    assert bow_score({1: 1.0}, {2: 1.0}) == pytest.approx(0.0)


def test_same_place_scores_higher(data):
    extractor, images, descriptors, vocabulary = data
    query = vocabulary.bow(extractor.detect(perturbed(images[0]))[1])
    scores = [bow_score(query, vocabulary.bow(d)) for d in descriptors]
    assert np.argmax(scores) == 0
    assert scores[0] > max(scores[1:]) + 0.15


def test_keyframe_database(data):
    extractor, images, descriptors, vocabulary = data
    db = KeyframeDatabase()
    for i, d in enumerate(descriptors):
        db.add(i, vocabulary.bow(d))
    assert len(db) == N_IMAGES
    query = vocabulary.bow(extractor.detect(perturbed(images[3], seed=3))[1])
    results = db.query(query, top_k=3)
    assert len(results) == 3 and results[0][0] == 3
    assert [s for _, s in results] == sorted((s for _, s in results), reverse=True)
    assert all(k != 3 for k, _ in db.query(query, exclude=[3]))
    assert db.query({}) == []
    assert db.query({10**6: 1.0}) == []  # no shared word, no candidate


def test_save_load_round_trip(data, tmp_path):
    _, _, descriptors, vocabulary = data
    path = tmp_path / 'vocabulary.npz'
    vocabulary.save(path)
    loaded = Vocabulary.load(path)
    assert loaded.size == vocabulary.size
    assert np.array_equal(loaded.words, vocabulary.words)
    assert np.array_equal(loaded.idf, vocabulary.idf)
    assert np.array_equal(loaded.words_of(descriptors[1]), vocabulary.words_of(descriptors[1]))
    assert loaded.bow(descriptors[1]) == pytest.approx(vocabulary.bow(descriptors[1]))


def test_empty_descriptors(data):
    vocabulary = data[3]
    empty = np.zeros((0, 32), np.uint8)
    assert vocabulary.words_of(empty).shape == (0,)
    assert vocabulary.bow(empty) == {}
