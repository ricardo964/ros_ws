"""Bag of visual words for place recognition (numpy + OpenCV, no ROS, so it is unit-tested).

Bag of words: a vocabulary of K "visual words" is learned offline by clustering (k-means) the
ORB descriptors of a set of training images. An image is then described by the histogram of
the words of its descriptors, weighted with TF-IDF (term frequency in the image times the
inverse document frequency log(N_images / n_i), so words seen everywhere count little) and
L1-normalized. Two images are compared with the DBoW2 L1 score
    s(a, b) = 1 - 0.5 * |a - b|_1   in [0, 1]   (1 = identical histograms).
A KeyframeDatabase keeps an inverted index word -> keyframes, so a query only scores the
keyframes that share at least one word with it.

Binary words: the k-means runs on the descriptors unpacked to 256 values of 0/1; each center
is binarized with > 0.5 (the k-majority rule: every bit takes the majority value of its
cluster), so words are ordinary 32-byte ORB descriptors.

Word lookup with a KD-tree: for 0/1 vectors the squared L2 distance equals the Hamming
distance, so FLANN randomized KD-trees (L2) on the 256 unpacked bits find the nearest word.
Measured on the dev PC with real ORB descriptors and a 500-word vocabulary, 500 descriptors:
the KD-tree (4 trees, 32 checks) takes ~7 ms, finding the exact nearest word 70-77% of the
time and on average only 0.6-1.8 bits (of 256) farther; with 128 checks it is 93-96% exact in
~25 ms. `checks` trades speed for accuracy. Approximate word assignment is fine for bag of words
(DBoW2's vocabulary tree is also approximate).

Honest comparison: brute force in numpy takes ~50 ms, but OpenCV's SIMD Hamming matcher
(cv2.BFMatcher) is exact and takes ~1.6 ms with 8 threads / ~6 ms with 1 thread at 500 words,
i.e. faster than the KD-tree at this size. The KD-tree pays off with larger vocabularies (its
cost grows with log(words) instead of words); 256 dimensions is also hard for KD-trees.
"""


import cv2
import numpy as np

_POPCOUNT = np.array([bin(i).count('1') for i in range(256)], dtype=np.uint8)


def unpack_bits(descriptors) -> np.ndarray:
    """uint8 N x 32 binary descriptors -> float32 N x 256 of 0/1.

    For 0/1 vectors the squared L2 distance equals the Hamming distance, which is why a
    KD-tree (L2) can search binary words.
    """
    d = np.asarray(descriptors, dtype=np.uint8).reshape(-1, 32)
    return np.unpackbits(d, axis=1).astype(np.float32)


def hamming_matrix(a, b) -> np.ndarray:
    """Hamming distances (Na x Nb, int) between uint8 Na x 32 and Nb x 32 descriptors."""
    a = np.asarray(a, dtype=np.uint8).reshape(-1, 32)
    b = np.asarray(b, dtype=np.uint8).reshape(-1, 32)
    return _POPCOUNT[a[:, None, :] ^ b[None, :, :]].sum(axis=2, dtype=np.int64)


def bow_score(a: dict, b: dict) -> float:
    """DBoW2 L1 score of two L1-normalized BoW vectors: 1 - 0.5 * sum |a - b|, in [0, 1].

    1 means identical; an empty vector scores 0 against anything.
    """
    if not a or not b:
        return 0.0
    l1 = sum(abs(a.get(w, 0.0) - b.get(w, 0.0)) for w in a.keys() | b.keys())
    return max(0.0, 1.0 - 0.5 * l1)


class Vocabulary:
    """Binary visual words with IDF weights; nearest-word lookup with FLANN KD-trees."""

    def __init__(self, words, idf, trees=4, checks=64, seed=0):
        """words: uint8 K x 32 binary word centers, idf: K weights.

        The randomized KD-trees are built with OpenCV's RNG reseeded with `seed` (this resets
        the calling thread's cv2 RNG), so the same words always give the same tree and the same
        approximate word assignments.
        """
        self.words = np.ascontiguousarray(words, dtype=np.uint8).reshape(-1, 32)
        self.idf = np.asarray(idf, dtype=np.float64).reshape(-1)
        assert len(self.idf) == len(self.words), 'one idf weight per word'
        self.checks = checks
        # FLANN may keep a pointer to the data: keep the array alive as long as the index.
        self._data = unpack_bits(self.words)
        cv2.setRNGSeed(seed)
        self._index = cv2.flann_Index(self._data, dict(algorithm=1, trees=trees))

    @classmethod
    def train(cls, descriptor_sets, size=500, iterations=20, seed=0, trees=4, checks=64):
        """Learn a vocabulary from a list of uint8 N_i x 32 descriptor arrays (one per image).

        Deterministic for a given seed (used for k-means and for the KD-trees).

        k-means (k-means++ seeding) on the unpacked bits, centers binarized with the
        k-majority rule; idf_i = log(N_images / n_i), n_i = images containing word i
        (words never seen get log(N_images)).
        """
        sets = [np.asarray(d, dtype=np.uint8).reshape(-1, 32) for d in descriptor_sets]
        data = unpack_bits(np.concatenate(sets))
        k = min(size, len(data))
        cv2.setRNGSeed(seed)
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, iterations, 0.5)
        _, _, centers = cv2.kmeans(data, k, None, criteria, 1, cv2.KMEANS_PP_CENTERS)
        words = np.packbits(centers > 0.5, axis=1)
        vocabulary = cls(words, np.zeros(k), trees, checks, seed)
        n_images = len(sets)
        seen = np.zeros(k)
        for d in sets:
            seen[np.unique(vocabulary.words_of(d))] += 1
        vocabulary.idf = np.log(n_images / np.maximum(seen, 1))
        return vocabulary

    @property
    def size(self) -> int:
        """Number of words K."""
        return len(self.words)

    def words_of(self, descriptors) -> np.ndarray:
        """Index (int, N) of the (approximately) nearest word of each descriptor."""
        d = np.asarray(descriptors, dtype=np.uint8).reshape(-1, 32)
        if len(d) == 0:
            return np.zeros(0, dtype=np.int64)
        indices, _ = self._index.knnSearch(unpack_bits(d), 1, params=dict(checks=self.checks))
        return indices[:, 0].astype(np.int64)

    def bow(self, descriptors) -> dict:
        """TF-IDF bag of words {word: weight}, L1-normalized ({} if empty or all-zero)."""
        words = self.words_of(descriptors)
        if len(words) == 0:
            return {}
        ids, counts = np.unique(words, return_counts=True)
        weights = counts / len(words) * self.idf[ids]
        total = weights.sum()
        if total <= 0.0:
            return {}
        return {int(w): float(v / total) for w, v in zip(ids, weights) if v > 0.0}

    def save(self, path):
        """Save words and idf to a .npz file."""
        np.savez(path, words=self.words, idf=self.idf)

    @classmethod
    def load(cls, path, trees=4, checks=64, seed=0):
        """Load a vocabulary saved with save()."""
        with np.load(path) as data:
            return cls(data['words'], data['idf'], trees, checks, seed)


class KeyframeDatabase:
    """Keyframe BoW vectors, scored all at once to retrieve the most similar keyframes.

    The vectors are rows of a dense matrix (keyframes x words). For L1-normalized vectors the
    DBoW2 L1 score 1 - 0.5 * |a - b|_1 equals sum(min(a, b)), so one vectorized min + sum scores
    every keyframe: ~0.3 ms with 300 keyframes, against ~26 ms scoring them one by one in Python
    through an inverted index (measured on the dev PC). Keyframes sharing no word score 0 and
    are never returned, as with an inverted index.
    """

    def __init__(self):
        self._ids = []                    # keyframe id of each row
        self._rows = {}                   # keyframe id -> row
        self._matrix = np.zeros((64, 0), np.float32)

    def _reserve(self, rows, columns):
        """Grow the matrix (doubling the rows) so it has at least rows x columns."""
        have_rows, have_cols = self._matrix.shape
        if rows <= have_rows and columns <= have_cols:
            return
        grown = np.zeros((max(have_rows * (2 if rows > have_rows else 1), rows),
                          max(have_cols, columns)), np.float32)
        grown[:have_rows, :have_cols] = self._matrix
        self._matrix = grown

    def add(self, keyframe_id, bow):
        """Store the BoW vector of a keyframe (replaces a previous one with the same id)."""
        row = self._rows.get(keyframe_id)
        if row is None:
            row = len(self._ids)
            self._rows[keyframe_id] = row
            self._ids.append(keyframe_id)
        self._reserve(row + 1, max(bow, default=-1) + 1)
        self._matrix[row] = 0.0
        for w, weight in bow.items():
            self._matrix[row, w] = weight

    def query(self, bow, top_k=5, exclude=()) -> list:
        """Best keyframes [(id, score)] sharing at least one word with bow, by score desc."""
        if not self._ids or not bow:
            return []
        n, columns = len(self._ids), self._matrix.shape[1]
        q = np.zeros(columns, np.float32)
        for w, weight in bow.items():
            if w < columns:              # words no keyframe has cannot add to any score
                q[w] = weight
        scores = np.minimum(self._matrix[:n], q).sum(axis=1)
        for keyframe_id in exclude:
            if keyframe_id in self._rows:
                scores[self._rows[keyframe_id]] = -1.0
        order = np.argsort(-scores, kind="stable")[:top_k]
        return [(self._ids[j], float(scores[j])) for j in order if scores[j] > 0.0]

    def __len__(self):
        return len(self._ids)
