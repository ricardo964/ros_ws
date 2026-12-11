"""Monocular visual localization that corrects the odometry drift (no ROS, so it is unit-tested).

The odometry (commanded speed + IMU heading) drifts. The camera sees the same places again, and
recognizing them gives an absolute reference. The localizer keeps a sparse map of 3D points and
estimates, for every processed frame, where the camera must be to see those points where it sees
them:

  1. Features: ORB keypoints and binary descriptors of the frame (features.OrbExtractor).
  2. Candidates: the most recent keyframes plus the keyframes that look most similar according
     to the bag of words (vocabulary.KeyframeDatabase, words looked up with a KD-tree). This is
     what finds an old place again after a long loop, without matching against the whole map.
  3. Pose: the frame's descriptors are matched (Hamming, ratio test) against the 3D map points
     of the candidates, and PnP + RANSAC gives the camera pose -> robot pose in the map. A pose
     is accepted only if enough points agree and it is physically plausible: the robot still on
     the floor (height ~0, tilt ~0) and not too far from where the odometry says it is.
  4. Correction: the drift is the transform map -> odom that makes the odometry agree with the
     camera. Each accepted pose moves it a fraction (correction_gain) towards the measured one,
     so single bad estimates cannot make the robot jump.
  5. Mapping: every keyframe_distance metres or keyframe_angle radians a keyframe is stored with
     its (corrected) pose. Its keypoints are matched with the previous keyframe and triangulated
     from the two known camera poses -> new 3D map points. The metric scale comes from the
     odometry (a single camera cannot measure distances by itself).

The vocabulary is trained from the first keyframes if none is given; until then all keyframes are
candidates (fine while the map is small).

Limitations: no bundle adjustment or pose-graph optimization, so points mapped while the
odometry was drifting keep that error; the correction is mainly obtained when the robot sees again
places mapped earlier (e.g. where it started).
"""

from dataclasses import dataclass, field

import cv2
import numpy as np

from localizacion.features import OrbExtractor
from localizacion.geometry import (camera_pose, estimate_camera_pose, project,
                                   robot_pose_from_camera, se2_compose, se2_interpolate,
                                   se2_inverse, triangulate)
from localizacion.vocabulary import KeyframeDatabase, Vocabulary


@dataclass
class LocalizerConfig:
    # keyframes
    keyframe_distance: float = 0.15        # m travelled since the last keyframe
    keyframe_angle: float = 0.26           # rad turned since the last keyframe (~15°)
    # bag of words
    vocabulary_size: int = 500             # words, when trained here
    vocabulary_training_keyframes: int = 20
    kd_trees: int = 4                      # FLANN randomized KD-trees
    kd_checks: int = 32                    # leaves visited per lookup (speed vs accuracy)
    candidate_keyframes: int = 5           # most similar keyframes (bag of words)
    recent_keyframes: int = 3              # latest keyframes, always candidates
    # descriptor matching
    max_hamming: int = 50                  # of 256 bits
    ratio: float = 0.8                     # best / second best distance (Lowe's ratio test)
    # pose estimation
    min_inliers: int = 30                  # few inliers (e.g. turning in place) give bad poses
    pnp_reprojection_px: float = 3.0
    max_height_error: float = 0.05         # m, robot origin height in the estimated pose
    max_tilt: float = 0.10                 # rad (~6°): facing a flat wall, PnP can trade
                                           # camera height for tilt; the robot does not tilt
    max_jump: float = 1.0                  # m, estimated vs odometry-predicted position
    correction_gain: float = 0.3           # 0..1, fraction of the correction applied per frame
    # triangulation
    triangulation_reprojection_px: float = 2.0
    min_parallax_deg: float = 2.0          # lower = more points but worse depths
    max_depth: float = 6.0                 # m
    association_reprojection_px: float = 5.0
    triangulation_keyframes: int = 3       # earlier keyframes a new one is triangulated with


@dataclass
class Keyframe:
    id: int
    pose: tuple                 # robot pose in the map when it was taken
    t_world_cam: np.ndarray
    points: np.ndarray          # N x 2 pixels
    descriptors: np.ndarray     # N x 32 uint8
    point_ids: np.ndarray       # N, map point of each keypoint (-1 = none)
    bow: dict = field(default_factory=dict)


@dataclass
class LocalizationResult:
    pose: tuple                 # robot pose in the map (odometry + correction)
    correction: tuple           # map -> odom transform (x, y, theta)
    localized: bool             # the camera pose of this frame was accepted
    inliers: int = 0
    measured_pose: tuple = None  # robot pose measured by the camera (if localized)
    keyframe: bool = False      # a keyframe was added


class MapPoints:
    """3D map points with one representative descriptor each.

    Stored in buffers that double their capacity when full, so adding points costs amortized
    O(1) instead of copying the whole map every keyframe. `positions` and `descriptors` are
    views of the used part.
    """

    def __init__(self, capacity=1024):
        self._positions = np.zeros((capacity, 3))
        self._descriptors = np.zeros((capacity, 32), np.uint8)
        self._size = 0

    def __len__(self):
        return self._size

    @property
    def positions(self):
        return self._positions[:self._size]

    @property
    def descriptors(self):
        return self._descriptors[:self._size]

    def add(self, positions, descriptors):
        """Append points; returns their ids."""
        n = len(positions)
        if self._size + n > len(self._positions):
            capacity = max(2 * len(self._positions), self._size + n)
            self._positions = np.resize(self._positions, (capacity, 3))
            self._descriptors = np.resize(self._descriptors, (capacity, 32))
        first = self._size
        self._positions[first:first + n] = positions
        self._descriptors[first:first + n] = descriptors
        self._size += n
        return np.arange(first, self._size)


def match_descriptors(query, train, max_hamming=50, ratio=0.8):
    """Match binary descriptors: (query index, train index) arrays, one query per train point.

    Brute-force Hamming (OpenCV, SIMD) with Lowe's ratio test and a maximum distance; if several
    query descriptors pick the same train point, only the closest is kept.
    """
    if len(query) == 0 or len(train) == 0:
        return np.zeros(0, int), np.zeros(0, int)
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
    k = 2 if len(train) >= 2 else 1
    best = {}
    for candidates in matcher.knnMatch(query, train, k=k):
        if not candidates:
            continue
        m = candidates[0]
        if m.distance > max_hamming:
            continue
        if len(candidates) == 2 and m.distance > ratio * candidates[1].distance:
            continue
        if m.trainIdx not in best or m.distance < best[m.trainIdx][1]:
            best[m.trainIdx] = (m.queryIdx, m.distance)
    if not best:
        return np.zeros(0, int), np.zeros(0, int)
    train_idx = np.fromiter(best.keys(), int)
    query_idx = np.array([best[t][0] for t in train_idx], int)
    return query_idx, train_idx


class VisualLocalizer:
    """Keyframe map + bag-of-words retrieval + PnP: estimates the map -> odom correction."""

    def __init__(self, t_base_cam, k=None, d=None, config=None, extractor=None, vocabulary=None):
        self.t_base_cam = t_base_cam
        self.k, self.d = k, d
        self.cfg = config or LocalizerConfig()
        self.extractor = extractor or OrbExtractor()
        self.vocabulary = vocabulary
        self.database = KeyframeDatabase()
        self.keyframes = []
        self.map_points = MapPoints()
        self.correction = (0.0, 0.0, 0.0)  # map -> odom

    def set_camera(self, k, d):
        """Camera intrinsics (3x3) and distortion coefficients."""
        self.d = np.asarray(d, np.float64)
        self.k = np.asarray(k, np.float64)   # last: process() checks k

    # --- per frame ----------------------------------------------------------------------------

    def process(self, gray, odom_pose) -> LocalizationResult:
        """Process one grayscale image taken at odometry pose odom_pose (x, y, theta)."""
        if self.k is None:
            raise RuntimeError("camera intrinsics not set")
        points, descriptors = self.extractor.detect(gray)
        predicted = se2_compose(self.correction, odom_pose)
        keypoint_ids = np.full(len(points), -1)
        result = LocalizationResult(predicted, self.correction, False)

        # bag of words once per frame: used for retrieval and, if it becomes one, the keyframe
        bow = self.vocabulary.bow(descriptors) if self.vocabulary is not None else None
        estimate = self._localize(points, descriptors, predicted, bow)
        if estimate is not None:
            measured, inliers, frame_idx, point_ids = estimate
            target = se2_compose(measured, se2_inverse(odom_pose))
            self.correction = se2_interpolate(self.correction, target, self.cfg.correction_gain)
            keypoint_ids[frame_idx] = point_ids
            result = LocalizationResult(se2_compose(self.correction, odom_pose), self.correction,
                                        True, inliers, measured)

        if self._needs_keyframe(result.pose):
            # stored at the blended pose: a single PnP measurement is noisier (storing keyframes
            # at the measured pose raised the worst error from 2 to 8 cm in the tests)
            self._add_keyframe(result.pose, points, descriptors, keypoint_ids, bow)
            result.keyframe = True
        return result

    def _candidates(self):
        """Keyframes whose map points are matched: recent ones + bag-of-words neighbours."""
        recent = [kf.id for kf in self.keyframes[-self.cfg.recent_keyframes:]]
        if self.vocabulary is None:
            return [kf.id for kf in self.keyframes]   # small map: everything
        return recent

    def _localize(self, points, descriptors, predicted, bow=None):
        """Camera pose from the map: (robot pose, inliers, frame indices, point ids) or None."""
        if len(descriptors) == 0 or len(self.map_points) == 0:
            return None
        candidates = set(self._candidates())
        if bow is not None:
            similar = self.database.query(bow, self.cfg.candidate_keyframes, exclude=candidates)
            candidates.update(kf_id for kf_id, _ in similar)
        ids = [kf.point_ids[kf.point_ids >= 0] for kf in self.keyframes if kf.id in candidates]
        point_ids = np.unique(np.concatenate(ids)) if ids else np.zeros(0, int)
        if len(point_ids) < self.cfg.min_inliers:
            return None

        frame_idx, map_idx = match_descriptors(descriptors, self.map_points.descriptors[point_ids],
                                               self.cfg.max_hamming, self.cfg.ratio)
        if len(frame_idx) < self.cfg.min_inliers:
            return None
        matched_points = point_ids[map_idx]
        t_world_cam, inliers = estimate_camera_pose(
            self.map_points.positions[matched_points], points[frame_idx], self.k, self.d,
            self.cfg.pnp_reprojection_px, self.cfg.min_inliers)
        if t_world_cam is None:
            return None
        pose, height, tilt = robot_pose_from_camera(t_world_cam, self.t_base_cam)
        jump = np.hypot(pose[0] - predicted[0], pose[1] - predicted[1])
        if (abs(height) > self.cfg.max_height_error or tilt > self.cfg.max_tilt
                or jump > self.cfg.max_jump):
            return None
        return pose, len(inliers), frame_idx[inliers], matched_points[inliers]

    # --- mapping ------------------------------------------------------------------------------

    def _needs_keyframe(self, pose):
        if not self.keyframes:
            return True
        last = self.keyframes[-1].pose
        turned = abs(se2_compose(se2_inverse(last), pose)[2])
        moved = np.hypot(pose[0] - last[0], pose[1] - last[1])
        return moved >= self.cfg.keyframe_distance or turned >= self.cfg.keyframe_angle

    def _add_keyframe(self, pose, points, descriptors, point_ids, bow=None):
        keyframe = Keyframe(len(self.keyframes), pose, camera_pose(pose, self.t_base_cam),
                            points, descriptors, point_ids.copy())
        # newest first: reuse the points of the previous keyframe, then triangulate what is
        # left against older keyframes too (longer baseline -> more parallax when driving
        # straight towards what the camera sees)
        for previous in reversed(self.keyframes[-self.cfg.triangulation_keyframes:]):
            self._triangulate(previous, keyframe)
        self.keyframes.append(keyframe)

        descriptors_seen = sum(len(kf.descriptors) for kf in self.keyframes)
        if (self.vocabulary is None
                and len(self.keyframes) >= self.cfg.vocabulary_training_keyframes
                # enough texture for every word (a dark or blank start postpones the training,
                # instead of saving a tiny vocabulary for good)
                and descriptors_seen >= 5 * self.cfg.vocabulary_size):
            self.vocabulary = Vocabulary.train([kf.descriptors for kf in self.keyframes],
                                               self.cfg.vocabulary_size, trees=self.cfg.kd_trees,
                                               checks=self.cfg.kd_checks)
            for kf in self.keyframes:      # index the keyframes taken before the vocabulary
                kf.bow = self.vocabulary.bow(kf.descriptors)
                self.database.add(kf.id, kf.bow)
        elif self.vocabulary is not None:
            keyframe.bow = bow if bow is not None else self.vocabulary.bow(descriptors)
            self.database.add(keyframe.id, keyframe.bow)

    def _triangulate(self, previous, current):
        """Match the new keyframe's unmapped keypoints with an earlier keyframe: reuse its map
        points or triangulate new ones."""
        free = np.flatnonzero(current.point_ids < 0)
        query_idx, train_idx = match_descriptors(current.descriptors[free], previous.descriptors,
                                                 self.cfg.max_hamming, self.cfg.ratio)
        cur_idx = free[query_idx]
        prev_ids = previous.point_ids[train_idx]

        # already mapped in the previous keyframe: associate if it reprojects where it was seen
        known = prev_ids >= 0
        if np.any(known):
            pixels, depth = project(self.map_points.positions[prev_ids[known]],
                                    current.t_world_cam, self.k, self.d)
            error = np.linalg.norm(pixels - current.points[cur_idx[known]], axis=1)
            ok = (depth > 0) & (error < self.cfg.association_reprojection_px)
            ok &= ~np.isin(prev_ids[known], current.point_ids)   # not already in this keyframe
            current.point_ids[cur_idx[known][ok]] = prev_ids[known][ok]

        # new: triangulate from the two keyframe poses
        new = ~known
        if not np.any(new):
            return
        positions, valid = triangulate(
            previous.points[train_idx[new]], current.points[cur_idx[new]],
            previous.t_world_cam, current.t_world_cam, self.k, self.d,
            self.cfg.triangulation_reprojection_px, self.cfg.min_parallax_deg,
            self.cfg.max_depth)
        if not np.any(valid):
            return
        ids = self.map_points.add(positions[valid], current.descriptors[cur_idx[new][valid]])
        current.point_ids[cur_idx[new][valid]] = ids
        previous.point_ids[train_idx[new][valid]] = ids
