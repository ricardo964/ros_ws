"""Synthetic camera for tests: a square room with randomly textured walls, rendered with a
pinhole camera (no distortion) using one homography per wall tile.

Conventions follow localizacion.geometry: T_world_cam maps optical-frame points (z forward,
x right, y down) into the world (z up). The floor and ceiling are flat gray (no features).
"""

import cv2
import numpy as np

# Logitech C270 calibration at 640x360; synthetic images use zero distortion.
K = np.array([[722.95, 0.0, 321.85],
              [0.0, 724.15, 188.45],
              [0.0, 0.0, 1.0]])
D = np.zeros(5)
WIDTH, HEIGHT = 640, 360

NEAR = 0.05            # m, near clipping plane
BACKGROUND = 100       # flat gray for floor, ceiling and anything out of the room


def _texture(rng, width, height):
    """Grayscale tile texture: mid-gray background with many random shapes (ORB-friendly)."""
    img = np.full((height, width), 128, np.uint8)
    area = width * height
    for _ in range(int(area / 600)):
        gray = int(rng.integers(0, 256))
        kind = rng.integers(3)
        x, y = int(rng.integers(width)), int(rng.integers(height))
        size = int(rng.integers(4, max(6, width // 6)))
        if kind == 0:
            cv2.circle(img, (x, y), size // 2, gray, -1, cv2.LINE_AA)
        elif kind == 1:
            w, h = size, int(rng.integers(4, max(6, width // 6)))
            cv2.rectangle(img, (x, y), (x + w, y + h), gray, -1)
        else:
            x2, y2 = x + int(rng.integers(-size, size + 1)), y + int(rng.integers(-size, size + 1))
            cv2.line(img, (x, y), (x2, y2), gray, int(rng.integers(1, 4)), cv2.LINE_AA)
    return cv2.GaussianBlur(img, (3, 3), 0)


class Room:
    """Square room centred at the world origin: walls x = ±half_size and y = ±half_size from
    z = 0 to z = height, split in vertical tiles `tile` m wide, each with its own texture."""

    def __init__(self, half_size=1.5, height=0.8, tile=0.5, seed=0, px_per_m=400):
        self.half_size, self.height, self.px_per_m = half_size, height, px_per_m
        n = int(round(2 * half_size / tile))
        step = 2 * half_size / n
        h = half_size
        # Each wall: (start corner on the floor, unit direction along the wall), going CCW
        # so the texture u axis runs left-to-right when seen from inside the room.
        walls = [((h, -h), (0.0, 1.0)), ((h, h), (-1.0, 0.0)),
                 ((-h, h), (0.0, -1.0)), ((-h, -h), (1.0, 0.0))]
        tex_w, tex_h = int(round(step * px_per_m)), int(round(height * px_per_m))
        self.tiles = []   # (origin = top-left corner in world, e_u, e_v, texture, corners 4x3)
        for w, ((x0, y0), (dx, dy)) in enumerate(walls):
            e_u = np.array([dx, dy, 0.0])
            e_v = np.array([0.0, 0.0, -1.0])           # texture rows go down
            for i in range(n):
                origin = np.array([x0, y0, height]) + i * step * e_u
                corners = np.array([origin, origin + step * e_u,
                                    origin + step * e_u + height * e_v, origin + height * e_v])
                rng = np.random.default_rng([seed, w * n + i])
                self.tiles.append((origin, e_u, e_v, _texture(rng, tex_w, tex_h), corners))

    def render(self, t_world_cam, k=K, width=WIDTH, height=HEIGHT):
        """Grayscale uint8 image of the room seen from T_world_cam (painter's algorithm).

        Each tile is clipped against the near plane in 3D, so tiles partly behind the camera
        are drawn correctly (no wrap-around), then warped with the plane homography.
        """
        image = np.full((height, width), BACKGROUND, np.uint8)
        t_cam_world = np.linalg.inv(t_world_cam)
        r, t = t_cam_world[:3, :3], t_cam_world[:3, 3]
        cam_center = t_world_cam[:3, 3]
        order = sorted(self.tiles, key=lambda tl: -np.linalg.norm(tl[4].mean(0) - cam_center))
        for origin, e_u, e_v, tex, corners in order:
            polygon = _clip_near((r @ corners.T).T + t)
            if len(polygon) < 3:
                continue
            pix = (k @ polygon.T).T
            pix = pix[:, :2] / pix[:, 2:]
            x0, y0 = np.floor(pix.min(0)).astype(int)
            x1, y1 = np.ceil(pix.max(0)).astype(int)
            x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, width), min(y1, height)
            if x1 <= x0 or y1 <= y0:
                continue
            # texture pixel (u, v, 1) -> image pixel, shifted to the ROI
            m = np.column_stack((r @ e_u / self.px_per_m, r @ e_v / self.px_per_m, r @ origin + t))
            shift = np.array([[1.0, 0.0, -x0], [0.0, 1.0, -y0], [0.0, 0.0, 1.0]])
            hom = shift @ k @ m
            roi_size = (x1 - x0, y1 - y0)
            warped = cv2.warpPerspective(tex, hom, roi_size, flags=cv2.INTER_LINEAR,
                                         borderMode=cv2.BORDER_REPLICATE)
            mask = np.zeros((roi_size[1], roi_size[0]), np.uint8)
            cv2.fillConvexPoly(mask, np.round((pix - (x0, y0)) * 16).astype(np.int32), 255,
                               cv2.LINE_8, 4)
            roi = image[y0:y1, x0:x1]
            np.copyto(roi, warped, where=mask.astype(bool))
        return cv2.GaussianBlur(image, (3, 3), 0.6)

    def wall_points(self, n, seed=0):
        """n random 3D points on the walls (N x 3), away from the floor and the ceiling."""
        rng = np.random.default_rng(seed)
        h = self.half_size
        along = rng.uniform(-h, h, n)
        side = rng.choice([-h, h], n)
        on_x = rng.random(n) < 0.5
        z = rng.uniform(0.02, self.height - 0.02, n)
        return np.column_stack((np.where(on_x, side, along), np.where(on_x, along, side), z))


def _clip_near(polygon):
    """Clip a convex polygon (camera frame, N x 3) to depth >= NEAR (Sutherland-Hodgman)."""
    out = []
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        a_in, b_in = a[2] >= NEAR, b[2] >= NEAR
        if a_in:
            out.append(a)
        if a_in != b_in:
            out.append(a + (NEAR - a[2]) / (b[2] - a[2]) * (b - a))
    return np.array(out)
