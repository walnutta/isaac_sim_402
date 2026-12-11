"""Offline tests for camera-based vessel localisation (synthetic mask and depth images)."""
import math
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lab_runtime.perception import fit_circle, rim_center_pixels, pixel_to_world  # noqa: E402

W, H, F, AP = 640, 480, 18., 20.955


def synthetic(center_xy, cam_eye, rim_z=1.05, floor_z=.903, outer=.030, inner=.027):
    """Top-down render of an open beaker: rim ring at rim_z, floor disc at floor_z, spout bump."""
    fx = F / AP * W
    v, u = np.mgrid[0:H, 0:W].astype(float)
    mask = np.zeros((H, W), bool); depth = np.full((H, W), np.inf)
    for z, r_out, r_in in ((floor_z, inner, 0.), (rim_z, outer, inner)):
        d = cam_eye[2] - z
        x = (u + .5 - W / 2) / fx * d + cam_eye[0]
        y = -(v + .5 - H / 2) / fx * d + cam_eye[1]
        dx, dy = x - center_xy[0], y - center_xy[1]
        r = np.hypot(dx, dy); ang = np.arctan2(dy, dx)
        r_out_eff = r_out * (1 + (.12 * np.maximum(np.cos(ang), 0) ** 16 if z == rim_z else 0))
        hit = (r <= r_out_eff) & (r >= r_in) & (d < depth)
        depth[hit] = d; mask |= hit
    return mask, depth


class PerceptionTests(unittest.TestCase):
    def test_fit_circle_exact(self):
        a = np.linspace(0, 2 * math.pi, 50)
        cx, cy, r, n = fit_circle(np.column_stack([100 + 30 * np.cos(a), 80 + 30 * np.sin(a)]))
        self.assertAlmostEqual(cx, 100, 6); self.assertAlmostEqual(cy, 80, 6); self.assertAlmostEqual(r, 30, 6)

    def test_center_from_offset_camera(self):
        eye = (-3.45, -4.05, 1.95); true = (-3.7519, -4.034)
        mask, depth = synthetic(true, eye)
        rim = rim_center_pixels(mask, depth)
        cam = np.eye(4); cam[:3, 3] = eye  # looking straight down, +Y up in the image
        world = pixel_to_world(rim['u'], rim['v'], rim['rim_depth_m'], cam, F, AP, W, H)
        err_mm = np.hypot(world[0] - true[0], world[1] - true[1]) * 1000
        self.assertLess(err_mm, 2.0)  # within 2 mm despite the spout and a 30 cm camera offset
        self.assertAlmostEqual(world[2], 1.05, 2)

    def test_invisible_vessel_raises(self):
        with self.assertRaises(RuntimeError):
            rim_center_pixels(np.zeros((H, W), bool), np.ones((H, W)))


if __name__ == '__main__':
    unittest.main()
