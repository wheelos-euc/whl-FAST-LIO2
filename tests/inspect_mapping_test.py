import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from tools import inspect_mapping


class InspectMappingTest(unittest.TestCase):
    def test_expand_records_dir_and_deduplicate(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            a = root / "map.record.00000"
            b = root / "map.record.00001"
            a.write_bytes(b"a")
            b.write_bytes(b"b")
            self.assertEqual(inspect_mapping.expand_records([str(root), str(a)]), [a.resolve(), b.resolve()])

    def test_expand_records_missing_raises(self):
        with self.assertRaises(FileNotFoundError):
            inspect_mapping.expand_records(["/nonexistent/path/to/missing.record"])

    def test_scene_bounds_ignores_distant_outliers(self):
        rng = np.random.default_rng(7)
        room = rng.uniform([-5, -4, -0.5], [5, 4, 2.5], size=(500, 3))
        outliers = np.array([[80.0, 60.0, 20.0], [-70.0, -50.0, 15.0]])
        pts = np.vstack([room, outliers])
        lo, hi = inspect_mapping.compute_scene_bounds(pts, quantile_low=2.0, quantile_high=98.0, pad_m=1.0)
        self.assertGreater(lo[0], -10.0)
        self.assertLess(hi[0], 10.0)
        self.assertGreater(hi[2], 2.5)

    def test_project_3d_places_target_at_center(self):
        pts = np.array([[1.0, 2.0, 0.5]])
        u, v, depth, valid = inspect_mapping.project_3d(
            pts, cam_target=np.array([1.0, 2.0, 0.5]), yaw=0.3, pitch=0.5, fov_px=500.0, cx=400.0, cy=300.0, dist=12.0
        )
        self.assertTrue(bool(valid[0]))
        self.assertEqual(int(u[0]), 400)
        self.assertEqual(int(v[0]), 300)
        self.assertAlmostEqual(float(depth[0]), 12.0, places=5)

    def test_revisit_z_stats_detects_vertical_offset(self):
        t = np.linspace(0.0, 60.0, 61)
        pos = np.zeros((61, 3))
        pos[:30, 0] = np.linspace(0.0, 10.0, 30)
        pos[30:, 0] = np.linspace(10.0, 0.0, 31)
        pos[30:, 2] = 0.03  # 3 cm offset on return pass
        stats = inspect_mapping.revisit_z_stats(t, pos, min_dt_sec=30.0, max_dist_m=0.25, stride=1)
        self.assertGreater(stats["pairs"], 0)
        self.assertAlmostEqual(stats["median_abs_dz_cm"], 3.0, places=1)

    def test_summarize_trajectory_basic(self):
        rows = [
            (10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            (11.0, 1.0, 0.0, 0.02, 0.0, 0.0, math.sin(0.1), math.cos(0.1)),
            (12.0, 2.0, 0.0, 0.04, 0.0, 0.0, 0.0, 1.0),
        ]
        summary, t, pos, rpy = inspect_mapping.summarize_trajectory(rows)
        self.assertEqual(summary["samples"], 3)
        self.assertAlmostEqual(summary["duration_s"], 2.0, places=2)
        self.assertAlmostEqual(summary["path_length_m"], 2.0, places=3)
        self.assertAlmostEqual(summary["start_end_dz_cm"], 4.0, places=1)
        self.assertEqual(pos.shape, (3, 3))
        self.assertEqual(rpy.shape, (3, 3))
        self.assertEqual(float(t[0]), 0.0)


if __name__ == "__main__":
    unittest.main()
