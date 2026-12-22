"""Verify the shipped FAST-LIO2 runtime layout and relocation."""

import os
import subprocess
import tarfile
import tempfile
import unittest
from pathlib import Path


class RuntimeArchiveTest(unittest.TestCase):
    def test_archive_contains_relocatable_component(self):
        runfiles = Path(os.environ["TEST_SRCDIR"]) / os.environ["TEST_WORKSPACE"]
        archive = runfiles / "fast_lio2_archive.tar"
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary) / "relocated runtime"
            root.mkdir()
            with tarfile.open(archive) as product:
                self.assertTrue(product.getmember("bin/mainboard").mode & 0o111)
                self.assertTrue(product.getmember("bin/cyber_recorder").mode & 0o111)
                product.extractall(root)

            self.assertTrue((root / "lib/libfast_lio2_component.so").is_file())
            dag = (root / "dag/fast_lio2/fast_lio2.dag").read_text()
            self.assertIn('module_library : "libfast_lio2_component.so"', dag)
            self.assertIn('config_file_path : "conf/fast_lio2/fast_lio2.pb.txt"', dag)
            self.assertTrue((root / "conf/fast_lio2/fast_lio2.pb.txt").is_file())
            config = (root / "conf/fast_lio2/fast_lio2.pb.txt").read_text()
            self.assertNotIn("initial_rotation_lidar_to_imu_qw:", config)
            self.assertIn(
                'notifier_type: "condition"', (root / "conf/cyber.pb.conf").read_text()
            )

            result = subprocess.run(
                [
                    "bash",
                    "-c",
                    'source "$1/bin/setup.bash"; printf "%s" "$WHEELOS_RUNTIME_ROOT"',
                    "test",
                    str(root),
                ],
                env={"PATH": os.environ["PATH"]},
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertEqual(result.stdout, str(root))
            subprocess.run(
                [
                    "bash",
                    "-c",
                    'source "$1/bin/setup.bash"; exec mainboard --help',
                    "test",
                    str(root),
                ],
                env={"PATH": os.environ["PATH"]},
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                check=True,
                timeout=15,
            )


if __name__ == "__main__":
    unittest.main()
