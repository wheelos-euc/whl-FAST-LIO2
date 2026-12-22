import re
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools import check_build


class CheckBuildTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        for name in ("VERSION", "MODULE.bazel", "deps.repos"):
            (self.root / name).write_text((check_build.ROOT / name).read_text())
        self.root_patch = patch.object(check_build, "ROOT", self.root)
        self.root_patch.start()
        self.addCleanup(self.root_patch.stop)

    def test_matching_versions_and_pins(self):
        self.assertEqual(
            check_build.check(), (self.root / "VERSION").read_text().strip()
        )

    def test_rejects_mismatched_version(self):
        (self.root / "VERSION").write_text("9.8.7\n")
        with self.assertRaisesRegex(ValueError, "MODULE.bazel version"):
            check_build.check()

    def test_rejects_mismatched_dependency_pin(self):
        path = self.root / "deps.repos"
        path.write_text(
            re.sub(
                r"(?m)^(    version: )[0-9a-f]{40}$",
                r"\g<1>" + "0" * 40,
                path.read_text(),
                count=1,
            )
        )
        with self.assertRaisesRegex(ValueError, "pins differ"):
            check_build.check()

    def test_rejects_wrong_release_tag(self):
        with self.assertRaisesRegex(ValueError, "release tag must"):
            check_build.check(tag="v9.8.7")

    def test_rejects_dirty_release(self):
        version = (self.root / "VERSION").read_text().strip()
        with patch.object(check_build, "git", return_value=" M tracked"):
            with self.assertRaisesRegex(ValueError, "clean checkout"):
                check_build.check(tag=f"v{version}")

    def test_accepts_matching_clean_release_tag(self):
        version = (self.root / "VERSION").read_text().strip()
        with patch.object(check_build, "git", side_effect=["", "commit", "commit"]):
            self.assertEqual(check_build.check(tag=f"v{version}"), version)

    def test_rejects_tag_on_another_commit(self):
        version = (self.root / "VERSION").read_text().strip()
        with patch.object(check_build, "git", side_effect=["", "other", "commit"]):
            with self.assertRaisesRegex(ValueError, "does not identify HEAD"):
                check_build.check(tag=f"v{version}")

    def test_rejects_mismatched_local_checkout(self):
        for checkout in ("core", "wheelos_msgs"):
            (self.root / "pkgs" / checkout / ".git").mkdir(parents=True)
        with patch.object(check_build, "git", return_value="0" * 40):
            with self.assertRaisesRegex(ValueError, "expected"):
                check_build.check(dev=True)


if __name__ == "__main__":
    unittest.main()
