import importlib.util
import os
from pathlib import Path
import tempfile
import unittest

SPEC = importlib.util.spec_from_file_location(
    "private_storage", Path(__file__).parents[1] / "qbo_vision_py" / "private_storage.py")
M = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(M)


class PrivatePolicyTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.home = Path(self.temp.name)
        self.root = self.home / "qbo_private"
        self.vision = self.root / "vision"
        self.learning = self.vision / "learning"
        self.faces = self.vision / "faces"
        for path in (self.root, self.vision, self.learning, self.faces):
            path.mkdir(mode=0o700)

    def test_default_and_explicit(self):
        self.assertEqual(M.resolve("", "learning", self.home), self.learning)
        self.assertEqual(M.resolve(str(self.faces), "faces", self.home), self.faces)

    def test_refuse_relative_and_other_path(self):
        for path in ("faces/learn", str(self.home / "workspace"), str(self.vision / "../vision/learning")):
            with self.assertRaises(ValueError):
                M.resolve(path, "learning", self.home)

    def test_missing_no_creation(self):
        self.learning.rmdir()
        with self.assertRaises(ValueError):
            M.capture_directory("", "Synthetic", self.home)
        self.assertFalse(self.learning.exists())

    def test_permissions(self):
        for path in (self.root, self.vision, self.learning):
            path.chmod(0o755)
            with self.assertRaises(ValueError):
                M.resolve("", "learning", self.home)
            path.chmod(0o700)

    def test_symlink(self):
        self.learning.rmdir()
        self.learning.symlink_to(self.faces, target_is_directory=True)
        with self.assertRaises(ValueError):
            M.resolve("", "learning", self.home)

    def test_name(self):
        for name in ("", "unknown", " ", ".", "..", "../bad", "a/b", "a\\b", "a\n"):
            with self.assertRaises(ValueError):
                M.capture_directory("", name, self.home)
        self.assertEqual(list(self.learning.iterdir()), [])

    def test_private_capture(self):
        path = M.capture_directory("", "Synthetic Person", self.home)
        self.assertEqual(path.stat().st_mode & 0o777, 0o700)
        file = path / "sample.jpg"
        M.write_exclusive(file, b"synthetic")
        self.assertEqual(file.stat().st_mode & 0o777, 0o600)
        self.assertEqual(file.read_bytes(), b"synthetic")

    def test_capture_link_rejected(self):
        (self.learning / "Synthetic").symlink_to(self.faces, target_is_directory=True)
        with self.assertRaises(ValueError):
            M.capture_directory("", "Synthetic", self.home)

    def test_no_overwrite(self):
        path = M.capture_directory("", "Synthetic", self.home) / "sample.jpg"
        M.write_exclusive(path, b"first")
        with self.assertRaises(FileExistsError):
            M.write_exclusive(path, b"second")
        self.assertEqual(path.read_bytes(), b"first")

    def test_no_follow_file(self):
        path = M.capture_directory("", "Synthetic", self.home) / "sample.jpg"
        outside = self.home / "outside"
        outside.write_bytes(b"unchanged")
        path.symlink_to(outside)
        with self.assertRaises(FileExistsError):
            M.write_exclusive(path, b"secret")
        self.assertEqual(outside.read_bytes(), b"unchanged")

    def test_legacy_entry_point_disabled(self):
        spec = importlib.util.spec_from_file_location(
            "legacy", Path(__file__).parents[1] / "qbo_vision_py" / "face_recognizer_node.py")
        legacy = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(legacy)
        self.assertEqual(legacy.main(), 1)


if __name__ == "__main__":
    unittest.main()
