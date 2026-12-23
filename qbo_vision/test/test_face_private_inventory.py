import importlib.util
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location('inventory', Path(__file__).parents[1] / 'tools/face_private_inventory.py')
M = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(M)


class InventoryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.base = Path(self.temp.name).resolve()
        self.repo = self.base / 'workspace' / 'src'
        self.source = self.repo / 'qbo_vision' / 'faces'
        self.source.mkdir(parents=True)
        self.root = self.base / 'private'
        self.git('init', '-q')
        self.git('config', 'user.name', 'Test')
        self.git('config', 'user.email', 'test@example.invalid')
        (self.source / 'embeddings').mkdir()
        (self.source / 'embeddings' / 'synthetic.bin').write_bytes(b'fake')
        (self.source / 'persons.yaml').write_text('persons: []\n')
        (self.source / 'learn').mkdir()
        (self.source / 'learn' / 'synthetic.txt').write_text('fake image')
        self.git('add', '.')
        self.git('commit', '-qm', 'synthetic')

    def git(self, *args):
        subprocess.run(['git', '-C', str(self.repo), *args], check=True, stdout=subprocess.DEVNULL)

    def test_inventory_read_only(self):
        r = M.inspect(self.repo, self.root)
        self.assertEqual(r['tracked_paths'], 3)
        self.assertEqual(r['historical_paths_local_refs'], 3)
        self.assertEqual(r['source']['faces']['files'], 2)
        self.assertEqual(r['source']['learning']['files'], 1)
        self.assertFalse(self.root.exists())
        self.assertNotIn('synthetic', str(r))

    def test_verified_copy(self):
        before = M.scan(self.source)
        r = M.inspect(self.repo, self.root, True)
        self.assertTrue(r['copy_verified'])
        self.assertEqual(M.scan(self.source), before)
        self.assertEqual(M.scan(self.root / 'vision' / 'faces'), M.split_inventory(before)['faces'])
        self.assertEqual(M.scan(self.root / 'vision' / 'learning'), M.split_inventory(before)['learning'])
        self.assertEqual(self.root.stat().st_mode & 0o777, 0o700)
        for p in (self.root / 'vision').rglob('*'):
            self.assertEqual(p.stat().st_mode & 0o777, 0o700 if p.is_dir() else 0o600)

    def test_existing_destination_rejected(self):
        M.inspect(self.repo, self.root, True)
        with self.assertRaises(M.InventoryError):
            M.inspect(self.repo, self.root, True)

    def test_workspace_rejected(self):
        with self.assertRaises(M.InventoryError):
            M.inspect(self.repo, self.repo.parent / 'build' / 'private', True)

    def test_symlink_rejected(self):
        (self.source / 'link').symlink_to(self.base)
        with self.assertRaises(M.InventoryError):
            M.inspect(self.repo, self.root, True)
        self.assertFalse(self.root.exists())

    def test_fifo_rejected(self):
        os.mkfifo(self.source / 'fifo')
        with self.assertRaises(M.InventoryError):
            M.inspect(self.repo, self.root)

    def test_private_permissions(self):
        self.root.mkdir(mode=0o755)
        with self.assertRaises(M.InventoryError):
            M.inspect(self.repo, self.root, True)

    def test_failed_copy_preserves_source(self):
        before = M.scan(self.source)
        with patch.object(M.shutil, 'copyfileobj', side_effect=OSError('synthetic')):
            with self.assertRaises(OSError):
                M.inspect(self.repo, self.root, True)
        self.assertEqual(M.scan(self.source), before)
        self.assertFalse((self.root / 'vision').exists())
        self.assertEqual(list(self.root.iterdir()), [])

    def test_source_change_rejected(self):
        old = M.shutil.copyfileobj
        def mutate(a, b):
            old(a, b)
            (self.source / 'new').write_text('changed')
        with patch.object(M.shutil, 'copyfileobj', side_effect=mutate):
            with self.assertRaises(M.InventoryError):
                M.inspect(self.repo, self.root, True)
        self.assertFalse((self.root / 'vision').exists())
        self.assertTrue((self.source / 'new').exists())

    def test_missing_tracked_file_rejected(self):
        (self.source / 'persons.yaml').unlink()
        self.assertEqual(M.inspect(self.repo, self.root)['missing_tracked_paths'], 1)
        with self.assertRaises(M.InventoryError):
            M.inspect(self.repo, self.root, True)
        self.assertFalse(self.root.exists())

    def test_history_includes_deleted(self):
        self.git('rm', 'qbo_vision/faces/learn/synthetic.txt')
        self.git('commit', '-qm', 'remove synthetic')
        r = M.inspect(self.repo, self.root)
        self.assertEqual(r['tracked_paths'], 2)
        self.assertEqual(r['historical_paths_local_refs'], 3)


if __name__ == '__main__':
    unittest.main()
