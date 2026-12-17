import importlib.util
from pathlib import Path
import sqlite3
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('recovery', Path(__file__).with_name('recover_stopped_request.py'))
r = importlib.util.module_from_spec(spec); spec.loader.exec_module(r)


class RecoveryTests(unittest.TestCase):
    def test_orphan_preview_and_apply_preserve_successes_and_duplicate_guard(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d); (root / '.tb3_stack').mkdir()
            db = sqlite3.connect(root / '.tb3_stack/request_ids_domain30.sqlite3')
            db.executescript("CREATE TABLE seen(request_id TEXT PRIMARY KEY); CREATE TABLE unfinished(request_id TEXT PRIMARY KEY); CREATE TABLE outcomes(request_id TEXT PRIMARY KEY,status INTEGER,error_code INTEGER); INSERT INTO seen VALUES ('done'); INSERT INTO unfinished VALUES ('orphan'); INSERT INTO outcomes VALUES ('done',4,0);")
            with patch.object(r.Path, 'home', return_value=root), patch.object(r.subprocess, 'run', return_value=SimpleNamespace(returncode=1, stdout='')):
                r.main(['--request-id', 'orphan'])
                self.assertEqual(db.execute('SELECT COUNT(*) FROM unfinished').fetchone()[0], 1)
                with self.assertRaisesRegex(RuntimeError, 'named orphan'):
                    r.main(['--request-id', 'wrong', '--apply'])
                r.main(['--request-id', 'orphan', '--apply'])
            self.assertEqual(db.execute('SELECT * FROM unfinished').fetchall(), [])
            self.assertEqual(db.execute("SELECT status,error_code FROM outcomes WHERE request_id='done'").fetchone(), (4, 0))
            self.assertEqual(db.execute("SELECT status,error_code FROM outcomes WHERE request_id='orphan'").fetchone(), (6, 99))
            self.assertEqual(db.execute("SELECT request_id FROM seen WHERE request_id='orphan'").fetchone(), ('orphan',))
            self.assertEqual(len(list((root / 'tb3_fix_backups').glob('*/request_ids_domain30.sqlite3'))), 1)
            db.close()

    def test_running_stack_blocks_even_preview(self):
        with patch.object(r.subprocess, 'run', return_value=SimpleNamespace(returncode=0, stdout='123 nav2_container')):
            with self.assertRaisesRegex(RuntimeError, 'still be running'):
                r.main(['--request-id', 'orphan', '--apply'])
