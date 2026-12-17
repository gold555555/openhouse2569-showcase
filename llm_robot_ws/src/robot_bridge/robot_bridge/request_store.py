"""Durable duplicate rejection; no stored command is ever replayed."""
import fcntl
import os
from pathlib import Path
import sqlite3


class RequestStore:
    def __init__(self, filename):
        path = Path(filename).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.lock = open(str(path) + '.lock', 'a')
        os.chmod(str(path) + '.lock', 0o600)
        self.db = None
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.db = sqlite3.connect(path, check_same_thread=False, timeout=2)
            os.chmod(path, 0o600)
            self.db.execute('PRAGMA synchronous=FULL')
            self.db.execute('CREATE TABLE IF NOT EXISTS seen (request_id TEXT PRIMARY KEY)')
            self.db.execute('CREATE TABLE IF NOT EXISTS outcomes '
                            '(request_id TEXT PRIMARY KEY, status INTEGER, error_code INTEGER)')
            self.db.execute('CREATE TABLE IF NOT EXISTS unfinished (request_id TEXT PRIMARY KEY)')
            self.db.commit()
        except Exception:
            self.close()
            raise

    def reserve(self, request_id):
        with self.db:
            cursor = self.db.execute('INSERT OR IGNORE INTO seen VALUES (?)', (request_id,))
        return cursor.rowcount == 1

    def close(self):
        if self.db is not None:
            self.db.close()
            self.db = None
        if not self.lock.closed:
            self.lock.close()

    def terminal(self, request_id, status, error_code):
        with self.db:
            self.db.execute('INSERT OR REPLACE INTO outcomes VALUES (?, ?, ?)',
                            (request_id, status, error_code))

    def outcomes(self):
        return [dict(request_id=r[0], status=r[1], error_code=r[2]) for r in self.db.execute(
            'SELECT request_id,status,error_code FROM outcomes ORDER BY rowid DESC LIMIT 256')]

    def mark_active(self, request_id):
        with self.db:
            self.db.execute('INSERT INTO unfinished VALUES (?)', (request_id,))

    def clear_active(self, request_id):
        with self.db:
            self.db.execute('DELETE FROM unfinished WHERE request_id=?', (request_id,))

    def unfinished(self):
        return [row[0] for row in self.db.execute('SELECT request_id FROM unfinished')]
