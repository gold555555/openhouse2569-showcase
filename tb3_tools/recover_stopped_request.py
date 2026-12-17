#!/usr/bin/env python3
"""Reconcile one named orphan only after all robot processes have stopped.

Default is read-only preview. No stored goal is ever executed or replayed.
"""
import argparse
import fcntl
import json
from pathlib import Path
import sqlite3
import subprocess
import time


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--request-id', required=True)
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args(argv)
    running = subprocess.run(['pgrep', '-af',
        '[r]obot_bridge_node|[/]component_container[^ ]*.*nav2_container|'
        '[/]nav2_[^ /]+/|[/]turtlebot3_ros|[/]ld08_driver/ld08_driver|[r]os2 launch'],
        capture_output=True, text=True, check=False)
    if running.returncode not in (0, 1) or running.stdout.strip():
        raise RuntimeError('Robot/ROS processes may still be running; no request changes: ' + running.stdout)
    path = Path.home() / '.tb3_stack/request_ids_domain30.sqlite3'
    if not path.exists():
        raise RuntimeError('No request store at ' + str(path))
    with open(str(path) + '.lock', 'a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        con = sqlite3.connect('file:' + str(path) + '?mode=rw', uri=True)
        try:
            rows = [r[0] for r in con.execute('SELECT request_id FROM unfinished')]
            if rows != [args.request_id]:
                raise RuntimeError('Expected exactly the named orphan; no changes: ' + repr(rows))
            existing = con.execute('SELECT status,error_code FROM outcomes WHERE request_id=?',
                                   (args.request_id,)).fetchone()
            if existing and existing[0] not in (4, 5, 6):
                raise RuntimeError('Existing outcome is not terminal; inspect manually')
            report = {'request_id': args.request_id, 'apply': args.apply,
                      'existing_outcome': existing, 'resolved_outcome': existing or [6, 99],
                      'reason': 'No ROS/motion processes remain. Original arrival is unconfirmed; record ABORTED/error99 if no terminal outcome exists. Preserve duplicate-ID protection. No replay.'}
            if args.apply:
                backup = Path.home() / 'tb3_fix_backups' / ('orphan_' + str(time.time_ns()))
                backup.mkdir(parents=True)
                with sqlite3.connect(backup / path.name) as out:
                    con.backup(out)
                (backup / path.name).chmod(0o600)
                report['backup'] = str(backup)
                (backup / 'reason.json').write_text(json.dumps(report, indent=2) + '\n')
                with con:
                    # Keep the ID reserved even if an older store lacked it.
                    con.execute('INSERT OR IGNORE INTO seen VALUES (?)', (args.request_id,))
                    if existing is None:
                        con.execute('INSERT INTO outcomes VALUES (?,6,99)', (args.request_id,))
                    con.execute('DELETE FROM unfinished WHERE request_id=?', (args.request_id,))
            print(json.dumps(report, indent=2))
        finally:
            con.close()


if __name__ == '__main__':
    main()
