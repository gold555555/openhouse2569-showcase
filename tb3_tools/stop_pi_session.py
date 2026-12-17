#!/usr/bin/env python3
"""Inspect/stop only ROS processes inherited from one VM's SSH sessions.

No motor requests, goals, config changes, database edits or SIGKILL.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import time


def role(argv):
    if not argv:
        return None
    names = [Path(a).name for a in argv[:2]]
    if 'robot_bridge_node' in names:
        return 'bridge'
    if 'nav2_startup.py' in names:
        return 'navigation_coordinator'
    if any(n.startswith('component_container') for n in names) and any('nav2_container' in a for a in argv):
        return 'navigation'
    if 'fast-discovery-server' in names:
        # Only this stack's Pi-local server; not a separate Discovery instance.
        if '-i' in argv and argv[argv.index('-i')+1:argv.index('-i')+2] == ['1'] and '-p' in argv and argv[argv.index('-p')+1:argv.index('-p')+2] == ['11812']:
            return 'discovery'
    if 'ros2' in names and 'launch' in argv:
        if 'turtlebot3_bringup' in argv:
            return 'bringup_launcher'
        if any(a.endswith('/navigation.launch.py') for a in argv):
            return 'navigation_launcher'
    if 'turtlebot3_ros' in names or 'ld08_driver' in names:
        return 'bringup'
    return None


def identity(pid):
    try:
        fields=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
        return None if fields[0]=='Z' else fields[19]
    except (OSError,IndexError):
        return None


def inspect():
    rows = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        kind=None
        try:
            argv = [a.decode(errors='replace') for a in (entry/'cmdline').read_bytes().split(b'\0') if a]
            kind = role(argv)
            if kind is None:
                continue
            env = dict(item.split(b'=',1) for item in (entry/'environ').read_bytes().split(b'\0') if b'=' in item)
            connection = env.get(b'SSH_CONNECTION',b'').split()
            rows.append({'pid':int(entry.name),'identity':identity(entry.name),'role':kind,
                         'peer':connection[0].decode() if connection else None,
                         'domain':env.get(b'ROS_DOMAIN_ID',b'').decode(),
                         'owner_id':env.get(b'TB3_VM_OWNER_ID',b'').decode()})
        except (FileNotFoundError,ProcessLookupError):
            continue
        except PermissionError:
            if kind is not None:
                rows.append({'pid':int(entry.name),'role':kind,'peer':None,'domain':None,'identity':None})
    return rows


def validate(rows, peer, owner_id=None):
    peers={peer} if isinstance(peer,str) else set(peer)
    foreign = [r for r in rows if
               (r['peer'] not in peers and not (owner_id and r.get('owner_id')==owner_id))
               or (r['role'] != 'discovery' and r['domain'] != '30') or not r['identity']]
    if foreign:
        raise RuntimeError('Unverified/other-owner ROS processes; no signals sent: '+json.dumps(foreign))


def alive(row):
    return row['identity'] is not None and identity(row['pid']) == row['identity']


def send(rows, sig):
    for row in rows:
        if alive(row):
            try:
                os.kill(row['pid'],sig)
            except ProcessLookupError:
                pass


def wait(rows, seconds):
    deadline = time.monotonic()+seconds
    while any(alive(row) for row in rows) and time.monotonic()<deadline:
        time.sleep(.2)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--peer',required=True,action='append')
    parser.add_argument('--apply',action='store_true')
    parser.add_argument('--owner-id',help='stable VM owner label inherited by managed processes')
    args=parser.parse_args(argv)
    rows=inspect();validate(rows,args.peer,args.owner_id)
    print(json.dumps({'apply':args.apply,'owned_processes':rows}),flush=True)
    if not args.apply:
        return 0
    # Bridge cancellation/persistence happens while Nav2 and sensors are alive.
    stages = [({'bridge'},35),({'navigation_launcher','navigation','navigation_coordinator'},10),
              ({'bringup_launcher','bringup'},10),({'discovery'},5)]
    for kinds,seconds in stages:
        stage=[r for r in rows if r['role'] in kinds]
        if not stage:
            continue
        # Let launch propagate SIGINT instead of interrupting each child twice.
        roots=[r for r in stage if r['role'].endswith('_launcher')]
        send(roots or stage,signal.SIGINT);wait(stage,seconds)
        remaining=[r for r in stage if alive(r)]
        if remaining:
            send(remaining,signal.SIGTERM);wait(remaining,5)
    remaining=inspect()
    print(json.dumps({'remaining_processes':remaining,'note':'No requests replayed. Any unfinished request stays blocked pending inspection.'}),flush=True)
    return 2 if remaining else 0


if __name__=='__main__':
    raise SystemExit(main())
