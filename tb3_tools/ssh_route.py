"""Prefer verified same-subnet SSH; ROS/DDS endpoints are not changed."""
import ipaddress
import json
import os
from pathlib import Path
import socket
import subprocess

CACHE=Path.home()/'.tb3_stack/pi_ssh_lan.json'
PRIVATE=[ipaddress.ip_network(n) for n in ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16')]
TAILSCALE=ipaddress.ip_network('100.64.0.0/10')


def assigned_ipv4():
    rows=json.loads(subprocess.check_output(['ip','-j','-4','addr','show'],text=True,timeout=5))
    return [a for r in rows for a in r.get('addr_info',[]) if a.get('scope')=='global']


def private(value):
    try:
        address=ipaddress.IPv4Address(value)
        return any(address in n for n in PRIVATE)
    except (ValueError,TypeError):
        return False


def route_options(host, prefer_lan=True):
    # Prefer a verified same-subnet address; keep the Pi host key pinned.
    # Explicit 0 opts out. This never changes DDS transport profiles.
    if os.environ.get('TB3_SSH_LAN_TRIAL') == '0':
        return []
    peer=host.rsplit('@',1)[-1]
    try:
        if not prefer_lan or ipaddress.IPv4Address(peer) not in TAILSCALE:
            return []
    except ValueError:
        return []
    candidates=[]
    try:
        candidates.extend(json.loads(CACHE.read_text()).get(peer,[]))
    except (OSError,ValueError,TypeError):
        pass
    try:
        state=json.loads(subprocess.check_output(['tailscale','status','--json'],text=True,timeout=5))
        for p in state.get('Peer',{}).values():
            if peer in p.get('TailscaleIPs',[]):
                candidate=p.get('CurAddr','').rsplit(':',1)[0]
                if private(candidate):candidates.insert(0,candidate)
        assigned=assigned_ipv4()
    except (OSError,ValueError,subprocess.SubprocessError):
        return []
    networks=[ipaddress.ip_network(a['local']+'/'+str(a['prefixlen']),strict=False)
              for a in assigned if private(a.get('local'))]
    own={a['local'] for a in assigned}
    for candidate in list(dict.fromkeys(candidates))[:4]:
        if not private(candidate) or candidate in own or not any(ipaddress.IPv4Address(candidate) in n for n in networks):
            continue
        try:
            with socket.create_connection((candidate,22),timeout=1.5) as connection:
                connection.settimeout(1.5)
                if not connection.recv(256).startswith(b'SSH-'):continue
        except OSError:
            continue
        # LAN IP discovery is not authentication. Pin the existing Pi host
        # identity; StrictHostKeyChecking=yes remains required by every caller.
        return ['-o','HostName='+candidate,'-o','HostKeyAlias='+peer]
    return []


def learn(ssh, host):
    """Cache addresses only after a host-key-verified SSH connection."""
    peer=host.rsplit('@',1)[-1]
    result=subprocess.run(ssh+[host,'ip -j -4 addr show'],capture_output=True,text=True,timeout=15)
    if result.returncode:return
    rows=json.loads(result.stdout)
    addresses=sorted({a['local'] for r in rows for a in r.get('addr_info',[])
                      if a.get('scope')=='global' and private(a.get('local'))})
    try:cache=json.loads(CACHE.read_text())
    except (OSError,ValueError):cache={}
    cache[peer]=addresses
    CACHE.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
    tmp=CACHE.with_suffix('.tmp');tmp.write_text(json.dumps(cache,indent=2)+'\n');tmp.chmod(0o600);tmp.replace(CACHE)
