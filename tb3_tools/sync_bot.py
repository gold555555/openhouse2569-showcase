#!/usr/bin/env python3
"""Synchronize ROS network profiles; no OS network changes or robot startup."""
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
import tb3_network as network
import ssh_route


def main():
    tools=Path(__file__).resolve().parent
    selected=network.mode();address=network.local_ip()
    if subprocess.run(['pgrep','-A','-f','[f]ast-discovery-server|[r]obot_bridge_node|[r]viz2|[/]nav2_map_server/map_server|[/]component_container[^ ]*.*nav2_container'],capture_output=True).returncode==0:
        raise RuntimeError('Stop the VM ROS stack before synchronizing profiles')
    names=['tb3_network.py','pi_env.sh','bot_bringup.sh']
    payload={'mode':selected,'server':address,'owner_ips':sorted({address}|{a['local'] for a in ssh_route.assigned_ipv4()}),'files':{name:(tools/name).read_text() for name in names}}
    remote=r'''import json,pathlib,subprocess,sys,time,shutil
p=json.load(sys.stdin);h=pathlib.Path.home()
pattern='[r]os2 launch turtlebot3_bringup|[/]turtlebot3_ros|[/]ld08_driver/ld08_driver|[r]obot_bridge_node|[/]nav2_amcl/amcl|[/]nav2_map_server/map_server|[/]component_container[^ ]*.*nav2_container|[f]ast-discovery-server'
deadline=time.monotonic()+30;announced=False
while True:
 r=subprocess.run(['pgrep','-af',pattern],capture_output=True,text=True)
 if getattr(r,'returncode',0) not in (0,1):sys.exit('Cannot inspect Pi ROS processes; no files changed')
 rows=r.stdout.strip().splitlines()
 if not rows:break
 owned=True
 for row in rows:
  try:
   pid=int(row.split(None,1)[0]);env=pathlib.Path('/proc/'+str(pid)+'/environ').read_bytes().split(b'\0')
   source=next(x.split(b'=',1)[1].split()[0].decode() for x in env if x.startswith(b'SSH_CONNECTION='))
   if source not in p.get('owner_ips',[p['server']]):owned=False
  except (OSError,ValueError,StopIteration,IndexError):owned=False
 if not owned:
  sys.exit('Stop the existing Pi ROS session before synchronizing (no files changed): '+r.stdout)
 if time.monotonic()>=deadline:
  sys.exit('Previous Pi session from this VM still running after 30s; inspect its original session (no files changed): '+r.stdout)
 if not announced:
  print('[WAIT] Previous Pi ROS processes from this VM are still stopping; checking for up to 30s. No signals/files changed.',flush=True);announced=True
 time.sleep(1)
ns={'__name__':'tb3_network_remote'}
exec(compile(p['files']['tb3_network.py'],'tb3_network_remote','exec'),ns)
local=ns['tailscale_ip']() if p['mode']=='tailscale' else ns['lan_source_ip'](p['server'])
local_discovery=p['mode']=='tailscale'
profile=ns['profile_xml'](local,p['server'],p['mode'],local_discovery)
# Validate all inputs before changing files. write_if_changed backs up each changed file.
write=ns['write_if_changed'];tools=h/'tb3_tools';tools.mkdir(exist_ok=True)
for name,content in p['files'].items():
 write(tools/name,content);(tools/name).chmod(0o755)
write(h/'.config/tb3/ros_profile.xml',profile)
write(h/'.config/tb3/network.json',json.dumps({'mode':p['mode'],'server_ip':p['server'],'local_discovery':local_discovery},indent=2)+'\n')
write(h/'.config/tb3/discovery.env','export ROS_DISCOVERY_SERVER='+p['server']+':11811\n')
bash=h/'.bashrc';text=bash.read_text()
lines=[line for line in text.splitlines() if not line.strip().startswith(('export ROS_DISCOVERY_SERVER=','export ROS_DOMAIN_ID=','export RMW_IMPLEMENTATION=','export ROS_AUTOMATIC_DISCOVERY_RANGE=')) and 'source "$HOME/tb3_tools/pi_env.sh"' not in line]
write(bash,'\n'.join(lines)+'\nsource "$HOME/tb3_tools/pi_env.sh"\n')
print('[OK] Pi network='+p['mode']+' local='+local+' Discovery='+p['server']+':11811; robot remains stopped.')
'''
    ssh=['ssh','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10','-o','ServerAliveInterval=10','-o','ServerAliveCountMax=3']
    if os.getenv('TB3_SSH_CONTROL_PATH'):
        ssh+=['-o','ControlPath='+os.environ['TB3_SSH_CONTROL_PATH']]
    host=os.getenv('TB3_PI_HOST','robot@100.64.0.20')
    subprocess.run(ssh+[host,'python3 -c '+shlex.quote(remote)],input=json.dumps(payload),text=True,check=True,timeout=60)
    network.configure_vm(address)
    print('[OK] VM/Pi profiles synchronized. Existing terminals must source their environment again.')

if __name__=='__main__':
    try:main()
    except subprocess.CalledProcessError as exc:
        print(f'[ERROR] Pi profile synchronization exited ({exc.returncode}); see the preceding Pi message.',file=sys.stderr);sys.exit(1)
    except (RuntimeError,OSError,ValueError,subprocess.SubprocessError) as exc:
        print('[ERROR] '+str(exc),file=sys.stderr);sys.exit(1)
