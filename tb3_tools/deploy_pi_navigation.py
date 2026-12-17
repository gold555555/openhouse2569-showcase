#!/usr/bin/env python3
"""Copy existing ROS sources/config to Pi and build locally; no downloads or goals."""
import base64,hashlib,io,json,os,pathlib,shlex,sqlite3,subprocess,sys,tarfile
ROOT=pathlib.Path.home();TOOLS=ROOT/'tb3_tools'

def main():
 if subprocess.run(['pgrep','-A','-f','[r]obot_bridge_node|[/]nav2_map_server/map_server|[/]component_container[^ ]*.*nav2_container'],capture_output=True).returncode==0:
  raise RuntimeError('Stop VM navigation/Bridge before snapshotting request history')
 files={}
 for package in ('ai_interfaces','robot_bridge'):
  base=ROOT/'llm_robot_ws/src'/package
  for file in sorted(base.rglob('*')):
   if file.is_file() and not any(x in file.parts for x in ('__pycache__','.git','build','install','log')) and file.suffix!='.pyc':
    files['tb3_nav_runtime/src/'+str(file.relative_to(base.parent))]=file.read_bytes()
 for name in ('navigation.launch.py','nav2_startup.py','nav2_open_house.yaml','check_mapping_input.py','start_navigation.sh'):
  data=(TOOLS/name).read_bytes()
  if name=='start_navigation.sh':
   data=data.replace(b'source "$HOME/tb3_tools/vm_env.sh"',b'source "$HOME/tb3_tools/pi_env.sh"')
   # Pi has four CPU cores. Compose Nav2 to reduce DDS participants and
   # discovery work; lifecycle/heartbeat and collision checks remain enabled.
   data=data.replace(b'exec ros2 launch "$HOME/tb3_tools/navigation.launch.py"',
                     b'exec ros2 launch "$HOME/tb3_tools/navigation.launch.py" use_composition:=True')
  files['tb3_tools/'+name]=data
 for name in ('open_house_manual.yaml','open_house_manual.pgm'):
  files['maps/'+name]=(ROOT/'maps'/name).read_bytes()
 points=json.loads((ROOT/'maps/open_house_waypoints.json').read_text());points['map_yaml']='open_house_manual.yaml'
 files['maps/open_house_waypoints.json']=(json.dumps(points,indent=2)+'\n').encode()
 # Runtime scripts/maps deploy independently; only source changes need colcon.
 sourcehash=hashlib.sha256(b''.join(name.encode()+hashlib.sha256(data).digest() for name,data in sorted(files.items()) if name.startswith('tb3_nav_runtime/src/'))).hexdigest()
 stream=io.BytesIO()
 with tarfile.open(fileobj=stream,mode='w:gz') as tar:
  for name,data in files.items():
   member=tarfile.TarInfo(name);member.size=len(data);member.mode=0o644;tar.addfile(member,io.BytesIO(data))
 # Snapshot preserves durable de-duplication/outcomes across the host change.
 store=ROOT/'.tb3_stack/request_ids_domain30.sqlite3'
 db=None
 if store.exists():
  con=sqlite3.connect(store)
  if con.execute('SELECT COUNT(*) FROM unfinished').fetchone()[0]:raise RuntimeError('Unfinished VM request: resolve outcome before moving Bridge')
  target=ROOT/'.tb3_stack/pi_store_snapshot.sqlite3'
  with sqlite3.connect(target) as out:con.backup(out)
  con.close();db=base64.b64encode(target.read_bytes()).decode()
 payload={'archive':base64.b64encode(stream.getvalue()).decode(),'hash':sourcehash,'store':db}
 remote=r'''import base64,fcntl,hashlib,io,json,pathlib,shutil,sqlite3,subprocess,sys,tarfile,time
p=json.load(sys.stdin);h=pathlib.Path.home()
r=subprocess.run(['pgrep','-af','[/]nav2_amcl/amcl|[/]nav2_map_server/map_server|[r]obot_bridge_node|[/]component_container[^ ]*.*nav2_container'],capture_output=True,text=True)
if r.stdout.strip():sys.exit('Stop Pi navigation/Bridge before deployment: '+r.stdout)
# Guard the durable store before changing any runtime files. Share the same
# lock as Bridge, so a competing starter cannot enter during deployment.
store=h/'.tb3_stack/request_ids_domain30.sqlite3';store.parent.mkdir(exist_ok=True)
store_lock=open(str(store)+'.lock','a');pathlib.Path(str(store)+'.lock').chmod(0o600)
try:fcntl.flock(store_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
except BlockingIOError:sys.exit('Pi Bridge/deployment holds request-store lock; no runtime files changed')
if store.exists():
 con=sqlite3.connect('file:'+str(store)+'?mode=ro',uri=True)
 unfinished=con.execute('SELECT COUNT(*) FROM unfinished').fetchone()[0];con.close()
 if unfinished:sys.exit('Unfinished Pi request: resolve before changing runtime; no runtime files changed')
b=h/'tb3_fix_backups'/('pi_navigation_'+str(time.time_ns()));b.mkdir(parents=True)
with tarfile.open(fileobj=io.BytesIO(base64.b64decode(p['archive'])),mode='r:gz') as tar:
 for m in tar.getmembers():
  rel=pathlib.PurePosixPath(m.name)
  if rel.is_absolute() or '..' in rel.parts or not m.isfile():sys.exit('Invalid deployment member')
  dst=h/m.name;data=tar.extractfile(m).read()
  if m.name=='tb3_tools/nav2_open_house.yaml':
   data=data.replace(b'/home/robot/maps/',str(h/'maps').encode()+b'/')
  if dst.exists() and dst.read_bytes()==data:continue
  if dst.exists():
   old=b/m.name;old.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(dst,old)
  dst.parent.mkdir(parents=True,exist_ok=True);tmp=dst.with_name(dst.name+'.deploy.tmp');tmp.write_bytes(data);tmp.replace(dst)
ws=h/'tb3_nav_runtime';manifest=ws/'deployed.sha256'
if not (ws/'install/setup.bash').exists() or not manifest.exists() or manifest.read_text().strip()!=p['hash']:
 command='set -e; source /opt/ros/jazzy/setup.bash; source ~/turtlebot3_ws/install/setup.bash; cd ~/tb3_nav_runtime; colcon --log-base log build --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release'
 print('[BUILD] Building existing ai_interfaces/robot_bridge sources on Pi; no packages downloaded.',flush=True)
 with (ws/'build.log').open('w') as log:
  result=subprocess.run(['bash','-c',command],stdout=log,stderr=subprocess.STDOUT)
 if result.returncode:
  print((ws/'build.log').read_text()[-6000:]);sys.exit('Pi build failed; see ~/tb3_nav_runtime/build.log')
 manifest.write_text(p['hash']+'\n')
# Merge VM history once/repeatedly without losing outcomes already recorded on Pi.
if p['store']:
 incoming=store.parent/'vm_history_import.sqlite3';incoming.write_bytes(base64.b64decode(p['store']))
 con=sqlite3.connect(store)
 con.execute('CREATE TABLE IF NOT EXISTS seen (request_id TEXT PRIMARY KEY)')
 con.execute('CREATE TABLE IF NOT EXISTS outcomes (request_id TEXT PRIMARY KEY,status INTEGER,error_code INTEGER)')
 con.execute('CREATE TABLE IF NOT EXISTS unfinished (request_id TEXT PRIMARY KEY)')
 con.execute('ATTACH DATABASE ? AS incoming',(str(incoming),))
 with con:
  con.execute('INSERT OR IGNORE INTO seen SELECT * FROM incoming.seen')
  con.execute('INSERT OR IGNORE INTO outcomes SELECT * FROM incoming.outcomes')
 con.close();store.chmod(0o600);incoming.unlink()
print('[OK] Pi navigation deployed. Map/A/B/C and request history preserved. No robot command sent.',flush=True)
'''
 ssh=['ssh','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10','-o','ServerAliveInterval=10','-o','ServerAliveCountMax=3']
 if os.getenv('TB3_SSH_CONTROL_PATH'):ssh+=['-o','ControlPath='+os.environ['TB3_SSH_CONTROL_PATH']]
 subprocess.run(ssh+[os.getenv('TB3_PI_HOST','robot@100.64.0.20'),'python3 -c '+shlex.quote(remote)],input=json.dumps(payload),text=True,check=True,timeout=600)

if __name__=='__main__':
 try:main()
 except subprocess.CalledProcessError as exc:
  print(f'[ERROR] Pi deployment exited ({exc.returncode}); see the preceding Pi message. No automatic retry.',file=sys.stderr);sys.exit(1)
 except (RuntimeError,OSError,ValueError,subprocess.SubprocessError) as exc:print('[ERROR] '+str(exc),file=sys.stderr);sys.exit(1)
