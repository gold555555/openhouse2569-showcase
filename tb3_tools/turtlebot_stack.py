#!/usr/bin/env python3
"""Foreground TurtleBot3 supervisor. Starts no motion commands or motor power."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import shlex
import signal
import socket as tcp_socket
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET
sys.path.insert(0, str(Path(__file__).resolve().parent))
import tb3_network as network
import ssh_route

HOME = Path.home()
TOOLS = HOME / 'tb3_tools'
STATE = HOME / '.tb3_stack'
MANIFEST = STATE / 'session.json'


def vm_owner_id():
    """Stable machine label; ownership survives DHCP changes (not a credential)."""
    path=STATE/'vm_owner_id'
    STATE.mkdir(mode=0o700,parents=True,exist_ok=True)
    try:
        with path.open('x') as out:out.write(uuid.uuid4().hex+'\n')
        path.chmod(0o600)
    except FileExistsError:pass
    value=path.read_text().strip()
    if len(value)!=32 or any(c not in '0123456789abcdef' for c in value):
        raise RuntimeError('Invalid VM owner label; no remote stop/start sent')
    return value
PATTERN = ('[f]ast-discovery-server|[r]obot_bridge_node|[v]r_bridge_node|'
           '[v]lm_bridge_node|[a]sync_slam_toolbox_node|[s]ync_slam_toolbox_node|'
           '[m]ock_arena_demo.py|[r]viz2|[r]os2 launch turtlebot3_bringup|'
           '[s]sh -tt.*bot_bringup|[/]nav2_amcl/amcl|[/]nav2_map_server/map_server|'
           '[/]component_container[^ ]*.*nav2_container')


def run(args, **kwargs):
    return subprocess.run(args, check=True, **kwargs)


def check_peer_connection(host, logfile, ssh_address=None):
    """Warm Tailscale's path and verify SSH before deploying/starting ROS.

    A working relay is valid: tailscale ping can exit 1 when no direct path
    forms even though its relay pongs succeed. Verify the SSH banner instead
    of treating that exit code as a disconnected robot.
    """
    peer = host.rsplit('@', 1)[-1]
    address=ssh_address or peer
    report = {'peer': peer, 'ssh_address': address, 'tcp_attempts': []}
    try:
        ping = subprocess.run(
            ['tailscale', 'ping', '--c', '5', '--timeout', '3s', peer],
            capture_output=True, text=True, timeout=20)
        report.update(ping_exit=ping.returncode, ping=ping.stdout, ping_error=ping.stderr)
    except subprocess.TimeoutExpired:
        report['ping_error'] = 'Tailscale path warm-up timed out'
    for attempt in range(1, 4):
        try:
            with tcp_socket.create_connection((address, 22), timeout=4) as connection:
                banner = connection.recv(256)
                if not banner.startswith(b'SSH-'):
                    raise OSError('SSH banner missing')
            report['tcp_attempts'].append({'attempt': attempt, 'status': 'OK'})
            logfile.write_text(json.dumps(report, indent=2))
            print(f'[NETWORK] SSH ready: {address}:22 (robot {peer}).', flush=True)
            return
        except OSError as exc:
            report['tcp_attempts'].append({'attempt': attempt, 'status': str(exc)})
            if attempt < 3:
                time.sleep(1)
    logfile.write_text(json.dumps(report, indent=2))
    raise RuntimeError(f'Pi SSH unreachable over Tailscale; check Internet/Tailscale on both machines. No ROS started. See {logfile}')


def local_ip():
    if network.mode() == 'tailscale':
        return network.tailscale_ip()
    rows = json.loads(subprocess.check_output([
        'ip', '-j', '-4', 'addr', 'show', 'dev', os.getenv('TB3_VM_IFACE', 'ens33')]))
    ips = [a['local'] for r in rows for a in r['addr_info'] if a.get('scope') == 'global']
    if len(ips) != 1:
        raise RuntimeError('Expected one VM LAN IPv4 address')
    return ips[0]


def identity(pid):
    try:
        # comm can contain spaces and parentheses; split after its closing ).
        return Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]
    except (OSError, IndexError):
        return None


def active_processes():
    r = subprocess.run(['pgrep', '-A', '-af', PATTERN], capture_output=True, text=True)
    return r.stdout.strip()


def wait_navigation_startup(logfile, check_children, timeout=180.0):
    """Avoid Bridge/RViz service polling while Nav2 forms its lifecycle bonds.

    The coordinator emits this marker only after localization is active and
    navigation is configured. It still requires an operator pose to activate.
    """
    deadline = time.monotonic() + timeout
    next_update = 0.0
    while True:
        check_children()
        if logfile.exists():
            content = logfile.read_text(errors='replace')
            if 'WAITING: Use 2D Pose Estimate' in content:
                print('[OK] Map/AMCL active; navigation configured. Opening Bridge/RViz.', flush=True)
                return
        now = time.monotonic()
        if now >= deadline:
            raise RuntimeError(f'Nav2 startup not confirmed within {timeout:g}s; inspect {logfile}')
        if now >= next_update:
            print(f'[WAIT] Robot inputs and Nav2 localization/configuration; log={logfile}', flush=True)
            next_update = now + 15.0
        time.sleep(.2)


def shell(command):
    return ('set -e\nsource /opt/ros/jazzy/setup.bash\n'
            'source "$HOME/tb3_tools/vm_env.sh"\n'
            'source "$HOME/llm_robot_ws/install/setup.bash"\n' + command)


def status():
    ip = local_ip()
    print(f'Network: {network.mode()} | VM: {ip} | Discovery: {ip}:11811 | domain=30')
    try:
        addresses = network.server_addresses(HOME / 'super_client_configuration_file.xml')
        print('DDS XML:', ', '.join(addresses))
        if addresses != [ip]:
            print('CONFIG MISMATCH: stop old ROS sessions, then start to update the XML.')
    except (OSError, ET.ParseError) as exc:
        print('DDS XML error:', exc)
    print('Pi state is not queried by status (no SSH/password prompt).')
    print('Processes (including systems started outside this script):')
    print(active_processes() or '(none)')
    if MANIFEST.exists():
        s = json.loads(MANIFEST.read_text())
        alive = identity(s['pid']) == s['identity']
        print(f"Managed session: mode={s['mode']} pid={s['pid']} alive={alive}")
        if s.get('navigation_host') == 'pi':
            print('Navigation host: Pi (Nav2 + Robot Bridge); VM hosts Discovery/RViz.')
        print('Logs:', s['log_dir'])
        if s['ip'] != ip:
            print('NETWORK CHANGED: stop the old session before restarting.')
    else:
        print('No managed session. stop will not kill unrelated/existing processes.')


def llm_env():
    ip = local_ip()
    if network.mode() == 'tailscale':
        print(f'source ./setup_tailscale_ros.sh {ip}')
        print('# Run inside Linux/WSL with its own logged-in Tailscale interface; source workspace first.')
        return
    print('source /opt/ros/jazzy/setup.bash')
    print('export ROS_DOMAIN_ID=30')
    print('export RMW_IMPLEMENTATION=rmw_fastrtps_cpp')
    print(f'export ROS_DISCOVERY_SERVER={ip}:11811')
    print('# Also source the LLM workspace containing the same ai_interfaces.')


def doctor(seconds, local=False):
    """Read sensor/readiness evidence without starting any robot services."""
    script = TOOLS / 'navigation_health.py'
    if local:
        return subprocess.run(['bash', '-c', shell(
            f'python3 {shlex.quote(str(script))} --seconds {seconds}')]).returncode
    host = os.getenv('TB3_PI_HOST', 'robot@100.64.0.20')
    command = ('set -e; source /opt/ros/jazzy/setup.bash; '
               'source "$HOME/turtlebot3_ws/install/setup.bash"; '
               'source "$HOME/tb3_nav_runtime/install/setup.bash"; '
               'source "$HOME/tb3_tools/pi_env.sh"; '
               f'exec timeout --signal=INT --kill-after=5 {seconds + 25} '
               f'python3 - --seconds {seconds}')
    ssh = ['ssh']+ssh_route.route_options(host)+['-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=10',
           '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3',
           '-o', f'ControlPath={STATE / "ssh.sock"}', host, 'bash -c ' + shlex.quote(command)]
    print('[DOCTOR] Opening read-only Pi audit; waiting for fresh data. No robot commands sent.',flush=True)
    try:
        return subprocess.run(ssh, input=script.read_text(), text=True,
                              timeout=seconds + 45).returncode
    except subprocess.TimeoutExpired:
        print('[UNCONFIRMED] Pi audit timed out: no current readiness result. '
              'Do not resend goals or start another stack. The remote audit has its own time limit.',file=sys.stderr)
        return 2


def stop_session():
    if not MANIFEST.exists():
        print('No managed session. Existing processes are untouched.')
        return
    s = json.loads(MANIFEST.read_text())
    if identity(s['pid']) != s['identity']:
        print('Stale session record; no signal sent.')
        return
    cmd = Path(f"/proc/{s['pid']}/cmdline").read_bytes().split(b'\0')
    if str(Path(__file__).resolve()).encode() not in cmd or b'start' not in cmd:
        raise RuntimeError('Supervisor identity mismatch; refusing signal')
    os.kill(s['pid'], signal.SIGTERM)
    for attempt in range(600):
        if identity(s['pid']) != s['identity']:
            print('Managed session stopped.')
            return
        time.sleep(.2)
        if attempt and attempt % 100 == 0:
            print('[WAIT] Graceful shutdown: Bridge cancellation precedes Nav2/bringup stop.', flush=True)
    raise RuntimeError('Stop still in progress; inspect status and logs. No forced kill sent.')


def stop_pi_session():
    """Explicit recovery when SSH loss left Pi children without a VM manifest."""
    if active_processes():
        raise RuntimeError('VM ROS processes remain; stop/inspect their original session before remote cleanup')
    host=os.getenv('TB3_PI_HOST','robot@100.64.0.20')
    peers=sorted({local_ip()}|{a['local'] for a in ssh_route.assigned_ipv4()})
    script=(TOOLS/'stop_pi_session.py').read_text()
    peer_args=' '.join('--peer '+shlex.quote(peer) for peer in peers)
    peer_args+=' --owner-id '+shlex.quote(vm_owner_id())
    ssh=['ssh']+ssh_route.route_options(host)+['-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=10',
         '-o','ServerAliveInterval=5','-o','ServerAliveCountMax=3',
         '-o',f'ControlPath={STATE / "ssh.sock"}',host,
         'python3 - '+peer_args+' --apply']
    STATE.mkdir(mode=0o700,exist_ok=True)
    with (STATE/'lock').open('w') as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('A managed start/stop is still in progress; remote cleanup was not sent')
        if active_processes():
            raise RuntimeError('VM ROS processes remain; remote cleanup was not sent')
        return subprocess.run(ssh,input=script,text=True,timeout=110).returncode


def recover_navigation(args):
    """Explicit crash recovery is opt-in; live recovery never restarts nodes."""
    if args.restart:
        stop_session()
        if stop_pi_session():
            raise RuntimeError('Pi stop not confirmed; recovery aborted, no startup sent')
        # The stopped-request helper rechecks processes and the database lock.
        # Resolve only one named orphan, preserving an existing terminal result.
        helper = (TOOLS/'recover_stopped_request.py').read_text()
        remote = '''import json,sys,pathlib,sqlite3
p=json.load(sys.stdin);ns={'__name__':'stopped_recovery'}
exec(compile(p['helper'],'recover_stopped_request.py','exec'),ns)
path=pathlib.Path.home()/'.tb3_stack/request_ids_domain30.sqlite3'
if path.exists():
 c=sqlite3.connect('file:'+str(path)+'?mode=ro',uri=True)
 rows=[r[0] for r in c.execute('SELECT request_id FROM unfinished')];c.close()
 if len(rows)>1:sys.exit('Multiple unfinished requests; inspect manually. No startup sent.')
 if rows:ns['main'](['--request-id',rows[0],'--apply'])
print('[OK] Stopped request history checked; no goal replayed.')
'''
        host=os.getenv('TB3_PI_HOST','robot@100.64.0.20')
        ssh=['ssh']+ssh_route.route_options(host)+[
            '-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=15',
            '-o','ServerAliveInterval=5','-o','ServerAliveCountMax=3',
            '-o',f'ControlPath={STATE / "ssh.sock"}',host,
            'python3 -c '+shlex.quote(remote)]
        run(ssh,input=json.dumps({'helper':helper}),text=True,timeout=45)
        print('[RECOVERY] Starting navigation; localization and motor readiness still required. No old goal will be retried.',flush=True)
        args.mode='navigation';args.robot=False;args.vlm=False;args.camera=False
        start(args)
        return 0
    command=('set -e; source /opt/ros/jazzy/setup.bash; '
             'source "$HOME/turtlebot3_ws/install/setup.bash"; '
             'source "$HOME/tb3_nav_runtime/install/setup.bash"; '
             'source "$HOME/tb3_tools/pi_env.sh"; python3 -')
    host=os.getenv('TB3_PI_HOST','robot@100.64.0.20')
    ssh=['ssh']+ssh_route.route_options(host)+[
        '-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=15',
        '-o','ServerAliveInterval=5','-o','ServerAliveCountMax=3',
        '-o',f'ControlPath={STATE / "ssh.sock"}',host,'bash -c '+shlex.quote(command)]
    return subprocess.run(ssh,input=(TOOLS/'recover_navigation.py').read_text(),
                          text=True,timeout=45).returncode


def save_map(name):
    # Never allow a filename to overwrite a different directory or a saved map.
    if not name or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in name):
        raise RuntimeError('Use letters, numbers, underscore or hyphen for --name')
    base = HOME / 'maps' / name
    if any(base.with_suffix(ext).exists() for ext in ('.yaml', '.pgm', '.posegraph', '.data')):
        raise RuntimeError('Map already exists; choose a new --name')
    base.parent.mkdir(exist_ok=True)
    run(['bash', '-c', shell('ros2 run nav2_map_server map_saver_cli -f ' + shlex.quote(str(base)) +
                            ' --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=15.0')], timeout=30)
    # Save SLAM graph only when SLAM is actually running, not in localization.
    if subprocess.run(['pgrep', '-f', '[a]sync_slam_toolbox_node|[s]ync_slam_toolbox_node'], capture_output=True).returncode == 0:
        request = '{filename: ' + str(base) + '}'
        run(['bash', '-c', shell('ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph ' +
                                shlex.quote(request))], timeout=30)
    print('Saved:', base.with_suffix('.yaml'))


def update_local_profile(ip):
    network.configure_vm(ip)


def select_network(value):
    STATE.mkdir(mode=0o700, exist_ok=True)
    with (STATE / 'lock').open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Stop the managed session before changing network mode')
        if active_processes():
            raise RuntimeError('Stop the ROS stack before changing network mode')
        # Validate before persisting. Never silently fall back to LAN.
        previous = os.environ.get('TB3_NETWORK_MODE')
        os.environ['TB3_NETWORK_MODE'] = value
        try:
            address = local_ip()
            update_local_profile(address)
            network.write_if_changed(network.CONFIG, json.dumps({'mode': value}, indent=2)+'\n')
        finally:
            if previous is None: os.environ.pop('TB3_NETWORK_MODE', None)
            else: os.environ['TB3_NETWORK_MODE'] = previous
        print(f'[OK] Saved network={value}; Discovery={address}:11811. Pi synchronizes on next start.')


def port_ready(port, udp=False):
    out = subprocess.check_output(['ss', '-H', '-lun' if udp else '-ltn'], text=True)
    return any(line.split()[3].endswith(':' + str(port)) for line in out.splitlines() if len(line.split()) >= 5)


def child_exit_message(name, returncode, logfile):
    message = f'{name} exited ({returncode}); inspect {logfile}'
    # ros2 launch may exit zero after a required coordinator fails. Surface
    # the actual error rather than implying a successful navigation startup.
    if logfile.exists():
        lines = logfile.read_text(errors='replace').splitlines()
        evidence = [line for line in lines if any(marker in line for marker in (
            'RuntimeError:', 'CRITICAL FAILURE:', 'Timeout, server',
            'Inputs not ready:', 'Stop Pi', 'Permission denied', 'Nav2 container exited'))]
        if evidence:
            message += '\nCause from log: ' + evidence[-1][-800:]
    return message


def stop_owned_children(children):
    for name, p, remote in reversed(children):
        if p.poll() is not None:
            continue
        try:
            if remote:
                p.stdin.write(b'\x03'); p.stdin.flush()
            else:
                os.killpg(p.pid, signal.SIGINT)
            # Keep Nav2/bringup alive for Bridge's 25s cancellation/persistence.
            p.wait(timeout=40 if name == 'robot_bridge' else 8)
        except (OSError, subprocess.TimeoutExpired):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass  # It exited between poll() and signal(). Continue cleanup.
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    print(f'[WARN] {name} still running; inspect PID {p.pid}. No SIGKILL sent.')
            if remote:
                print(f'[WARN] {name}: SSH/channel termination is not proof the Pi process stopped. '
                      'The next start must pass the remote duplicate-process check.', flush=True)

def start(args):
    STATE.mkdir(mode=0o700, exist_ok=True)
    with (STATE / 'lock').open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Another managed session is already running')
        existing = active_processes()
        if existing:
            raise RuntimeError('Existing ROS stack detected; stop its original terminals first.\n' + existing)
        ip = local_ip()
        robot = args.robot or args.mode in ('mapping', 'navigation')
        if args.camera and not args.vlm:
            raise RuntimeError('--camera requires --vlm')
        host = os.getenv('TB3_PI_HOST', 'robot@100.64.0.20')
        socket = str(STATE / 'ssh.sock')
        ssh = ['ssh', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=20',
               '-o', 'ServerAliveInterval=10', '-o', 'ServerAliveCountMax=6',
               '-o', 'ControlMaster=auto', '-o', 'ControlPersist=120', '-o', f'ControlPath={socket}']
        route=ssh_route.route_options(host) if robot or args.camera else []
        ssh[1:1]=route
        if robot and network.mode()=='lan' and host.rsplit('@',1)[-1].startswith('100.') and not route:
            raise RuntimeError('LAN mode requires a verified same-subnet Pi address; no Tailscale fallback sent')
        ssh_address=next((v.split('=',1)[1] for v in route if v.startswith('HostName=')),None)
        if ssh_address:
            print(f'[SSH] Using same-subnet LAN {ssh_address}; Pi host identity remains {host}. ROS/DDS still uses the selected network profile.',flush=True)
        logdir = STATE / 'logs' / time.strftime('%Y%m%d_%H%M%S')
        logdir.mkdir(parents=True)
        children = []
        optional_exits = set()
        shutdown = False
        owns_ssh = False
        def request_stop(*_):
            nonlocal shutdown
            shutdown = True
        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
    
        def launch(name, command, remote=False):
            if remote:
                command=list(command)
                command[-1]='env TB3_VM_OWNER_ID='+shlex.quote(vm_owner_id())+' '+command[-1]
            logfile = (logdir / f'{name}.log').open('wb')
            p = subprocess.Popen(command, stdin=subprocess.PIPE if remote else subprocess.DEVNULL,
                                 stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True)
            logfile.close()
            children.append((name, p, remote))
            print(f'[START] {name}: PID={p.pid} log={logdir / (name + ".log")}', flush=True)
            return p
    
        def check_children():
            for name, p, _ in children:
                if p.poll() is not None:
                    if name == 'rviz':
                        if name not in optional_exits:
                            print(f'[WARN] RViz exited ({p.returncode}); robot session remains running. '
                                  'Use turtlebot.sh stop to stop the session.', flush=True)
                            optional_exits.add(name)
                        continue
                    raise RuntimeError(child_exit_message(name, p.returncode, logdir / (name + '.log')))
            if shutdown:
                raise KeyboardInterrupt
    
    
        try:
            if robot or args.camera:
                if network.mode() == 'tailscale':
                    check_peer_connection(host, logdir / 'network_preflight.json',ssh_address)
                # Authenticate once in the foreground; no password is stored.
                master_log = logdir / 'ssh_master.log'
                master_log.touch(mode=0o600)
                try:
                    run(ssh + ['-v', '-E', str(master_log), '-MNf', host])
                except subprocess.CalledProcessError as exc:
                    raise RuntimeError(f'SSH authentication/connection failed (exit {exc.returncode}); inspect {master_log}') from exc
                owns_ssh = True
                if os.environ.get('TB3_SSH_LAN_TRIAL') != '0':
                    try:
                        ssh_route.learn(ssh,host)
                    except (OSError,ValueError,subprocess.SubprocessError):
                        print('[WARN] Could not refresh Pi LAN address cache; keeping the authenticated SSH connection.',flush=True)
                # sync_bot.py uses ordinary SSH: pass the same multiplex options via a wrapper.
                # Run its actual SSH subprocess through this Python shim, preserving JSON stdin.
                scripts = ['sync_bot.py']
                if args.mode == 'navigation':
                    scripts.append('deploy_pi_navigation.py')
                    print('[SETUP] Navigation and Robot Bridge run on Pi; VM displays RViz.', flush=True)
                for script in scripts:
                    sync = ('import runpy,subprocess; original=subprocess.run; '
                            'options=' + repr(ssh[1:]) + '; '
                            'subprocess.run=lambda cmd,**kw: original(([cmd[0]]+options+cmd[1:]) '
                            'if isinstance(cmd,list) and cmd and cmd[0]=="ssh" else cmd,**kw); '
                            'runpy.run_path(' + repr(str(TOOLS / script)) + ',run_name="__main__")')
                    run([sys.executable, '-c', sync])
                    check_children()
            else:
                update_local_profile(ip)
            session = {'pid': os.getpid(), 'identity': identity(os.getpid()), 'ip': ip,
                       'mode': args.mode, 'navigation_host': 'pi' if args.mode == 'navigation' else None,
                       'log_dir': str(logdir)}
            MANIFEST.write_text(json.dumps(session, indent=2))
            launch('discovery', ['bash', '-c', shell(
                f'exec fast-discovery-server -i 0 -l {shlex.quote(ip)} -p 11811')])
            until = time.monotonic() + 8
            while not port_ready(11811, udp=True):
                check_children()
                if time.monotonic() > until: raise RuntimeError('Discovery UDP 11811 not ready')
                time.sleep(.2)
            if robot:
                if network.mode() == 'tailscale':
                    pi_server = ('set -e; address="$(python3 ~/tb3_tools/tb3_network.py ip)"; '
                                 'unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER; '
                                 'source /opt/ros/jazzy/setup.bash; '
                                 'exec fast-discovery-server -i 1 -l "$address" -p 11812')
                    launch('pi_discovery', ssh + ['-tt', host, 'bash -c ' + shlex.quote(pi_server)], remote=True)
                    deadline = time.monotonic() + 15
                    pi_log = logdir / 'pi_discovery.log'
                    while '### Server is running ###' not in pi_log.read_text(errors='replace'):
                        check_children()
                        if time.monotonic() > deadline:
                            raise RuntimeError(f'Pi local discovery did not start; inspect {pi_log}')
                        time.sleep(.2)
                launch('bot', ssh + ['-tt', host, 'bash ~/tb3_tools/bot_bringup.sh'], remote=True)
            bridge_command = 'exec ros2 run robot_bridge robot_bridge_node'
            if args.mode == 'navigation':
                bridge_command += ' --ros-args -p enable_nav2:=true'
            if args.mode == 'navigation':
                nav_command = 'exec bash "$HOME/tb3_tools/start_navigation.sh"'
                launch('nav2', ssh + ['-tt', host, 'bash -c ' + shlex.quote(nav_command)], remote=True)
                wait_navigation_startup(logdir / 'nav2.log', check_children)
                pi_bridge = ('set -e; source /opt/ros/jazzy/setup.bash; '
                             'source "$HOME/turtlebot3_ws/install/setup.bash"; '
                             'source "$HOME/tb3_nav_runtime/install/setup.bash"; '
                             'source "$HOME/tb3_tools/pi_env.sh"; ' + bridge_command)
                launch('robot_bridge', ssh + ['-tt', host, 'bash -c ' + shlex.quote(pi_bridge)], remote=True)
            else:
                launch('robot_bridge', ['bash', '-c', shell(bridge_command)])
            if args.mode == 'mapping':
                # Gate on fresh scans, odometry and timestamped TF before SLAM.
                ready = False
                for _ in range(3):
                    check_children()
                    try:
                        run(['bash', '-c', shell(f'python3 {shlex.quote(str(TOOLS / "check_mapping_input.py"))}')], timeout=20)
                        ready = True; break
                    except subprocess.CalledProcessError:
                        time.sleep(1)
                if not ready: raise RuntimeError('Robot input check failed; SLAM was not started')
                launch('slam', ['bash', '-c', shell('exec bash "$HOME/tb3_tools/start_mapping.sh"')])
            if args.vr:
                launch('vr', ['bash', '-c', shell(
                    'source "$HOME/vr_bridge_ws/install/setup.bash"\n'
                    'export ROBOT_VR_MODE=real\nexec ros2 run vr_bridge vr_bridge_node')])
            if args.vlm:
                launch('vlm', ['bash', str(HOME / 'vlm_bridge_v1/robot_vm/start_vlm_bridge.sh')])
            if args.camera:
                camera = ('source /opt/ros/jazzy/setup.bash; source ~/turtlebot3_ws/install/setup.bash; '
                          'source ~/tb3_tools/pi_env.sh; '
                          'if pgrep -f "[/]camera_ros/camera_node|[r]os2 run camera_ros camera_node" >/dev/null; '
                          'then echo "Camera already running"; exit 2; fi; '
                          'exec ros2 run camera_ros camera_node --ros-args -p width:=640 -p height:=480')
                launch('camera', ssh + ['-tt', host, 'bash -c ' + shlex.quote(camera)], remote=True)
            if args.rviz:
                config = (' -d '+shlex.quote(str(TOOLS/'navigation_vm.rviz'))
                          if args.mode == 'navigation' else '')
                # VMware's virtual GL driver reports shader/link errors. Scope
                # software rendering to the viewer, not Nav2 or other programs.
                launch('rviz', ['bash', '-c', shell('exec env LIBGL_ALWAYS_SOFTWARE=1 rviz2' + config)])
            print('[STARTED] Check /robot/navigation_state. Navigation mode requires RViz 2D Pose Estimate.', flush=True)
            print('No teleop, goal, motor-enable or movement commands are sent.', flush=True)
            print('Ctrl+C stops this session. Other terminal: bash ~/turtlebot.sh stop', flush=True)
            while not shutdown:
                check_children()
                if local_ip() != ip:
                    raise RuntimeError('VM IP changed. Stopping this owned session; rerun after network stabilizes.')
                time.sleep(1)
        finally:
            print('[STOP] Stopping only processes started by this session.', flush=True)
            stop_owned_children(children)
            if owns_ssh:
                subprocess.run(ssh + ['-O', 'exit', host], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if MANIFEST.exists():
                try:
                    if json.loads(MANIFEST.read_text()).get('pid') == os.getpid(): MANIFEST.unlink()
                except (OSError, ValueError): pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('status'); sub.add_parser('llm-env')
    p=sub.add_parser('stop');p.add_argument('--pi',action='store_true',help='also stop verified Pi ROS processes from this VM after SSH loss')
    p=sub.add_parser('recover',help='reconcile late terminal result; never replay a goal')
    p.add_argument('--restart',action='store_true',help='explicitly stop verified old stack, reconcile one orphan and start navigation again')
    p.add_argument('--rviz',action='store_true');p.add_argument('--vr',action='store_true')
    p = sub.add_parser('doctor', help='read-only health audit on Pi; no robot startup or motion')
    p.add_argument('--seconds', type=int, choices=range(5, 121), default=20, metavar='5..120')
    p.add_argument('--local', action='store_true', help='observe from VM instead of Pi')
    p = sub.add_parser('network'); p.add_argument('value', choices=['lan', 'tailscale'])
    p = sub.add_parser('save'); p.add_argument('--name', default='open_house_' + time.strftime('%Y%m%d_%H%M%S'))
    p = sub.add_parser('start'); p.add_argument('mode', choices=['llm', 'mapping', 'navigation'], nargs='?', default='llm')
    for flag in ('robot', 'rviz', 'vr', 'vlm', 'camera'): p.add_argument('--' + flag, action='store_true')
    args = parser.parse_args(sys.argv[1:] or ['status'])
    try:
        if args.command == 'status': status()
        elif args.command == 'stop':
            stop_session()
            if args.pi:return stop_pi_session()
        elif args.command == 'llm-env': llm_env()
        elif args.command == 'recover': return recover_navigation(args)
        elif args.command == 'doctor': return doctor(args.seconds, args.local)
        elif args.command == 'network': select_network(args.value)
        elif args.command == 'save': save_map(args.name)
        else: start(args)
    except KeyboardInterrupt:
        print('Stopped.')
    except subprocess.CalledProcessError as exc:
        print(f'[ERROR] Setup step exited ({exc.returncode}); see the preceding error. '
              'The stack was not started. No automatic retry.', file=sys.stderr)
        return 1
    except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as exc:
        print('[ERROR]', exc, file=sys.stderr); return 1
    return 0


if __name__ == '__main__': sys.exit(main())
