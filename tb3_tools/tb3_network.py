#!/usr/bin/env python3
"""Generate ROS 2 transport profiles; never edits OS networking or starts robots."""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

HOME = Path.home()
CONFIG = HOME / '.config/tb3/network.json'
PROFILE = HOME / 'super_client_configuration_file.xml'
TS_NET = ipaddress.ip_network('100.64.0.0/10')
NS = 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'

def config():
    return json.loads(CONFIG.read_text()) if CONFIG.exists() else {'mode': 'lan'}

def mode():
    value = os.environ.get('TB3_NETWORK_MODE') or config().get('mode', 'lan')
    if value not in ('lan', 'tailscale'):
        raise RuntimeError('Network mode must be lan or tailscale')
    return value

def ipv4(value, tailscale=False):
    addr = ipaddress.IPv4Address(value)
    if tailscale and addr not in TS_NET:
        raise RuntimeError('Expected a Tailscale IPv4 address in 100.64.0.0/10')
    return str(addr)

def tailscale_ip():
    try:
        state = json.loads(subprocess.check_output(['tailscale', 'status', '--json'], text=True, timeout=8))
        rows = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr', 'show'], text=True, timeout=5))
    except (FileNotFoundError, subprocess.SubprocessError) as exc:
        raise RuntimeError('Linux Tailscale must be installed, running and logged in on this machine (inside WSL for ROS in WSL).') from exc
    if state.get('BackendState') != 'Running':
        raise RuntimeError('Tailscale is not Running; log in before starting ROS')
    addresses = [a for a in state.get('Self', {}).get('TailscaleIPs', []) if ':' not in a]
    assigned = {a['local'] for row in rows for a in row.get('addr_info', [])}
    if len(addresses) != 1 or addresses[0] not in assigned:
        raise RuntimeError('No locally assigned Tailscale IPv4. Windows-only/userspace Tailscale cannot bind this ROS UDP profile.')
    return ipv4(addresses[0], tailscale=True)

def local_ip():
    if mode() == 'tailscale':
        return tailscale_ip()
    rows = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr', 'show', 'dev', os.getenv('TB3_VM_IFACE', 'ens33')], text=True))
    addresses = [a['local'] for row in rows for a in row.get('addr_info', []) if a.get('scope') == 'global']
    if len(addresses) != 1:
        raise RuntimeError('Expected one VM LAN IPv4 address')
    return ipv4(addresses[0])

def lan_source_ip(server):
    rows=json.loads(subprocess.check_output(['ip','-j','-4','route','get',ipv4(server)],text=True,timeout=5))
    address=ipv4(rows[0].get('prefsrc') or rows[0].get('src'))
    if ipaddress.IPv4Address(address) in TS_NET or rows[0].get('dev')=='tailscale0':
        raise RuntimeError('LAN route must not use Tailscale')
    return address

def profile_xml(local, server, transport_mode, local_discovery=False):
    local = ipv4(local, transport_mode == 'tailscale')
    server = ipv4(server, transport_mode == 'tailscale')
    if transport_mode=='lan' and any(ipaddress.IPv4Address(a) in TS_NET for a in (local,server)):
        raise RuntimeError('LAN profile cannot bind or discover through Tailscale')
    ET.register_namespace('', NS)
    root = ET.Element('dds')
    profiles = ET.SubElement(root, 'profiles', xmlns=NS)
    if transport_mode in ('tailscale','lan'):
        descriptors = ET.SubElement(profiles, 'transport_descriptors')
        td = ET.SubElement(descriptors, 'transport_descriptor')
        transport_id='tb3_'+transport_mode+'_udp'
        ET.SubElement(td, 'transport_id').text = transport_id
        ET.SubElement(td, 'type').text = 'UDPv4'
        # Fits Tailscale's 1280-byte MTU including IPv4+UDP headers.
        ET.SubElement(td, 'maxMessageSize').text = '1200' if transport_mode=='tailscale' else '1400'
        whitelist = ET.SubElement(td, 'interfaceWhiteList')
        ET.SubElement(whitelist, 'address').text = local
    participant = ET.SubElement(profiles, 'participant', profile_name='tb3_super_client', is_default_profile='true')
    rtps = ET.SubElement(participant, 'rtps')
    if transport_mode in ('tailscale','lan'):
        transports = ET.SubElement(rtps, 'userTransports')
        ET.SubElement(transports, 'transport_id').text = transport_id
        ET.SubElement(rtps, 'useBuiltinTransports').text = 'false'
    builtin = ET.SubElement(rtps, 'builtin')
    discovery = ET.SubElement(builtin, 'discovery_config')
    ET.SubElement(discovery, 'discoveryProtocol').text = 'SUPER_CLIENT'
    servers = ET.SubElement(discovery, 'discoveryServersList')
    remote = ET.SubElement(servers, 'RemoteServer', prefix='44.53.00.5f.45.50.52.4f.53.49.4d.41')
    udp = ET.SubElement(ET.SubElement(ET.SubElement(remote, 'metatrafficUnicastLocatorList'), 'locator'), 'udpv4')
    ET.SubElement(udp, 'address').text = server
    ET.SubElement(udp, 'port').text = '11811'
    if local_discovery and transport_mode == 'tailscale':
        # Pi-local server (ID 1) lets local nodes discover each other without
        # a WAN round trip. ID 0 remains registered for VM/LLM participants.
        remote = ET.SubElement(servers, 'RemoteServer', prefix='44.53.01.5f.45.50.52.4f.53.49.4d.41')
        udp = ET.SubElement(ET.SubElement(ET.SubElement(remote, 'metatrafficUnicastLocatorList'), 'locator'), 'udpv4')
        ET.SubElement(udp, 'address').text = local
        ET.SubElement(udp, 'port').text = '11812'
    if transport_mode in ('tailscale','lan'):
        # ROS uses RELIABLE /tf readers. A lost packet otherwise waits for
        # Fast DDS's default 3s heartbeat, stalling newer transforms behind it.
        # Writer timing is separate from ROS QoS and preserves reliability,
        # history, TF timestamps and all sensor/Bridge freshness limits.
        writer = ET.SubElement(profiles, 'data_writer', profile_name='/tf')
        times = ET.SubElement(writer, 'times')
        heartbeat = ET.SubElement(times, 'heartbeatPeriod')
        ET.SubElement(heartbeat, 'sec').text = '0'
        ET.SubElement(heartbeat, 'nanosec').text = '100000000'
    ET.indent(root)
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(root, encoding='unicode') + '\n'

def server_addresses(path):
    root = ET.parse(path).getroot()
    return [n.text for r in root.iter() if r.tag.split('}')[-1] == 'RemoteServer' for n in r.iter() if n.tag.split('}')[-1] == 'address']

def write_if_changed(path, text):
    path = Path(path)
    if path.exists() and path.read_text() == text:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        shutil.copy2(path, str(path) + '.before-network-' + str(time.time_ns()))
    temp = path.with_name(path.name + '.tmp-' + str(os.getpid()))
    temp.write_text(text)
    temp.replace(path)

def configure_vm(address=None):
    address = address or local_ip()
    write_if_changed(PROFILE, profile_xml(address, address, mode()))
    write_if_changed(HOME/'robot_endpoints.env', f'ROBOT_VM_IP={address}\nROS_DISCOVERY_SERVER={address}:11811\nVR_WS_URL=ws://{address}:8765\n')

def environment(role):
    cfg = config()
    selected = mode()
    address = local_ip() if role == 'vm' else (tailscale_ip() if selected == 'tailscale' else lan_source_ip(cfg['server_ip']))
    server = address if role == 'vm' else ipv4(cfg['server_ip'], selected == 'tailscale')
    profile = PROFILE if role == 'vm' else HOME/'.config/tb3/ros_profile.xml'
    local_discovery = role == 'pi' and selected == 'tailscale' and cfg.get('local_discovery', False)
    expected_servers = [server] + ([address] if local_discovery else [])
    if not profile.exists() or server_addresses(profile) != expected_servers:
        raise RuntimeError('DDS profile missing/stale; run turtlebot.sh start (VM) or synchronize from VM (Pi) first')
    if profile.read_text() != profile_xml(address, server, selected, local_discovery):
        raise RuntimeError('Local IP/profile changed; stop ROS and synchronize again')
    values = {'ROS_DOMAIN_ID':'30', 'RMW_IMPLEMENTATION':'rmw_fastrtps_cpp', 'ROS_AUTOMATIC_DISCOVERY_RANGE':'SUBNET',
              'ROS_DISCOVERY_SERVER':server+':11811'+(';' + address+':11812' if local_discovery else ''), 'FASTRTPS_DEFAULT_PROFILES_FILE':str(profile),
              'FASTDDS_DEFAULT_PROFILES_FILE':str(profile), 'TURTLEBOT3_MODEL':'burger', 'LDS_MODEL':'LDS-02'}
    if selected in ('tailscale','lan'):
        # Keep slow WAN delivery off the application publishing thread. This
        # does not change ROS reliability/history or any safety freshness gate.
        values['RMW_FASTRTPS_PUBLICATION_MODE'] = 'ASYNCHRONOUS'
        values['RMW_FASTRTPS_USE_QOS_FROM_XML'] = '0'
    print('unset ROS_LOCALHOST_ONLY ROS_SUPER_CLIENT FASTDDS_BUILTIN_TRANSPORTS')
    for key, value in values.items():
        print('export '+key+'='+shlex.quote(value))

def main():
    p=argparse.ArgumentParser(description=__doc__);s=p.add_subparsers(dest='cmd',required=True)
    s.add_parser('ip')
    e=s.add_parser('env');e.add_argument('role',choices=['vm','pi','llm'])
    c=s.add_parser('llm');c.add_argument('--server',required=True)
    a=p.parse_args()
    if a.cmd=='ip':print(local_ip())
    elif a.cmd=='env':environment(a.role)
    else:
        server=ipv4(a.server,True);address=tailscale_ip()
        profile=HOME/'.config/tb3/ros_profile.xml'
        text=profile_xml(address,server,'tailscale')
        if not profile.exists() or profile.read_text()!=text:
            running=subprocess.run(['pgrep','-A','-f','[i]ntent_node|[b]ooth_web_bridge_node|[s]ubtitle_node|[m]ock_robot'],capture_output=True,text=True)
            if running.returncode==0:
                raise RuntimeError('Stop existing LLM ROS nodes before changing their DDS profile; source again after stopping them')
        write_if_changed(profile,text)
        write_if_changed(CONFIG,json.dumps({'mode':'tailscale','server_ip':server},indent=2)+'\n')
        os.environ['TB3_NETWORK_MODE']='tailscale'
        environment('llm')

if __name__=='__main__':
    try:main()
    except (RuntimeError,ValueError,KeyError,OSError,subprocess.SubprocessError) as exc:
        print('[NETWORK ERROR] '+str(exc),file=sys.stderr);sys.exit(1)
