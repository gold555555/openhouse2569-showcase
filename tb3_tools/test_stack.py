import importlib.util
import io
import json
import os
from pathlib import Path
import tempfile
import types
import unittest
from unittest.mock import patch, Mock
spec=importlib.util.spec_from_file_location('stack',str(__import__('pathlib').Path(__file__).resolve().parents[1] / 'tb3_tools/turtlebot_stack.py'))
s=importlib.util.module_from_spec(spec);spec.loader.exec_module(s)

class StackTests(unittest.TestCase):
 def test_doctor_timeout_reports_unknown_and_bounds_remote_observer(self):
  with patch.object(s.ssh_route,'route_options',return_value=[]),patch.object(s.subprocess,'run',side_effect=s.subprocess.TimeoutExpired('ssh',55)) as run:
   self.assertEqual(s.doctor(10),2)
   self.assertIn('timeout --signal=INT --kill-after=5 35',run.call_args.args[0][-1])
 def test_bridge_finishes_cancellation_before_nav2_stop(self):
  finished=[]
  def process(name,pid):
   p=Mock();p.pid=pid;p.poll.return_value=None
   def wait(timeout):
    if name=='robot_bridge':self.assertGreaterEqual(timeout,25)
    if name=='nav2':self.assertIn('robot_bridge',finished)
    finished.append(name)
   p.wait.side_effect=wait
   return p
  nav=process('nav2',1001);bridge=process('robot_bridge',1002)
  with patch.object(s.os,'killpg') as kill:
   s.stop_owned_children([('nav2',nav,True),('robot_bridge',bridge,True)])
  self.assertEqual(finished,['robot_bridge','nav2']);kill.assert_not_called()
 def test_exit_signal_race_does_not_skip_other_children(self):
  late=Mock();late.pid=1002;late.poll.return_value=None;late.wait.side_effect=[s.subprocess.TimeoutExpired('late',8),0]
  other=Mock();other.pid=1001;other.poll.return_value=None
  with patch.object(s.os,'killpg',side_effect=[None,ProcessLookupError(),None]):
   s.stop_owned_children([('other',other,False),('late',late,False)])
  other.wait.assert_called_once()
 def test_zero_launch_exit_reports_coordinator_failure(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'nav2.log';p.write_text('RuntimeError: lifecycle_manager_localization transition unconfirmed\nprocess finished cleanly\n')
   message=s.child_exit_message('nav2',0,p)
   self.assertIn('transition unconfirmed',message)
   self.assertIn('exited (0)',message)
 def setUp(self):
  self.network_mode=patch.object(s.network,"mode",return_value="lan");self.network_mode.start();self.addCleanup(self.network_mode.stop)
 def test_relay_ping_exit_one_is_accepted_when_ssh_works(self):
  with tempfile.TemporaryDirectory() as d:
   connection=Mock();connection.__enter__=Mock(return_value=connection);connection.__exit__=Mock(return_value=False);connection.recv.return_value=b'SSH-2.0-OpenSSH_test\r\n'
   ping=types.SimpleNamespace(returncode=1,stdout='pong via DERP(sin)',stderr='')
   with patch.object(s.subprocess,'run',return_value=ping),patch.object(s.tcp_socket,'create_connection',return_value=connection):
    p=Path(d)/'network.json';s.check_peer_connection('user@100.64.0.2',p)
   self.assertEqual(json.loads(p.read_text())['tcp_attempts'],[{'attempt':1,'status':'OK'}])
 def test_unreachable_ssh_is_bounded_before_any_ros_launch(self):
  with tempfile.TemporaryDirectory() as d,patch.object(s.subprocess,'run',return_value=types.SimpleNamespace(returncode=1,stdout='',stderr='timeout')),patch.object(s.tcp_socket,'create_connection',side_effect=TimeoutError('timeout')) as connect,patch.object(s.time,'sleep'):
   p=Path(d)/'network.json'
   with self.assertRaisesRegex(RuntimeError,'No ROS started'):s.check_peer_connection('user@100.64.0.2',p)
   self.assertEqual(connect.call_count,3);self.assertEqual(len(json.loads(p.read_text())['tcp_attempts']),3)
 def test_tcp_open_without_ssh_banner_is_not_ready(self):
  with tempfile.TemporaryDirectory() as d:
   connection=Mock();connection.__enter__=Mock(return_value=connection);connection.__exit__=Mock(return_value=False);connection.recv.return_value=b''
   with patch.object(s.subprocess,'run',return_value=types.SimpleNamespace(returncode=0,stdout='pong',stderr='')),patch.object(s.tcp_socket,'create_connection',return_value=connection),patch.object(s.time,'sleep'):
    with self.assertRaisesRegex(RuntimeError,'SSH unreachable'):s.check_peer_connection('user@100.64.0.2',Path(d)/'network.json')
 def test_navigation_gate_requires_coordinator_confirmation(self):
  with tempfile.TemporaryDirectory() as d:
   log=Path(d)/'nav2.log';log.write_text('Read map 64 X 70\nActivating map_server\n')
   checks=[]
   def check():
    checks.append(True)
    if len(checks)==2:log.write_text('WAITING: Use 2D Pose Estimate in RViz\n')
   with patch.object(s.time,'sleep'):
    s.wait_navigation_startup(log,check,timeout=1)
   self.assertEqual(len(checks),2)
 def test_navigation_gate_propagates_failed_child(self):
  with self.assertRaisesRegex(RuntimeError,'nav2 exited'):
   s.wait_navigation_startup(Path('/does-not-exist'),Mock(side_effect=RuntimeError('nav2 exited')))
 def test_navigation_gate_times_out_without_readiness(self):
  with tempfile.TemporaryDirectory() as d,patch.object(s.time,'monotonic',side_effect=[0,2]):
   with self.assertRaisesRegex(RuntimeError,'startup not confirmed'):
    s.wait_navigation_startup(Path(d)/'missing.log',Mock(),timeout=1)
 def test_local_ip_detects_change(self):
  rows=[{'addr_info':[{'scope':'global','local':'10.1.2.3'}]}]
  with patch.object(s.subprocess,'check_output',return_value=json.dumps(rows).encode()):self.assertEqual(s.local_ip(),'10.1.2.3')
 def test_no_or_multiple_ips_rejected(self):
  for rows in [[],[{'addr_info':[{'scope':'global','local':'1.2.3.4'},{'scope':'global','local':'1.2.3.5'}]}]]:
   with patch.object(s.subprocess,'check_output',return_value=json.dumps(rows).encode()):
    with self.assertRaises(RuntimeError):s.local_ip()
 def test_udp_local_port_not_peer_port(self):
  with patch.object(s.subprocess,'check_output',return_value='UNCONN 0 0 0.0.0.0:11811 0.0.0.0:*\n'):
   self.assertTrue(s.port_ready(11811,udp=True));self.assertFalse(s.port_ready(8765))
 def test_save_cannot_escape_or_overwrite(self):
  with self.assertRaises(RuntimeError):s.save_map('../old')
  with tempfile.TemporaryDirectory() as d,patch.object(s,'HOME',Path(d)):
   (Path(d)/'maps').mkdir();(Path(d)/'maps/old.yaml').write_text('old')
   with self.assertRaises(RuntimeError):s.save_map('old')
 def test_stale_pid_never_signaled(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'session.json';p.write_text(json.dumps({'pid':123,'identity':'old'}))
   with patch.object(s,'MANIFEST',p),patch.object(s,'identity',return_value='new'),patch.object(s.os,'kill') as kill:
    s.stop_session();kill.assert_not_called()
 def test_refuses_existing_stack_before_start(self):
  with tempfile.TemporaryDirectory() as d,patch.object(s,'STATE',Path(d)),patch.object(s,'active_processes',return_value='123 robot_bridge_node'),patch.object(s.subprocess,'Popen') as popen:
   with self.assertRaises(RuntimeError):s.start(types.SimpleNamespace())
   popen.assert_not_called()
 def test_xml_update_creates_backup(self):
  with tempfile.TemporaryDirectory() as d,patch.object(s,'HOME',Path(d)),patch.object(s.network,'HOME',Path(d)),patch.object(s.network,'PROFILE',Path(d)/'super_client_configuration_file.xml'):
   p=Path(d)/'super_client_configuration_file.xml';p.write_text('<dds><address>1.2.3.4</address></dds>')
   s.update_local_profile('10.1.2.3');self.assertIn('10.1.2.3',p.read_text());self.assertEqual(len(list(Path(d).glob('*.before-network-*'))),1)
 def test_network_change_cleans_only_owned_groups(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);kids=[]
   def popen(*a,**kw):
    child=Mock();child.pid=10000+len(kids);child.poll.return_value=None;kids.append(child);return child
   args=types.SimpleNamespace(mode='llm',robot=False,camera=False,vlm=False,vr=False,rviz=False)
   with patch.object(s,'STATE',root),patch.object(s,'MANIFEST',root/'session.json'),patch.object(s,'active_processes',return_value=''),patch.object(s,'local_ip',side_effect=['10.1.1.1','10.1.1.2']),patch.object(s,'update_local_profile'),patch.object(s,'port_ready',return_value=True),patch.object(s,'identity',return_value='tick'),patch.object(s.signal,'signal'),patch.object(s.subprocess,'Popen',side_effect=popen),patch.object(s.os,'killpg') as kill:
    with self.assertRaisesRegex(RuntimeError,'IP changed'):s.start(args)
    self.assertEqual([x.args[0] for x in kill.call_args_list],[10001,10000]);self.assertFalse((root/'session.json').exists())

if __name__=='__main__':unittest.main()
