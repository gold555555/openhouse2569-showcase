import importlib.util,json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
spec=importlib.util.spec_from_file_location('network',str(__import__('pathlib').Path(__file__).resolve().parents[1] / 'tb3_tools/tb3_network.py'));n=importlib.util.module_from_spec(spec);spec.loader.exec_module(n)
class NetworkTests(unittest.TestCase):
 def test_tailscale_environment_uses_async_without_relaxing_ros_qos(self):
  import io,contextlib
  with tempfile.TemporaryDirectory() as d:
   profile=Path(d)/'profile.xml';profile.write_text(n.profile_xml('100.64.0.2','100.64.0.2','tailscale'))
   with patch.object(n,'config',return_value={'mode':'tailscale'}),patch.object(n,'mode',return_value='tailscale'),patch.object(n,'local_ip',return_value='100.64.0.2'),patch.object(n,'PROFILE',profile):
    out=io.StringIO()
    with contextlib.redirect_stdout(out):n.environment('vm')
   self.assertIn('export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS',out.getvalue())
   self.assertIn('export RMW_FASTRTPS_USE_QOS_FROM_XML=0',out.getvalue())
   self.assertIn('export ROS_DOMAIN_ID=30',out.getvalue())
 def test_tailscale_profile_limits_both_discovery_and_data(self):
  text=n.profile_xml('100.64.0.20','100.64.0.10','tailscale')
  root=n.ET.fromstring(text);tags=lambda name:[x for x in root.iter() if x.tag.split('}')[-1]==name]
  self.assertEqual(tags('useBuiltinTransports')[0].text,'false')
  self.assertEqual(tags('maxMessageSize')[0].text,'1200')
  white=list(tags('interfaceWhiteList')[0]);self.assertEqual([x.text for x in white],['100.64.0.20'])
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'p.xml';p.write_text(text);self.assertEqual(n.server_addresses(p),['100.64.0.10'])
 def test_lan_profile_excludes_tailscale_transport(self):
  text=n.profile_xml('10.0.0.2','10.0.0.3','lan');root=n.ET.fromstring(text)
  tags=lambda name:[x for x in root.iter() if x.tag.split('}')[-1]==name]
  self.assertEqual(tags('useBuiltinTransports')[0].text,'false')
  self.assertEqual([x.text for x in tags('interfaceWhiteList')[0]],['10.0.0.2'])
  self.assertEqual(tags('maxMessageSize')[0].text,'1400')
  with self.assertRaisesRegex(RuntimeError,'cannot bind'):n.profile_xml('100.64.0.2','10.0.0.3','lan')
 def test_pi_lan_source_uses_pi_address_not_vm_address(self):
  with patch.object(n.subprocess,'check_output',return_value='[{"prefsrc":"192.0.2.20","dev":"wlan0"}]'):
   self.assertEqual(n.lan_source_ip('192.0.2.10'),'192.0.2.20')
  with patch.object(n.subprocess,'check_output',return_value='[{"prefsrc":"100.64.0.2","dev":"tailscale0"}]'):
   with self.assertRaisesRegex(RuntimeError,'must not use'):n.lan_source_ip('192.0.2.10')
 def test_tf_recovery_timing_is_scoped_and_keeps_ros_qos(self):
  root=n.ET.fromstring(n.profile_xml('100.64.0.20','100.64.0.10','tailscale'))
  writers=[x for x in root.iter() if x.tag.split('}')[-1]=='data_writer']
  self.assertEqual(len(writers),1);self.assertEqual(writers[0].get('profile_name'),'/tf')
  self.assertIsNone(writers[0].get('is_default_profile'))
  tags={x.tag.split('}')[-1]:x.text for x in writers[0].iter()}
  self.assertEqual(tags['nanosec'],'100000000');self.assertNotIn('qos',tags)
  self.assertIn('data_writer',n.profile_xml('10.0.0.2','10.0.0.2','lan'))
 def test_refuses_lan_address_for_tailscale(self):
  with self.assertRaises(RuntimeError):n.profile_xml('192.0.2.10','100.64.0.10','tailscale')
 def test_pi_local_discovery_preserves_vm_server_and_unique_id(self):
  text=n.profile_xml("100.64.0.20","100.64.0.10","tailscale",True)
  root=n.ET.fromstring(text);servers=[x for x in root.iter() if x.tag.split("}")[-1]=="RemoteServer"]
  self.assertEqual([x.get("prefix") for x in servers],["44.53.00.5f.45.50.52.4f.53.49.4d.41","44.53.01.5f.45.50.52.4f.53.49.4d.41"])
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/"p.xml";p.write_text(text);self.assertEqual(n.server_addresses(p),["100.64.0.10","100.64.0.20"])
 def test_rejects_tailscale_not_logged_in(self):
  with patch.object(n.subprocess,'check_output',side_effect=[json.dumps({'BackendState':'NeedsLogin'}),'[]']):
   with self.assertRaisesRegex(RuntimeError,'not Running'):n.tailscale_ip()
 def test_rejects_unassigned_windows_only_ip(self):
  state={'BackendState':'Running','Self':{'TailscaleIPs':['100.64.0.2']}}
  with patch.object(n.subprocess,'check_output',side_effect=[json.dumps(state),'[]']):
   with self.assertRaisesRegex(RuntimeError,'No locally assigned'):n.tailscale_ip()
 def test_accepts_locally_assigned_tailscale(self):
  state={'BackendState':'Running','Self':{'TailscaleIPs':['100.64.0.2','fd7a::2']}}
  rows=[{'addr_info':[{'local':'100.64.0.2'}]}]
  with patch.object(n.subprocess,'check_output',side_effect=[json.dumps(state),json.dumps(rows)]):self.assertEqual(n.tailscale_ip(),'100.64.0.2')
 def test_idempotent_write_and_backup(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'p';n.write_if_changed(p,'old');n.write_if_changed(p,'old');self.assertEqual(len(list(Path(d).iterdir())),1)
   n.write_if_changed(p,'new');backups=list(Path(d).glob('*.before-network-*'));self.assertEqual(len(backups),1);self.assertEqual(backups[0].read_text(),'old')
 def test_missing_profile_rejected(self):
  with tempfile.TemporaryDirectory() as d,patch.object(n,'CONFIG',Path(d)/'network.json'),patch.object(n,'PROFILE',Path(d)/'missing.xml'),patch.object(n,'local_ip',return_value='10.0.0.2'),patch.object(n,'mode',return_value='lan'):
   with self.assertRaisesRegex(RuntimeError,'missing/stale'):n.environment('vm')
if __name__=='__main__':unittest.main()
