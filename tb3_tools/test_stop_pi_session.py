import importlib.util
from pathlib import Path
import os
import subprocess
import tempfile
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('pi_stop',Path(__file__).with_name('stop_pi_session.py'))
s=importlib.util.module_from_spec(spec);spec.loader.exec_module(s)


class PiStopTests(unittest.TestCase):
    def test_same_vm_owner_survives_ip_change(self):
        row={'pid':123,'identity':'tick','role':'bridge','peer':'192.0.2.10',
             'domain':'30','owner_id':'vm-a'}
        s.validate([row],['192.0.2.99'],'vm-a')
        for changes in ({'owner_id':'vm-b'},{'owner_id':''},{'domain':'31'},{'identity':None}):
            with self.assertRaisesRegex(RuntimeError,'no signals sent'):
                s.validate([dict(row,**changes)],['192.0.2.99'],'vm-a')

    def test_classifies_only_scoped_native_processes(self):
        self.assertEqual(s.role(['/usr/bin/python3','/home/pi/install/robot_bridge_node']),'bridge')
        self.assertEqual(s.role(['/opt/ros/jazzy/lib/rclcpp_components/component_container_isolated','--ros-args','-r','__node:=nav2_container']),'navigation')
        self.assertIsNone(s.role(['fast-discovery-server','-i','0','-p','11811']))
        self.assertEqual(s.role(['fast-discovery-server','-i','1','-p','11812']),'discovery')
        self.assertIsNone(s.role(['/usr/bin/python3','-c','robot_bridge_node']))
        self.assertIsNone(s.role(['/usr/bin/python3','/opt/ros/jazzy/bin/ros2','run','robot_bridge','robot_bridge_node']))

    def test_foreign_missing_identity_or_wrong_domain_is_never_signaled(self):
        valid={'pid':123,'identity':'tick','role':'bridge','peer':'100.64.0.2','domain':'30'}
        for updates in ({'peer':'100.64.0.30'},{'identity':None},{'domain':'31'}):
            with patch.object(s,'inspect',return_value=[dict(valid,**updates)]),patch.object(s.os,'kill') as kill:
                with self.assertRaisesRegex(RuntimeError,'no signals sent'):
                    s.main(['--peer','100.64.0.2','--apply'])
                kill.assert_not_called()

    def test_reused_pid_is_not_signaled(self):
        row={'pid':123,'identity':'old'}
        with patch.object(s,'identity',return_value='new'),patch.object(s.os,'kill') as kill:
            s.send([row],s.signal.SIGINT);kill.assert_not_called()

    def test_graceful_native_child_stop_without_sigkill_or_ros(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);code=root/'robot_bridge_node';flag=root/'stopped'
            code.write_text("import signal,time,sys\nfrom pathlib import Path\ndef stop(*_):\n Path(sys.argv[1]).write_text('graceful');sys.exit(0)\nsignal.signal(signal.SIGINT,stop)\nprint('READY',flush=True)\nwhile True:time.sleep(.05)\n")
            env=os.environ.copy();env.update(ROS_DOMAIN_ID='30',SSH_CONNECTION='100.64.0.2 1234 100.64.0.20 22')
            child=subprocess.Popen(['/usr/bin/python3',str(code),str(flag)],env=env,stdout=subprocess.PIPE,text=True)
            try:
                self.assertEqual(child.stdout.readline().strip(),'READY')
                rows=[r for r in s.inspect() if r['pid']==child.pid]
                self.assertEqual(len(rows),1)
                with patch.object(s,'inspect',side_effect=[rows,[]]):
                    self.assertEqual(s.main(['--peer','100.64.0.2','--apply']),0)
                self.assertEqual(child.wait(timeout=3),0)
                self.assertEqual(flag.read_text(),'graceful')
            finally:
                if child.poll() is None:child.terminate();child.wait(timeout=3)
                child.stdout.close()
