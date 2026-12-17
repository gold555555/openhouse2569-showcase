"""Sync waits boundedly for this VM's old session, never kills a peer session."""
import ast
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

TOOLS=Path(__file__).resolve().parent


class SyncIdleTests(unittest.TestCase):
    def execute(self, rows, peer='10.0.0.2', times=None, error=None):
        tree=ast.parse((TOOLS/'sync_bot.py').read_text())
        code=next(x.value.value for x in ast.walk(tree) if isinstance(x,ast.Assign)
                  and any(isinstance(t,ast.Name) and t.id=='remote' for t in x.targets))
        payload={'mode':'lan','server':'10.0.0.2','files':{
            'tb3_network.py':(TOOLS/'tb3_network.py').read_text(), 'pi_env.sh':'# test\n','bot_bringup.sh':'# test\n'}}
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);(root/'.bashrc').write_text('# original\n')
            with patch('pathlib.Path.home',return_value=root),patch('sys.stdin',io.StringIO(json.dumps(payload))),patch('subprocess.run',side_effect=rows) as run,patch('pathlib.Path.read_bytes',return_value=('SSH_CONNECTION='+peer+' 12345 100.64.0.20 22\0').encode()),patch('subprocess.check_output',return_value='[{"prefsrc":"10.0.0.3","dev":"wlan0"}]'),patch('time.sleep') as sleep,patch('time.monotonic',side_effect=times,return_value=0):
                if error:
                    with self.assertRaisesRegex(SystemExit,error):exec(code,{})
                    self.assertFalse((root/'.config/tb3/ros_profile.xml').exists())
                else:
                    exec(code,{})
                    self.assertTrue((root/'.config/tb3/ros_profile.xml').exists())
                return run.call_count,sleep.call_count

    def test_previous_same_vm_session_finishes_before_sync(self):
        running=SimpleNamespace(returncode=0,stdout='123 fast-discovery-server\n')
        empty=SimpleNamespace(returncode=1,stdout='')
        calls,sleeps=self.execute([running,empty])
        self.assertEqual((calls,sleeps),(2,1))

    def test_other_peer_is_rejected_immediately_without_waiting(self):
        calls,sleeps=self.execute([SimpleNamespace(returncode=0,stdout='123 fast-discovery-server\n')],peer='100.64.0.30',error='Stop the existing')
        self.assertEqual((calls,sleeps),(1,0))

    def test_same_vm_still_running_is_bounded_and_changes_nothing(self):
        calls,sleeps=self.execute([SimpleNamespace(returncode=0,stdout='123 fast-discovery-server\n')],times=[0,31],error='after 30s')
        self.assertEqual((calls,sleeps),(1,0))

    def test_failed_process_inspection_never_counts_as_idle(self):
        self.execute([SimpleNamespace(returncode=2,stdout='')],error='Cannot inspect')
