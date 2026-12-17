import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch, Mock
import unittest

spec=importlib.util.spec_from_file_location('recovery_stack',str(__import__('pathlib').Path(__file__).resolve().parents[1] / 'tb3_tools/turtlebot_stack.py'))
s=importlib.util.module_from_spec(spec);spec.loader.exec_module(s)


class RecoveryTests(unittest.TestCase):
    def args(self, restart=False):
        return SimpleNamespace(restart=restart,rviz=True,vr=True)

    def test_live_recovery_never_stops_or_starts_stack(self):
        with patch.object(s,'stop_session') as stop,patch.object(s,'start') as start, \
             patch.object(s.ssh_route,'route_options',return_value=[]), \
             patch.object(s.subprocess,'run',return_value=SimpleNamespace(returncode=2)) as run:
            self.assertEqual(s.recover_navigation(self.args()),2)
            stop.assert_not_called();start.assert_not_called()
            self.assertIn('recover_navigation',run.call_args.kwargs['input'])

    def test_restart_never_proceeds_after_unconfirmed_pi_stop(self):
        with patch.object(s,'stop_session'),patch.object(s,'stop_pi_session',return_value=1), \
             patch.object(s,'run') as remote,patch.object(s,'start') as start:
            with self.assertRaisesRegex(RuntimeError,'stop not confirmed'):
                s.recover_navigation(self.args(True))
            remote.assert_not_called();start.assert_not_called()

    def test_restart_reconciles_history_only_after_stop_then_starts_without_goal(self):
        order=[]
        with patch.object(s,'stop_session',side_effect=lambda:order.append('local-stop')), \
             patch.object(s,'stop_pi_session',side_effect=lambda:order.append('pi-stop') or 0), \
             patch.object(s.ssh_route,'route_options',return_value=[]), \
             patch.object(s,'run',side_effect=lambda *a,**kw:order.append('history')), \
             patch.object(s,'start',side_effect=lambda args:order.append(args.mode)):
            self.assertEqual(s.recover_navigation(self.args(True)),0)
        self.assertEqual(order,['local-stop','pi-stop','history','navigation'])

    def test_history_failure_prevents_restart(self):
        with patch.object(s,'stop_session'),patch.object(s,'stop_pi_session',return_value=0), \
             patch.object(s.ssh_route,'route_options',return_value=[]), \
             patch.object(s,'run',side_effect=RuntimeError('history refused')), \
             patch.object(s,'start') as start:
            with self.assertRaisesRegex(RuntimeError,'history refused'):
                s.recover_navigation(self.args(True))
            start.assert_not_called()
