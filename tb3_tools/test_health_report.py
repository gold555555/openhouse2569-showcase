import importlib.util
from pathlib import Path
import subprocess
import unittest

spec = importlib.util.spec_from_file_location('health', Path(__file__).with_name('navigation_health.py'))
health = importlib.util.module_from_spec(spec); spec.loader.exec_module(health)


class HealthReportTests(unittest.TestCase):
    def test_gap_and_stale_last_sample_are_visible_even_if_median_is_good(self):
        report = health.timing_summary([(1., .01), (1.1, .01), (9.36, 1.55)], 0., 15.)
        self.assertEqual(report['source_age_median_sec'], .01)
        self.assertEqual(report['source_age_max_sec'], 1.55)
        self.assertEqual(report['arrival_gap_max_sec'], 8.26)
        self.assertEqual(report['last_receive_age_sec'], 5.64)

    def test_no_samples_is_not_a_healthy_zero_latency(self):
        self.assertEqual(health.timing_summary([], 0., 20.), {'count': 0})

    def test_legacy_entrypoints_fail_without_launching_any_stack(self):
        for name in ('tb3_nav.sh', 'robot_system.sh', 'robot_system_auto_ip.sh',
                     'start_vr_stack.sh', 'start_robot_vlm_oneclick.sh', 'start_camera_vlm.sh'):
            result = subprocess.run(['bash', str(Path.home()/name)], capture_output=True, text=True, timeout=2)
            self.assertEqual(result.returncode, 2)
            self.assertIn('no processes started', result.stderr)
            self.assertIn('turtlebot.sh', result.stderr)
