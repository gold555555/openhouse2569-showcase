"""Fault regressions without any robot connection."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import threading
import unittest
from collections import deque
from types import SimpleNamespace as N
from unittest.mock import Mock, patch

from rclpy.task import Future
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from robot_bridge.nav2_backend import Nav2Backend
from robot_bridge.runtime_map import ExpectedMap
from robot_bridge.request_store import RequestStore


class EdgeSafetyTests(unittest.TestCase):
    def test_lost_lifecycle_response_recovers_and_late_callback_is_ignored(self):
        b=Nav2Backend.__new__(Nav2Backend); b.pending={}; b.pending_since={}; b.lifecycle={}
        b.lifecycle_lock=threading.RLock()
        futures=[Future(),Future()]
        client=N(service_is_ready=lambda:True,call_async=Mock(side_effect=futures),remove_pending_request=Mock())
        b.clients={'amcl':client}
        with patch('robot_bridge.nav2_backend.time.monotonic',return_value=10):b.poll_lifecycle()
        with patch('robot_bridge.nav2_backend.time.monotonic',return_value=12):b.poll_lifecycle()
        self.assertEqual(client.call_async.call_count,1)
        with patch('robot_bridge.nav2_backend.time.monotonic',return_value=14):b.poll_lifecycle()
        self.assertEqual(client.call_async.call_count,2)
        futures[1].set_result(N(current_state=N(id=3)))
        self.assertEqual(b.lifecycle['amcl'][0],3)
        self.assertTrue(futures[0].cancelled())
        # Even an executor-delayed stale callback cannot replace current state.
        self.assertIs(b.pending['amcl'],futures[1])

    def test_sensor_replay_does_not_bypass_source_age_gate(self):
        b=Nav2Backend.__new__(Nav2Backend); b.scan_times=deque(maxlen=10)
        from builtin_interfaces.msg import Time
        b.lifecycle_lock=threading.RLock()
        b.motor_subscription_error='';b.motor_state=True;b.motor_received=time.monotonic();b.motor_stamp=Time(sec=100)
        b.node=N(get_clock=lambda:N(now=lambda:N(nanoseconds=100_000_000_000)))
        b.node.count_publishers=lambda topic:1
        b.map_seen=True;b.localized=True;b.inhibited='';b.clients={};b.lifecycle={};b.client=N(server_is_ready=lambda:True)
        s=LaserScan();s.header.frame_id='base_scan';s.header.stamp.sec=90;s.ranges=[1.]*221;s.angle_increment=.02
        b.scan(s);self.assertFalse(b.source_fresh(b.scan_times[-1][1].stamp,.8))
        o=Odometry();o.header.stamp.sec=90;b.odom(o)
        self.assertLess(time.monotonic()-b.last_odom,.1)
        self.assertFalse(b.source_fresh(b.odom_stamp,1.))
        self.assertEqual(b.reason(),'Odometry stale')
        o.header.stamp.sec=100;b.odom(o)
        self.assertEqual(b.reason(),'LaserScan stale')
        o.header.stamp.sec=100;o.header.stamp.nanosec=100_000_000
        self.assertTrue(b.source_fresh(o.header.stamp,1.))
        o.header.stamp.nanosec=200_000_000
        self.assertFalse(b.source_fresh(o.header.stamp,1.))
        o.header.stamp.sec=0;o.header.stamp.nanosec=0
        self.assertFalse(b.source_fresh(o.header.stamp,1.))

    def test_runtime_map_checks_cells_and_origin_and_resolution(self):
        expected=ExpectedMap(str(__import__('pathlib').Path(__file__).resolve().parents[4] / 'maps/open_house_manual.yaml'))
        m=OccupancyGrid();m.header.frame_id='map';m.info.width=expected.width;m.info.height=expected.height
        m.info.resolution=expected.resolution;m.info.origin.position.x=expected.origin[0];m.info.origin.position.y=expected.origin[1]
        m.info.origin.orientation.w=1.;m.data=expected.cells
        self.assertTrue(expected.matches(m))
        m.info.origin.position.x+=.05;self.assertFalse(expected.matches(m));m.info.origin.position.x-=.05
        m.info.resolution=.1;self.assertFalse(expected.matches(m));m.info.resolution=expected.resolution
        m.data[0]=0 if m.data[0]!=0 else 100;self.assertFalse(expected.matches(m))

    def test_duplicate_survives_process_crash_and_larger_than_ram_cache(self):
        with tempfile.TemporaryDirectory() as d:
            path=str(Path(d)/'seen.db')
            code="from robot_bridge.request_store import RequestStore; import os,sys; s=RequestStore(sys.argv[1]); assert s.reserve('crashed'); s.mark_active('crashed'); os._exit(0)"
            subprocess.run([sys.executable,'-c',code,path],check=True)
            s=RequestStore(path)
            try:
                self.assertFalse(s.reserve('crashed'))
                self.assertEqual(s.unfinished(),['crashed'])
                s.terminal('crashed',6,20)
                self.assertEqual(s.outcomes()[0],dict(request_id='crashed',status=6,error_code=20))
                s.clear_active('crashed');self.assertFalse(s.unfinished())
                for i in range(2100):self.assertTrue(s.reserve(str(i)))
                self.assertFalse(s.reserve('0'))
                with self.assertRaises(BlockingIOError):RequestStore(path)
            finally:s.close()
            s=RequestStore(path);self.assertFalse(s.reserve('0'));s.close()

if __name__=='__main__':unittest.main()
