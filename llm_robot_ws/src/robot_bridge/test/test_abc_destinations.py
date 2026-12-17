"""Regression coverage for the map-bound A/B/C contract; never sends motor goals."""
import copy
import json
import tempfile
import unittest
from pathlib import Path

import rclpy
from rclpy.parameter import Parameter
from ai_interfaces.action import GuideToDestination
from robot_bridge.robot_bridge_node import (
    RobotBridgeNode, ERR_OK, ERR_UNKNOWN_DESTINATION, ERR_NOT_READY,
    ERR_EXPIRED, ERR_BUSY, ERR_DUPLICATE_REQUEST, ERR_CANCELED,
)
from robot_bridge.waypoints import load_waypoints

FILE = str(__import__('pathlib').Path(__file__).resolve().parents[4] / 'maps/open_house_waypoints.json')


class Handle:
    def __init__(self, request, cancel=False):
        self.request = request
        self.is_cancel_requested = cancel
        self.outcome = None

    def abort(self): self.outcome = 'aborted'
    def succeed(self): self.outcome = 'succeeded'
    def canceled(self): self.outcome = 'canceled'
    def publish_feedback(self, feedback): pass


class BridgeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(domain_id=231)

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = RobotBridgeNode(parameter_overrides=[
            Parameter('mock_mode', value=True),
            Parameter('waypoints_file', value=FILE),
            Parameter('mock_start_distance_m', value=0.0),
        ])

    def tearDown(self):
        self.node.destroy_node()

    def request(self, request_id, destination):
        req = GuideToDestination.Goal()
        req.request_id = request_id
        req.destination_id = destination
        req.valid_until.sec = self.node.get_clock().now().nanoseconds // 10**9 + 60
        return req

    def test_current_coordinates_and_inspectable_parameters(self):
        expected = {'A': (-.6, -.6), 'B': (-.6, .6), 'C': (.6, .6), 'D': (.6, -.6)}
        self.assertEqual(self.node.valid_destinations, set(expected))
        for name, (x, y) in expected.items():
            pose = self.node.get_destination_pose(name)
            self.assertEqual(pose.header.frame_id, 'map')
            self.assertEqual((pose.pose.position.x, pose.pose.position.y), (x, y))
            self.assertEqual(pose.pose.orientation.w, 1.0)
            self.assertEqual(self.node.get_parameter(f'waypoints.{name}.position.x').value, x)

    def test_sequential_abc_without_legacy_home_requirement(self):
        for name in ('A', 'B', 'C', 'D', 'A'):
            handle = Handle(self.request('request-' + name + str(id(name)) + str(self.node.current_destination), name))
            result = self.node.execute_callback(handle)
            self.assertEqual(result.error_code, ERR_OK)
            self.assertEqual(handle.outcome, 'succeeded')
            self.assertEqual(self.node.current_phase, 'ARRIVED')
            self.assertTrue(self.node.ready_for_goal)
            self.assertFalse(self.node.active_request_id)

    def test_legacy_ids_rejected(self):
        for name in ('booth_09', 'booth_10', 'start'):
            result = self.node.execute_callback(Handle(self.request('old-' + name, name)))
            self.assertEqual(result.error_code, ERR_UNKNOWN_DESTINATION)

    def test_real_backend_remains_not_ready(self):
        self.node.mock_mode = False
        self.node.current_phase = 'NOT_READY'
        self.node.ready_for_goal = False
        result = self.node.execute_callback(Handle(self.request('real-A', 'A')))
        self.assertEqual(result.error_code, ERR_NOT_READY)
        self.assertFalse(self.node.active_request_id)

    def test_expiry_duplicate_and_busy(self):
        req = self.request('expired', 'A'); req.valid_until.sec = 1
        self.assertEqual(self.node.validate_and_reserve(req)[1], ERR_EXPIRED)
        self.assertEqual(self.node.validate_and_reserve(req)[1], ERR_DUPLICATE_REQUEST)
        self.assertTrue(self.node.validate_and_reserve(self.request('first', 'A'))[0])
        self.assertEqual(self.node.validate_and_reserve(self.request('second', 'B'))[1], ERR_BUSY)

    def test_cancel_allows_next_destination(self):
        h = Handle(self.request('cancel-A', 'A'), cancel=True)
        self.assertEqual(self.node.execute_callback(h).error_code, ERR_CANCELED)
        self.assertTrue(self.node.ready_for_goal)
        h = Handle(self.request('after-cancel-B', 'B'))
        self.assertEqual(self.node.execute_callback(h).error_code, ERR_OK)


class FileTests(unittest.TestCase):
    def test_missing_invalid_and_stale_map_rejected(self):
        original = json.loads(Path(FILE).read_text())
        for change in ('old-id', 'nan', 'quaternion', 'stale-map', 'stale-metadata'):
            data = copy.deepcopy(original)
            if change == 'old-id': data['waypoints']['start'] = data['waypoints'].pop('A')
            if change == 'nan': data['waypoints']['A']['position']['x'] = float('nan')
            if change == 'quaternion': data['waypoints']['A']['orientation']['w'] = 0.0
            if change == 'stale-map': data['map_image_sha256'] = 'bad'
            if change == 'stale-metadata': data['map_yaml_sha256'] = 'bad'
            with tempfile.TemporaryDirectory() as directory:
                p = Path(directory) / 'points.json'; p.write_text(json.dumps(data))
                with self.assertRaises(ValueError): load_waypoints(p)


if __name__ == '__main__': unittest.main()
