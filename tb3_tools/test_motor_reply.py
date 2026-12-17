"""Lost motor replies must not be reported as motor OFF or resent."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

spec = importlib.util.spec_from_file_location('motor', Path(__file__).with_name('mapping_motor.py'))
motor = importlib.util.module_from_spec(spec); spec.loader.exec_module(motor)


class MotorReplyTests(unittest.TestCase):
    def test_pending_reply_reports_unknown_without_reading_result(self):
        future = Mock(); future.done.return_value = False
        with self.assertRaisesRegex(TimeoutError, 'may already have taken effect'):
            motor.response_result(future)
        future.result.assert_not_called()

    def test_canceled_wait_does_not_imply_remote_command_was_canceled(self):
        future = Mock(); future.done.return_value = True; future.cancelled.return_value = True
        with self.assertRaisesRegex(TimeoutError, 'Do not repeat'):
            motor.response_result(future)

    def test_rejection_and_missing_result_are_explicit(self):
        future = Mock(); future.done.return_value = True; future.cancelled.return_value = False
        future.result.return_value = None
        with self.assertRaisesRegex(RuntimeError, 'unconfirmed'):
            motor.response_result(future)
        future.result.return_value = SimpleNamespace(success=False, message='OpenCR unavailable')
        with self.assertRaisesRegex(RuntimeError, 'OpenCR unavailable'):
            motor.response_result(future)

    def test_success_requires_positive_service_response(self):
        response = SimpleNamespace(success=True, message='ok')
        future = Mock(); future.done.return_value = True; future.cancelled.return_value = False
        future.result.return_value = response
        self.assertIs(motor.response_result(future), response)
