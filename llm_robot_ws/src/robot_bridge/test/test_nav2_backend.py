"""Nav2 adapter tests: fake action server only, no nodes or robot commands."""
import time
import threading
import unittest
import tempfile
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
from rclpy.task import Future
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header
from builtin_interfaces.msg import Time
from robot_bridge.nav2_backend import Nav2Backend
from robot_bridge.request_store import RequestStore


def done(value):
    f = Future(); f.set_result(value); return f


def result(status, code=0, message=''):
    return NS(status=status, result=NS(error_code=code, error_msg=message))


class BackendTests(unittest.TestCase):
    def test_roundoff_covariance_is_localized_but_negative_variance_is_not(self):
        b=Nav2Backend.__new__(Nav2Backend)
        from geometry_msgs.msg import PoseWithCovarianceStamped
        m=PoseWithCovarianceStamped();m.header.frame_id='map'
        m.pose.covariance[0]=-2.5e-13;m.pose.covariance[7]=.01;m.pose.covariance[35]=.02
        b.pose(m);self.assertTrue(b.localized)
        m.pose.covariance[0]=-.001;b.pose(m);self.assertFalse(b.localized)
        m.pose.covariance[0]=.3;b.pose(m);self.assertFalse(b.localized)

    def test_feedback_is_limited_to_five_hz_without_delaying_result(self):
        b=self.backend();self.assertEqual(b.execute(b.outer,PoseStamped(),180),('succeeded',''))
        feedback=b.client.send_goal_async.call_args.kwargs['feedback_callback']
        with patch('robot_bridge.nav2_backend.time.monotonic',side_effect=[0.,.01,.02,.2,.21,.4]):
            for i in range(6):feedback(NS(feedback=NS(distance_remaining=1.0)))
        self.assertEqual(b.outer.publish_feedback.call_count,3)
        self.assertEqual(b.node.set_state.call_count,3)

    def backend(self, status=GoalStatus.STATUS_SUCCEEDED, accepted=True):
        b = Nav2Backend.__new__(Nav2Backend)
        b.node = NS(active_request_id='request', set_state=Mock())
        b.reason = lambda: ''
        b.inhibited = ''
        b.handle = NS(accepted=accepted, get_result_async=Mock(return_value=done(result(status))),
                      cancel_goal_async=Mock(return_value=done(NS(goals_canceling=[]))))
        b.client = NS(send_goal_async=Mock(return_value=done(b.handle)))
        b.outer = NS(request=NS(request_id='request'), is_cancel_requested=False,
                     publish_feedback=Mock())
        return b

    def test_success_forwards_exact_pose(self):
        b = self.backend(); pose = PoseStamped();pose.header.frame_id='map';pose.pose.position.x=-0.6
        self.assertEqual(b.execute(b.outer, pose, 180), ('succeeded',''))
        self.assertEqual(b.client.send_goal_async.call_args.args[0].pose, pose)

    def test_rejected_goal_is_failure(self):
        b = self.backend(accepted=False)
        self.assertEqual(b.execute(b.outer, PoseStamped(), 180)[0], 'failed')

    def test_aborted_not_reported_arrived(self):
        b = self.backend(GoalStatus.STATUS_ABORTED)
        self.assertEqual(b.execute(b.outer, PoseStamped(), 180)[0], 'failed')

    def test_nonzero_result_error_not_success(self):
        b = self.backend();b.handle.get_result_async.return_value=done(result(GoalStatus.STATUS_SUCCEEDED,1,'failed'))
        self.assertEqual(b.execute(b.outer, PoseStamped(), 180)[0],'failed')

    def test_cancel_before_dispatch_sends_nothing(self):
        b=self.backend();b.outer.is_cancel_requested=True
        self.assertEqual(b.execute(b.outer,PoseStamped(),180)[0],'canceled');b.client.send_goal_async.assert_not_called()

    def test_cancel_after_dispatch_waits_for_terminal(self):
        b=self.backend();pending=Future()
        def received():b.outer.is_cancel_requested=True;return pending
        b.handle.get_result_async.side_effect=received
        def canceled():pending.set_result(result(GoalStatus.STATUS_CANCELED));return done(NS())
        b.handle.cancel_goal_async.side_effect=canceled
        self.assertEqual(b.execute(b.outer,PoseStamped(),180)[0],'canceled');b.handle.cancel_goal_async.assert_called_once()

    def test_sensor_loss_cancels_active_goal(self):
        b=self.backend();pending=Future();b.handle.get_result_async.return_value=pending;b.reason=lambda:'Odometry stale'
        def canceled():pending.set_result(result(GoalStatus.STATUS_CANCELED));return done(NS())
        b.handle.cancel_goal_async.side_effect=canceled
        self.assertEqual(b.execute(b.outer,PoseStamped(),180),('failed','Odometry stale'))

    def test_late_ack_is_canceled_and_inhibited(self):
        b=self.backend();pending=Future();b.client.send_goal_async.return_value=pending;b.wait=Mock(side_effect=TimeoutError())
        self.assertEqual(b.execute(b.outer,PoseStamped(),180)[0],'failed');self.assertTrue(b.inhibited)
        pending.set_result(b.handle);b.handle.cancel_goal_async.assert_called_once()

    def test_unconfirmed_cancel_latches_inhibit(self):
        b=self.backend();b.wait=Mock(side_effect=TimeoutError())
        self.assertFalse(b.cancel_and_confirm(b.handle,Future()));self.assertTrue(b.inhibited)

    def test_completed_success_during_readiness_does_not_cancel(self):
        b=self.backend(); pending=Future()
        b.handle.get_result_async.return_value=pending
        def stale_at_completion():
            pending.set_result(result(GoalStatus.STATUS_SUCCEEDED))
            return 'Motor feedback stale or unavailable (/sensor_state)'
        b.reason=stale_at_completion
        self.assertEqual(b.execute(b.outer,PoseStamped(),180),('succeeded',''))
        b.handle.cancel_goal_async.assert_not_called()
        self.assertEqual(b.inhibited,'')

    def test_terminal_result_needs_no_cancel_rpc(self):
        b=self.backend()
        self.assertTrue(b.cancel_and_confirm(b.handle,done(result(GoalStatus.STATUS_SUCCEEDED))))
        b.handle.cancel_goal_async.assert_not_called()

    def test_lost_cancel_reply_still_checks_terminal_result(self):
        b=self.backend(); pending=Future()
        def wait(future, seconds):
            if future is pending:
                pending.set_result(result(GoalStatus.STATUS_CANCELED))
                return pending.result()
            raise TimeoutError('cancel reply lost')
        b.wait=wait
        self.assertTrue(b.cancel_and_confirm(b.handle,pending))
        self.assertEqual(b.inhibited,'')

    def test_lost_cancel_reply_and_missing_result_still_inhibits(self):
        b=self.backend(); b.wait=Mock(side_effect=TimeoutError())
        self.assertFalse(b.cancel_and_confirm(b.handle,Future()))
        self.assertEqual(b.wait.call_count,2)
        self.assertIn('unconfirmed',b.inhibited)

    def test_nonterminal_cancel_reply_also_latches_inhibit(self):
        b=self.backend(GoalStatus.STATUS_EXECUTING)
        self.assertFalse(b.cancel_and_confirm(b.handle,b.handle.get_result_async()))
        self.assertIn('unconfirmed',b.inhibited)

    def recovery_backend(self, directory):
        b=self.backend()
        store=RequestStore(directory+'/requests.db')
        store.reserve('request');store.mark_active('request');store.terminal('request',6,20)
        b.node.state_lock=threading.RLock();b.node.active_request_id=None
        b.node.request_store=store;b.node.get_logger=lambda:Mock()
        b._request_id='request';b._send=None;b._result=Future()
        b.inhibited='Nav2 cancellation unconfirmed: stop robot and restart Bridge after inspection'
        return b,store

    def test_late_terminal_releases_interlock_without_replaying_or_rewriting_outcome(self):
        for status in (4,5,6):
            with self.subTest(status=status),tempfile.TemporaryDirectory() as d:
                b,store=self.recovery_backend(d)
                try:
                    b._result.set_result(result(status))
                    self.assertTrue(b.reconcile_terminal());self.assertEqual(b.inhibited,'')
                    self.assertEqual(store.unfinished(),[])
                    self.assertEqual(store.outcomes()[0]['status'],6)
                    self.assertFalse(store.reserve('request'))
                    b.client.send_goal_async.assert_not_called()
                    self.assertFalse(b.reconcile_terminal())
                finally:store.close()

    def test_recovery_never_unlocks_unknown_active_or_nonterminal_goal(self):
        with tempfile.TemporaryDirectory() as d:
            b,store=self.recovery_backend(d)
            try:
                self.assertFalse(b.reconcile_terminal())
                b._result.set_result(result(2));self.assertFalse(b.reconcile_terminal())
                b._result=done(result(4));b.node.active_request_id='request'
                self.assertFalse(b.reconcile_terminal())
                b.node.active_request_id=None;del b._request_id
                self.assertFalse(b.reconcile_terminal())
                self.assertEqual(store.unfinished(),['request'])
            finally:store.close()

    def test_recovery_persistence_error_and_missing_public_outcome_stay_locked(self):
        with tempfile.TemporaryDirectory() as d:
            b,store=self.recovery_backend(d)
            try:
                b._result=done(result(4))
                with patch.object(store,'outcomes',return_value=[]):
                    self.assertFalse(b.reconcile_terminal())
                with patch.object(store,'clear_active',side_effect=OSError('disk error')):
                    self.assertFalse(b.reconcile_terminal())
                self.assertTrue(b.inhibited);self.assertEqual(store.unfinished(),['request'])
            finally:store.close()

    def test_late_rejected_ack_can_unlock_but_accepted_ack_alone_cannot(self):
        with tempfile.TemporaryDirectory() as d:
            b,store=self.recovery_backend(d)
            try:
                b._send=done(NS(accepted=True));self.assertFalse(b.reconcile_terminal())
                b._send=done(NS(accepted=False));self.assertTrue(b.reconcile_terminal())
            finally:store.close()

    def test_readiness_requires_localization_active_nodes_and_fresh_sensors(self):
        b=Nav2Backend.__new__(Nav2Backend);now=time.monotonic();b.inhibited=''
        b.lifecycle_lock=threading.RLock()
        b.motor_subscription_error='';b.motor_state=True;b.motor_received=now;b.motor_stamp=Time(sec=100)
        b.client=NS(server_is_ready=lambda:True);b.clients={'amcl':None,'collision_monitor':None};b.lifecycle={k:(3,now) for k in b.clients};b.map_seen=True;b.localized=False;b.last_odom=now
        header=Header(frame_id='base_scan',stamp=Time(sec=100));b.scan_times=[(now,header)]
        b.node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=100_000_000_000)),count_publishers=lambda topic:1);b.odom_stamp=Time(sec=100)
        b.buffer=NS(lookup_transform=lambda *a:NS(header=header),can_transform=lambda *a:True)
        self.assertIn('2D Pose',b.reason());b.localized=True;self.assertEqual(b.reason(),'')
        b.lifecycle['collision_monitor']=(2,now);self.assertIn('collision_monitor',b.reason())
        b.lifecycle['collision_monitor']=(3,now);b.last_odom=now-2;self.assertIn('Odometry',b.reason())

    def test_motor_off_missing_and_replayed_feedback_block_navigation(self):
        b=Nav2Backend.__new__(Nav2Backend);b.inhibited='';b.motor_subscription_error=''
        b.motor_state=None;b.motor_received=0.;b.motor_stamp=None
        b.node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=100_000_000_000)))
        self.assertIn('Motor feedback',b.reason())
        b.motor(NS(torque=False,header=Header(stamp=Time(sec=100))))
        self.assertIn('Motor power is OFF',b.reason())
        b.motor(NS(torque=True,header=Header(stamp=Time(sec=90))))
        self.assertIn('Motor feedback',b.reason())
        b.motor(NS(torque=True,header=Header(stamp=Time(sec=100))))
        b.motor_received=time.monotonic()-2
        self.assertIn('Motor feedback',b.reason())
        b.motor_subscription_error='Motor feedback unavailable: missing interface'
        self.assertEqual(b.reason(),b.motor_subscription_error)

if __name__=='__main__':unittest.main()
