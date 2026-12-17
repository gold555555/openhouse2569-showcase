"""Real ROS action handshakes on domain 231, fake Nav2, no motor publisher."""
import threading,time,unittest,tempfile
import rclpy
from rclpy.action import ActionClient,ActionServer,CancelResponse
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from nav2_msgs.action import NavigateToPose
from ai_interfaces.action import GuideToDestination
from robot_bridge.robot_bridge_node import RobotBridgeNode

class WireTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):rclpy.init(domain_id=231)
 @classmethod
 def tearDownClass(cls):rclpy.shutdown()
 def setUp(self):
  self.fake=Node('fake_nav2_test');self.received=[];self.slow=False
  self.abort_goal=False
  def execute(h):
   self.received.append(h.request.pose)
   if self.abort_goal:h.abort();return NavigateToPose.Result()
   while self.slow:
    if h.is_cancel_requested:h.canceled();return NavigateToPose.Result()
    time.sleep(.03)
   f=NavigateToPose.Feedback();f.distance_remaining=.2;h.publish_feedback(f);h.succeed();return NavigateToPose.Result()
  self.server=ActionServer(self.fake,NavigateToPose,'/navigate_to_pose',execute_callback=execute,cancel_callback=lambda h:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
  self.temp=tempfile.TemporaryDirectory()
  self.bridge=RobotBridgeNode(parameter_overrides=[Parameter('enable_nav2',value=True),Parameter('request_store_file',value=self.temp.name+'/requests.db')])
  # Only readiness inputs are bypassed in this isolated fake-server test.
  self.bridge.nav2_backend.reason=lambda:self.bridge.nav2_backend.inhibited;self.bridge.heartbeat()
  self.clientnode=Node('llm_action_test');self.client=ActionClient(self.clientnode,GuideToDestination,'/guide/navigate')
  self.executor=MultiThreadedExecutor(num_threads=6)
  for n in [self.fake,self.bridge,self.clientnode]:self.executor.add_node(n)
  self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()
  self.assertTrue(self.client.wait_for_server(timeout_sec=5));self.assertTrue(self.bridge.nav2_backend.client.wait_for_server(timeout_sec=5))
 def tearDown(self):
  self.executor.shutdown(timeout_sec=3);self.thread.join(timeout=3)
  self.server.destroy();self.client.destroy()
  for n in [self.fake,self.bridge,self.clientnode]:n.destroy_node()
  self.temp.cleanup()
 def wait(self,f,seconds=8):
  t=time.monotonic()
  while not f.done() and time.monotonic()-t<seconds:time.sleep(.02)
  self.assertTrue(f.done(),'future did not finish');return f.result()
 def goal(self,name):
  g=GuideToDestination.Goal();g.destination_id=name;g.request_id='wire-'+name;g.valid_until.sec=self.bridge.get_clock().now().nanoseconds//10**9+30
  return self.wait(self.client.send_goal_async(g))
 def test_exact_abc_poses_and_results(self):
  for name in 'ABCD':
   h=self.goal(name);self.assertTrue(h.accepted);r=self.wait(h.get_result_async());self.assertEqual(r.status,4);self.assertEqual(r.result.error_code,0)
   p=self.received[-1];expected=self.bridge.waypoints[name]['position'];self.assertEqual(p.header.frame_id,'map');self.assertEqual(p.pose.position.x,expected['x']);self.assertEqual(p.pose.position.y,expected['y'])
  self.assertEqual(self.bridge.current_phase,'ARRIVED');self.assertTrue(self.bridge.ready_for_goal)
 def test_llm_cancel_reaches_nav2(self):
  self.slow=True;h=self.goal('A');result=h.get_result_async()
  deadline=time.monotonic()+5
  while not self.received and time.monotonic()<deadline:time.sleep(.02)
  self.assertTrue(self.received);self.wait(h.cancel_goal_async());r=self.wait(result);self.assertEqual(r.status,5);self.assertEqual(r.result.error_code,1)
 def test_blocked_goal_failure_then_new_goal_without_restart(self):
  self.abort_goal=True
  h=self.goal('A');r=self.wait(h.get_result_async());self.assertEqual(r.status,6)
  deadline=time.monotonic()+3
  while not self.bridge.ready_for_goal and time.monotonic()<deadline:time.sleep(.02)
  self.assertTrue(self.bridge.ready_for_goal)
  self.assertEqual(self.bridge.request_store.unfinished(),[])
  self.abort_goal=False
  h=self.goal('B');r=self.wait(h.get_result_async());self.assertEqual(r.status,4)
 def test_late_nav2_result_releases_failed_goal_without_resending(self):
  b=self.bridge.nav2_backend;self.slow=True;lost=[False]
  b.reason=lambda:b.inhibited or ('Odometry stale' if lost[0] else '')
  def unconfirmed(*args):
   b.inhibited='Nav2 cancellation unconfirmed: stop robot and restart Bridge after inspection'
   return False
  b.cancel_and_confirm=unconfirmed
  h=self.goal('A');future=h.get_result_async()
  deadline=time.monotonic()+5
  while not self.received and time.monotonic()<deadline:time.sleep(.02)
  self.assertTrue(self.received);lost[0]=True
  r=self.wait(future);self.assertEqual(r.status,6)
  self.assertFalse(self.bridge.ready_for_goal)
  self.assertEqual(self.bridge.request_store.unfinished(),['wire-A'])
  lost[0]=False;self.slow=False
  deadline=time.monotonic()+5
  while not self.bridge.ready_for_goal and time.monotonic()<deadline:time.sleep(.02)
  self.assertTrue(self.bridge.ready_for_goal)
  self.assertEqual(self.bridge.request_store.unfinished(),[])
  self.assertEqual(len(self.received),1)
  self.assertEqual(self.bridge.request_store.outcomes()[0]['status'],6)
  h=self.goal('B');self.assertEqual(self.wait(h.get_result_async()).status,4)

if __name__=='__main__':unittest.main()
