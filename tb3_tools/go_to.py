#!/usr/bin/env python3
"""Explicit attended A/B/C command. Ctrl+C requests cancel; uncertain stop disables motors."""
import argparse,signal,time,uuid,sys
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from ai_interfaces.action import GuideToDestination
from std_srvs.srv import SetBool

p=argparse.ArgumentParser();p.add_argument('destination',choices=['A','B','C']);args=p.parse_args()
rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=rclpy.create_node('manual_waypoint_client');cancel=False

def interrupted(*_):
 global cancel
 cancel=True
signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)

def wait(f,seconds,interruptible=True):
 deadline=time.monotonic()+seconds
 while not f.done() and time.monotonic()<deadline:
  rclpy.spin_once(n,timeout_sec=.05)
  if interruptible and cancel:raise KeyboardInterrupt
 if not f.done():raise TimeoutError('Action response timeout')
 return f.result()

def motor_off():
 c=n.create_client(SetBool,'/motor_power')
 if c.wait_for_service(timeout_sec=2):
  q=SetBool.Request();q.data=False
  try:print('Fallback motor OFF:',wait(c.call_async(q),3,False))
  except Exception as e:print('MOTOR STOP UNCONFIRMED:',e)
 else:print('MOTOR STOP UNCONFIRMED: use the physical emergency stop.')

client=ActionClient(n,GuideToDestination,'/guide/navigate');handle=None;result_future=None;sent=None;terminal=False;exit_code=1
try:
 if not client.wait_for_server(timeout_sec=8):raise RuntimeError('Robot Bridge unavailable')
 goal=GuideToDestination.Goal();goal.request_id='manual-'+str(uuid.uuid4());goal.destination_id=args.destination;goal.valid_until=(n.get_clock().now()+Duration(seconds=30)).to_msg()
 print('Sending:',goal.request_id,args.destination,flush=True)
 def feedback(msg):print('remaining:',round(msg.feedback.distance_remaining_m,2),'m',flush=True)
 sent=client.send_goal_async(goal,feedback_callback=feedback);handle=wait(sent,10)
 if not handle.accepted:raise RuntimeError('Bridge rejected request')
 result_future=handle.get_result_async();outcome=wait(result_future,210);terminal=True
 exit_code=0 if outcome.status==4 and outcome.result.error_code==0 else 1
 print('Action status:',outcome.status,'error_code:',outcome.result.error_code,'message:',outcome.result.error_msg)
except (KeyboardInterrupt,Exception) as exc:
 print('Stopping:',type(exc).__name__,str(exc))
finally:
 if sent is not None and not terminal:
  try:
   if handle is None and sent.done():handle=sent.result()
   if handle is not None and handle.accepted:
    if result_future is None:result_future=handle.get_result_async()
    wait(handle.cancel_goal_async(),5,False);outcome=wait(result_future,12,False)
    terminal=outcome.status in (4,5,6);print('Cancellation terminal status:',outcome.status)
   else:
    def late_cancel(f):
     try:
      h=f.result()
      if h and h.accepted:h.cancel_goal_async()
     except Exception:pass
    sent.add_done_callback(late_cancel)
  except Exception as e:print('Cancellation unconfirmed:',e)
  if not terminal:motor_off()
 n.destroy_node();rclpy.shutdown()

sys.exit(exit_code)
