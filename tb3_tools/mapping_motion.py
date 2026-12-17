#!/usr/bin/env python3
"""Bounded, attended mapping motion. Fresh scan/odom required; stops on uncertainty."""
import math,time,sys,signal
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
mode=sys.argv[1];target=float(sys.argv[2]);speed=float(sys.argv[3])
assert mode in ('reverse','forward','rotate')
assert 0<target<=(math.pi*2+.1 if mode=='rotate' else .5)
assert 0<speed<=(.2 if mode=='rotate' else .05)
rclpy.init();n=rclpy.create_node('attended_mapping_motion');pub=n.create_publisher(TwistStamped,'/cmd_vel',10)
state={'scan':None,'odom':None,'st':0,'ot':0};stop=False
for sig in [signal.SIGTERM,signal.SIGINT]:signal.signal(sig,lambda *a:state.update(interrupted=True))
def scan(m):state.update(scan=m,st=time.monotonic())
def odom(m):state.update(odom=m,ot=time.monotonic())
n.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data);n.create_subscription(Odometry,'/odom',odom,10)
def yaw(m):
 q=m.pose.pose.orientation;return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def command(v=0,w=0):
 m=TwistStamped();m.header.stamp=n.get_clock().now().to_msg();m.twist.linear.x=float(v);m.twist.angular.z=float(w);pub.publish(m)
reason='not started';progress=0
try:
 t=time.monotonic()
 while time.monotonic()-t<3:rclpy.spin_once(n,timeout_sec=.05)
 others=[p.node_name for p in n.get_publishers_info_by_topic('/cmd_vel') if p.node_name!='attended_mapping_motion']
 if others:raise RuntimeError('Other cmd_vel publishers: '+str(others))
 if not state['odom']:raise RuntimeError('No odometry')
 start=state['odom'];lastyaw=yaw(start);totalyaw=0;deadline=time.monotonic()+target/speed+4;lastprint=0
 while time.monotonic()<deadline:
  rclpy.spin_once(n,timeout_sec=.03);now=time.monotonic()
  if state.get('interrupted'):reason='interrupted';break
  if now-state['st']>.35 or now-state['ot']>.35:reason='scan/odom stale';break
  m=state['scan'];o=state['odom'];pts=[]
  for i,r in enumerate(m.ranges):
   if math.isfinite(r) and m.range_min<r<=m.range_max:
    a=m.angle_min+i*m.angle_increment;pts.append((a,r))
  if len(pts)<60:reason='insufficient scan coverage';break
  if min(r for a,r in pts)<.16:reason='object within 16cm';break
  if mode=='rotate':
   if min(r for a,r in pts)<.26:reason='rotation clearance below 26cm';break
   for center in [0,math.pi/2,math.pi,-math.pi/2]:
    if sum(abs(math.atan2(math.sin(a-center),math.cos(a-center)))<math.pi/4 for a,r in pts)<8:raise RuntimeError('Unknown rotation sector')
   y=yaw(o);totalyaw+=math.atan2(math.sin(y-lastyaw),math.cos(y-lastyaw));lastyaw=y;progress=abs(totalyaw)
  else:
   center=math.pi if mode=='reverse' else 0
   cone=[r for a,r in pts if abs(math.atan2(math.sin(a-center),math.cos(a-center)))<math.pi/6]
   # Check the robot's swept corridor in base coordinates. LiDAR is 32mm behind base.
   direction=-1 if mode=='reverse' else 1
   corridor=[direction*(r*math.cos(a)-.032) for a,r in pts
             if abs(r*math.sin(a))<.22 and direction*(r*math.cos(a)-.032)>.04]
   if len(cone)<8 or not corridor or min(corridor)<.35:
    reason='swept corridor clearance below 35cm or unknown';break
   progress=math.hypot(o.pose.pose.position.x-start.pose.pose.position.x,o.pose.pose.position.y-start.pose.pose.position.y)
  if progress>=target:reason='target reached';break
  if abs(o.twist.twist.linear.x)>.12 or abs(o.twist.twist.angular.z)>.5:reason='unexpected odometry speed';break
  command(0 if mode=='rotate' else (-speed if mode=='reverse' else speed),speed if mode=='rotate' else 0)
  if now-lastprint>2:print(mode,'progress',round(progress,3),flush=True);lastprint=now
 else:reason='time limit reached'
except Exception as e:reason=str(e)
finally:
 for _ in range(8):
  command();rclpy.spin_once(n,timeout_sec=.05)
 print('STOP:',reason,'progress',round(progress,3),flush=True)
 n.destroy_node();rclpy.shutdown()
if reason!='target reached':sys.exit(2)
