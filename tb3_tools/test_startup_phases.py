"""Test real lifecycle service handshakes on domain 231; no robot or velocity publisher."""
import os,signal,subprocess,tempfile,time,threading,sys
from pathlib import Path
for k in ['ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE']:os.environ.pop(k,None)
os.environ['ROS_DOMAIN_ID']='231'
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from geometry_msgs.msg import PoseWithCovarianceStamped,TransformStamped
from tf2_ros import TransformBroadcaster
rclpy.init(domain_id=231);node=Node('fake_lifecycle_nodes');names=['map_server','amcl','controller_server','smoother_server','planner_server','route_server','behavior_server','velocity_smoother','collision_monitor','bt_navigator','waypoint_follower','docking_server'];states={x:1 for x in names};calls=[];services=[]
delayed=set()
for name in names:
 def read(req,res,key=name):
  if '--delayed-activation' in sys.argv and key=='controller_server' and states[key]==3 and key not in delayed:
   delayed.add(key);time.sleep(6)
  res.current_state.id=states[key];return res
 services.append(node.create_service(GetState,'/'+name+'/get_state',read))
for manager,group in [('lifecycle_manager_localization',names[:2]),('lifecycle_manager_navigation',names[2:])]:
 def manage(req,res,key=manager,targets=group):
  calls.append((key,req.command));desired=2 if req.command==5 else 3
  for name in targets:states[name]=desired
  res.success=True;return res
 services.append(node.create_service(ManageLifecycleNodes,'/'+manager+'/manage_nodes',manage))
pub=node.create_publisher(PoseWithCovarianceStamped,'/amcl_pose',10);tf=TransformBroadcaster(node);localized=[False]
def publish():
 if not localized[0]:return
 pose=PoseWithCovarianceStamped();pose.header.frame_id='map';pose.header.stamp=node.get_clock().now().to_msg();pose.pose.pose.orientation.w=1.;pub.publish(pose)
 t=TransformStamped();t.header=pose.header;t.child_frame_id='base_footprint';t.transform.rotation.w=1.;tf.sendTransform(t)
timer=node.create_timer(.1,publish);executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node);thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
with tempfile.TemporaryDirectory() as d:
 log=Path(d)/'startup.log'
 with log.open('w') as handle:p=subprocess.Popen(['python3',str(__import__('pathlib').Path(__file__).resolve().parents[1] / 'tb3_tools/nav2_startup.py')],stdout=handle,stderr=subprocess.STDOUT,env=os.environ.copy())
 def wait(text,limit=40):
  end=time.monotonic()+limit
  while time.monotonic()<end:
   if text in log.read_text():return
   if p.poll() is not None:raise AssertionError(log.read_text())
   time.sleep(.1)
  raise AssertionError('Timeout: '+log.read_text())
 try:
  wait('WAITING:');assert states['amcl']==3;assert all(states[x]==2 for x in names[2:]);assert not any(x[1]==2 for x in calls)
  localized[0]=True;wait('Navigation activated.');assert all(states[x]==3 for x in names)
  assert calls.count(('lifecycle_manager_navigation',2))==1,calls
  if '--delayed-activation' in sys.argv:assert 'confirmation pending' in log.read_text(),log.read_text()
  end=time.monotonic()+5
  while time.monotonic()<end:
   subscribed=any(info.node_name=='tb3_navigation_startup' for topic in ('/tf','/tf_static','/amcl_pose') for info in node.get_subscriptions_info_by_topic(topic))
   if not subscribed:break
   time.sleep(.1)
  assert not subscribed,'startup coordinator should stop consuming TF/AMCL after activation'
  print('PASS: localization active, Nav2 configured first, no activation before operator pose; activation confirmed after pose/TF; startup TF/AMCL subscriptions released')
 finally:
  p.send_signal(signal.SIGINT);p.wait(timeout=8)
executor.shutdown();thread.join();node.destroy_node();rclpy.shutdown()
