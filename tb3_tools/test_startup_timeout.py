"""Lost manager reply must fail boundedly without duplicate transitions."""
import os
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path
for key in ('ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
    os.environ.pop(key,None)
os.environ['ROS_DOMAIN_ID']='85'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
rclpy.init(domain_id=85)
node=Node('nonresponding_startup_test');group=ReentrantCallbackGroup();calls=[];release=threading.Event()
def read(req,res):res.current_state.id=1;return res
services=[node.create_service(GetState,'/'+name+'/get_state',read,callback_group=group) for name in ('map_server','amcl')]
def manage(req,res):
    calls.append(req.command);release.wait(20);res.success=False;return res
services.append(node.create_service(ManageLifecycleNodes,'/lifecycle_manager_localization/manage_nodes',manage,callback_group=group))
ex=MultiThreadedExecutor(num_threads=4);ex.add_node(node);thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
try:
    start=time.monotonic()
    p=subprocess.run(['python3',str(__import__('pathlib').Path(__file__).resolve().parents[1] / 'tb3_tools/nav2_startup.py'),'--ros-args','-p','lifecycle_response_timeout_sec:=0.3','-p','lifecycle_service_timeout_sec:=2.0'],capture_output=True,text=True,timeout=18)
    elapsed=time.monotonic()-start
    assert p.returncode!=0,p.stdout+p.stderr
    assert len(calls)==1,calls
    assert 'transition unconfirmed' in p.stderr,p.stdout+p.stderr
    assert 'Navigation activated' not in p.stdout
    print(f'PASS: lost response failed in {elapsed:.2f}s, exactly one transition request, no activation')
finally:
    release.set();ex.shutdown(timeout_sec=3);thread.join(timeout=3);node.destroy_node();rclpy.shutdown()
