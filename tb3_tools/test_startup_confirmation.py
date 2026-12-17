"""Real ROS fake lifecycle tests; isolated domain, no robot publishers."""
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path


def run_case(case):
    for key in ('ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key,None)
    os.environ['ROS_DOMAIN_ID']='86'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    import rclpy
    from rclpy.node import Node
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.srv import ManageLifecycleNodes
    rclpy.init(domain_id=86)
    n=Node('fake_startup_confirmation');group=ReentrantCallbackGroup()
    names=['map_server','amcl','controller_server','smoother_server','planner_server',
           'route_server','behavior_server','velocity_smoother','collision_monitor',
           'bt_navigator','waypoint_follower','docking_server']
    states={name:1 for name in names};calls=[];services=[];delayed=set()
    for name in names:
        if case=='missing-endpoint' and name=='amcl':continue
        def read(req,res,key=name):
            if case=='delayed-state' and key=='amcl' and states[key]==3 and key not in delayed:
                delayed.add(key);time.sleep(5)
            res.current_state.id=states[key];return res
        services.append(n.create_service(GetState,'/'+name+'/get_state',read,callback_group=group))
    for manager,targets in [('lifecycle_manager_localization',names[:2]),('lifecycle_manager_navigation',names[2:])]:
        def manage(req,res,key=manager,targets=targets):
            calls.append((key,req.command))
            if case!='false-success':
                for name in targets:states[name]=2 if req.command==5 else 3
            if case=='late-reply' and key.endswith('localization'):time.sleep(1.0)
            res.success=True;return res
        services.append(n.create_service(ManageLifecycleNodes,'/'+manager+'/manage_nodes',manage,callback_group=group))
    ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n)
    thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/'startup.log'
        with path.open('w') as out:
            p=subprocess.Popen(['python3',str(__import__('pathlib').Path(__file__).resolve().parents[1] / 'tb3_tools/nav2_startup.py'),'--ros-args',
                                '-p','lifecycle_response_timeout_sec:=0.3',
                                '-p','lifecycle_service_timeout_sec:=3.0'],stdout=out,stderr=subprocess.STDOUT)
        try:
            end=time.monotonic()+18
            while time.monotonic()<end:
                text=path.read_text()
                if case in ('late-reply','delayed-state') and 'WAITING:' in text:break
                if p.poll() is not None:break
                time.sleep(.05)
            text=path.read_text()
            if case in ('late-reply','delayed-state'):
                assert 'WAITING:' in text,text
                if case=='delayed-state':assert 'confirmation pending' in text,text
                assert calls.count(('lifecycle_manager_localization',0))==1,calls
                assert ('lifecycle_manager_navigation',5) in calls,calls
                assert not any(command==2 for _,command in calls),calls
            elif case=='missing-endpoint':
                assert p.poll() not in (None,0),text
                assert 'Lifecycle endpoints unavailable: amcl' in text,text
                assert calls==[],calls
            else:
                assert p.poll() not in (None,0),text
                assert 'replied success but node states unconfirmed' in text,text
                assert len(calls)==1,calls
            print('PASS:',case,'no duplicate transition or activation before pose')
        finally:
            if p.poll() is None:p.send_signal(signal.SIGINT)
            p.wait(timeout=5)
            ex.shutdown(timeout_sec=3);thread.join(timeout=3)
            n.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':
    if len(sys.argv)>1:run_case(sys.argv[1])
    else:
        for case in ('late-reply','missing-endpoint','false-success','delayed-state'):
            subprocess.run([sys.executable,__file__,case],check=True,timeout=25)
