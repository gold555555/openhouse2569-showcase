#!/usr/bin/env python3
"""Two-phase startup. Configures Nav2; waits for operator localization before activation."""
import math,time
import rclpy
from rclpy.time import Time
from nav2_msgs.srv import ManageLifecycleNodes
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer,TransformListener
from rclpy.executors import ExternalShutdownException


def main():
    rclpy.init();n=rclpy.create_node('tb3_navigation_startup');buf=Buffer();listener=TransformListener(buf,n);pose=[False]
    service_timeout=float(n.declare_parameter('lifecycle_service_timeout_sec',20.0).value)
    response_timeout=float(n.declare_parameter('lifecycle_response_timeout_sec',25.0).value)
    if not all(math.isfinite(v) and v>0 for v in (service_timeout,response_timeout)):
        raise ValueError('Lifecycle timeouts must be positive and finite')
    def localized(m):
        c=m.pose.covariance
        pose[0]=(m.header.frame_id=='map' and all(math.isfinite(v) for v in (c[0],c[7],c[35]))
                 and -1e-9<=c[0]<=.25 and -1e-9<=c[7]<=.25 and -1e-9<=c[35]<=.5)
    sub=n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',localized,10)
    # Reuse clients through startup, timeout and state verification. Recreating
    # every GetState client after a lost reply forces fresh DDS discovery at
    # precisely the time we need to confirm what the manager actually did.
    state_clients={}
    manager_clients={}
    def managed_names(manager):
        return (['map_server','amcl'] if manager.endswith('localization') else
                ['controller_server','smoother_server','planner_server','route_server',
                 'behavior_server','velocity_smoother','collision_monitor','bt_navigator',
                 'waypoint_follower','docking_server'])
    def state_client(name):
        if name not in state_clients:
            state_clients[name]=n.create_client(GetState,'/'+name+'/get_state')
        return state_clients[name]
    def wait_endpoints(manager):
        names=managed_names(manager)
        for name in names:state_client(name)
        if manager not in manager_clients:
            manager_clients[manager]=n.create_client(ManageLifecycleNodes,'/'+manager+'/manage_nodes')
        deadline=time.monotonic()+service_timeout
        while rclpy.ok():
            missing=[name for name in names if not state_clients[name].service_is_ready()]
            if not manager_clients[manager].service_is_ready():missing.append(manager)
            if not missing:return
            if time.monotonic()>=deadline:
                raise RuntimeError('Lifecycle endpoints unavailable: '+', '.join(missing)+'; no transition sent')
            rclpy.spin_once(n,timeout_sec=.1)
        raise RuntimeError('Shutdown while waiting for lifecycle endpoints; no transition sent')
    def states_match(manager,command):
        names=managed_names(manager)
        desired=2 if command==ManageLifecycleNodes.Request.CONFIGURE else 3
        clients=[];futures=[]
        for name in names:
            clients.append(state_client(name))
        for c in clients:
            futures.append(c.call_async(GetState.Request()) if c.service_is_ready() else None)
        end=time.monotonic()+4
        while any(f is not None and not f.done() for f in futures) and time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.05)
        try:
            ok=all(f is not None and f.done() and not f.cancelled() and f.result() is not None
                   and f.result().current_state.id==desired for f in futures)
        except Exception:
            ok=False
        def observed_state(future):
            try:
                if future is not None and future.done() and not future.cancelled():
                    return future.result().current_state.id
            except Exception:pass
            return 'unconfirmed'
        observed={name:observed_state(f) for name,f in zip(names,futures)}
        states_match.last_observed=observed
        n.get_logger().info('Lifecycle state check: '+str(observed))
        for c,f in zip(clients,futures):
            if f is not None and not f.done():
                c.remove_pending_request(f);f.cancel()
        return ok

    def lifecycle(manager,command):
        wait_endpoints(manager)
        # A timed-out manager can still be processing its transition. Never
        # enqueue the same non-idempotent command again on that manager.
        for attempt in range(1,2):
            if states_match(manager,command):
                n.get_logger().info(manager+' already in requested lifecycle state')
                return
            client=manager_clients[manager]
            # Allow service request and response endpoints to match before sending.
            end=time.monotonic()+2
            while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
            n.get_logger().info(f'{manager}: command={command}, attempt={attempt}')
            req=ManageLifecycleNodes.Request();req.command=command
            f=client.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=response_timeout)
            if f.done() and f.result() is not None:
                ok=f.result().success
                if not ok:raise RuntimeError(manager+' rejected lifecycle transition; inspect nav2.log')
                while not states_match(manager,command):
                    observed=states_match.last_observed
                    desired=2 if command==ManageLifecycleNodes.Request.CONFIGURE else 3
                    if any(value!='unconfirmed' and value!=desired for value in observed.values()):
                        raise RuntimeError(manager+' replied success but node states unconfirmed; observed conflicting states; inspect nav2.log')
                    if not rclpy.ok():return
                    # An unanswered read is not evidence that activation failed.
                    # Keep this required launch process alive and wait read-only;
                    # Bridge independently keeps goals gated on actual readiness.
                    n.get_logger().warning(manager+' confirmation pending: retrying state reads only; no lifecycle command resent')
                    end=time.monotonic()+1
                    while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
                return
            client.remove_pending_request(f);f.cancel()
            n.get_logger().warning(manager+' response delayed; checking actual node states without resending the transition')
        if not states_match(manager,command):
            raise RuntimeError(manager+' transition unconfirmed; inspect nav2.log')
    try:
        n.get_logger().info('Starting map server and AMCL (no motor commands).')
        lifecycle('lifecycle_manager_localization',ManageLifecycleNodes.Request.STARTUP)
        n.get_logger().info('Configuring navigation; activation waits for operator initial pose.')
        lifecycle('lifecycle_manager_navigation',ManageLifecycleNodes.Request.CONFIGURE)
        n.get_logger().info('WAITING: Use 2D Pose Estimate in RViz at the actual robot position/direction.')
        stable=None;last_wait_log=time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.1)
            if time.monotonic()-last_wait_log>30:
                n.get_logger().info('Still waiting for operator pose and current localization TF; navigation stays inactive.')
                last_wait_log=time.monotonic()
            ready=False
            if pose[0]:
                try:
                    t=buf.lookup_transform('map','base_footprint',Time())
                    age=(n.get_clock().now().nanoseconds-Time.from_msg(t.header.stamp).nanoseconds)/1e9
                    ready=-.75<=age<=1
                except Exception:pass
            if ready:
                if stable is None:stable=time.monotonic()
                if time.monotonic()-stable>3:break
            else:stable=None
        n.get_logger().info('Localization TF ready; activating navigation lifecycle nodes.')
        # Localization has been confirmed. Release high-rate subscriptions before
        # activation, when costmaps and all navigation nodes start concurrently.
        listener.unregister()
        n.destroy_subscription(sub)
        buf.clear()
        lifecycle('lifecycle_manager_navigation',ManageLifecycleNodes.Request.RESUME)
        # Startup no longer needs TF/AMCL traffic. Bridge and Nav2 maintain
        # their own safety checks; this required process only stays alive.
        # Avoid retaining another high-rate TF consumer on the four-core Pi.
        n.get_logger().info('Navigation activated. Bridge performs its own readiness checks. No goal sent.')
        rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        n.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
