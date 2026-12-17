#!/usr/bin/env python3
"""Read-only persistent input gate: never publishes motion or changes parameters."""
import argparse,collections,math,time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


def valid_scan(m):
    count=len(m.ranges)
    return (count>=2 and bool(m.header.frame_id)
            and all(math.isfinite(v) for v in (m.angle_min,m.angle_max,m.angle_increment))
            and m.angle_increment>0
            and abs((m.angle_max-m.angle_min)/m.angle_increment-(count-1))<=.01
            and any(math.isfinite(v) and v>0 and m.range_min<=v<=m.range_max for v in m.ranges))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--timeout',type=float,default=8.0)
    args=parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout<3:parser.error('--timeout must be at least 3 seconds')
    rclpy.init();node=rclpy.create_node('tb3_mapping_input_check');buf=Buffer();listener=TransformListener(buf,node)
    scans=collections.deque();odoms=collections.deque();pending=collections.deque(maxlen=60);tf_passes=collections.deque();totals=collections.Counter()
    def scan(m):
        now=time.monotonic();good=valid_scan(m);totals['scan']+=1
        scans.append((now,good,(len(m.ranges),round(m.angle_min,5),round(m.angle_increment,5))))
        if good:pending.append((now,m.header))
    def odom(m):
        totals['odom']+=1
        p=m.pose.pose.position
        if all(math.isfinite(v) for v in (p.x,p.y)):
            odoms.append(time.monotonic())
    subs=[node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data),node.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)]
    start=time.monotonic();stable_since=None;last_report=0;ok=False
    try:
        while time.monotonic()-start<args.timeout:
            rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
            for received,header in list(pending):
                if now-received>5:
                    pending.remove((received,header));continue
                if buf.can_transform('odom',header.frame_id,Time.from_msg(header.stamp)):
                    tf_passes.append(now);pending.remove((received,header))
            for queue in (odoms,tf_passes):
                while queue and now-queue[0]>5:queue.popleft()
            while scans and now-scans[0][0]>5:scans.popleft()
            shapes={shape for received,good,shape in scans if good}
            bad=sum(not good for received,good,shape in scans)
            healthy=(len(scans)>=10 and len(odoms)>=10 and bad==0 and len(shapes)==1
                     and len(tf_passes)>=5 and now-scans[-1][0]<1 and now-odoms[-1]<1)
            if healthy:
                if stable_since is None:stable_since=now
                if now-stable_since>=2:
                    ok=True;break
            else:stable_since=None
            if now-last_report>=5:
                print(f'Waiting for robot inputs ({now-start:.0f}/{args.timeout:.0f}s): '
                      f'last5s scan={len(scans)} odom={len(odoms)} TF={len(tf_passes)} '
                      f'invalid_scan={bad} geometries={len(shapes)}',flush=True)
                last_report=now
        print('Input check:',dict(totals),'recent scan:',len(scans),'recent odom:',len(odoms),
              'scan-time TF passes:',len(tf_passes),'stable:',ok,flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()
    if not ok:raise SystemExit('Inputs not ready: inspect bot.log, DDS, scan and odom TF. Navigation/SLAM was not started.')


if __name__=='__main__':main()
