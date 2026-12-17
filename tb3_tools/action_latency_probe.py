#!/usr/bin/env python3
"""Measure ROS Action discovery/ack/result using a deliberately invalid destination.

The VM Robot Bridge rejects __latency_probe__ before checking readiness or
dispatching Nav2. This program never sends A/B/C or publishes velocity.
Source the normal ROS/DDS environment on the client machine before running.
"""
import argparse
import json
import math
import time
from uuid import uuid4

import rclpy
from rclpy.action import ActionClient
from ai_interfaces.action import GuideToDestination


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples',type=int,default=20)
    parser.add_argument('--timeout',type=float,default=30)
    parser.add_argument('--output')
    args=parser.parse_args()
    if not 1<=args.samples<=100 or not math.isfinite(args.timeout) or args.timeout<=0:
        parser.error('Use 1..100 samples and a positive finite timeout')
    rclpy.init();node=rclpy.create_node('guide_action_latency_probe')
    client=ActionClient(node,GuideToDestination,'/guide/navigate')
    rows=[]

    def wait(future,seconds):
        deadline=time.monotonic()+seconds
        while not future.done() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.01)
        if not future.done():raise TimeoutError('Action response did not arrive')
        return future.result()

    try:
        started=time.monotonic()
        while not client.server_is_ready() and time.monotonic()-started<args.timeout:
            rclpy.spin_once(node,timeout_sec=.02)
        discovery=time.monotonic()-started
        if not client.server_is_ready():raise TimeoutError('Action server not discovered; check DDS/domain/IP')
        for i in range(args.samples):
            goal=GuideToDestination.Goal();goal.request_id='latency-'+str(uuid4())
            goal.destination_id='__latency_probe__'
            deadline=node.get_clock().now().nanoseconds+30*10**9
            goal.valid_until.sec,goal.valid_until.nanosec=divmod(deadline,10**9)
            begin=time.monotonic();handle=wait(client.send_goal_async(goal),args.timeout);ack=time.monotonic()
            if not handle.accepted:raise RuntimeError('Server differs from VM Bridge contract: goal rejected without diagnostic result')
            result=wait(handle.get_result_async(),args.timeout);finish=time.monotonic()
            if result.status!=6 or result.result.error_code!=11:
                raise RuntimeError(f'Expected unknown-destination ABORTED/11, got {result.status}/{result.result.error_code}')
            rows.append(dict(sample=i+1,ack_ms=round((ack-begin)*1000,3),result_ms=round((finish-begin)*1000,3)))
            print(json.dumps(rows[-1]),flush=True)
        def percentile(key,fraction):
            values=sorted(r[key] for r in rows)
            return values[min(len(values)-1,int(math.ceil(fraction*len(values)))-1)]
        report=dict(domain=node.context.get_domain_id(),discovery_s=round(discovery,3),samples=rows,
                    ack_p50_ms=percentile('ack_ms',.5),ack_p95_ms=percentile('ack_ms',.95),
                    result_p50_ms=percentile('result_ms',.5),result_p95_ms=percentile('result_ms',.95))
        print(json.dumps(report),flush=True)
        if args.output:
            from pathlib import Path
            Path(args.output).write_text(json.dumps(report,indent=2)+'\n')
    finally:
        client.destroy();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
