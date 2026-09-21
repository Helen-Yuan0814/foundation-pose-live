#!/usr/bin/env python3
"""Measure unique pen poses, age, and three-fresh-samples coverage.

Use the same ROS domain as the bridge. Across computers, timestamp age assumes
synchronized system clocks. This is a read-only subscriber, not a robot command.
"""
import argparse
from collections import deque
import json
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import PoseStamped


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration',type=float,default=20.)
    parser.add_argument('--output')
    args=parser.parse_args()
    if args.duration<=0:parser.error('duration must be positive')
    rclpy.init();node=Node('pen_pose_delivery_check')
    names=('primary','table','base')
    stats={name:dict(arrivals=[],stamps=[],ages=[],recent=deque(maxlen=3),checks=0,passing=0,duplicates=0) for name in names}
    subscriptions=[]
    def receive(name,msg):
        s=stats[name];stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if s['stamps'] and stamp<=s['stamps'][-1]:s['duplicates']+=1;return
        s['arrivals'].append(time.monotonic());s['stamps'].append(stamp)
        s['ages'].append((time.time_ns()-stamp)/1e6);s['recent'].append(stamp)
    for name in names:
        topic=(f'/foundationpose/sources/{name}/objects/clarus_marker_1/pose_camera'
               if name!='base' else '/foundationpose/objects/clarus_marker_1/pose_base')
        subscriptions.append(node.create_subscription(PoseStamped,topic,lambda msg,n=name:receive(n,msg),QoSProfile(depth=10)))
    def check():
        now=time.time_ns()
        for s in stats.values():
            if len(s['stamps'])<3:continue
            s['checks']+=1
            s['passing']+=0<=now-s['recent'][0]<=350_000_000
    node.create_timer(.01,check)
    start=time.monotonic()
    try:
        while time.monotonic()-start<args.duration:rclpy.spin_once(node,timeout_sec=.02)
        result={'duration_s':time.monotonic()-start,'clock_note':'Cross-host age requires synchronized clocks.',
                'coverage_note':'Three unique acquisition timestamps in 350 ms, sampled at 100 Hz after first three messages; not the robot validity/IK/motion checks.', 'sources':{}}
        for name,s in stats.items():
            times=s['arrivals'];ages=s['ages']
            result['sources'][name]={'fresh_poses':len(times),'hz':(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0.,
                'age_ms_p50_p95_max':np.percentile(ages,[50,95,100]).tolist() if ages else None,
                'max_arrival_gap_ms':float(max(np.diff(times))*1000) if len(times)>1 else None,
                'duplicates_or_out_of_order':s['duplicates'],
                'three_samples_in_350ms_fraction':s['passing']/s['checks'] if s['checks'] else None}
        text=json.dumps(result,indent=2);print(text)
        if args.output:
            with open(args.output,'w') as f:f.write(text+'\n')
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
