#!/usr/bin/env python3
"""Measure camera delivery independently of a planner's executor.

Run on either ROS computer. Add --source-url only on the camera host to compare
tracker acquisition with ROS delivery. Image age across hosts assumes synced
wall clocks; arrival gaps do not require clock synchronization.
"""
import argparse
import json
import threading
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


class Samples:
    def __init__(self, start):
        self.start = start
        self.arrivals, self.stamps, self.ages = [], [], []
        self.errors = 0

    def add(self, stamp):
        self.arrivals.append(time.monotonic())
        self.stamps.append(stamp)
        self.ages.append((time.time_ns()-stamp)/1e9)

    def report(self, end):
        times = [self.start]+self.arrivals+[end]
        return {'frames': len(self.arrivals), 'unique_stamps': len(set(self.stamps)),
                'hz': (len(self.arrivals)-1)/(self.arrivals[-1]-self.arrivals[0]) if len(self.arrivals)>1 else 0.,
                'max_arrival_gap_s': max(b-a for a,b in zip(times,times[1:])),
                'max_age_s': max(self.ages) if self.ages else None,
                'mean_age_s': sum(self.ages)/len(self.ages) if self.ages else None,
                'errors': self.errors}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--duration',type=float,default=20.)
    p.add_argument('--compressed',action='store_true',help='Measure lossless PNG instead of raw RGB')
    p.add_argument('--source-url',default='',help='Camera host only: http://127.0.0.1:8765/frame')
    p.add_argument('--output',help='Optional JSON report path')
    p.add_argument('--topic-prefix',default='/table_camera/color')
    args=p.parse_args()
    if args.duration <= 0: p.error('duration must be positive')
    rclpy.init()
    node=Node('table_rgb_delivery_check')
    start=time.monotonic(); stop=threading.Event()
    samples={key:Samples(start) for key in ('image','camera_info','source')}
    prefix=args.topic_prefix.rstrip('/')
    topic=prefix+'/image_raw'+('/compressed' if args.compressed else '')
    def receive(key,msg):
        samples[key].add(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)
    subs=[node.create_subscription(CompressedImage if args.compressed else Image,topic,
                lambda msg:receive('image',msg),QoSProfile(depth=1)),
          node.create_subscription(CameraInfo,prefix+'/camera_info',
                lambda msg:receive('camera_info',msg),QoSProfile(depth=1))]
    def source():
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}));seq=0
        while not stop.is_set():
            try:
                with opener.open(args.source_url+'?after='+str(seq),timeout=2) as result:
                    meta=json.loads(result.headers['X-Frame-Metadata']);result.read()
                seq=int(meta['sequence']);samples['source'].add(int(meta['timestamp_ns']))
            except (OSError,ValueError,KeyError):
                samples['source'].errors+=1;seq=0
            stop.wait(.1)
    worker=threading.Thread(target=source,daemon=True) if args.source_url else None
    if worker: worker.start()
    try:
        while time.monotonic()-start < args.duration:
            rclpy.spin_once(node,timeout_sec=.05)
        stop.set()
        if worker: worker.join(timeout=3)
        end=time.monotonic()
        report={'topic':topic,'duration_s':end-start,
                'publisher_count':node.count_publishers(topic),
                'image':samples['image'].report(end),
                'camera_info':samples['camera_info'].report(end),
                'source':samples['source'].report(end) if args.source_url else None,
                'age_note':'Across computers, age assumes synchronized wall clocks; arrival gaps do not.'}
        text=json.dumps(report,indent=2)
        print(text)
        if args.output:
            with open(args.output,'w') as f:f.write(text+'\n')
    finally:
        stop.set();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
