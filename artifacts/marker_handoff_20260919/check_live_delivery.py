"""Read-only verification of fresh poses, validity, and camera fallback."""
from collections import Counter
import json,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool,String
rclpy.init();node=rclpy.create_node('marker_handoff_verification')
stats={s:{'arrivals':[],'stamps':[],'ages':[],'duplicates':0} for s in ('primary','table','base')}
validity={s:None for s in stats};changes={s:[] for s in stats};valid_counts={s:Counter() for s in stats};selected=Counter();subscriptions=[]
start=time.monotonic()
def pose(source,msg):
 st=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec;entry=stats[source]
 if entry['stamps'] and st<=entry['stamps'][-1]:entry['duplicates']+=1;return
 entry['arrivals'].append(time.monotonic());entry['stamps'].append(st);entry['ages'].append((time.time_ns()-st)/1e6)
def valid(source,msg):
 valid_counts[source][str(msg.data)]+=1
 if validity[source]!=msg.data:changes[source].append([time.monotonic()-start,bool(msg.data)])
 validity[source]=bool(msg.data)
for source in stats:
 prefix='/foundationpose/objects/clarus_marker_1/' if source=='base' else f'/foundationpose/sources/{source}/objects/clarus_marker_1/'
 subscriptions.append(node.create_subscription(PoseStamped,prefix+('pose_base' if source=='base' else 'pose_camera'),lambda m,s=source:pose(s,m),10))
 subscriptions.append(node.create_subscription(Bool,prefix+('valid' if source=='base' else 'valid_vision'),lambda m,s=source:valid(s,m),QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
subscriptions.append(node.create_subscription(String,'/foundationpose/objects/clarus_marker_1/fusion_source',lambda m:selected.update([m.data]),10))
while time.monotonic()-start<40:rclpy.spin_once(node,timeout_sec=.02)
result={'duration_s':time.monotonic()-start,'sources':{},'fusion_source_messages':selected,'validity_message_counts':valid_counts,'validity_changes_seconds':changes,'subscribers':{}}
for source,entry in stats.items():
 times=entry['arrivals'];result['sources'][source]={'fresh_poses':len(times),'hz':(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0,'max_gap_ms':max(np.diff(times))*1000 if len(times)>1 else None,'age_ms_p50_p95_max':np.percentile(entry['ages'],[50,95,100]).tolist() if times else None,'duplicates':entry['duplicates']}
for topic in ('pose_base','valid'):
 result['subscribers'][topic]=[s.node_name for s in node.get_subscriptions_info_by_topic('/foundationpose/objects/clarus_marker_1/'+topic)]
text=json.dumps(result,indent=2);print(text)
Path(__file__).with_name('after_delivery.json').write_text(text+'\n')
node.destroy_node();rclpy.shutdown()
