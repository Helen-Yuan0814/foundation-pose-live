from pathlib import Path
import json
import cv2
import numpy as np
import pyrealsense2 as rs

root=Path(__file__).resolve().parent
reference=np.load(root/'primary_59.npz')
points=np.array([[360,368],[375,357],[414,377],[411,417],[397,430],[360,410]],np.float32)
rays=np.c_[points,np.ones(len(points))]@np.linalg.inv(reference['K']).T
report={}
for width,height in ((640,480),(848,480),(1280,720)):
    pipe=rs.pipeline();cfg=rs.config();cfg.enable_device('024122061301')
    cfg.enable_stream(rs.stream.color,width,height,rs.format.rgb8,30)
    cfg.enable_stream(rs.stream.depth,width,height,rs.format.z16,30)
    profile=pipe.start(cfg);sensor=profile.get_device().first_depth_sensor()
    intr=profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    K=np.array([[intr.fx,0,intr.ppx],[0,intr.fy,intr.ppy],[0,0,1]],np.float32)
    projected=rays@K.T;polygon=np.rint(projected[:,:2]/projected[:,2,None]).astype(np.int32)
    mask=np.zeros((height,width),np.uint8);cv2.fillPoly(mask,[polygon],1);mask=mask.astype(bool)
    align=rs.align(rs.stream.color);scale=sensor.get_depth_scale();rows=[]
    try:
        for i in range(50):
            frames=align.process(pipe.wait_for_frames(5000))
            depth=np.asanyarray(frames.get_depth_frame().get_data()).astype(np.float32)*scale
            if i<20:continue
            valid=np.isfinite(depth)&(depth>=.1);v=depth[valid&mask]
            rows.append({'coverage':float(valid[mask].mean()),'full_coverage':float(valid.mean()),'depth_m':np.percentile(v,[5,50,95]).tolist() if len(v) else []})
            if i==49:
                color=np.asanyarray(frames.get_color_frame().get_data()).copy()
                np.savez(root/f'primary_{width}x{height}.npz',color=color,depth=depth,K=K,mask=mask)
                cv2.imwrite(str(root/f'primary_{width}x{height}_color.png'),cv2.cvtColor(color,cv2.COLOR_RGB2BGR))
        report[f'{width}x{height}']=rows
        print(width,height,'can coverage min/median/max',np.percentile([r['coverage'] for r in rows],[0,50,100]).tolist(),'full coverage',np.median([r['full_coverage'] for r in rows]),'depth',rows[-1]['depth_m'],flush=True)
    finally:pipe.stop()
(root/'resolution_report.json').write_text(json.dumps(report,indent=2)+'\n')
