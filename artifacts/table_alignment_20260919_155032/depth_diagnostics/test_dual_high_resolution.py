from pathlib import Path
import json
import cv2
import numpy as np
import pyrealsense2 as rs

root=Path(__file__).resolve().parent
reference=np.load(root/'primary_1280x720.npz')
pipes=[];report={};saved_laser=None;primary_sensor=None
try:
    for name,serial,width,height in (('primary','024122061301',1280,720),('table','810512060304',640,480)):
        p=rs.pipeline();c=rs.config();c.enable_device(serial)
        c.enable_stream(rs.stream.color,width,height,rs.format.rgb8,30)
        c.enable_stream(rs.stream.depth,width,height,rs.format.z16,30)
        profile=p.start(c);sensor=profile.get_device().first_depth_sensor()
        intr=profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        K=np.array([[intr.fx,0,intr.ppx],[0,intr.fy,intr.ppy],[0,0,1]],np.float32)
        if name=='primary':
            primary_sensor=sensor;saved_laser=sensor.get_option(rs.option.laser_power)
            sensor.set_option(rs.option.laser_power,360)
            mask=reference['mask']
        else:
            mask=np.zeros((height,width),np.uint8)
            cv2.fillPoly(mask,[np.array([[174,39],[190,30],[206,36],[215,86],[190,94],[180,80]])],1)
            mask=mask.astype(bool)
        pipes.append((name,p,rs.align(rs.stream.color),sensor.get_depth_scale(),K,mask))
    for i in range(65):
        for name,p,align,scale,K,mask in pipes:
            frames=align.process(p.wait_for_frames(5000));depth=np.asanyarray(frames.get_depth_frame().get_data()).astype(np.float32)*scale
            if i<20:continue
            valid=np.isfinite(depth)&(depth>=.1);values=depth[mask&valid]
            report.setdefault(name,[]).append({'coverage':float(valid[mask].mean()),'depth_m':np.percentile(values,[5,50,95]).tolist() if len(values) else []})
            if i==64:
                color=np.asanyarray(frames.get_color_frame().get_data()).copy()
                np.savez(root/f'{name}_dual_highres.npz',color=color,depth=depth,K=K,mask=mask)
                cv2.imwrite(str(root/f'{name}_dual_highres_color.png'),cv2.cvtColor(color,cv2.COLOR_RGB2BGR))
    for name,rows in report.items():print(name,'coverage min/median/max',np.percentile([r['coverage'] for r in rows],[0,50,100]).tolist(),'depth',rows[-1]['depth_m'],flush=True)
finally:
    if primary_sensor is not None and saved_laser is not None:primary_sensor.set_option(rs.option.laser_power,saved_laser)
    for _,p,*_ in pipes:p.stop()
    (root/'dual_highres_report.json').write_text(json.dumps(report,indent=2)+'\n')
