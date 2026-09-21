from pathlib import Path
import json
import cv2
import numpy as np
import pyrealsense2 as rs

root = Path(__file__).resolve().parent
pipe = rs.pipeline()
cfg = rs.config()
cfg.enable_device("024122061301")
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
cfg.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, 30)
cfg.enable_stream(rs.stream.infrared, 2, 640, 480, rs.format.y8, 30)
profile = pipe.start(cfg)
sensor = profile.get_device().first_depth_sensor()
saved = {o: sensor.get_option(o) for o in (rs.option.laser_power, rs.option.exposure, rs.option.gain, rs.option.enable_auto_exposure)}
align = rs.align(rs.stream.color)
scale = sensor.get_depth_scale()
mask = np.zeros((480, 640), np.uint8)
cv2.fillPoly(mask, [np.array([[360, 368], [375, 357], [414, 377], [411, 417], [397, 430], [360, 410]])], 1)
mask = mask.astype(bool)
report = {}
try:
    modes = (('alone_original', None, None), ('alone_laser360', None, 360), ('alone_exposure33000_laser360', 33000, 360))
    for name, exposure, laser in modes:
        if laser is not None: sensor.set_option(rs.option.laser_power, laser)
        if exposure is not None:
            sensor.set_option(rs.option.enable_auto_exposure, 0)
            sensor.set_option(rs.option.exposure, exposure)
        metrics = []
        for index in range(45):
            raw = pipe.wait_for_frames(5000)
            frames = align.process(raw)
            color = np.asanyarray(frames.get_color_frame().get_data()).copy()
            depth = np.asanyarray(frames.get_depth_frame().get_data()).astype(np.float32) * scale
            if index < 20: continue
            valid = np.isfinite(depth) & (depth >= .1)
            values = depth[mask & valid]
            metrics.append({'frame_depth_fraction':float(valid.mean()), 'can_depth_fraction':float(valid[mask].mean()),
                            'can_depth_percentiles_m':np.percentile(values,[5,50,95]).tolist() if len(values) else []})
            if index == 44:
                np.savez(root/f'{name}.npz', color=color, depth=depth, mask=mask)
                cv2.imwrite(str(root/f'{name}_color.png'), cv2.cvtColor(color,cv2.COLOR_RGB2BGR))
                for n in (1,2): cv2.imwrite(str(root/f'{name}_ir{n}.png'),np.asanyarray(raw.get_infrared_frame(n).get_data()))
        report[name]={'frames':metrics,'exposure':sensor.get_option(rs.option.exposure),'gain':sensor.get_option(rs.option.gain)}
        print(name,'can coverage min/median/max',np.percentile([m['can_depth_fraction'] for m in metrics],[0,50,100]).tolist(),
              'frame coverage',float(np.median([m['frame_depth_fraction'] for m in metrics])),
              'depth',metrics[-1]['can_depth_percentiles_m'],'exposure',report[name]['exposure'],flush=True)
finally:
    for option in (rs.option.laser_power, rs.option.exposure, rs.option.gain, rs.option.enable_auto_exposure):
        sensor.set_option(option, saved[option])
    pipe.stop()
    (root/'primary_settings_report.json').write_text(json.dumps(report,indent=2)+'\n')
