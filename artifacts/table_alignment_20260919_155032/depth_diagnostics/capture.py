from pathlib import Path
import json
import cv2
import numpy as np
import pyrealsense2 as rs

root = Path(__file__).resolve().parent
pipes = []
try:
    for name, serial in (("primary", "024122061301"), ("table", "810512060304")):
        pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
        cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        profile = pipe.start(cfg)
        sensor = profile.get_device().first_depth_sensor()
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]], np.float32)
        mask = cv2.imread(str(root.parent / "masks_retry_usb3" / name / "meat_can_1.png"), 0) > 0
        pipes.append((name, pipe, rs.align(rs.stream.color), sensor.get_depth_scale(), K, mask))
    report = {}
    for index in range(60):
        for name, pipe, align, scale, K, mask in pipes:
            frames = align.process(pipe.wait_for_frames(5000))
            color = np.asanyarray(frames.get_color_frame().get_data()).copy()
            depth = np.asanyarray(frames.get_depth_frame().get_data()).astype(np.float32) * scale
            if index < 30:
                continue
            valid = np.isfinite(depth) & (depth >= .1)
            values = depth[mask & valid]
            metrics = {"frame": index, "frame_depth_fraction": float(valid.mean()),
                       "mask_depth_fraction": float(valid[mask].mean()),
                       "mask_depth_percentiles_m": np.percentile(values, [5, 50, 95]).tolist() if len(values) else []}
            report.setdefault(name, []).append(metrics)
            if index in (30, 45, 59):
                np.savez(root / f"{name}_{index}.npz", color=color, depth=depth, K=K, mask=mask)
                cv2.imwrite(str(root / f"{name}_{index}_color.png"), cv2.cvtColor(color, cv2.COLOR_RGB2BGR))
    (root / "capture_report.json").write_text(json.dumps(report, indent=2) + "\n")
    for name, metrics in report.items():
        print(name, "mask depth coverage min/median/max:",
              np.percentile([m["mask_depth_fraction"] for m in metrics], [0, 50, 100]).tolist(),
              "last frame:", metrics[-1], flush=True)
finally:
    for _, pipe, *_ in pipes:
        pipe.stop()
