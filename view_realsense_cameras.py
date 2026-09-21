#!/usr/bin/env python3
"""Display color streams from selected Intel RealSense cameras."""

import argparse

import cv2
import numpy as np
import pyrealsense2 as rs


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("serials", nargs="+", help="RealSense serial numbers")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument(
        "--widths", type=int, nargs="+",
        help="Width for each camera, in serial order; overrides --width",
    )
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()
    if args.widths is not None and len(args.widths) != len(args.serials):
        parser.error("--widths requires one width for each camera serial")
    return args


def main():
    args = parse_args()
    pipelines = []
    try:
        widths = args.widths if args.widths is not None else [args.width] * len(args.serials)
        for serial, width in zip(args.serials, widths):
            pipeline = rs.pipeline()
            config = rs.config()
            config.enable_device(serial)
            config.enable_stream(
                rs.stream.color,
                width,
                args.height,
                rs.format.bgr8,
                args.fps,
            )
            pipeline.start(config)
            pipelines.append((serial, pipeline))

        while True:
            views = []
            for serial, pipeline in pipelines:
                frame = pipeline.wait_for_frames().get_color_frame()
                if not frame:
                    continue
                image = np.asanyarray(frame.get_data()).copy()
                cv2.putText(
                    image,
                    serial,
                    (15, 35),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                views.append(image)

            if views:
                cv2.imshow("RealSense cameras - Q/Esc to quit", np.hstack(views))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    finally:
        for _, pipeline in pipelines:
            pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
