import argparse
import os
import time

import cv2
import nvdiffrast.torch as dr
import numpy as np
import pyrealsense2 as rs
import trimesh

from estimater import FoundationPose, PoseRefinePredictor, ScorePredictor
from mask import create_mask_from_image, select_camera_serial
from pose_source import (
    JsonlPosePublisher,
    PosePublisherGroup,
    PoseValidator,
    UdpPosePublisher,
    load_pose_source_config,
    pose_record,
)
from Utils import draw_posed_3d_box, draw_xyz_axis, set_logging_format, set_seed


def parse_args():
    code_dir = os.path.dirname(os.path.realpath(__file__))
    parser = argparse.ArgumentParser(
        description="Track configured objects and publish camera-frame poses as JSONL"
    )
    parser.add_argument(
        "--config",
        default=os.path.join(code_dir, "config", "ycb_mug_bowl.yml"),
        help="Object registry YAML file",
    )
    parser.add_argument("--est_refine_iter", type=int, default=4)
    parser.add_argument("--track_refine_iter", type=int, default=2)
    parser.add_argument(
        "--camera_serial",
        default=os.environ.get("REALSENSE_SERIAL"),
        help="Override camera_serial from the YAML file",
    )
    parser.add_argument(
        "--pose_output",
        help="Override the JSONL output path; use '-' for JSONL on stdout",
    )
    parser.add_argument(
        "--pose_stdout",
        action="store_true",
        help="Also print each pose as a POSE-prefixed JSON record",
    )
    udp_group = parser.add_mutually_exclusive_group()
    udp_group.add_argument(
        "--enable_udp",
        action="store_true",
        help="Enable live UDP pose transport",
    )
    udp_group.add_argument(
        "--disable_udp",
        action="store_true",
        help="Disable live UDP pose transport",
    )
    parser.add_argument("--udp_host", help="Override the UDP destination host")
    parser.add_argument("--udp_port", type=int, help="Override the UDP destination port")
    return parser.parse_args()


def resolve_runtime_path(path, code_dir):
    if path == "-":
        return path
    path = os.path.expanduser(os.path.expandvars(str(path)))
    if not os.path.isabs(path):
        path = os.path.join(code_dir, path)
    return os.path.abspath(path)


def camera_matrix_from_profile(profile):
    color_profile = profile.get_stream(
        rs.stream.color
    ).as_video_stream_profile()
    intr = color_profile.get_intrinsics()
    return np.array(
        [
            [intr.fx, 0.0, intr.ppx],
            [0.0, intr.fy, intr.ppy],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float32,
    )


def capture_aligned_frame(pipeline, align, depth_scale):
    frames = pipeline.wait_for_frames()
    host_timestamp_ns = time.time_ns()
    aligned_frames = align.process(frames)
    depth_frame = aligned_frames.get_depth_frame()
    color_frame = aligned_frames.get_color_frame()
    if not depth_frame or not color_frame:
        raise RuntimeError("RealSense did not return aligned depth and color frames")

    color = np.asanyarray(color_frame.get_data()).copy()
    depth = np.asanyarray(depth_frame.get_data()).astype(np.float32) * depth_scale
    depth[(depth < 0.1) | ~np.isfinite(depth)] = 0
    return {
        "color": color,
        "depth": depth,
        "timestamp_ns": host_timestamp_ns,
        "camera_timestamp_ms": color_frame.get_timestamp(),
        "frame_number": color_frame.get_frame_number(),
    }


def load_mesh(mesh_path):
    mesh = trimesh.load(mesh_path, force="mesh")
    if not isinstance(mesh, trimesh.Trimesh) or mesh.vertices.size == 0:
        raise ValueError(f"Could not load a triangle mesh from {mesh_path}")
    return mesh


def prepare_tracker(spec, mesh, scorer, refiner, glctx, validation_config):
    to_origin, extents = trimesh.bounds.oriented_bounds(mesh)
    bbox = np.stack([-extents / 2, extents / 2], axis=0).reshape(2, 3)
    estimator = FoundationPose(
        model_pts=mesh.vertices,
        model_normals=mesh.vertex_normals,
        mesh=mesh,
        scorer=scorer,
        refiner=refiner,
        glctx=glctx,
    )
    return {
        "spec": spec,
        "estimator": estimator,
        "to_origin": to_origin,
        "bbox": bbox,
        "pose": None,
        "status": "INITIALIZING",
        "validation_reason": None,
        "validator": PoseValidator(**validation_config),
    }


def publish_tracker_pose(publisher, tracker, frame, camera_frame):
    publisher.publish(
        pose_record(
            timestamp_ns=frame["timestamp_ns"],
            camera_timestamp_ms=frame["camera_timestamp_ms"],
            frame_number=frame["frame_number"],
            camera_frame=camera_frame,
            spec=tracker["spec"],
            transform=tracker["pose"],
            tracking_status=tracker["status"],
            validation_reason=tracker["validation_reason"],
        )
    )


def draw_trackers(color, cam_K, trackers):
    vis = color.copy()
    palette = [(0, 255, 0), (255, 128, 0), (255, 0, 255), (0, 255, 255)]
    for index, tracker in enumerate(trackers):
        if tracker["pose"] is not None and tracker["status"] == "TRACKING":
            # This transform is only for drawing the oriented bounding box.
            center_pose = tracker["pose"] @ np.linalg.inv(tracker["to_origin"])
            vis = draw_posed_3d_box(
                cam_K,
                img=vis,
                ob_in_cam=center_pose,
                bbox=tracker["bbox"],
                line_color=palette[index % len(palette)],
            )
            vis = draw_xyz_axis(
                vis,
                ob_in_cam=center_pose,
                scale=0.1,
                K=cam_K,
                thickness=3,
                transparency=0,
                is_input_rgb=True,
            )
        cv2.putText(
            vis,
            f'{tracker["spec"].object_id}: {tracker["status"]}',
            (10, 25 + 22 * index),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            palette[index % len(palette)],
            1,
            cv2.LINE_AA,
        )
    return vis


def main():
    args = parse_args()
    code_dir = os.path.dirname(os.path.realpath(__file__))
    source_config = load_pose_source_config(args.config)
    camera_serial = select_camera_serial(
        args.camera_serial or source_config["camera_serial"]
    )
    camera_frame = source_config["camera_frame"]
    pose_output = resolve_runtime_path(
        args.pose_output or source_config["pose_output"], code_dir
    )
    mask_dir = resolve_runtime_path(source_config["mask_dir"], code_dir)
    udp_config = source_config["udp"]
    udp_enabled = udp_config["enabled"]
    if args.enable_udp:
        udp_enabled = True
    elif args.disable_udp:
        udp_enabled = False
    udp_host = args.udp_host or udp_config["host"]
    udp_port = args.udp_port or udp_config["port"]

    set_logging_format()
    set_seed(0)

    pipeline = rs.pipeline()
    rs_config = rs.config()
    rs_config.enable_device(camera_serial)
    rs_config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    rs_config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
    align = rs.align(rs.stream.color)
    pipeline_started = False

    try:
        profile = pipeline.start(rs_config)
        pipeline_started = True
        depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        cam_K = camera_matrix_from_profile(profile)
        print(f"RealSense color intrinsics:\n{cam_K}")

        # Warm up auto exposure, then freeze one shared RGB-D frame for all masks
        # and all initial registrations.
        for _ in range(30):
            pipeline.wait_for_frames()
        initial_frame = capture_aligned_frame(pipeline, align, depth_scale)

        masks = {}
        for spec in source_config["objects"]:
            mask_path = os.path.join(mask_dir, f"{spec.object_id}.png")
            masks[spec.object_id] = create_mask_from_image(
                initial_frame["color"],
                object_id=spec.object_id,
                output_path=mask_path,
            ).astype(bool).astype(np.uint8)

        # These networks and the CUDA rasterizer are stateless with respect to
        # object identity and can be shared by sequential object trackers.
        scorer = ScorePredictor()
        refiner = PoseRefinePredictor()
        glctx = dr.RasterizeCudaContext()
        trackers = []
        for spec in source_config["objects"]:
            mesh = load_mesh(spec.mesh_path)
            tracker = prepare_tracker(
                spec,
                mesh,
                scorer,
                refiner,
                glctx,
                source_config["validation"],
            )
            initial_pose = tracker["estimator"].register(
                K=cam_K,
                rgb=initial_frame["color"],
                depth=initial_frame["depth"],
                ob_mask=masks[spec.object_id],
                iteration=args.est_refine_iter,
            )
            valid, reason = tracker["validator"].validate(initial_pose)
            if not valid:
                raise RuntimeError(
                    f"Initial pose for {spec.object_id} failed validation: {reason}"
                )
            tracker["pose"] = initial_pose
            tracker["status"] = "TRACKING"
            trackers.append(tracker)

        jsonl_publisher = JsonlPosePublisher(pose_output, args.pose_stdout)
        udp_publisher = (
            UdpPosePublisher(udp_host, udp_port) if udp_enabled else None
        )
        with PosePublisherGroup([jsonl_publisher, udp_publisher]) as publisher:
            print(f"Writing raw T_camera_object poses to {jsonl_publisher.output_path}")
            if udp_publisher is not None:
                print(f"Sending live poses by UDP to {udp_host}:{udp_port}")
            for tracker in trackers:
                publish_tracker_pose(publisher, tracker, initial_frame, camera_frame)

            while True:
                frame = capture_aligned_frame(pipeline, align, depth_scale)
                for tracker in trackers:
                    previous_pose_last = tracker["estimator"].pose_last.clone()
                    try:
                        candidate_pose = tracker["estimator"].track_one(
                            rgb=frame["color"],
                            depth=frame["depth"],
                            K=cam_K,
                            iteration=args.track_refine_iter,
                        )
                        valid, reason = tracker["validator"].validate(candidate_pose)
                        if valid:
                            tracker["pose"] = candidate_pose
                            tracker["status"] = "TRACKING"
                            tracker["validation_reason"] = None
                        else:
                            tracker["estimator"].pose_last = previous_pose_last
                            tracker["pose"] = None
                            tracker["status"] = "LOST"
                            tracker["validation_reason"] = reason
                    except Exception as error:
                        tracker["estimator"].pose_last = previous_pose_last
                        tracker["pose"] = None
                        tracker["status"] = "LOST"
                        tracker["validation_reason"] = "tracking_exception"
                        print(
                            f'{tracker["spec"].object_id} tracking failed: {error}',
                            flush=True,
                        )
                    publish_tracker_pose(publisher, tracker, frame, camera_frame)

                vis = draw_trackers(frame["color"], cam_K, trackers)
                cv2.imshow("FoundationPose multi-object", vis[..., ::-1])
                key = cv2.waitKey(1) & 0xFF
                if key in (10, 13, 27, ord("q"), ord("Q")):
                    break
    finally:
        if pipeline_started:
            pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
