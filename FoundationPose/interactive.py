import argparse
import os
import time

import cv2
import nvdiffrast.torch as dr
import numpy as np
import pyrealsense2 as rs
import trimesh
import torch

from estimater import FoundationPose, PoseRefinePredictor, ScorePredictor
from mask import create_mask_from_image, select_camera_serial
from pose_source import (
    CameraSpec,
    JsonlPosePublisher,
    PosePublisherGroup,
    PoseValidator,
    UdpPosePublisher,
    load_pose_source_config,
    pose_record,
    should_track_camera,
)
from Utils import draw_posed_3d_box, draw_xyz_axis, nvdiffrast_render, set_logging_format, set_seed
from tracking_quality import depth_support, validated_track


def parse_args():
    code_dir = os.path.dirname(os.path.realpath(__file__))
    parser = argparse.ArgumentParser(
        description="Track configured objects and publish camera-frame poses as JSONL"
    )
    parser.add_argument(
        "--config",
        default=os.path.join(code_dir, "config", "ycb_mug_meat_can.yml"),
        help="Object registry YAML file",
    )
    parser.add_argument("--est_refine_iter", type=int, default=4)
    parser.add_argument("--track_refine_iter", type=int, default=2)
    parser.add_argument("--ready_file", help="Create this launcher marker after fresh tracking is ready")
    parser.add_argument(
        "--preferred_camera",
        help="Track this camera every cycle and use adaptive secondary scheduling",
    )
    parser.add_argument(
        "--secondary_track_stride",
        type=int,
        default=1,
        help=(
            "While the preferred camera is healthy, track other cameras once "
            "per N cycles; they return to every cycle if the preferred view is lost"
        ),
    )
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


def capture_aligned_frame(pipeline, align, depth_scale, timeout_ms=5000):
    frames = pipeline.wait_for_frames(timeout_ms)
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
        "validator": PoseValidator(
            **validation_config,
            rotation_symmetry="axial_z" if spec.category == "bowl" else "none",
        ),
        "recovery_count": 0,
    }


def publish_tracker_pose(publisher, tracker, frame, camera):
    publisher.publish(
        pose_record(
            timestamp_ns=frame["timestamp_ns"],
            camera_timestamp_ms=frame["camera_timestamp_ms"],
            frame_number=frame["frame_number"],
            camera_frame=camera["spec"].frame,
            camera_name=camera["spec"].name,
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
            f'{tracker["spec"].object_id}: {tracker["status"]} '
            f'{tracker["validation_reason"] or ""}',
            (10, 25 + 22 * index),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            palette[index % len(palette)],
            1,
            cv2.LINE_AA,
        )
    return vis


def hardware_reset_camera(serial, timeout_sec=10.0):
    """Reset one RealSense and wait for its serial to re-enumerate."""
    context = rs.context()
    device = next(
        (
            candidate
            for candidate in context.query_devices()
            if candidate.get_info(rs.camera_info.serial_number) == serial
        ),
        None,
    )
    if device is None:
        raise RuntimeError(f"RealSense camera {serial} is no longer connected")
    device.hardware_reset()
    del device, context

    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        time.sleep(0.5)
        context = rs.context()
        if any(
            candidate.get_info(rs.camera_info.serial_number) == serial
            for candidate in context.query_devices()
        ):
            time.sleep(1.0)
            return
    raise RuntimeError(f"RealSense camera {serial} did not re-enumerate after reset")


def start_camera(spec):
    serial = select_camera_serial(spec.serial or None)
    for attempt in range(2):
        pipeline = rs.pipeline()
        rs_config = rs.config()
        rs_config.enable_device(serial)
        rs_config.enable_stream(
            rs.stream.depth, spec.width, spec.height, rs.format.z16, spec.fps
        )
        rs_config.enable_stream(
            rs.stream.color, spec.width, spec.height, rs.format.rgb8, spec.fps
        )
        started = False
        try:
            profile = pipeline.start(rs_config)
            started = True
            frames = pipeline.wait_for_frames(5000)
            if not frames.get_depth_frame() or not frames.get_color_frame():
                raise RuntimeError("initial synchronized RGB-D frame is incomplete")
            break
        except RuntimeError as error:
            if started:
                try:
                    pipeline.stop()
                except RuntimeError:
                    pass
            if not started or attempt == 1:
                raise
            print(
                f"{spec.name} opened but sent no usable frame; resetting "
                f"RealSense {serial} and retrying once ({error})",
                flush=True,
            )
            hardware_reset_camera(serial)
    print(
        f"Started {spec.name} at {spec.width}x{spec.height}@{spec.fps} FPS",
        flush=True,
    )
    return {
        "spec": CameraSpec(
            name=spec.name,
            serial=serial,
            frame=spec.frame,
            width=spec.width,
            height=spec.height,
            fps=spec.fps,
        ),
        "pipeline": pipeline,
        "align": rs.align(rs.stream.color),
        "depth_scale": profile.get_device().first_depth_sensor().get_depth_scale(),
        "cam_K": camera_matrix_from_profile(profile),
        "trackers": [],
    }


def initialize_camera_trackers(
    camera, source_config, mask_dir, scorer, refiner, glctx, refine_iterations
):
    warmup_frames = max(6, min(30, camera["spec"].fps * 2))
    try:
        for _ in range(warmup_frames):
            camera["pipeline"].wait_for_frames()
    except RuntimeError as error:
        spec = camera["spec"]
        raise RuntimeError(
            f"{spec.name} camera {spec.serial} stopped delivering frames at "
            f"{spec.width}x{spec.height}@{spec.fps}. This usually means an "
            "unreliable USB link; verify that the camera reports USB 3.x."
        ) from error
    initial_frame = capture_aligned_frame(
        camera["pipeline"], camera["align"], camera["depth_scale"]
    )
    print(
        f'{camera["spec"].name} ({camera["spec"].serial}) color intrinsics:\n'
        f'{camera["cam_K"]}'
    )
    camera_mask_dir = os.path.join(mask_dir, camera["spec"].name)
    for spec in source_config["objects"]:
        mask_path = os.path.join(camera_mask_dir, f"{spec.object_id}.png")
        mask = create_mask_from_image(
            initial_frame["color"],
            object_id=f'{camera["spec"].name}/{spec.object_id}',
            output_path=mask_path,
        ).astype(bool).astype(np.uint8)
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
            K=camera["cam_K"],
            rgb=initial_frame["color"],
            depth=initial_frame["depth"],
            ob_mask=mask,
            iteration=refine_iterations,
        )
        valid, reason = tracker["validator"].validate(initial_pose)
        if not valid:
            raise RuntimeError(
                f'Initial pose for {camera["spec"].name}/{spec.object_id} '
                f"failed validation: {reason}"
            )
        tracker["pose"] = initial_pose
        tracker["status"] = "TRACKING"
        camera["trackers"].append(tracker)
    return initial_frame


def check_tracker_depth(camera, tracker, frame):
    """Render the centered mesh in its internal pose and check RGB-D support."""
    estimator = tracker["estimator"]
    height, width = frame["depth"].shape
    small_width = min(320, width)
    small_height = int(round(height * small_width / width))
    K = camera["cam_K"].copy()
    K[0, :] *= small_width / width
    K[1, :] *= small_height / height
    _, rendered, _ = nvdiffrast_render(
        K=K, H=small_height, W=small_width,
        ob_in_cams=estimator.pose_last.reshape(1, 4, 4),
        glctx=estimator.glctx, mesh_tensors=estimator.mesh_tensors, extra={},
    )
    observed = cv2.resize(frame["depth"], (small_width, small_height),
                          interpolation=cv2.INTER_NEAREST)
    return depth_support(rendered[0].detach().cpu().numpy(), observed)


def track_camera(camera, frame, refine_iterations, publisher=None):
    for tracker in camera["trackers"]:
        previous_status = tracker["status"]
        candidate, reason = validated_track(
            tracker["estimator"], tracker["validator"],
            dict(rgb=frame["color"], depth=frame["depth"], K=camera["cam_K"]),
            lambda: check_tracker_depth(camera, tracker, frame), refine_iterations,
        )
        if candidate is None:
            tracker["pose"] = None
            tracker["status"] = "LOST"
            tracker["recovery_count"] = 0
            tracker["validation_reason"] = reason
        else:
            tracker["recovery_count"] += 1
            ready = previous_status == "TRACKING" or tracker["recovery_count"] >= 3
            tracker["status"] = "TRACKING" if ready else "RECOVERING"
            tracker["pose"] = candidate if ready else None
            tracker["validation_reason"] = None if ready else "confirming_recovery"
        if tracker["status"] != previous_status:
            print(f'{camera["spec"].name}/{tracker["spec"].object_id}: '
                  f'{tracker["status"]} {tracker["validation_reason"] or ""}', flush=True)
        if publisher is not None:
            # Publish this measurement immediately; a second object's inference
            # or recovery must not add latency to the first object's timestamp.
            publish_tracker_pose(publisher, tracker, frame, camera)


def camera_is_healthy(camera):
    return bool(camera["trackers"]) and all(
        tracker["status"] == "TRACKING" for tracker in camera["trackers"]
    )


def publish_camera_lost(publisher, camera, reason):
    """Invalidate one camera without interrupting the other camera streams."""
    frame = {
        "timestamp_ns": time.time_ns(),
        "camera_timestamp_ms": 0.0,
        "frame_number": 0,
    }
    for tracker in camera["trackers"]:
        tracker["pose"] = None
        tracker["status"] = "LOST"
        tracker["recovery_count"] = 0
        tracker["validation_reason"] = reason
        publish_tracker_pose(publisher, tracker, frame, camera)


def main():
    args = parse_args()
    cpu_threads = int(os.environ.get("FOUNDATIONPOSE_CPU_THREADS", "1"))
    if cpu_threads < 1:
        raise ValueError("FOUNDATIONPOSE_CPU_THREADS must be positive")
    torch.set_num_threads(cpu_threads)
    torch.set_num_interop_threads(1)
    cv2.setNumThreads(cpu_threads)
    print(f"CPU thread pools: {cpu_threads}; fresh poses published per object", flush=True)
    if args.secondary_track_stride < 1:
        raise ValueError("--secondary_track_stride must be at least 1")
    code_dir = os.path.dirname(os.path.realpath(__file__))
    source_config = load_pose_source_config(args.config)
    camera_specs = source_config["cameras"]
    if args.camera_serial:
        configured_match = next(
            (spec for spec in camera_specs if spec.serial == args.camera_serial), None
        )
        if configured_match is not None:
            camera_specs = [configured_match]
        elif len(camera_specs) == 1:
            first = camera_specs[0]
            camera_specs = [
                CameraSpec(
                    name=first.name,
                    serial=args.camera_serial,
                    frame=first.frame,
                    width=first.width,
                    height=first.height,
                    fps=first.fps,
                )
            ]
        else:
            configured_serials = ", ".join(spec.serial for spec in camera_specs)
            raise ValueError(
                f"Camera override {args.camera_serial} has no calibrated frame in "
                f"this multi-camera config; choose one of: {configured_serials}"
            )
    camera_names = {spec.name for spec in camera_specs}
    if args.preferred_camera and args.preferred_camera not in camera_names:
        raise ValueError(
            f"Preferred camera '{args.preferred_camera}' is not active; "
            f"choose one of: {', '.join(sorted(camera_names))}"
        )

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
    cameras = []
    try:
        # The inference networks and CUDA rasterizer are shared across all
        # camera/object trackers to avoid duplicating their GPU memory. Load
        # them before opening either camera: leaving the USB 2.1 stream
        # unconsumed during network startup can make the device stop sending.
        scorer = ScorePredictor()
        refiner = PoseRefinePredictor()
        glctx = dr.RasterizeCudaContext()

        initial_frames = {}
        # Open and initialize each camera immediately. This avoids leaving the
        # second pipeline idle while the first camera's masks are selected.
        for spec in camera_specs:
            camera = start_camera(spec)
            cameras.append(camera)
            initial_frames[camera["spec"].name] = initialize_camera_trackers(
                camera,
                source_config,
                mask_dir,
                scorer,
                refiner,
                glctx,
                args.est_refine_iter,
            )

        jsonl_publisher = JsonlPosePublisher(pose_output, args.pose_stdout)
        udp_publisher = UdpPosePublisher(udp_host, udp_port) if udp_enabled else None
        with PosePublisherGroup([jsonl_publisher, udp_publisher]) as publisher:
            print(f"Writing raw T_camera_object poses to {jsonl_publisher.output_path}")
            if udp_publisher is not None:
                print(f"Sending live poses by UDP to {udp_host}:{udp_port}")
            recovery_keys = ", ".join(f'{i + 1}={camera["spec"].name}'
                                      for i, camera in enumerate(cameras))
            print(f"Reselect masks: {recovery_keys}. "
                  "Keep objects stationary during mask selection.", flush=True)
            for camera in cameras:
                # Mask selection can take minutes. Never publish those old
                # registration frames as if they were current observations.
                publish_camera_lost(publisher, camera, "awaiting_fresh_tracking")

            stop_requested = False
            tracking_cycle = 0
            preferred_camera = next(
                (
                    camera
                    for camera in cameras
                    if camera["spec"].name == args.preferred_camera
                ),
                None,
            )
            while not stop_requested:
                preferred_healthy = (
                    camera_is_healthy(preferred_camera)
                    if preferred_camera is not None
                    else False
                )
                stride_cycle = tracking_cycle % args.secondary_track_stride == 0
                for camera in cameras:
                    if preferred_camera is not None:
                        is_preferred = camera is preferred_camera
                        if not should_track_camera(
                            is_preferred, preferred_healthy, stride_cycle
                        ):
                            continue
                    # Capture just before this camera's inference, not before
                    # another camera's potentially slow recovery/refinement.
                    try:
                        frame = capture_aligned_frame(
                            camera["pipeline"], camera["align"],
                            camera["depth_scale"], timeout_ms=250,
                        )
                    except RuntimeError as error:
                        print(f'{camera["spec"].name} frame unavailable: {error}', flush=True)
                        publish_camera_lost(publisher, camera, "camera_frame_unavailable")
                        if camera is preferred_camera:
                            preferred_healthy = False
                        continue
                    track_camera(camera, frame, args.track_refine_iter, publisher=publisher)
                    if camera is preferred_camera:
                        # A failure immediately promotes secondary cameras in
                        # this same cycle; recovery restores preferred-camera
                        # priority on the following cycle.
                        preferred_healthy = camera_is_healthy(camera)
                    vis = draw_trackers(
                        frame["color"], camera["cam_K"], camera["trackers"]
                    )
                    cv2.imshow(
                        f'FoundationPose {camera["spec"].name}', vis[..., ::-1]
                    )
                    key = cv2.waitKey(1) & 0xFF
                    if ord("1") <= key < ord("1") + len(cameras):
                        selected = cameras[key - ord("1")]
                        # Mask selection blocks this process, so invalidate all
                        # its sources immediately rather than rely on timeout.
                        for paused in cameras:
                            publish_camera_lost(publisher, paused, "manual_mask_recovery")
                        selected["trackers"].clear()
                        initialize_camera_trackers(
                            selected, source_config, mask_dir, scorer, refiner,
                            glctx, args.est_refine_iter,
                        )
                        publish_camera_lost(publisher, selected, "awaiting_fresh_tracking")
                        break
                    if key in (10, 13, 27, ord("q"), ord("Q")):
                        stop_requested = True
                        break
                tracking_cycle += 1
                if args.ready_file and all(camera_is_healthy(c) for c in cameras):
                    # The launcher supplies a unique path for this run. Unlike
                    # JSONL file size, this cannot match a previous session.
                    with open(args.ready_file, "x", encoding="utf-8") as stream:
                        stream.write("fresh_tracking_ready\n")
                    args.ready_file = None
    except KeyboardInterrupt:
        print("Stopping FoundationPose...", flush=True)
    finally:
        for camera in reversed(cameras):
            try:
                camera["pipeline"].stop()
            except (RuntimeError, KeyboardInterrupt):
                pass
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        raise SystemExit(f"ERROR: {error}") from None
