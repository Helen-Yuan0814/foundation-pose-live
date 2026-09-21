import argparse
import os
import signal
import time
from dataclasses import replace

import cv2
import nvdiffrast.torch as dr
import numpy as np
import pyrealsense2 as rs
import trimesh
import torch

from estimater import FoundationPose, PoseRefinePredictor, ScorePredictor
from mask import create_mask_from_image, select_camera_serial, MaskSelectionCancelled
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
from tracking_quality import (depth_support, validated_track,
                              InsufficientRegistrationDepth, registration_depth_count)
from table_rgb import RGBServer, RGBStream, CameraFramePump, apply_color_controls, read_color_controls
from tracking_recovery import LossPromptState, RecoverySignals
from reselection_controls import ReselectionControls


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
    parser.add_argument("--recovery_state_file", help="Session-local tracker status for the other worker")
    parser.add_argument("--peer_recovery_state_file", help="Other worker's session-local tracker status")
    parser.add_argument("--recovery_lock_file", help="Shared session lock/cooldown for recovery dialogs")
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
            rotation_symmetry=spec.rotation_symmetry,
        ),
        "recovery_count": 0,
        "loss_prompt": LossPromptState(),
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
            if spec.depth_laser_power is not None:
                sensor = profile.get_device().first_depth_sensor()
                option = rs.option.laser_power
                if not sensor.supports(option):
                    raise ValueError(f"{spec.name} does not support depth_laser_power")
                limits = sensor.get_option_range(option)
                if not limits.min <= spec.depth_laser_power <= limits.max:
                    raise ValueError(
                        f"{spec.name} depth_laser_power must be between "
                        f"{limits.min} and {limits.max}"
                    )
                sensor.set_option(option, spec.depth_laser_power)
                print(f"{spec.name} depth laser power: {sensor.get_option(option)}", flush=True)
            frames = pipeline.wait_for_frames(5000)
            if not frames.get_depth_frame() or not frames.get_color_frame():
                raise RuntimeError("initial synchronized RGB-D frame is incomplete")
            break
        except (RuntimeError, ValueError) as error:
            if started:
                try:
                    pipeline.stop()
                except RuntimeError:
                    pass
            if isinstance(error, ValueError) or not started or attempt == 1:
                raise
            print(
                f"{spec.name} opened but sent no usable frame; resetting "
                f"RealSense {serial} and retrying once ({error})",
                flush=True,
            )
            hardware_reset_camera(serial)
    try:
        color_sensor = apply_color_controls(profile, spec.color_controls)
        for _ in range(12):
            pipeline.wait_for_frames(5000)
        color_mode = "fixed" if spec.color_controls else "automatic"
        print(f"{spec.name} {color_mode} RGB controls: {read_color_controls(color_sensor)}", flush=True)
    except Exception:
        pipeline.stop()
        raise
    print(
        f"Started {spec.name} at {spec.width}x{spec.height}@{spec.fps} FPS",
        flush=True,
    )
    return {
        "spec": replace(spec, serial=serial),
        "color_sensor": color_sensor,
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
        mesh = load_mesh(spec.mesh_path)
        tracker = prepare_tracker(
            spec,
            mesh,
            scorer,
            refiner,
            glctx,
            source_config["validation"],
        )
        initial_pose, initial_frame = register_selected_object(
            camera, tracker, initial_frame, mask_path, refine_iterations
        )
        tracker["pose"] = initial_pose
        tracker["status"] = "TRACKING"
        camera["trackers"].append(tracker)
    return initial_frame


def register_selected_object(camera, tracker, initial_frame, mask_path, refine_iterations):
    """Reselect on a fresh RGB-D pair when initialization lacks valid depth."""
    label = f'{camera["spec"].name}/{tracker["spec"].object_id}'

    def refresh_image():
        nonlocal initial_frame
        initial_frame = capture_aligned_frame(
            camera["pipeline"], camera["align"], camera["depth_scale"]
        )
        return initial_frame["color"]

    while True:
        mask = create_mask_from_image(
            initial_frame["color"], object_id=label, output_path=mask_path,
            refresh_image=refresh_image,
        ).astype(bool).astype(np.uint8)
        count = registration_depth_count(initial_frame["depth"], mask)
        reason = f"Only {count} usable raw depth pixels inside the selected mask (need at least 4)"
        if count >= 4:
            try:
                pose = tracker["estimator"].register(
                    K=camera["cam_K"], rgb=initial_frame["color"],
                    depth=initial_frame["depth"], ob_mask=mask,
                    iteration=refine_iterations,
                )
                valid, reason = tracker["validator"].validate(pose)
                if valid:
                    return pose, initial_frame
            except InsufficientRegistrationDepth as error:
                reason = str(error)
        depth = initial_frame["depth"]
        depth_fraction = float(np.mean(np.isfinite(depth) & (depth >= 0.1)))
        print(
            f"Cannot initialize {label}: {reason}. "
            f"Whole-frame depth coverage: {depth_fraction:.1%}. "
            "Retrying mask selection on a fresh frame. Select the marker body, "
            "keep it still, and ensure it has visible depth; change its angle "
            "or move it closer if needed. If depth is missing across the whole "
            "image, reset/reconnect the camera. Esc cancels.", flush=True,
        )
        initial_frame = capture_aligned_frame(
            camera["pipeline"], camera["align"], camera["depth_scale"]
        )


def check_tracker_depth(camera, tracker, frame):
    """Render the centered mesh in its internal pose and check RGB-D support."""
    estimator = tracker["estimator"]
    height, width = frame["depth"].shape
    # Thin objects can lose most measured support when nearest-neighbor depth
    # sampling shrinks their silhouette to a few pixels. Preserve detail using
    # their configured resolution without changing visibility thresholds.
    small_width = min(tracker["spec"].depth_check_max_width, width)
    small_height = int(round(height * small_width / width))
    K = camera["cam_K"].copy()
    K[0, :] *= small_width / width
    K[1, :] *= small_height / height
    _, rendered, _ = nvdiffrast_render(
        K=K, H=small_height, W=small_width,
        ob_in_cams=estimator.pose_last.reshape(1, 4, 4),
        glctx=estimator.glctx, mesh_tensors=estimator.mesh_tensors, extra={},
    )
    observed = frame["depth"] if small_width == width else cv2.resize(
        frame["depth"], (small_width, small_height), interpolation=cv2.INTER_NEAREST)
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
    if camera.get("recovery_signals"):
        camera["recovery_signals"].publish([camera])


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
    if camera.get("recovery_signals"):
        camera["recovery_signals"].publish([camera])


def reselect_trackers(camera, cameras, mask_dir, refine_iterations, publisher, trackers=None):
    """Pause only this process; registration frames never become live output."""
    selected = list(camera["trackers"] if trackers is None else trackers)
    for paused in cameras:
        for tracker in paused["trackers"]:
            tracker.setdefault("loss_prompt", LossPromptState()).prompted(time.monotonic())
        publish_camera_lost(publisher, paused, "manual_mask_recovery")
    for tracker in selected:
        estimator, validator = tracker["estimator"], tracker["validator"]
        previous_seed = estimator.pose_last.clone()
        previous_accepted = validator.last_accepted_pose
        previous_accepted = None if previous_accepted is None else previous_accepted.copy()
        completed = False
        try:
            frame = capture_aligned_frame(camera["pipeline"], camera["align"], camera["depth_scale"])
            # A deliberate new mask may be far from the pre-occlusion pose.
            # Fresh registration establishes a new seed; normal tracking gates
            # and three-frame confirmation apply to its subsequent frames.
            validator.last_accepted_pose = None
            mask_path = os.path.join(mask_dir, camera["spec"].name,
                                     f'{tracker["spec"].object_id}.png')
            register_selected_object(camera, tracker, frame, mask_path, refine_iterations)
            completed = True
        except MaskSelectionCancelled:
            print(f'{camera["spec"].name}: reselection dismissed; local recovery continues. '
                  'Use the numbered camera key to reopen.', flush=True)
            break
        except RuntimeError as error:
            print(f'{camera["spec"].name}: reselection failed: {error}. '
                  'Use the numbered camera key to retry.', flush=True)
            break
        finally:
            if not completed:
                estimator.pose_last = previous_seed
                validator.last_accepted_pose = previous_accepted
    for paused in cameras:
        publish_camera_lost(publisher, paused, "awaiting_fresh_tracking")
        for tracker in paused["trackers"]:
            tracker["loss_prompt"].prompted(time.monotonic())


def maybe_reselect_lost(camera, cameras, source_config, mask_dir, refine_iterations, publisher):
    settings = source_config["recovery"]
    if not settings["auto_reselect_on_loss"]:
        return False
    now = time.monotonic()
    signals = camera.get("recovery_signals") or RecoverySignals()
    lost = []
    for tracker in camera["trackers"]:
        state = tracker.setdefault("loss_prompt", LossPromptState())
        state.observe(tracker["status"], now, settings.get("rearm_seconds", 5.))
        if state.due(now, settings.get("lost_seconds", 2.), settings.get("cooldown_seconds", 30.)):
            lost.append(tracker)
    if not lost:
        return False
    with signals.prompt_slot(settings.get("cooldown_seconds", 30.)) as available:
        if not available:
            return False
        print(f'{camera["spec"].name}: sustained tracking loss; opening mask reselection. '
              'Keep the object still; F refreshes the image, Esc dismisses.', flush=True)
        reselect_trackers(camera, cameras, mask_dir, refine_iterations, publisher, trackers=lost)
        return True


def maybe_reselect_requested(cameras, mask_dir, refine_iterations, publisher):
    """Honor manual requests even for TRACKING objects and during cooldown."""
    for camera in cameras:
        controls = camera.get('reselection_controls')
        if controls is None or not controls.pending:
            continue
        signals = camera.get('recovery_signals') or RecoverySignals()
        # Skip the automatic cooldown, but never overlap another worker's dialog.
        with signals.prompt_slot(0.) as available:
            if not available:
                continue  # Keep the request queued while tracking continues.
            requested = controls.take()
            selected = [tracker for tracker in camera['trackers']
                        if tracker['spec'].object_id in requested]
            print(f'{camera["spec"].name}: manual reselection of {", ".join(requested)}. '
                  'Keep the pens still; F refreshes, Esc dismisses.', flush=True)
            reselect_trackers(camera, cameras, mask_dir, refine_iterations,
                              publisher, trackers=selected)
            return True
    return False


def main():
    # Background workers inherit SIGINT ignored from the launching shell.
    # Restore graceful cleanup so the parallel launcher can release cameras.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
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
    recovery_paths = (args.recovery_state_file, args.peer_recovery_state_file, args.recovery_lock_file)
    if any(recovery_paths) and not all(recovery_paths):
        raise ValueError("Provide all three recovery state/peer/lock paths together")
    recovery_signals = RecoverySignals(*recovery_paths)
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
                    color_controls=first.color_controls,
                    depth_laser_power=first.depth_laser_power,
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
    rgb_server = None
    try:
        # The inference networks and CUDA rasterizer are shared across all
        # camera/object trackers to avoid duplicating their GPU memory. Load
        # them before opening either camera: leaving the USB 2.1 stream
        # unconsumed during network startup can make the device stop sending.
        scorer = ScorePredictor()
        refiner = PoseRefinePredictor()
        glctx = dr.RasterizeCudaContext()

        initial_frames = {}
        rgb_config = source_config["rgb_stream"]
        rgb_camera = None
        # Start the continuously drained RGB camera before any mask dialogs,
        # so image consumers do not depend on interactive tracking setup.
        if rgb_config.get("enabled", False):
            rgb_spec = next((s for s in camera_specs if s.name == rgb_config.get("camera", "table")), None)
            if rgb_spec is not None:
                rgb_camera = start_camera(rgb_spec)
                cameras.append(rgb_camera)  # Also clean it up if initialization fails.
                intrinsics = rgb_camera["pipeline"].get_active_profile().get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
                stream = RGBStream({"camera_serial": rgb_camera["spec"].serial,
                    "frame_id": rgb_spec.frame, "k": rgb_camera["cam_K"].reshape(-1).tolist(),
                    "distortion_model": str(intrinsics.model), "d": list(intrinsics.coeffs),
                    "color_controls": read_color_controls(rgb_camera["color_sensor"]) if rgb_camera["color_sensor"] else {}})
                rgb_server = RGBServer(stream, rgb_config.get("host", "127.0.0.1"), rgb_config.get("port", 8765))
                rgb_camera["pipeline"] = CameraFramePump(rgb_camera["pipeline"], stream)
        for spec in camera_specs:
            if rgb_camera is not None and spec.name == rgb_camera["spec"].name:
                camera = rgb_camera
            else:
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

        cameras.sort(key=lambda c: [s.name for s in camera_specs].index(c["spec"].name))
        for camera in cameras:
            camera["recovery_signals"] = recovery_signals
            camera['reselection_controls'] = ReselectionControls(
                [tracker['spec'].object_id for tracker in camera['trackers']],
                keyboard=len(cameras) == 1,
            )
            camera['preview_color'] = initial_frames[camera['spec'].name]['color']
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
            print('Manual reselection: click the buttons below each camera view. '
                  'In a single-camera worker: A=first pen, S=second pen, R=all. '
                  'Works even when tracking reports TRACKING.', flush=True)
            if source_config["recovery"]["auto_reselect_on_loss"]:
                print(f"Automatic mask reselection after {source_config['recovery']['lost_seconds']:g}s "
                      "of loss in that camera is enabled, even when the other camera tracks. "
                      "F refreshes the selection image; Esc dismisses without stopping tracking.", flush=True)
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
                if maybe_reselect_requested(cameras, mask_dir, args.est_refine_iter, publisher):
                    continue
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
                    else:
                        camera['preview_color'] = frame['color']
                        track_camera(camera, frame, args.track_refine_iter, publisher=publisher)
                    if camera is preferred_camera:
                        # A failure immediately promotes secondary cameras in
                        # this same cycle; recovery restores preferred-camera
                        # priority on the following cycle.
                        preferred_healthy = camera_is_healthy(camera)
                    vis = draw_trackers(
                        camera['preview_color'], camera["cam_K"], camera["trackers"]
                    )
                    controls = camera['reselection_controls']
                    window = f'FoundationPose {camera["spec"].name}'
                    cv2.imshow(window, controls.draw(vis)[..., ::-1])
                    cv2.setMouseCallback(window, controls.on_mouse)
                    key = cv2.waitKey(1) & 0xFF
                    if ord("1") <= key < ord("1") + len(cameras):
                        selected = cameras[key - ord("1")]
                        selected['reselection_controls'].request()
                    controls.handle_key(key)
                    if key in (10, 13, 27, ord("q"), ord("Q")):
                        stop_requested = True
                        break
                    if maybe_reselect_requested(cameras, mask_dir, args.est_refine_iter, publisher):
                        break
                    if maybe_reselect_lost(camera, cameras, source_config, mask_dir,
                                           args.est_refine_iter, publisher):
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
        if rgb_server:
            rgb_server.close()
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
