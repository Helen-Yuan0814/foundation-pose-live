import cv2
import numpy as np
import pyrealsense2 as rs
import time
import os


class MaskSelectionCancelled(RuntimeError):
    """The user dismissed a mask dialog without choosing a new object mask."""

def select_camera_serial(requested_serial=None):
    devices = list(rs.context().query_devices())
    if not devices:
        raise RuntimeError("No RealSense camera detected")

    available = {
        device.get_info(rs.camera_info.serial_number): device
        for device in devices
    }
    if requested_serial:
        if requested_serial not in available:
            raise RuntimeError(
                f"RealSense camera {requested_serial} not found; "
                f"available serials: {', '.join(available)}"
            )
        selected = available[requested_serial]
    else:
        def usb_speed(device):
            if not device.supports(rs.camera_info.usb_type_descriptor):
                return (0,)
            descriptor = device.get_info(rs.camera_info.usb_type_descriptor)
            try:
                return tuple(int(part) for part in descriptor.split('.'))
            except ValueError:
                return (0,)

        selected = max(devices, key=usb_speed)

    serial = selected.get_info(rs.camera_info.serial_number)
    usb_type = (
        selected.get_info(rs.camera_info.usb_type_descriptor)
        if selected.supports(rs.camera_info.usb_type_descriptor)
        else "unknown"
    )
    print(f"Using RealSense camera {serial} (USB {usb_type})")
    return serial


def create_mask_from_image(image_rgb, object_id="object", output_path=None, refresh_image=None):
    """Interactively select an object mask on an already captured RGB frame."""
    points = []
    window_name = f"Mask: {object_id}"
    image_display = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)
    original_display = image_display.copy()

    def select_points(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            points.append((x, y))
            cv2.circle(image_display, (x, y), 3, (0, 255, 0), -1)
            if len(points) > 1:
                cv2.line(image_display, points[-2], points[-1], (0, 255, 0), 1)
            cv2.imshow(window_name, image_display)

    def generate_mask(image, points):
        mask = np.zeros(image.shape[:2], dtype=np.uint8)
        points_array = np.array(points, dtype=np.int32)
        cv2.fillPoly(mask, [points_array], 255)
        return mask

    def reset_display():
        nonlocal image_display, original_display
        image_display = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)
        refresh_help = ", F fresh image" if refresh_image is not None else ""
        cv2.putText(image_display,
                    f"{object_id}: click polygon, R reset{refresh_help}, Enter finish, Esc cancel",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        original_display = image_display.copy()

    reset_display()
    cv2.namedWindow(window_name)
    cv2.setMouseCallback(window_name, select_points)

    print(
        f"Select mask for {object_id}: left click at least three polygon points, "
        "then press Enter. Press R to reset or Esc to cancel."
        + (" Press F for a fresh image after returning the object to view." if refresh_image else ""),
        flush=True,
    )

    try:
        while True:
            cv2.imshow(window_name, image_display)
            key = cv2.waitKey(20) & 0xFF
            try:
                visible = cv2.getWindowProperty(window_name, cv2.WND_PROP_VISIBLE)
            except cv2.error:
                visible = -1
            if key == 27 or visible < 1:
                raise MaskSelectionCancelled(f"Mask selection cancelled for {object_id}")
            if key in (ord("f"), ord("F")) and refresh_image is not None:
                try:
                    image_rgb = refresh_image()
                except RuntimeError as error:
                    print(f"Could not refresh {object_id}: {error}. Press F to retry.", flush=True)
                    continue
                points.clear()
                reset_display()
            elif key in (ord("r"), ord("R")):
                points.clear()
                image_display[:] = original_display
            elif key in (10, 13):
                if len(points) >= 3:
                    break
                print(f"{object_id}: select at least three points before pressing Enter")
    finally:
        try:
            cv2.destroyWindow(window_name)
        except cv2.error:
            pass  # Closing with the window manager may already destroy it.

    mask = generate_mask(image_rgb, points)
    if output_path:
        output_path = os.path.abspath(os.path.expanduser(output_path))
        os.makedirs(os.path.dirname(output_path), exist_ok=True)
        if not cv2.imwrite(output_path, mask):
            raise RuntimeError(f"Failed to save mask to {output_path}")
    return mask


def create_mask(camera_serial=None):
    """Backward-compatible single-camera mask capture helper."""
    mask_path = './mask.png'

    # Configure depth and color streams
    pipeline = rs.pipeline()
    config = rs.config()
    camera_serial = camera_serial or select_camera_serial()
    config.enable_device(camera_serial)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

    # Start streaming
    pipeline.start(config)

    try:
        # Wait for 1 second to allow the camera to warm up
        time.sleep(1)
        # Wait for a coherent pair of frames: depth and color    
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()

        if not color_frame:
            raise Exception("Could not capture color frame")

        # Convert image to numpy array
        image = np.asanyarray(color_frame.get_data())
        image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        create_mask_from_image(image_rgb, output_path=mask_path)
        return mask_path

    finally:
        # Stop streaming
        pipeline.stop()

if __name__ == "__main__":
    mask_file_path = create_mask()
    print(f"Mask saved at: {mask_file_path}")
