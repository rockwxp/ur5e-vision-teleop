"""RealSense RGB-D capture.

    python -m vision_teleop.camera                       # list cameras
    python -m vision_teleop.camera --capture 60 --preview
"""

import argparse
import time
from collections.abc import Callable

import cv2
import numpy as np
import pyrealsense2 as rs

WIDTH, HEIGHT, FPS = 640, 480, 60


def list_devices() -> list[dict[str, str]]:
    """Return name, serial number, firmware and USB type of each camera."""
    fields = {
        "name": rs.camera_info.name,
        "serial_number": rs.camera_info.serial_number,
        "firmware": rs.camera_info.firmware_version,
        "usb": rs.camera_info.usb_type_descriptor,
    }
    return [
        {key: device.get_info(field) if device.supports(field) else "unavailable"
         for key, field in fields.items()}
        for device in rs.context().query_devices()
    ]


def pixel_to_point(depth_m, intrinsics, x, y, depth_window_radius=0) -> list[float] | None:
    """Return the camera XYZ in meters of pixel (x, y), or None without valid depth.

    With a radius, use the median of the valid depths in a square window around the pixel.
    At least half of the window must be valid.
    """
    if depth_window_radius < 0:
        raise ValueError("Depth window radius must not be negative.")
    height, width = depth_m.shape
    if not (0 <= x < width and 0 <= y < height):
        raise ValueError("Pixel coordinates are outside the depth image.")
    r = depth_window_radius
    window = depth_m[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1].astype(float)
    valid = window[np.isfinite(window) & (window > 0)]
    if len(valid) < (window.size + 1) // 2:
        return None
    return rs.rs2_deproject_pixel_to_point(intrinsics, [x, y], float(np.median(valid)))


def read_frame(pipeline, align, depth_scale) -> dict[str, object]:
    """Read one frame set. Depth is aligned to the color image and converted to meters."""
    frames = pipeline.wait_for_frames(timeout_ms=5000)
    received_at_ns = time.monotonic_ns()  # Receipt time, not exposure time.
    aligned = align.process(frames)
    color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
    if not color or not depth:
        raise RuntimeError("A color or depth frame is missing.")
    rgb = np.asanyarray(color.get_data()).copy()
    aligned_depth = np.asanyarray(depth.get_data()).copy()
    return {
        "rgb": rgb,
        "aligned_depth": aligned_depth,
        "depth_m": aligned_depth.astype(np.float32) * depth_scale,
        "intrinsics": depth.profile.as_video_stream_profile().get_intrinsics(),
        "received_at_ns": received_at_ns,
    }


def capture_frames(
    frame_count: int | None = None,
    preview: bool = False,
    frame_processor: Callable[[dict[str, object]], np.ndarray] | None = None,
) -> dict[str, object]:
    """Read frames until frame_count, or until q in the preview window.

    frame_processor receives each frame and returns the RGB image to show.
    """
    if frame_count is not None and frame_count <= 0:
        raise ValueError("Frame count must be positive.")
    config = rs.config()
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.rgb8, FPS)
    config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)
    pipeline = rs.pipeline()
    align = rs.align(rs.stream.color)
    frames_received = 0
    profile = pipeline.start(config)
    try:
        depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        if not np.isfinite(depth_scale) or depth_scale <= 0:
            raise RuntimeError("Depth scale must be finite and positive.")
        while frame_count is None or frames_received < frame_count:
            frame = read_frame(pipeline, align, depth_scale)
            frames_received += 1
            image = frame_processor(frame) if frame_processor else frame["rgb"]
            if preview:
                cv2.imshow("RealSense RGB", cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    finally:
        pipeline.stop()
        if preview:
            cv2.destroyAllWindows()
    return {"frames_received": frames_received, "camera_stopped": True}


def main() -> int:
    parser = argparse.ArgumentParser(description="List RealSense cameras or check capture.")
    parser.add_argument("--capture", type=int, metavar="COUNT", help="Read COUNT frames.")
    parser.add_argument("--preview", action="store_true", help="Show frames. Press q to stop.")
    args = parser.parse_args()
    try:
        if args.capture is not None or args.preview:
            report = capture_frames(args.capture, preview=args.preview)
            print("frames_received:", report["frames_received"])
            return 0
        devices = list_devices()
    except (RuntimeError, ValueError, cv2.error) as error:
        print(f"Camera operation failed: {error}")
        return 1
    if not devices:
        print("No RealSense device found.")
        return 1
    for device in devices:
        print(", ".join(f"{key}: {value}" for key, value in device.items()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
