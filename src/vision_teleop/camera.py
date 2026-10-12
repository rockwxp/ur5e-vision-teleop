"""Access RealSense cameras and report device information."""
import argparse
import time

from collections.abc import Callable
from math import isfinite
from statistics import median

import cv2
import numpy as np
import pyrealsense2 as rs

def list_devices() -> list[dict[str, str]]:
    """Return information for each detected RealSense device."""
    context = rs.context()
    devices = context.query_devices()

    fields = (
        ("name", rs.camera_info.name),
        ("serial_number", rs.camera_info.serial_number),
        ("firmware", rs.camera_info.firmware_version),
        ("usb", rs.camera_info.usb_type_descriptor),
    )

    results = []
    for device in devices:
        info = {}
        for key, field in fields:
            if device.supports(field):
                info[key] = device.get_info(field)
            else:
                info[key] = "unavailable"
        results.append(info)

    return results

def pixel_to_point( depth_m: np.ndarray,intrinsics: rs.intrinsics,x: int, y: int,depth_window_radius: int = 0,) -> list[float] | None:
    """Convert a pixel and its metric depth to a camera point."""
    if depth_window_radius < 0:
        raise ValueError("Depth window radius must not be negative.")
    height, width = depth_m.shape

    if not (0 <= x < width and 0 <= y < height):
        raise ValueError("Pixel coordinates are outside the depth image.")

    if depth_window_radius == 0:
        z = float(depth_m[y, x])
    else:
        left_column = max(0, x - depth_window_radius)
        right_column = min(width, x + depth_window_radius + 1)
        top_row = max(0, y - depth_window_radius)
        bottom_row = min(height, y + depth_window_radius + 1)

        depth_window = depth_m[
            top_row:bottom_row,
            left_column:right_column,
        ]

        valid_depth_values = []

        for depth_row in depth_window:
            for depth_value in depth_row:
                distance_meters = float(depth_value)

                if isfinite(distance_meters) and distance_meters > 0:
                    valid_depth_values.append(distance_meters)

        minimum_valid_count = (depth_window.size + 1) // 2

        if len(valid_depth_values) < minimum_valid_count:
            return None

        z = float(median(valid_depth_values))
    if not np.isfinite(z) or z <= 0:
        return None

    return rs.rs2_deproject_pixel_to_point(intrinsics, [x, y], z)

def read_frame( pipeline: rs.pipeline, align: rs.align, depth_scale: float,) -> dict[str, object]:
    """Read one RGB-D frame set and return independent image arrays."""
    frames = pipeline.wait_for_frames(timeout_ms=5000)
    received_at_ns = time.monotonic_ns()    
    

    if not frames.get_color_frame() or not frames.get_depth_frame():
        raise RuntimeError("A color frame or depth frame is missing.")

    aligned_frames = align.process(frames)
    color = aligned_frames.get_color_frame()
    depth = aligned_frames.get_depth_frame()

    if not color or not depth:
        raise RuntimeError("Alignment returned an incomplete frame set.")

    rgb = np.asanyarray(color.get_data()).copy()
    aligned_depth = np.asanyarray(depth.get_data()).copy()

    if rgb.shape[:2] != aligned_depth.shape:
        raise RuntimeError("Color and aligned depth sizes do not match.")

    intrinsics = depth.profile.as_video_stream_profile().get_intrinsics()
    depth_m = aligned_depth.astype(np.float32) * depth_scale

    return {
        "rgb": rgb,
        "aligned_depth": aligned_depth,
        "depth_m": depth_m,
        "intrinsics": intrinsics,
        "received_at_ns": received_at_ns, 
    }

def capture_frames(frame_count: int | None = None, preview: bool = False,frame_processor: Callable[[dict[str, object]], np.ndarray] | None = None,
) -> dict[str, object]:
    """Read RGB-D frames and align depth to the color image."""

    if frame_count is not None and frame_count <= 0:
        raise ValueError("Frame count must be positive.")

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

    align = rs.align(rs.stream.color)
    started = False

    try:
        profile = pipeline.start(config)
        started = True
        frames_received = 0

        depth_sensor = profile.get_device().first_depth_sensor()
        depth_scale = depth_sensor.get_depth_scale()

        if not np.isfinite(depth_scale) or depth_scale <= 0:
            raise RuntimeError("Depth scale must be finite and positive.")

        while frame_count is None or frames_received < frame_count:
            frame = read_frame(pipeline, align, depth_scale)

            frames_received += 1
            display_rgb = frame["rgb"]
            if frame_processor is not None:
                display_rgb = frame_processor(frame)            

            if preview:
                display_bgr = cv2.cvtColor(display_rgb, cv2.COLOR_RGB2BGR)
                cv2.imshow("RealSense RGB", display_bgr)

                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

        rgb = frame["rgb"]
        aligned_depth = frame["aligned_depth"]
        depth_m = frame["depth_m"]
        intrinsics = frame["intrinsics"]

        center_y = depth_m.shape[0] // 2
        center_x = depth_m.shape[1] // 2
        center_raw = int(aligned_depth[center_y, center_x])
        center_depth_m = (
            float(depth_m[center_y, center_x]) if center_raw > 0 else None
        )

        center_xyz_m = pixel_to_point( depth_m, intrinsics, center_x, center_y)   

        report = {
            "frames_received": frames_received,
            "received_at_ns": frame["received_at_ns"],
            "rgb_shape": rgb.shape,
            "rgb_dtype": str(rgb.dtype),
            "aligned_depth_shape": aligned_depth.shape,
            "aligned_depth_dtype": str(aligned_depth.dtype),
            "nonzero_depth_ratio": float(np.mean(aligned_depth > 0)),
            "depth_scale_m_per_unit": depth_scale,
            "depth_m_dtype": str(depth_m.dtype),
            "center_raw_depth": center_raw,
            "center_depth_m": center_depth_m,
            "intrinsics_size": (intrinsics.width, intrinsics.height),
            "fx_fy": (intrinsics.fx, intrinsics.fy),
            "ppx_ppy": (intrinsics.ppx, intrinsics.ppy),
            "distortion_model": str(intrinsics.model),
            "distortion_coeffs": list(intrinsics.coeffs),
            "center_pixel": (center_x, center_y),
            "center_xyz_m": center_xyz_m,            
        }
    finally:
        try:
            if started:
                pipeline.stop()
        finally:
            if preview:
                cv2.destroyAllWindows()

    report["camera_stopped"] = True
    return report


def main() -> int:
    """Run a device query or a capture check."""
    parser = argparse.ArgumentParser(
        description="Query RealSense devices or check RGB-D capture."
    )
    parser.add_argument(
        "--capture",
        type=int,
        metavar="COUNT",
        help="Read COUNT RGB-D frames and report the result.",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Show color frames. Press q to stop. Requires --capture.",
    )
    args = parser.parse_args()

    if args.preview and args.capture is None:
        parser.error("--preview requires --capture.")
        

    try:
        if args.capture is not None:
            report = capture_frames(args.capture, preview=args.preview)
            for name, value in report.items():
                print(f"{name}: {value}")
            return 0

        devices = list_devices()
    except (RuntimeError, ValueError, cv2.error) as error:
        print(f"Camera operation failed: {error}")
        return 1

    print(f"device_count: {len(devices)}")
    if not devices:
        print("No RealSense device found.")
        return 1

    for index, device in enumerate(devices, start=1):
        print(f"device: {index}")
        for name, value in device.items():
            print(f"  {name}: {value}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())