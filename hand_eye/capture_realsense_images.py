"""Capture synchronized color images from a RealSense D435 for eye-in-hand calibration.

Controls
--------
Space / s : save the current color frame
q / Esc   : exit
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs

_PROJECT_ROOT = Path(__file__).resolve().parents[1]
_DEFAULT_DATA_ROOT = _PROJECT_ROOT / "data"


CSV_COLUMNS = [
    "capture_id",
    "captured_at",
    "image_path",
    "x",
    "y",
    "z",
    "a",
    "b",
    "c",
]


def create_session(output_root: Path) -> tuple[Path, Path, Path]:
    """Create an isolated capture session and its image folder."""
    session_name = datetime.now().strftime("session_%Y%m%d_%H%M%S")
    session_dir = output_root / session_name
    image_dir = session_dir / "images"
    image_dir.mkdir(parents=True, exist_ok=False)

    csv_path = session_dir / "samples.csv"
    with csv_path.open("w", newline="", encoding="utf-8-sig") as file:
        csv.DictWriter(file, fieldnames=CSV_COLUMNS).writeheader()

    return session_dir, image_dir, csv_path


def append_sample(csv_path: Path, capture_id: int, timestamp: datetime, image_path: Path) -> None:
    """Create one CSV row; robot pose cells intentionally remain blank."""
    row = {
        "capture_id": capture_id,
        "captured_at": timestamp.isoformat(timespec="milliseconds"),
        "image_path": str(image_path),
        "x": "",
        "y": "",
        "z": "",
        "a": "",
        "b": "",
        "c": "",
    }
    with csv_path.open("a", newline="", encoding="utf-8-sig") as file:
        csv.DictWriter(file, fieldnames=CSV_COLUMNS).writerow(row)


def save_color_intrinsics(profile: rs.pipeline_profile, output_path: Path) -> None:
    """Export factory intrinsics for the exact color stream being captured."""
    color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
    intrinsics = color_profile.get_intrinsics()
    device = profile.get_device()

    data = {
        "device_name": device.get_info(rs.camera_info.name),
        "serial_number": device.get_info(rs.camera_info.serial_number),
        "stream": "color",
        "width": intrinsics.width,
        "height": intrinsics.height,
        "fx": intrinsics.fx,
        "fy": intrinsics.fy,
        "ppx": intrinsics.ppx,
        "ppy": intrinsics.ppy,
        "distortion_model": str(intrinsics.model),
        "distortion_coefficients": list(intrinsics.coeffs),
    }
    output_path.write_text(json.dumps(data, indent=2), encoding="utf-8")


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Capture D435 color images for hand-eye calibration.")
    parser.add_argument(
        "--output",
        type=Path,
        default=_DEFAULT_DATA_ROOT,
        help=f"Root directory for captured sessions (default: {_DEFAULT_DATA_ROOT}).",
    )
    parser.add_argument("--width", type=int, default=1280, help="Color image width (default: 1280).")
    parser.add_argument("--height", type=int, default=720, help="Color image height (default: 720).")
    parser.add_argument("--fps", type=int, default=30, help="Color stream frame rate (default: 30).")
    return parser.parse_args()


def main() -> None:
    args = parse_arguments()
    session_dir, image_dir, csv_path = create_session(args.output)
    intrinsics_path = session_dir / "camera_intrinsics.json"

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)

    window_name = "D435 Capture | Space/S: save | Q/Esc: quit"
    capture_id = 0
    started = False

    try:
        profile = pipeline.start(config)
        started = True
        save_color_intrinsics(profile, intrinsics_path)
        print(f"Images: {image_dir.resolve()}")
        print(f"CSV:    {csv_path.resolve()}")
        print(f"Intrinsics: {intrinsics_path.resolve()}")
        print("Press Space or S to save a frame; press Q or Esc to quit.")

        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        while True:
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            color_image = np.asanyarray(color_frame.get_data())
            cv2.imshow(window_name, color_image)

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key not in (32, ord("s")):
                continue

            capture_id += 1
            captured_at = datetime.now().astimezone()
            image_path = image_dir / f"image_{capture_id:03d}.png"
            if not cv2.imwrite(str(image_path), color_image):
                capture_id -= 1
                print(f"Failed to save {image_path}")
                continue

            append_sample(csv_path, capture_id, captured_at, image_path)
            print(f"Saved #{capture_id:03d}: {image_path.name}")
    except RuntimeError as error:
        raise SystemExit(f"Unable to start the RealSense color stream: {error}") from error
    finally:
        if started:
            pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
