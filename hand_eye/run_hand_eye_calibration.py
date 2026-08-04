"""Calculate an eye-in-hand transform from a captured D435 session.

The default convention matches a pose reported as flange relative to robot base:
XYZ translations in millimetres and ABC rotations in extrinsic xyz degrees.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np


HAND_EYE_METHODS = {
    "tsai": cv2.CALIB_HAND_EYE_TSAI,
    "park": cv2.CALIB_HAND_EYE_PARK,
    "horaud": cv2.CALIB_HAND_EYE_HORAUD,
    "andreff": cv2.CALIB_HAND_EYE_ANDREFF,
    "daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run eye-in-hand calibration for one capture session.")
    parser.add_argument("session", type=Path, help="Capture session directory containing samples.csv.")
    parser.add_argument("--square-size-mm", type=float, required=True, help="Measured chessboard square size in mm.")
    # 纸面 12x8 方格 -> 内角点 11x7（calib.io 标注 8x12 同理）
    parser.add_argument("--pattern-cols", type=int, default=11, help="Number of inner corners across (default: 11).")
    parser.add_argument("--pattern-rows", type=int, default=7, help="Number of inner corners down (default: 7).")
    parser.add_argument(
        "--euler-order",
        choices=("xyz", "XYZ"),
        default="xyz",
        help="ABC interpretation: xyz=fixed-axis/extrinsic; XYZ=body-axis/intrinsic (default: xyz).",
    )
    parser.add_argument("--angle-unit", choices=("degrees", "radians"), default="degrees")
    parser.add_argument(
        "--method",
        choices=tuple(HAND_EYE_METHODS),
        default="park",
        help="OpenCV calibrateHandEye method (default: park).",
    )
    parser.add_argument(
        "--validation-ids",
        default="1,6,13,18,24",
        help="Comma-separated capture IDs excluded from solving and used only for validation (default: 1,6,13,18,24).",
    )
    parser.add_argument(
        "--exclude-ids",
        default="",
        help="Comma-separated capture IDs excluded from both solving and validation, e.g. 11,12,27.",
    )
    return parser.parse_args()


def axis_rotation(axis: str, angle: float) -> np.ndarray:
    cosine, sine = np.cos(angle), np.sin(angle)
    if axis == "x":
        return np.array(((1, 0, 0), (0, cosine, -sine), (0, sine, cosine)), dtype=np.float64)
    if axis == "y":
        return np.array(((cosine, 0, sine), (0, 1, 0), (-sine, 0, cosine)), dtype=np.float64)
    return np.array(((cosine, -sine, 0), (sine, cosine, 0), (0, 0, 1)), dtype=np.float64)


def euler_rotation(abc: np.ndarray, order: str, angle_unit: str) -> np.ndarray:
    """Convert ABC into a matrix without relying on a third-party rotation package."""
    angles = np.deg2rad(abc) if angle_unit == "degrees" else abc
    matrices = [axis_rotation(axis, angle) for axis, angle in zip(order.lower(), angles)]

    if order.islower():  # Fixed-frame/extrinsic xyz: Rz(c) @ Ry(b) @ Rx(a)
        rotation = np.eye(3)
        for matrix in matrices:
            rotation = matrix @ rotation
        return rotation

    rotation = np.eye(3)  # Body-frame/intrinsic XYZ: Rx(a) @ Ry(b) @ Rz(c)
    for matrix in matrices:
        rotation = rotation @ matrix
    return rotation


def transformation(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation.reshape(3)
    return matrix


def average_rotation(rotations: list[np.ndarray]) -> np.ndarray:
    total = sum(rotations, start=np.zeros((3, 3)))
    left, _, right_transposed = np.linalg.svd(total)
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(left @ right_transposed)
    return left @ correction @ right_transposed


def rotation_error_degrees(reference: np.ndarray, measured: np.ndarray) -> float:
    relative = reference.T @ measured
    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.rad2deg(np.arccos(cosine)))


def json_value(value: np.ndarray | np.floating | np.integer | float | int) -> object:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def residuals_against_board_pose(
    base_to_target: list[np.ndarray], reference_rotation: np.ndarray, reference_translation: np.ndarray, capture_ids: list[int]
) -> tuple[np.ndarray, np.ndarray, list[dict[str, float | int]]]:
    translation_errors = np.array([np.linalg.norm(matrix[:3, 3] - reference_translation) for matrix in base_to_target])
    rotation_errors = np.array(
        [rotation_error_degrees(reference_rotation, matrix[:3, :3]) for matrix in base_to_target]
    )
    per_sample = [
        {
            "capture_id": capture_id,
            "translation_error_mm": float(translation_error),
            "rotation_error_deg": float(rotation_error),
        }
        for capture_id, translation_error, rotation_error in zip(capture_ids, translation_errors, rotation_errors)
    ]
    return translation_errors, rotation_errors, per_sample


def summary(translation_errors: np.ndarray, rotation_errors: np.ndarray, per_sample: list[dict[str, float | int]]) -> dict[str, object]:
    if not len(translation_errors):
        return {"sample_count": 0, "per_sample_residuals": []}
    return {
        "sample_count": len(translation_errors),
        "translation_rms_mm": float(np.sqrt(np.mean(translation_errors**2))),
        "translation_max_mm": float(np.max(translation_errors)),
        "rotation_rms_deg": float(np.sqrt(np.mean(rotation_errors**2))),
        "rotation_max_deg": float(np.max(rotation_errors)),
        "per_sample_residuals": per_sample,
    }


def main() -> None:
    args = parse_arguments()
    try:
        validation_ids = {int(value) for value in args.validation_ids.split(",") if value.strip()}
        excluded_ids = {int(value) for value in args.exclude_ids.split(",") if value.strip()}
    except ValueError as error:
        raise SystemExit("--validation-ids and --exclude-ids must be comma-separated integer capture IDs.") from error
    overlap = validation_ids & excluded_ids
    if overlap:
        raise SystemExit(f"A capture ID cannot be both validation and excluded: {sorted(overlap)}")
    session_dir = args.session.resolve()
    csv_path = session_dir / "samples.csv"
    intrinsics_path = session_dir / "camera_intrinsics.json"
    if not csv_path.is_file() or not intrinsics_path.is_file():
        raise SystemExit("Session must contain samples.csv and camera_intrinsics.json.")

    intrinsics = json.loads(intrinsics_path.read_text(encoding="utf-8"))
    camera_matrix = np.array(
        ((intrinsics["fx"], 0.0, intrinsics["ppx"]), (0.0, intrinsics["fy"], intrinsics["ppy"]), (0.0, 0.0, 1.0)),
        dtype=np.float64,
    )
    distortion = np.asarray(intrinsics["distortion_coefficients"], dtype=np.float64)

    pattern = (args.pattern_cols, args.pattern_rows)
    object_points = np.zeros((args.pattern_cols * args.pattern_rows, 3), dtype=np.float32)
    object_points[:, :2] = np.mgrid[0 : args.pattern_cols, 0 : args.pattern_rows].T.reshape(-1, 2)
    object_points *= args.square_size_mm

    with csv_path.open(newline="", encoding="utf-8-sig") as file:
        rows = list(csv.DictReader(file))

    valid_samples: list[dict[str, object]] = []
    rejected: list[dict[str, object]] = []

    for row in rows:
        capture_id = int(row["capture_id"])
        image_path = Path(row["image_path"])
        if not image_path.is_absolute():
            # 优先相对 session 目录，兼容旧 CSV 里 data\session_...\images\... 写法
            candidate = (session_dir / image_path).resolve()
            if candidate.is_file():
                image_path = candidate
            else:
                image_path = (Path.cwd() / image_path).resolve()
        image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            rejected.append({"capture_id": capture_id, "reason": f"cannot read {image_path}"})
            continue
        if image.shape[::-1] != (intrinsics["width"], intrinsics["height"]):
            rejected.append({"capture_id": capture_id, "reason": "image size differs from intrinsics"})
            continue

        found, corners = cv2.findChessboardCornersSB(image, pattern, cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            rejected.append({"capture_id": capture_id, "reason": "chessboard not detected"})
            continue
        solved, rotation_vector, translation_vector = cv2.solvePnP(
            object_points, corners, camera_matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE
        )
        if not solved:
            rejected.append({"capture_id": capture_id, "reason": "solvePnP failed"})
            continue

        try:
            xyz = np.array((float(row["x"]), float(row["y"]), float(row["z"])), dtype=np.float64)
            abc = np.array((float(row["a"]), float(row["b"]), float(row["c"])), dtype=np.float64)
        except (KeyError, ValueError) as error:
            rejected.append({"capture_id": capture_id, "reason": f"invalid robot pose: {error}"})
            continue

        target_to_camera_rotation, _ = cv2.Rodrigues(rotation_vector)
        valid_samples.append(
            {
                "capture_id": capture_id,
                "gripper_to_base_rotation": euler_rotation(abc, args.euler_order, args.angle_unit),
                "gripper_to_base_translation": xyz.reshape(3, 1),
                "target_to_camera_rotation": target_to_camera_rotation,
                "target_to_camera_translation": translation_vector,
            }
        )

    training_samples = [
        sample for sample in valid_samples if sample["capture_id"] not in validation_ids | excluded_ids
    ]
    validation_samples = [sample for sample in valid_samples if sample["capture_id"] in validation_ids]
    valid_ids = {sample["capture_id"] for sample in valid_samples}
    missing_ids = sorted((validation_ids | excluded_ids) - valid_ids)
    if missing_ids:
        raise SystemExit(f"Validation or excluded IDs not found or invalid: {missing_ids}")
    if len(training_samples) < 3:
        msg = f"Only {len(training_samples)} training samples; at least 3 are required."
        if rejected:
            msg += f"\nRejected {len(rejected)} sample(s):"
            for item in rejected[:10]:
                msg += f"\n  #{item['capture_id']}: {item['reason']}"
            if len(rejected) > 10:
                msg += f"\n  ... and {len(rejected) - 10} more"
        raise SystemExit(msg)

    gripper_to_base_rotations = [sample["gripper_to_base_rotation"] for sample in training_samples]
    gripper_to_base_translations = [sample["gripper_to_base_translation"] for sample in training_samples]
    target_to_camera_rotations = [sample["target_to_camera_rotation"] for sample in training_samples]
    target_to_camera_translations = [sample["target_to_camera_translation"] for sample in training_samples]
    used_ids = [sample["capture_id"] for sample in training_samples]

    camera_to_gripper_rotation, camera_to_gripper_translation = cv2.calibrateHandEye(
        gripper_to_base_rotations,
        gripper_to_base_translations,
        target_to_camera_rotations,
        target_to_camera_translations,
        method=HAND_EYE_METHODS[args.method],
    )

    gripper_to_camera = transformation(camera_to_gripper_rotation, camera_to_gripper_translation)
    base_to_target = [
        transformation(gripper_rotation, gripper_translation)
        @ gripper_to_camera
        @ transformation(target_rotation, target_translation)
        for gripper_rotation, gripper_translation, target_rotation, target_translation in zip(
            gripper_to_base_rotations,
            gripper_to_base_translations,
            target_to_camera_rotations,
            target_to_camera_translations,
        )
    ]
    mean_rotation = average_rotation([matrix[:3, :3] for matrix in base_to_target])
    mean_translation = np.mean([matrix[:3, 3] for matrix in base_to_target], axis=0)
    training_translation_errors, training_rotation_errors, training_residuals = residuals_against_board_pose(
        base_to_target, mean_rotation, mean_translation, used_ids
    )
    validation_base_to_target = [
        transformation(sample["gripper_to_base_rotation"], sample["gripper_to_base_translation"])
        @ gripper_to_camera
        @ transformation(sample["target_to_camera_rotation"], sample["target_to_camera_translation"])
        for sample in validation_samples
    ]
    validation_ids_used = [sample["capture_id"] for sample in validation_samples]
    validation_translation_errors, validation_rotation_errors, validation_residuals = residuals_against_board_pose(
        validation_base_to_target, mean_rotation, mean_translation, validation_ids_used
    )

    result = {
        "description": "T_flange_camera maps coordinates from the D435 color-camera frame to the robot flange frame.",
        "assumptions": {
            "robot_pose": "flange relative to robot base",
            "translation_unit": "mm",
            "euler_order": args.euler_order,
            "angle_unit": args.angle_unit,
            "chessboard_inner_corners": [args.pattern_cols, args.pattern_rows],
            "chessboard_square_size_mm": args.square_size_mm,
            "method": f"opencv_calibrateHandEye_{args.method}",
        },
        "samples": {
            "training_capture_ids": used_ids,
            "validation_capture_ids": validation_ids_used,
            "excluded_capture_ids": sorted(excluded_ids),
            "rejected": rejected,
        },
        "T_flange_camera": gripper_to_camera,
        "rotation_flange_from_camera": camera_to_gripper_rotation,
        "translation_camera_origin_in_flange_mm": camera_to_gripper_translation.reshape(3),
        "training_fixed_board_residual": summary(training_translation_errors, training_rotation_errors, training_residuals),
        "held_out_board_validation": summary(validation_translation_errors, validation_rotation_errors, validation_residuals),
    }
    output_path = session_dir / "hand_eye_result.json"
    output_path.write_text(json.dumps(result, indent=2, default=json_value), encoding="utf-8")

    training_validation = result["training_fixed_board_residual"]
    held_out_validation = result["held_out_board_validation"]
    print(
        f"Used {len(used_ids)} training samples, {len(validation_ids_used)} held-out samples, "
        f"and excluded {len(excluded_ids)} samples. Output: {output_path}"
    )
    print("T_flange_camera:")
    print(np.array2string(gripper_to_camera, precision=6, suppress_small=True))
    print("Camera origin expressed in flange frame (mm):")
    print(np.array2string(camera_to_gripper_translation.reshape(3), precision=3, suppress_small=True))
    print(
        "Fixed-board residual: "
        f"translation RMS {training_validation['translation_rms_mm']:.3f} mm, "
        f"max {training_validation['translation_max_mm']:.3f} mm; "
        f"rotation RMS {training_validation['rotation_rms_deg']:.3f} deg, "
        f"max {training_validation['rotation_max_deg']:.3f} deg"
    )
    if validation_ids_used:
        print(
            "Held-out validation: "
            f"translation RMS {held_out_validation['translation_rms_mm']:.3f} mm, "
            f"max {held_out_validation['translation_max_mm']:.3f} mm; "
            f"rotation RMS {held_out_validation['rotation_rms_deg']:.3f} deg, "
            f"max {held_out_validation['rotation_max_deg']:.3f} deg"
        )


if __name__ == "__main__":
    main()
