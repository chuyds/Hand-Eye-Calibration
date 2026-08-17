"""视觉感知：D435 对齐深度 + YOLO11 线缆实例分割 + 相机系三维点。

能力范围（本模块只到相机坐标系）：
  彩色图 + 对齐深度
    -> YOLO11seg 得到 wire 实例掩膜
    -> 选一个实例
    -> 掩膜内稳健深度
    -> 反投影得到 P_camera (mm)

使用方式
--------
1. 直接运行本文件（IDE 点运行 / 右键 Run），改下方 CONFIG 即可调参。
2. 后续集成：其它模块 import run_vision_once / WireSegmenter / RealSenseCamera 调用。

操作：预览窗口按 Space/S 对当前帧做一次定位并打印；Q/Esc 退出。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs
from ultralytics import YOLO

# ---------------------------------------------------------------------------
# 硬编码配置（改这里，不需要命令行）
# ---------------------------------------------------------------------------

_PROJECT_ROOT = Path(__file__).resolve().parents[1]

CONFIG = {
    "model_path": _PROJECT_ROOT / "model" / "best.pt",
    "conf": 0.25,  # YOLO 置信度阈值；误检多可改成 0.5
    "select_strategy": "highest_conf",  # "highest_conf" 或 "nearest_center"
    "device": None,  # None=自动；也可写 "cpu" 或 0
    "color_width": 1280,
    "color_height": 720,
    "depth_width": 848,
    "depth_height": 480,
    "fps": 30,
    "min_depth_m": 0.15,
    "max_depth_m": 1.50,
}


# ---------------------------------------------------------------------------
# 数据结构
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class AlignedFrames:
    color_bgr: np.ndarray
    depth_m: np.ndarray
    color_intrinsics: rs.intrinsics
    timestamp_ms: float


@dataclass(frozen=True)
class SegmentInstance:
    class_id: int
    class_name: str
    confidence: float
    mask: np.ndarray
    bbox_xyxy: tuple[float, float, float, float]


@dataclass(frozen=True)
class CameraPointEstimate:
    u: int
    v: int
    depth_m: float
    point_camera_mm: np.ndarray
    valid_pixel_count: int
    depth_median_m: float


@dataclass(frozen=True)
class VisionResult:
    instance: SegmentInstance
    camera_point: CameraPointEstimate


# ---------------------------------------------------------------------------
# 相机：彩色 + 深度对齐到彩色
# ---------------------------------------------------------------------------


class RealSenseCamera:
    def __init__(
        self,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        depth_width: int = 848,
        depth_height: int = 480,
    ) -> None:
        self.width = width
        self.height = height
        self.fps = fps
        self.depth_width = depth_width
        self.depth_height = depth_height

        self._pipeline = rs.pipeline()
        self._config = rs.config()
        self._config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        self._config.enable_stream(rs.stream.depth, depth_width, depth_height, rs.format.z16, fps)
        self._align = rs.align(rs.stream.color)
        self._profile: rs.pipeline_profile | None = None
        self._started = False

    def start(self) -> None:
        if self._started:
            return
        try:
            self._profile = self._pipeline.start(self._config)
        except RuntimeError as error:
            raise RuntimeError(f"无法启动 RealSense 流: {error}") from error
        self._started = True

        color = self._profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        depth = self._profile.get_stream(rs.stream.depth).as_video_stream_profile()
        print(f"[vision] color={color.width}x{color.height} fx={color.fx:.2f} fy={color.fy:.2f}")
        print(f"[vision] depth_native={depth.width()}x{depth.height()} aligned_to=color")

    def stop(self) -> None:
        if self._started:
            self._pipeline.stop()
            self._started = False

    def wait_for_frames(self, timeout_ms: int = 5000) -> AlignedFrames:
        if not self._started or self._profile is None:
            raise RuntimeError("相机尚未 start。")

        frames = self._align.process(self._pipeline.wait_for_frames(timeout_ms))
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        if not color_frame or not depth_frame:
            raise RuntimeError("缺少彩色帧或对齐深度帧。")

        color_bgr = np.asanyarray(color_frame.get_data())
        depth_scale = self._profile.get_device().first_depth_sensor().get_depth_scale()
        depth_m = np.asanyarray(depth_frame.get_data()).astype(np.float32) * float(depth_scale)
        color_intrinsics = (
            self._profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        )
        return AlignedFrames(
            color_bgr=color_bgr,
            depth_m=depth_m,
            color_intrinsics=color_intrinsics,
            timestamp_ms=float(color_frame.get_timestamp()),
        )


# ---------------------------------------------------------------------------
# YOLO 实例分割与目标选择
# ---------------------------------------------------------------------------


class WireSegmenter:
    def __init__(self, model_path: Path | str, device: str | None = None, conf: float = 0.25) -> None:
        self.model_path = Path(model_path)
        self.device = device
        self.conf = conf
        self.model = YOLO(str(self.model_path))
        print(f"[vision] model={self.model_path} task={self.model.task} names={self.model.names}")

    def predict(self, color_bgr: np.ndarray) -> list[SegmentInstance]:
        height, width = color_bgr.shape[:2]
        results = self.model.predict(source=color_bgr, conf=self.conf, device=self.device, verbose=False)
        if not results:
            return []

        result = results[0]
        if result.masks is None or result.boxes is None or len(result.boxes) == 0:
            return []

        masks = result.masks.data.cpu().numpy()
        class_ids = result.boxes.cls.cpu().numpy().astype(int)
        confidences = result.boxes.conf.cpu().numpy().astype(float)
        xyxy = result.boxes.xyxy.cpu().numpy().astype(float)
        names = result.names

        instances: list[SegmentInstance] = []
        for index, (class_id, confidence, box) in enumerate(zip(class_ids, confidences, xyxy)):
            mask = masks[index]
            if mask.shape != (height, width):
                mask = cv2.resize(mask, (width, height), interpolation=cv2.INTER_LINEAR)
            instances.append(
                SegmentInstance(
                    class_id=int(class_id),
                    class_name=str(names.get(int(class_id), class_id)),
                    confidence=float(confidence),
                    mask=mask > 0.5,
                    bbox_xyxy=(float(box[0]), float(box[1]), float(box[2]), float(box[3])),
                )
            )
        return instances


def select_instance(
    instances: list[SegmentInstance],
    strategy: str = "highest_conf",
    image_shape: tuple[int, int] | None = None,
) -> SegmentInstance | None:
    if not instances:
        return None
    if strategy == "highest_conf":
        return max(instances, key=lambda item: item.confidence)
    if strategy == "nearest_center":
        if image_shape is None:
            raise ValueError("nearest_center 需要 image_shape=(H, W)。")
        height, width = image_shape
        center = np.array([width / 2.0, height / 2.0], dtype=np.float64)

        def distance(item: SegmentInstance) -> float:
            x1, y1, x2, y2 = item.bbox_xyxy
            box_center = np.array([(x1 + x2) / 2.0, (y1 + y2) / 2.0], dtype=np.float64)
            return float(np.linalg.norm(box_center - center))

        return min(instances, key=distance)
    raise ValueError(f"未知选择策略: {strategy}")


def sort_instances_left_to_right(instances: list[SegmentInstance]) -> list[SegmentInstance]:
    """按 bbox 中心 X 从左到右排序（编号 #1…#N）。"""

    def center_x(item: SegmentInstance) -> float:
        x1, _, x2, _ = item.bbox_xyxy
        return (x1 + x2) / 2.0

    return sorted(instances, key=center_x)


# ---------------------------------------------------------------------------
# 掩膜深度 -> 相机坐标系三维点
# ---------------------------------------------------------------------------


def estimate_camera_point_from_mask(
    mask: np.ndarray,
    depth_m: np.ndarray,
    color_intrinsics: rs.intrinsics,
    *,
    min_depth_m: float = 0.15,
    max_depth_m: float = 1.50,
    erode_kernel: int = 3,
    search_radius_px: int = 12,
) -> CameraPointEstimate | None:
    if mask.shape != depth_m.shape:
        raise ValueError(f"掩膜尺寸 {mask.shape} 与深度图 {depth_m.shape} 不一致。")

    working_mask = mask.astype(bool)
    if erode_kernel > 1:
        kernel = np.ones((erode_kernel, erode_kernel), dtype=np.uint8)
        eroded = cv2.erode(working_mask.astype(np.uint8), kernel, iterations=1).astype(bool)
        if eroded.any():
            working_mask = eroded

    depths = depth_m[working_mask]
    valid = (depths > min_depth_m) & (depths < max_depth_m) & np.isfinite(depths)
    if not np.any(valid):
        return None

    valid_depths = depths[valid]
    depth_median = float(np.median(valid_depths))

    ys, xs = np.nonzero(working_mask)
    candidate_depths = depth_m[ys, xs]
    candidate_valid = (
        (candidate_depths > min_depth_m)
        & (candidate_depths < max_depth_m)
        & np.isfinite(candidate_depths)
    )
    if not np.any(candidate_valid):
        return None

    xs = xs[candidate_valid]
    ys = ys[candidate_valid]
    candidate_depths = candidate_depths[candidate_valid]

    centroid_x = float(np.mean(xs))
    centroid_y = float(np.mean(ys))
    distance_to_centroid = np.hypot(xs.astype(np.float64) - centroid_x, ys.astype(np.float64) - centroid_y)
    near_centroid = distance_to_centroid <= float(search_radius_px)
    if np.any(near_centroid):
        xs = xs[near_centroid]
        ys = ys[near_centroid]
        candidate_depths = candidate_depths[near_centroid]
        distance_to_centroid = distance_to_centroid[near_centroid]

    depth_delta = np.abs(candidate_depths.astype(np.float64) - depth_median)
    best_index = int(np.lexsort((distance_to_centroid, depth_delta))[0])
    u = int(xs[best_index])
    v = int(ys[best_index])
    depth_value = float(candidate_depths[best_index])

    point_m = rs.rs2_deproject_pixel_to_point(color_intrinsics, [float(u), float(v)], depth_value)
    point_mm = np.asarray(point_m, dtype=np.float64) * 1000.0
    return CameraPointEstimate(
        u=u,
        v=v,
        depth_m=depth_value,
        point_camera_mm=point_mm,
        valid_pixel_count=int(valid_depths.size),
        depth_median_m=depth_median,
    )


# ---------------------------------------------------------------------------
# 对外主流程
# ---------------------------------------------------------------------------


def run_vision_once(
    frames: AlignedFrames,
    segmenter: WireSegmenter,
    *,
    select_strategy: str = "highest_conf",
    min_depth_m: float = 0.15,
    max_depth_m: float = 1.50,
) -> VisionResult | None:
    instances = segmenter.predict(frames.color_bgr)
    selected = select_instance(instances, strategy=select_strategy, image_shape=frames.color_bgr.shape[:2])
    if selected is None:
        return None

    camera_point = estimate_camera_point_from_mask(
        selected.mask,
        frames.depth_m,
        frames.color_intrinsics,
        min_depth_m=min_depth_m,
        max_depth_m=max_depth_m,
    )
    if camera_point is None:
        return None
    return VisionResult(instance=selected, camera_point=camera_point)


def print_vision_result(result: VisionResult) -> None:
    point = result.camera_point.point_camera_mm
    print("=" * 60)
    print(
        f"selected: class={result.instance.class_name} "
        f"conf={result.instance.confidence:.3f} "
        f"pixel=({result.camera_point.u}, {result.camera_point.v}) "
        f"depth={result.camera_point.depth_m * 1000.0:.1f} mm "
        f"valid_px={result.camera_point.valid_pixel_count}"
    )
    print(f"P_camera (mm): {point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}")
    print("=" * 60)


def draw_overlay(color_bgr: np.ndarray, result: VisionResult | None, message: str) -> np.ndarray:
    canvas = color_bgr.copy()
    if result is not None:
        overlay = canvas.copy()
        overlay[result.instance.mask] = (0, 180, 0)
        canvas = cv2.addWeighted(overlay, 0.35, canvas, 0.65, 0.0)
        cv2.circle(canvas, (result.camera_point.u, result.camera_point.v), 6, (0, 0, 255), -1)
        point = result.camera_point.point_camera_mm
        cv2.putText(
            canvas,
            f"P_camera mm: {point[0]:.1f},{point[1]:.1f},{point[2]:.1f}",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
    cv2.putText(
        canvas,
        message,
        (20, canvas.shape[0] - 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    return canvas


def draw_selection_preview(
    color_bgr: np.ndarray,
    instances: list[SegmentInstance],
    selected: SegmentInstance | None,
    camera_point: CameraPointEstimate | None,
    *,
    strategy: str,
    numbers_from_one: bool = True,
) -> np.ndarray:
    """画出所有检出实例；选中实例高亮，并标出取点。默认编号 #1…#N。"""
    canvas = color_bgr.copy()
    overlay = canvas.copy()
    palette = [
        (80, 80, 200),
        (200, 120, 40),
        (40, 160, 200),
        (160, 40, 160),
        (40, 180, 120),
    ]
    base = 1 if numbers_from_one else 0

    for index, item in enumerate(instances):
        label_id = index + base
        if selected is not None and item is selected:
            continue
        color = palette[index % len(palette)]
        overlay[item.mask] = color
        x1, y1, x2, y2 = [int(v) for v in item.bbox_xyxy]
        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 1)
        cv2.putText(
            canvas,
            f"#{label_id} {item.confidence:.2f}",
            (x1, max(20, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            1,
            cv2.LINE_AA,
        )

    canvas = cv2.addWeighted(overlay, 0.25, canvas, 0.75, 0.0)

    if selected is not None:
        sel_index = next((i for i, it in enumerate(instances) if it is selected), None)
        sel_id = (sel_index + base) if sel_index is not None else "?"
        highlight = canvas.copy()
        highlight[selected.mask] = (0, 220, 0)
        canvas = cv2.addWeighted(highlight, 0.45, canvas, 0.55, 0.0)
        x1, y1, x2, y2 = [int(v) for v in selected.bbox_xyxy]
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(
            canvas,
            f"#{sel_id} SELECTED conf={selected.confidence:.3f}",
            (x1, max(28, y1 - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )

    if camera_point is not None:
        cv2.circle(canvas, (camera_point.u, camera_point.v), 8, (0, 0, 255), -1)
        cv2.circle(canvas, (camera_point.u, camera_point.v), 14, (0, 0, 255), 2)
        point = camera_point.point_camera_mm
        cv2.putText(
            canvas,
            f"depth={camera_point.depth_m * 1000:.0f}mm  "
            f"P_cam=({point[0]:.1f},{point[1]:.1f},{point[2]:.1f})",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

    cv2.putText(
        canvas,
        f"strategy={strategy}  total={len(instances)}  ids=#1..#{len(instances)}",
        (20, canvas.shape[0] - 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    return canvas


def main() -> None:
    """直接运行本文件时的入口；参数全部来自文件顶部 CONFIG。"""
    segmenter = WireSegmenter(
        CONFIG["model_path"],
        device=CONFIG["device"],
        conf=CONFIG["conf"],
    )
    camera = RealSenseCamera(
        width=CONFIG["color_width"],
        height=CONFIG["color_height"],
        fps=CONFIG["fps"],
        depth_width=CONFIG["depth_width"],
        depth_height=CONFIG["depth_height"],
    )

    window = "vision | Space: locate | Q: quit"
    last_result: VisionResult | None = None
    status = "Space=定位一根线缆并打印 P_camera"

    try:
        camera.start()
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        print("[vision] 本模块只输出相机坐标 P_camera，不做手眼变换，也不驱动机械臂。")
        print(f"[vision] select={CONFIG['select_strategy']} conf={CONFIG['conf']}")

        while True:
            frames = camera.wait_for_frames()
            display = draw_overlay(frames.color_bgr, last_result, status)
            cv2.imshow(window, display)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key not in (32, ord("s")):
                continue

            result = run_vision_once(
                frames,
                segmenter,
                select_strategy=CONFIG["select_strategy"],
                min_depth_m=CONFIG["min_depth_m"],
                max_depth_m=CONFIG["max_depth_m"],
            )
            if result is None:
                last_result = None
                status = "未得到有效目标（检查检测/深度）"
                print(status)
                continue

            last_result = result
            status = "已定位。下一步再做坐标变换到基座。"
            print_vision_result(result)
    finally:
        camera.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
