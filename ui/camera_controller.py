"""D435 相机控制（预览 + 检测编号）。"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from vision import vision_runtime as vision_mod
from vision.vision_runtime import (
    AlignedFrames,
    CameraPointEstimate,
    RealSenseCamera,
    SegmentInstance,
    WireSegmenter,
    draw_selection_preview,
    estimate_camera_point_from_mask,
    sort_instances_left_to_right,
)


@dataclass
class DetectedCable:
    number: int
    instance: SegmentInstance
    camera_point: CameraPointEstimate | None

    @property
    def depth_ok(self) -> bool:
        return self.camera_point is not None


class CameraController:
    def __init__(self) -> None:
        self._camera: RealSenseCamera | None = None
        self._segmenter: WireSegmenter | None = None
        self._last_frames: AlignedFrames | None = None
        self._cables: list[DetectedCable] = []
        self._overlay_bgr: np.ndarray | None = None

    @property
    def connected(self) -> bool:
        return self._camera is not None

    @property
    def cables(self) -> list[DetectedCable]:
        return list(self._cables)

    def connect(self) -> None:
        if self._camera is not None:
            return
        cam = RealSenseCamera(
            width=vision_mod.CONFIG["color_width"],
            height=vision_mod.CONFIG["color_height"],
            fps=vision_mod.CONFIG["fps"],
            depth_width=vision_mod.CONFIG["depth_width"],
            depth_height=vision_mod.CONFIG["depth_height"],
        )
        cam.start()
        self._camera = cam
        self._segmenter = WireSegmenter(
            vision_mod.CONFIG["model_path"],
            device=vision_mod.CONFIG["device"],
            conf=vision_mod.CONFIG["conf"],
        )

    def disconnect(self) -> None:
        if self._camera is not None:
            try:
                self._camera.stop()
            except Exception:  # noqa: BLE001
                pass
        self._camera = None
        self._segmenter = None
        self._last_frames = None
        self._cables = []
        self._overlay_bgr = None

    def grab_frame(self) -> np.ndarray | None:
        if self._camera is None:
            return None
        frames = self._camera.wait_for_frames(timeout_ms=2000)
        self._last_frames = frames
        # 检测后到开始夹取前：冻结展示编号叠加；开始夹取后恢复实时
        if self._overlay_bgr is not None:
            return self._overlay_bgr.copy()
        return frames.color_bgr.copy()

    def detect(self) -> list[DetectedCable]:
        if self._camera is None or self._segmenter is None:
            raise RuntimeError("相机未连接")
        frames = self._camera.wait_for_frames(timeout_ms=5000)
        self._last_frames = frames
        ordered = sort_instances_left_to_right(self._segmenter.predict(frames.color_bgr))
        cables: list[DetectedCable] = []
        for i, inst in enumerate(ordered, start=1):
            pt = estimate_camera_point_from_mask(
                inst.mask,
                frames.depth_m,
                frames.color_intrinsics,
                min_depth_m=vision_mod.CONFIG["min_depth_m"],
                max_depth_m=vision_mod.CONFIG["max_depth_m"],
            )
            cables.append(DetectedCable(number=i, instance=inst, camera_point=pt))
        self._cables = cables
        selected = next((c.instance for c in cables if c.depth_ok), None)
        cam_pt = next((c.camera_point for c in cables if c.depth_ok), None)
        self._overlay_bgr = draw_selection_preview(
            frames.color_bgr,
            [c.instance for c in cables],
            selected,
            cam_pt,
            strategy="left_to_right",
        )
        return cables

    def select_cable(self, number: int) -> DetectedCable:
        """更新选中高亮；保持检测冻结画面，直到 clear_overlay()。"""
        for c in self._cables:
            if c.number == number:
                if self._last_frames is not None and self._cables:
                    self._overlay_bgr = draw_selection_preview(
                        self._last_frames.color_bgr,
                        [x.instance for x in self._cables],
                        c.instance,
                        c.camera_point,
                        strategy="left_to_right",
                    )
                return c
        raise ValueError(f"无效线缆编号: {number}")

    def clear_overlay(self) -> None:
        """清除检测冻结画面，预览恢复实时流。"""
        self._overlay_bgr = None
