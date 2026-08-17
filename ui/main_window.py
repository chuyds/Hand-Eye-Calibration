"""线缆松紧探测上位机主窗口。"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import QEasingCurve, QPropertyAnimation, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication,
    QFrame,
    QGraphicsOpacityEffect,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QSpinBox,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

_PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(_PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(_PROJECT_ROOT))

from ui.camera_controller import CameraController
from ui.robot_controller import RobotController
from ui.styles import APP_STYLE
from ui.workers import Worker, make_connect_robot, make_full_cycle, make_go_home


def _bgr_to_pixmap(bgr: np.ndarray, max_w: int = 1100, max_h: int = 780) -> QPixmap:
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    h, w, ch = rgb.shape
    scale = min(max_w / w, max_h / h, 1.0)
    if scale < 1.0:
        rgb = cv2.resize(rgb, (int(w * scale), int(h * scale)))
        h, w, ch = rgb.shape
    image = QImage(rgb.data, w, h, ch * w, QImage.Format.Format_RGB888).copy()
    return QPixmap.fromImage(image)


def _section_label(text: str) -> QLabel:
    lab = QLabel(text.upper())
    lab.setObjectName("sectionLabel")
    return lab


def _divider() -> QFrame:
    line = QFrame()
    line.setObjectName("divider")
    line.setFrameShape(QFrame.Shape.HLine)
    line.setFixedHeight(1)
    return line


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("线缆松紧探测上位机")
        self.resize(1360, 860)
        self.setMinimumSize(1100, 700)

        self.camera = CameraController()
        self.robot = RobotController()
        self._worker: Worker | None = None
        self._busy = False
        self._pulse_anim: QPropertyAnimation | None = None

        self._build_ui()
        self._wire_signals()

        self._timer = QTimer(self)
        self._timer.setInterval(80)
        self._timer.timeout.connect(self.refresh_preview)
        self._update_buttons()
        self._update_status_chips()
        self.append_log("就绪。请连接相机与机械臂。")
        self._fade_in_side()

    def _build_ui(self) -> None:
        # —— 顶栏品牌 ——
        self.brand = QLabel("CABLE PROBE")
        self.brand.setObjectName("brandTitle")
        self.brand_sub = QLabel("眼在手上 · 线缆松紧探测")
        self.brand_sub.setObjectName("brandSub")

        brand_col = QVBoxLayout()
        brand_col.setSpacing(2)
        brand_col.addWidget(self.brand)
        brand_col.addWidget(self.brand_sub)

        self.chip_cam = QLabel("相机 · 未连接")
        self.chip_cam.setObjectName("statusChip")
        self.chip_cam.setProperty("state", "off")
        self.chip_arm = QLabel("机械臂 · 未连接")
        self.chip_arm.setObjectName("statusChip")
        self.chip_arm.setProperty("state", "off")
        self.chip_busy = QLabel("空闲")
        self.chip_busy.setObjectName("statusChip")
        self.chip_busy.setProperty("state", "off")

        chips = QHBoxLayout()
        chips.setSpacing(8)
        chips.addWidget(self.chip_cam)
        chips.addWidget(self.chip_arm)
        chips.addWidget(self.chip_busy)
        chips.addStretch(1)

        header = QHBoxLayout()
        header.addLayout(brand_col, stretch=1)
        header.addLayout(chips)

        # —— 预览台 ——
        self.preview = QLabel("连接相机后显示实时画面")
        self.preview.setObjectName("previewLabel")
        self.preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.preview.setMinimumSize(720, 520)
        self.preview.setSizePolicy(
            QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding
        )

        preview_frame = QFrame()
        preview_frame.setObjectName("previewFrame")
        pf = QVBoxLayout(preview_frame)
        pf.setContentsMargins(0, 0, 0, 0)
        pf.addWidget(self.preview)

        # —— 右侧控制 ——
        self.btn_cam_on = QPushButton("连接相机")
        self.btn_cam_off = QPushButton("断开")
        self.btn_cam_off.setObjectName("btnGhost")
        self.btn_arm_on = QPushButton("连接机械臂")
        self.btn_arm_off = QPushButton("断开")
        self.btn_arm_off.setObjectName("btnGhost")
        self.btn_home = QPushButton("回初始位")
        self.btn_detect = QPushButton("检测线缆")
        self.btn_detect.setObjectName("btnPrimary")
        self.btn_run = QPushButton("开始夹取")
        self.btn_run.setObjectName("btnAccent")

        self.cable_list = QListWidget()
        self.cable_list.setMinimumHeight(160)

        self.target_spin = QSpinBox()
        self.target_spin.setMinimum(1)
        self.target_spin.setMaximum(1)
        self.target_spin.setEnabled(False)
        self.target_spin.setPrefix("#  ")

        self.log = QTextEdit()
        self.log.setObjectName("logView")
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(150)

        cam_row = QHBoxLayout()
        cam_row.setSpacing(8)
        cam_row.addWidget(self.btn_cam_on, stretch=2)
        cam_row.addWidget(self.btn_cam_off, stretch=1)

        arm_row = QHBoxLayout()
        arm_row.setSpacing(8)
        arm_row.addWidget(self.btn_arm_on, stretch=2)
        arm_row.addWidget(self.btn_arm_off, stretch=1)

        right = QVBoxLayout()
        right.setContentsMargins(16, 16, 16, 16)
        right.setSpacing(10)
        right.addWidget(_section_label("设备"))
        right.addLayout(cam_row)
        right.addLayout(arm_row)
        right.addWidget(self.btn_home)
        right.addWidget(_divider())
        right.addWidget(_section_label("检测"))
        right.addWidget(self.btn_detect)
        right.addWidget(QLabel("结果（左 → 右 #1…N）"))
        right.addWidget(self.cable_list, stretch=1)
        right.addWidget(QLabel("目标编号"))
        right.addWidget(self.target_spin)
        right.addWidget(_divider())
        right.addWidget(_section_label("动作"))
        right.addWidget(self.btn_run)
        right.addWidget(_section_label("日志"))
        right.addWidget(self.log)

        side = QFrame()
        side.setObjectName("sidePanel")
        side.setLayout(right)
        side.setFixedWidth(360)
        self._side_panel = side

        body = QHBoxLayout()
        body.setSpacing(16)
        body.addWidget(preview_frame, stretch=1)
        body.addWidget(side)

        root = QVBoxLayout()
        root.setContentsMargins(20, 18, 20, 18)
        root.setSpacing(14)
        root.addLayout(header)
        root.addLayout(body, stretch=1)

        central = QWidget()
        central.setObjectName("centralRoot")
        central.setLayout(root)
        self.setCentralWidget(central)

    def _wire_signals(self) -> None:
        self.btn_cam_on.clicked.connect(self.on_cam_connect)
        self.btn_cam_off.clicked.connect(self.on_cam_disconnect)
        self.btn_arm_on.clicked.connect(self.on_arm_connect)
        self.btn_arm_off.clicked.connect(self.on_arm_disconnect)
        self.btn_home.clicked.connect(self.on_home)
        self.btn_detect.clicked.connect(self.on_detect)
        self.btn_run.clicked.connect(self.on_run)
        self.cable_list.currentRowChanged.connect(self.on_list_row)
        self.target_spin.valueChanged.connect(self.on_spin_changed)

    def _fade_in_side(self) -> None:
        effect = QGraphicsOpacityEffect(self._side_panel)
        self._side_panel.setGraphicsEffect(effect)
        anim = QPropertyAnimation(effect, b"opacity", self)
        anim.setDuration(420)
        anim.setStartValue(0.0)
        anim.setEndValue(1.0)
        anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        anim.start()
        self._pulse_anim = anim  # 保持引用，避免被回收

    def _set_chip(self, chip: QLabel, text: str, state: str) -> None:
        chip.setText(text)
        chip.setProperty("state", state)
        chip.style().unpolish(chip)
        chip.style().polish(chip)

    def _update_status_chips(self) -> None:
        if self.camera.connected:
            self._set_chip(self.chip_cam, "相机 · 已连接", "on")
        else:
            self._set_chip(self.chip_cam, "相机 · 未连接", "off")
        if self.robot.connected:
            self._set_chip(self.chip_arm, "机械臂 · 已连接", "on")
        else:
            self._set_chip(self.chip_arm, "机械臂 · 未连接", "off")
        if self._busy:
            self._set_chip(self.chip_busy, "执行中", "busy")
        else:
            self._set_chip(self.chip_busy, "空闲", "off")

    def append_log(self, text: str) -> None:
        self.log.append(text)

    def _set_busy(self, busy: bool) -> None:
        self._busy = busy
        self._update_buttons()
        self._update_status_chips()

    def _update_buttons(self) -> None:
        cam = self.camera.connected
        arm = self.robot.connected
        has = bool(self.camera.cables)
        self.btn_cam_on.setEnabled(not cam and not self._busy)
        self.btn_cam_off.setEnabled(cam and not self._busy)
        self.btn_arm_on.setEnabled(not arm and not self._busy)
        self.btn_arm_off.setEnabled(arm and not self._busy)
        self.btn_home.setEnabled(arm and not self._busy)
        self.btn_detect.setEnabled(cam and not self._busy)
        self.btn_run.setEnabled(arm and has and not self._busy)
        self.target_spin.setEnabled(has and not self._busy)
        self._update_status_chips()

    def refresh_preview(self) -> None:
        if not self.camera.connected:
            return
        try:
            frame = self.camera.grab_frame()
        except Exception as exc:  # noqa: BLE001
            self.append_log(f"[相机] 取帧失败: {exc}")
            return
        if frame is not None:
            pix = _bgr_to_pixmap(frame)
            # 按预览区实际尺寸缩放，铺满画面
            scaled = pix.scaled(
                self.preview.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
            self.preview.setPixmap(scaled)

    def on_cam_connect(self) -> None:
        try:
            self.camera.connect()
            self._timer.start()
            self.preview.setText("")
            self.append_log("[相机] 已连接")
        except Exception as exc:  # noqa: BLE001
            QMessageBox.critical(self, "相机连接失败", str(exc))
            self.append_log(f"[相机] 失败: {exc}")
        self._update_buttons()

    def on_cam_disconnect(self) -> None:
        self._timer.stop()
        self.camera.disconnect()
        self.preview.clear()
        self.preview.setText("连接相机后显示实时画面")
        self.cable_list.clear()
        self.append_log("[相机] 已断开")
        self._update_buttons()

    def _start_worker(self, worker: Worker, ok_msg: str) -> None:
        if self._worker is not None and self._worker.isRunning():
            QMessageBox.warning(self, "忙", "已有任务在执行")
            return
        self._worker = worker
        self._set_busy(True)

        def on_ok(result) -> None:
            self.append_log(ok_msg if result is None else f"{ok_msg} → {result}")
            self._set_busy(False)

        def on_fail(err: str) -> None:
            self.append_log(f"[错误] {err}")
            QMessageBox.critical(self, "任务失败", err)
            self._set_busy(False)

        worker.finished_ok.connect(on_ok)
        worker.failed.connect(on_fail)
        worker.start()

    def on_arm_connect(self) -> None:
        self.append_log("[机械臂] 连接中（成功后自动回初始位）...")
        self._start_worker(
            make_connect_robot(self.robot, go_home=True),
            "[机械臂] 已连接并回初始位",
        )

    def on_arm_disconnect(self) -> None:
        try:
            self.robot.disconnect()
            self.append_log("[机械臂] 已断开")
        except Exception as exc:  # noqa: BLE001
            QMessageBox.critical(self, "断开失败", str(exc))
        self._update_buttons()

    def on_home(self) -> None:
        self.append_log("[机械臂] 回初始位...")
        self._start_worker(make_go_home(self.robot), "[机械臂] 已回初始位")

    def on_detect(self) -> None:
        try:
            cables = self.camera.detect()
        except Exception as exc:  # noqa: BLE001
            QMessageBox.critical(self, "检测失败", str(exc))
            self.append_log(f"[检测] 失败: {exc}")
            return
        self.cable_list.clear()
        if not cables:
            self.append_log("[检测] 未检出线缆")
            self._update_buttons()
            return
        self.target_spin.setMaximum(len(cables))
        best = None
        for c in cables:
            depth = (
                f"{c.camera_point.depth_m * 1000:.0f} mm"
                if c.camera_point is not None
                else "无深度"
            )
            item = QListWidgetItem(
                f"#{c.number}    conf {c.instance.confidence:.3f}    {depth}"
            )
            if not c.depth_ok:
                item.setForeground(QColor("#b42318"))
            self.cable_list.addItem(item)
            if c.depth_ok and (
                best is None or c.instance.confidence > best.instance.confidence
            ):
                best = c
        default = best.number if best is not None else 1
        self.target_spin.blockSignals(True)
        self.target_spin.setValue(default)
        self.target_spin.blockSignals(False)
        self.cable_list.blockSignals(True)
        self.cable_list.setCurrentRow(default - 1)
        self.cable_list.blockSignals(False)
        try:
            self.camera.select_cable(default)
        except Exception as exc:  # noqa: BLE001
            self.append_log(f"[选择] {exc}")
        self.append_log(f"[检测] 共 {len(cables)} 根，默认目标 #{default}")
        self._update_buttons()
        self.refresh_preview()

    def on_list_row(self, row: int) -> None:
        if row < 0 or not self.camera.cables:
            return
        number = row + 1
        self.target_spin.blockSignals(True)
        self.target_spin.setValue(number)
        self.target_spin.blockSignals(False)
        try:
            self.camera.select_cable(number)
            self.refresh_preview()
        except Exception as exc:  # noqa: BLE001
            self.append_log(f"[选择] {exc}")

    def on_spin_changed(self, number: int) -> None:
        if not self.camera.cables:
            return
        self.cable_list.blockSignals(True)
        self.cable_list.setCurrentRow(number - 1)
        self.cable_list.blockSignals(False)
        try:
            self.camera.select_cable(number)
            self.refresh_preview()
        except Exception as exc:  # noqa: BLE001
            self.append_log(f"[选择] {exc}")

    def on_run(self) -> None:
        number = int(self.target_spin.value())
        try:
            cable = self.camera.select_cable(number)
        except Exception as exc:  # noqa: BLE001
            QMessageBox.warning(self, "目标无效", str(exc))
            return
        if not cable.depth_ok or cable.camera_point is None:
            QMessageBox.warning(self, "目标无效", f"#{number} 无有效深度")
            return
        reply = QMessageBox.question(
            self,
            "确认夹取",
            f"对线缆 #{number} 执行 full_cycle 夹取探测？",
        )
        if reply != QMessageBox.StandardButton.Yes:
            return
        self.camera.clear_overlay()
        self.refresh_preview()
        point = cable.camera_point.point_camera_mm.copy()
        self.append_log(f"[夹取] 开始，目标 #{number} P_camera={point}")
        self._start_worker(make_full_cycle(self.robot, point), "[夹取] 完成 verdict")

    def closeEvent(self, event) -> None:  # noqa: N802
        self._timer.stop()
        try:
            self.camera.disconnect()
        except Exception:  # noqa: BLE001
            pass
        try:
            if self.robot.connected:
                self.robot.disconnect()
        except Exception:  # noqa: BLE001
            pass
        event.accept()


def run_app() -> int:
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(APP_STYLE)
    # 保证中文标题字重在部分机器上可读
    font = QFont("Microsoft YaHei UI", 10)
    if not font.exactMatch():
        font = QFont("Microsoft YaHei", 10)
    app.setFont(font)
    win = MainWindow()
    win.show()
    return app.exec()
