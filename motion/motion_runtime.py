"""抓取策略与运动。

流程
----
1. 连接右臂 B +（可选）大寰夹爪 COM
2. 夹爪开到 open_pos（约 22%，避免碰邻线）
3. 关节到初始观测位 → 视觉 → P_base
4. 预抓取 → 停靠位
5. full_cycle：夹紧 → 基座竖直（Y，先上后下）分段探测 → 判松紧
   → 松开 → 回停靠 → 沿去程直线回预抓取 → 直线回初始位
6. 下使能、关夹爪串口

末端约定：控制器仍下发法兰 xyzabc；代码用 gripper_offset_flange_mm 换算夹具 TCP。
松紧探测说明见 motion/CABLE_LOOSE_PROBE.md。
"""

from __future__ import annotations

import json
import sys
import time
from collections.abc import Callable
from pathlib import Path

import numpy as np

# ---------------------------------------------------------------------------
# 硬编码配置
# ---------------------------------------------------------------------------

_PROJECT_ROOT = Path(__file__).resolve().parents[1]
_SDK_ROOT = Path(r"D:\TJRobot\TJ_FX_ROBOT_CONTRL_SDK-master\TJ_FX_ROBOT_CONTRL_SDK-master")

CONFIG = {
    # --- 机器人 ---
    "sdk_root": _SDK_ROOT,
    "robot_ip": "192.168.1.190",
    "arm": "B",  # 右臂
    "arm_type": 1,  # 运动学：左0 / 右1
    "arm_index": 1,  # subscribe 数组：左0 / 右1
    "kine_config": _SDK_ROOT / "CommonConfig" / "config" / "ccs_m6_31.MvKDCfg",
    "vel_ratio": 5,  # 位置模式速度百分比（减半）
    "acc_ratio": 5,
    "movl_vel": 40.0,  # mm/s
    "movl_acc": 40.0,  # mm/s^2
    "movl_freq_hz": 50,
    # --- 固定初始观测位（与 transform CONFIG 一致）---
    "home_joints_deg": (-84.114, 104.117, -44.952, -107.597, 72.525, -42.685, -7.935),
    "home_flange_xyzabc": (-252.230, 229.734, 439.884, 2.546, 0.434, 5.456),
    # 夹具末端相对法兰中心（法兰系 x右 y下 z前，单位 mm）
    "gripper_offset_flange_mm": (0.0, -20.0, 170.0),
    # 夹具 TCP 沿 home→P_base 后退（mm）
    "flange_standoff_mm": 15,
    "approach_offset_mm": 40.0,
    "retreat_offset_mm": 80.0,
    # --- 大寰夹爪 PGEA-15（Modbus / COM）---
    "use_gripper": True,
    "gripper_port": "COM3",
    "gripper_force": 40,  # 20~100
    "gripper_vel": 50,  # 1~100
    "gripper_open_pos": 420,  # 220~22%，多线间距约 5 mm，禁止用 1000 全开
    "gripper_close_pos": 0,
    "gripper_settle_s": 1.0,
    # --- 基座竖直方向松紧探测（full_cycle）---
    # 与法兰约定一致（ABC≈0）：基座 x右 y下 z前 → 竖直上下用 Y，不是 Z（Z 是前后）
    "probe_mm": 5.0,  # 每个方向的最大总行程；兼容旧配置键
    "probe_step_schedule_mm": (1.5, 1.5, 1.0, 0.5, 0.5),
    "probe_axis": "y",  # "x" | "y" | "z"
    "probe_up_sign": -1,  # 先上：沿轴乘此符号（Y 向下故上为 -1）
    "probe_movl_vel": 5.0,  # mm/s，分段探测速度
    "probe_movl_acc": 10.0,  # mm/s^2，降低启停冲击
    "probe_sample_hz": 50.0,
    "probe_baseline_s": 0.5,
    "probe_baseline_jump_sigma": 12.0,
    "probe_baseline_outlier_ratio": 0.2,
    "probe_dwell_s": 0.6,
    "probe_event_persist_s": 0.2,
    "probe_event_consecutive": 3,
    "probe_motion_min_ratio": 0.5,
    "probe_gripper_slip_pos": 50,  # PGEA 位置计数变化超过此值视为滑线
    "probe_gripper_poll_hz": 10.0,  # 串口反馈低于机器人订阅频率即可
    "probe_mode": "classify",  # "record"=只采集；"classify"=启用自动判定
    "probe_record_load_stop": True,  # 未标定时仅作明显受力保护，不产生 verdict
    "probe_calibration_path": _PROJECT_ROOT / "data" / "probe_calibration.json",
    "probe_log_dir": _PROJECT_ROOT / "data" / "probe_runs",
    # 未有标定文件时只用于日志/明显异常保护；正式 classify 应使用标定阈值。
    "probe_fallback_sigma": 12.0,
    "probe_fallback_floor": {
        # 当前实机记录显示 cToq 基线变化较大，未标定阶段不让它单独误触发。
        "fb_joint_cToq": 20.0,
        "fb_joint_sToq": 0.1,
        "est_joint_force": 0.1,
        "est_cart_fn": 0.5,
    },
    "probe_timeout_s": 30.0,
    "min_cart_move_mm": 0.5,  # 更短的笛卡尔位移直接跳过，避免 SDK 报点数不足
    # --- 运行模式 ---
    # "dry_run"            : 只算位姿并打印，不连臂
    # "to_pregrasp_only"   : 回零+视觉+到预抓取，然后回初始位（夹爪保持 open_pos）
    # "full_cycle"         : 停靠→夹紧→Y上下分段探测→松开→停靠→初始位
    "run_mode": "full_cycle",
    "require_enter_before_move": True,
    "use_live_vision": True,
    "show_vision_preview": True,
    "fallback_point_camera_mm": (42.820, 47.163, 246.000),
    "joint_tol_deg": 1.0,
    "joint_timeout_s": 60.0,
}


def _print_hand_eye_session() -> None:
    from transform.coordinate_transform import CONFIG as tf_cfg

    print(f"[motion] hand-eye: {tf_cfg['hand_eye_result']}")


def _ensure_import_paths() -> None:
    root = str(_PROJECT_ROOT)
    sdk = str(CONFIG["sdk_root"])
    if root not in sys.path:
        sys.path.insert(0, root)
    if sdk not in sys.path:
        sys.path.insert(0, sdk)


# ---------------------------------------------------------------------------
# 位姿构造
# ---------------------------------------------------------------------------


def _gripper_offset_in_base(
    home_xyzabc: tuple[float, float, float, float, float, float],
) -> np.ndarray:
    """夹具 TCP 相对法兰中心，在基座系下的偏移向量。"""
    from transform.coordinate_transform import flange_xyzabc_to_matrix

    t_bf = flange_xyzabc_to_matrix(
        *home_xyzabc[:6],
        euler_order="xyz",
        angle_unit="degrees",
    )
    t_fg = np.asarray(CONFIG["gripper_offset_flange_mm"], dtype=np.float64).reshape(3)
    return t_bf[:3, :3] @ t_fg


def build_approach_poses(
    point_base_mm: np.ndarray,
    home_xyzabc: tuple[float, float, float, float, float, float],
    *,
    flange_standoff_mm: float,
    approach_offset_mm: float,
) -> tuple[list[float], list[float], np.ndarray]:
    """
    夹具 TCP 对准 P_base，沿 home→P_base 后退；反算法兰 xyz。

    返回: (pregrasp_xyzabc, flange_hold_xyzabc, unit_approach)
    """
    target = np.asarray(point_base_mm, dtype=np.float64).reshape(3)
    home_xyz = np.asarray(home_xyzabc[:3], dtype=np.float64)
    abc = list(home_xyzabc[3:])
    gripper_off = _gripper_offset_in_base(home_xyzabc)

    direction = target - home_xyz
    norm = float(np.linalg.norm(direction))
    if norm < 1e-6:
        unit = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    else:
        unit = direction / norm


    gripper_hold = target - unit * float(flange_standoff_mm)
    gripper_pre = gripper_hold - unit * float(approach_offset_mm)
    hold_xyz = gripper_hold - gripper_off
    pregrasp_xyz = gripper_pre - gripper_off

    pregrasp = [float(pregrasp_xyz[0]), float(pregrasp_xyz[1]), float(pregrasp_xyz[2]), *abc]
    hold = [float(hold_xyz[0]), float(hold_xyz[1]), float(hold_xyz[2]), *abc]
    return pregrasp, hold, unit


def _print_approach_summary(
    point_base: np.ndarray,
    pregrasp: list[float],
    flange_hold: list[float],
    home_xyzabc: tuple[float, float, float, float, float, float],
    *,
    flange_standoff_mm: float,
    approach_offset_mm: float,
) -> None:
    gripper_off = _gripper_offset_in_base(home_xyzabc)
    g_pre = np.array(pregrasp[:3], dtype=np.float64) + gripper_off
    g_hold = np.array(flange_hold[:3], dtype=np.float64) + gripper_off
    print(f"P_base cable: {point_base[0]:.3f}, {point_base[1]:.3f}, {point_base[2]:.3f}")
    print(
        f"[motion] 目标=夹具 TCP；停靠退 {flange_standoff_mm:.0f} mm, "
        f"预抓取再退 {approach_offset_mm:.0f} mm（沿 home→P_base）"
    )
    print(
        f"[motion] gripper_offset_flange={CONFIG['gripper_offset_flange_mm']} "
        f"(法兰系 x右 y下 z前)"
    )
    print_pose("pregrasp (flange)   ", pregrasp)
    print_pose("flange_hold         ", flange_hold)
    print_pose("gripper@pregrasp    ", [*g_pre, *pregrasp[3:]])
    print_pose("gripper@hold        ", [*g_hold, *flange_hold[3:]])
    print_pose("gripper@grasp target", [*point_base, *pregrasp[3:]])


def print_pose(name: str, xyzabc: list[float]) -> None:
    print(
        f"{name}: "
        f"{xyzabc[0]:.3f}, {xyzabc[1]:.3f}, {xyzabc[2]:.3f}, "
        f"{xyzabc[3]:.3f}, {xyzabc[4]:.3f}, {xyzabc[5]:.3f}"
    )


# ---------------------------------------------------------------------------
# 机器人辅助
# ---------------------------------------------------------------------------


def connect_robot(robot, dcss, ip: str, arm_index: int) -> None:
    init = robot.connect(ip)
    if init == 0:
        raise RuntimeError("连接失败：端口被占用或无法连接控制器")

    robot.check_error_and_clear(dcss)

    motion_tag = 0
    frame_update = None
    for _ in range(10):
        sub_data = robot.subscribe(dcss)
        serial = sub_data["outputs"][arm_index]["frame_serial"]
        print(f"[motion] frame_serial={serial}")
        if serial != 0 and frame_update != serial:
            motion_tag += 1
            frame_update = serial
        time.sleep(0.01)
    if motion_tag <= 0:
        raise RuntimeError("UDP 数据未刷新，请检查网络/防火墙/是否被其它程序占用")


def enable_position_mode(robot, arm: str, vel_ratio: int, acc_ratio: int) -> None:
    robot.clear_set()
    robot.set_vel_acc(arm=arm, velRatio=vel_ratio, AccRatio=acc_ratio)
    robot.send_cmd()
    robot.send_cmd_wait_response(100)
    time.sleep(0.2)

    robot.clear_set()
    robot.set_state(arm=arm, state=1)
    robot.send_cmd()
    robot.send_cmd_wait_response(100)
    time.sleep(0.5)


def disable_arm(robot, arm: str) -> None:
    robot.clear_set()
    robot.set_state(arm=arm, state=0)
    robot.send_cmd()
    time.sleep(0.3)


def stop_any_traj(robot, arm: str) -> None:
    """停掉残留规划，避免 traj_state 卡在 running / 触发 PVT 异常。"""
    try:
        if hasattr(robot, "stop_pln"):
            robot.stop_pln(arm)
        else:
            # 旧接口名
            if arm == "A":
                robot.robot.OnStopPlnJoint_A()
            else:
                robot.robot.OnStopPlnJoint_B()
        print(f"[motion] stop_pln({arm}) done")
    except Exception as exc:  # noqa: BLE001
        print(f"[motion] stop_pln warning: {exc}")
    time.sleep(0.2)


ARM_ERR_NAMES = {
    1: "总线拓扑异常",
    2: "伺服故障",
    3: "PVT异常",
    4: "请求进位置失败",
    5: "进位置失败",
    6: "请求进扭矩失败",
    7: "进扭矩失败",
    8: "请求上伺服失败",
    9: "上伺服失败",
    10: "请求下伺服失败",
    11: "下伺服失败",
    12: "内部错",
    13: "急停",
}


def format_arm_error(state: int, err: int) -> str:
    err_name = ARM_ERR_NAMES.get(err, f"未知错误码{err}")
    state_name = {
        0: "下伺服",
        1: "位置模式",
        2: "PVT",
        3: "扭矩",
        4: "释放",
        100: "报错态",
    }.get(state, f"state={state}")
    return f"{state_name}, err={err}({err_name})"


def ensure_arm_ready(robot, dcss, arm: str, arm_index: int) -> None:
    """
    笛卡尔规划前必须：停残留轨迹、清错、回到位置模式。
    state=100 表示报错；err=13 为急停（需先在硬件/示教器松开急停）。
    """
    data = robot.subscribe(dcss)
    state = data["states"][arm_index]["cur_state"]
    err = data["states"][arm_index]["err_code"]
    traj = traj_state_value(data["outputs"][arm_index]["traj_state"])
    print(f"[motion] ensure_ready: {format_arm_error(state, err)} traj_state={traj}")

    if traj != 0:
        stop_any_traj(robot, arm)

    if state == 100 or err != 0:
        if err == 13:
            raise RuntimeError(
                "检测到急停(err=13)。请先松开急停按钮/示教器急停，"
                "在上位机确认已恢复后再重新运行程序。"
            )
        print(f"[motion] arm error detected ({format_arm_error(state, err)}), clearing ...")
        robot.clear_error(arm)
        time.sleep(0.3)
        robot.check_error_and_clear(dcss)
        time.sleep(0.2)

    enable_position_mode(robot, arm, CONFIG["vel_ratio"], CONFIG["acc_ratio"])
    time.sleep(0.3)

    data = robot.subscribe(dcss)
    state = data["states"][arm_index]["cur_state"]
    err = data["states"][arm_index]["err_code"]
    traj = traj_state_value(data["outputs"][arm_index]["traj_state"])
    print(f"[motion] after ensure_ready: {format_arm_error(state, err)} traj_state={traj}")
    if state == 100 or err != 0:
        hint = ""
        if err == 13:
            hint = "（急停：请先松开急停再清错）"
        raise RuntimeError(
            f"手臂仍处于错误状态：{format_arm_error(state, err)}{hint}，请在上位机处理后重试"
        )
    if state not in (1, 101):
        print(f"[motion] 警告: 期望位置模式 state=1，当前 state={state}")


def traj_state_value(raw) -> int:
    """Normalize SDK traj_state to int. 0=idle, 1=receiving, 2=received, >=3=running."""
    if raw is None:
        return -1
    if isinstance(raw, (bytes, bytearray)):
        return raw[0] if raw else -1
    if isinstance(raw, str):
        return ord(raw[0]) if raw else -1
    if isinstance(raw, (list, tuple)) and raw:
        return traj_state_value(raw[0])
    try:
        return int(raw)
    except (TypeError, ValueError):
        return -1


def read_fb_joints(robot, dcss, arm_index: int) -> list[float]:
    data = robot.subscribe(dcss)
    fb = data["outputs"][arm_index]["fb_joint_pos"]
    if not fb or len(fb) != 7:
        raise RuntimeError("无法读取当前关节反馈")
    return [float(v) for v in fb]


def xyzabc_from_joints(kk, joints: list[float]) -> list[float]:
    """官方 Demo 做法：当前关节正解 -> xyzabc，作为 movLA 起点。"""
    fk_mat = kk.fk(joints=joints)
    if not fk_mat:
        raise RuntimeError("正运动学失败，无法由当前关节得到笛卡尔位姿")
    pose = kk.mat4x4_to_xyzabc(pose_mat=fk_mat)
    return [float(v) for v in pose]


def wait_joints(
    robot,
    dcss,
    arm_index: int,
    target_joints: list[float],
    tol_deg: float,
    timeout_s: float,
) -> bool:
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        data = robot.subscribe(dcss)
        fb = data["outputs"][arm_index]["fb_joint_pos"]
        if fb and len(fb) == 7 and all(abs(a - b) < tol_deg for a, b in zip(fb, target_joints)):
            return True
        time.sleep(0.05)
    return False


def wait_traj_done(
    robot,
    dcss,
    arm_index: int,
    *,
    start_joints: list[float] | None = None,
    end_joints: list[float] | None = None,
    timeout_s: float = 120.0,
    min_joint_travel_deg: float = 0.5,
) -> bool:
    """
    先等到规划真正进入 running(>=3)，再等到 idle(0)。

    注意：毫米级笛卡尔短位移的关节变化常 < 1°。若仍用“关节已接近终点”
    立即兜底，会在手臂尚未运动时就返回成功（表现为第二次及以后探测“不拔动”）。
    因此仅当规划关节行程足够大，或已经见到过 running 后，才允许关节兜底。
    """
    t0 = time.time()
    seen_running = False
    last_print = 0.0
    planned_travel = None
    if start_joints is not None and end_joints is not None:
        planned_travel = max(abs(a - b) for a, b in zip(start_joints, end_joints))

    while time.time() - t0 < timeout_s:
        data = robot.subscribe(dcss)
        out = data["outputs"][arm_index]
        state = traj_state_value(out["traj_state"])
        now = time.time()
        if now - last_print > 1.0:
            print(
                f"[motion] traj_state={state} "
                f"fb_joints={[round(v, 2) for v in out['fb_joint_pos']]}"
            )
            last_print = now

        if state >= 3:
            seen_running = True
        if seen_running and state == 0:
            return True

        if end_joints is not None:
            fb = out["fb_joint_pos"]
            near_end = bool(
                fb and all(abs(a - b) < CONFIG["joint_tol_deg"] for a, b in zip(fb, end_joints))
            )
            vel = out.get("fb_joint_vel") or []
            low_speed = bool(vel) and all(abs(v) < 1.0 for v in vel)
            # 短关节行程：禁止“一开始就 near_end”的假成功
            travel_ok = planned_travel is None or planned_travel >= min_joint_travel_deg
            if near_end and low_speed and travel_ok and (seen_running or (now - t0) > 0.5):
                print(
                    f"[motion] traj wait fallback: joints near end "
                    f"(planned_travel={planned_travel})"
                )
                return True
        time.sleep(0.01)

    print(f"[motion] traj wait timeout, last seen_running={seen_running}")
    return False


def wait_cart_near(
    robot,
    kk,
    dcss,
    arm_index: int,
    target_xyzabc: list[float],
    *,
    tol_mm: float,
    timeout_s: float,
    sample_callback: Callable[[dict], None] | None = None,
    sample_period_s: float = 0.02,
    sample_gripper=None,
) -> bool:
    """短笛卡尔位移用法兰 FK 到位判断（不依赖关节兜底）。

    ``sample_callback`` 供探测模式使用。回调在每次订阅帧上调用；若回调
    抛出异常，调用方可以停止当前规划后再处理该异常。
    """
    t0 = time.time()
    last_print = 0.0
    period = max(0.005, float(sample_period_s))
    while time.time() - t0 < timeout_s:
        if sample_callback is None:
            pose = read_flange_xyzabc(robot, kk, dcss, arm_index)
        else:
            snapshot = read_probe_feedback(robot, kk, dcss, arm_index, sample_gripper)
            sample_callback(snapshot)
            pose = snapshot["pose_xyzabc"]
        dist = cart_distance_mm(pose, target_xyzabc)
        now = time.time()
        if now - last_print > 0.5:
            print(f"[motion] wait_cart |Δxyz|={dist:.3f} mm (tol={tol_mm:.3f})")
            last_print = now
        if dist <= tol_mm:
            return True
        time.sleep(period)
    return False


def move_joints(robot, dcss, arm: str, arm_index: int, joints: list[float]) -> None:
    robot.clear_set()
    robot.set_joint_cmd_pose(arm=arm, joints=joints)
    # 与官方 Demo 一致，同时发一次 send_cmd，避免个别固件只响应其一
    robot.send_cmd()
    robot.send_cmd_wait_response(100)
    ok = wait_joints(
        robot,
        dcss,
        arm_index,
        joints,
        tol_deg=CONFIG["joint_tol_deg"],
        timeout_s=CONFIG["joint_timeout_s"],
    )
    if not ok:
        raise TimeoutError("等待关节到位超时")


def cart_distance_mm(a: list[float], b: list[float]) -> float:
    return float(np.linalg.norm(np.asarray(a[:3], dtype=np.float64) - np.asarray(b[:3], dtype=np.float64)))


def move_line_cart(
    robot,
    kk,
    dcss,
    *,
    arm: str,
    arm_index: int,
    end_xyzabc: list[float],
    vel: float | None = None,
    acc: float | None = None,
    timeout_s: float | None = None,
    min_distance_mm: float | None = None,
    sample_callback: Callable[[dict], None] | None = None,
    sample_gripper=None,
) -> list[float]:
    """
    从*当前实到关节*直线规划到 end_xyzabc。
    返回运动结束后的反馈关节，供下一段参考。
    若笛卡尔位移过小则跳过（避免 SDK “少于 5 点”报错）。
    """
    ref_joints = read_fb_joints(robot, dcss, arm_index)
    start_xyzabc = xyzabc_from_joints(kk, ref_joints)
    print_pose("start_fk", start_xyzabc)
    print_pose("end_cmd ", end_xyzabc)
    print(f"[motion] ref_joints={[round(v, 3) for v in ref_joints]}")

    skip_eps = float(
        CONFIG.get("min_cart_move_mm", 0.5) if min_distance_mm is None else min_distance_mm
    )
    dist = cart_distance_mm(start_xyzabc, end_xyzabc)
    if dist < skip_eps:
        print(f"[motion] skip cart move: |Δxyz|={dist:.3f} mm < {skip_eps} mm")
        return ref_joints

    use_vel = float(CONFIG["movl_vel"] if vel is None else vel)
    use_acc = float(CONFIG["movl_acc"] if acc is None else acc)
    use_timeout = float(CONFIG.get("probe_timeout_s", 120.0) if timeout_s is None else timeout_s)

    points, pset = kk.movLA(
        start_xyzabc=start_xyzabc,
        end_xyzabc=end_xyzabc,
        ref_joints=ref_joints,
        vel=use_vel,
        acc=use_acc,
        freq_hz=CONFIG["movl_freq_hz"],
    )
    if not pset or not points:
        raise RuntimeError("movLA 规划失败（可能超限或距离过短）")

    print(f"[motion] movLA points={len(points)} vel={use_vel} acc={use_acc} |Δxyz|={dist:.3f} mm")
    print(f"[motion] traj first={[round(v, 3) for v in points[0]]}")
    print(f"[motion] traj last ={[round(v, 3) for v in points[-1]]}")
    planned_joint_travel = max(abs(a - b) for a, b in zip(points[0], points[-1]))
    print(f"[motion] planned joint travel max={planned_joint_travel:.3f} deg")

    # 起点关节应接近当前实到，否则控制器可能拒跑
    start_err = max(abs(a - b) for a, b in zip(points[0], ref_joints))
    print(f"[motion] |traj0 - fb_joints|_max = {start_err:.3f} deg")
    if start_err > 5.0:
        print("[motion] 警告: 规划起点与当前关节偏差较大，控制器可能不执行运动")

    # 官方新接口 run_pln_cart：会检查错误态、等待旧轨迹结束、必要时把 vel 拉满再下发
    if hasattr(robot, "run_pln_cart"):
        ok = robot.run_pln_cart(arm=arm, pset=pset)
        print(f"[motion] run_pln_cart returned {ok}")
        if not ok:
            raise RuntimeError("run_pln_cart 失败（常见原因：手臂错误态/未进位置模式）")
    else:
        ok = robot.setPln_Cart(arm=arm, pset=pset)
        print(f"[motion] setPln_Cart returned {ok}")
    time.sleep(0.05)

    # 毫米级短位移：关节变化常 <1°，必须用法兰到位等待，不能靠关节兜底
    micro_move = planned_joint_travel < 0.5 or dist < 8.0
    if micro_move:
        if sample_callback is not None:
            # 探测段可能只有 0.5 mm，普通动作的 0.6 mm 下限会造成“尚未移动即到位”。
            cart_tol = max(0.15, min(0.6, 0.20 * dist))
        else:
            cart_tol = max(0.6, min(1.5, 0.25 * dist))
        print(f"[motion] micro-move wait by FK (tol={cart_tol:.2f} mm)")
        if not wait_cart_near(
            robot,
            kk,
            dcss,
            arm_index,
            end_xyzabc,
            tol_mm=cart_tol,
            timeout_s=use_timeout,
            sample_callback=sample_callback,
            sample_period_s=1.0 / max(1.0, float(CONFIG.get("probe_sample_hz", 50.0))),
            sample_gripper=sample_gripper,
        ):
            after = read_flange_xyzabc(robot, kk, dcss, arm_index)
            left = cart_distance_mm(after, end_xyzabc)
            raise TimeoutError(
                f"短位移法兰未到位：剩余 |Δxyz|={left:.2f} mm（指令 {dist:.2f} mm）"
            )
    else:
        if not wait_traj_done(
            robot,
            dcss,
            arm_index,
            start_joints=list(points[0]),
            end_joints=list(points[-1]),
            timeout_s=use_timeout,
        ):
            raise TimeoutError("等待笛卡尔规划轨迹结束超时（请看上方 traj_state 日志）")

    return read_fb_joints(robot, dcss, arm_index)


def read_flange_xyzabc(robot, kk, dcss, arm_index: int) -> list[float]:
    return xyzabc_from_joints(kk, read_fb_joints(robot, dcss, arm_index))


class ProbeFeedbackInvalid(RuntimeError):
    """探测过程中无法信任机器人或夹爪反馈。"""


class ProbeStopRequested(RuntimeError):
    """探测反馈达到停止条件，要求中止当前短轨迹。"""

    def __init__(self, reason: str, scores: dict[str, float] | None = None) -> None:
        super().__init__(reason)
        self.reason = reason
        self.scores = scores or {}


_PROBE_SIGNAL_KEYS = (
    "fb_joint_cToq",
    "fb_joint_sToq",
    "est_joint_force",
    "est_cart_fn",
)


def _finite_vector(values, length: int) -> np.ndarray | None:
    try:
        vector = np.asarray(values, dtype=np.float64).reshape(-1)
    except (TypeError, ValueError):
        return None
    if vector.size != length or not np.all(np.isfinite(vector)):
        return None
    return vector


def _as_int(value, default: int = 0) -> int:
    try:
        if isinstance(value, (bytes, bytearray)):
            return int(value[0]) if value else default
        if isinstance(value, str):
            return ord(value[0]) if value else default
        return int(value)
    except (TypeError, ValueError, IndexError):
        return default


def read_probe_feedback(robot, kk, dcss, arm_index: int, gripper=None) -> dict:
    """读取一次位置模式反馈，并计算当前法兰 FK。"""
    try:
        data = robot.subscribe(dcss)
    except Exception as exc:  # noqa: BLE001
        raise ProbeFeedbackInvalid(f"SDK 订阅失败: {exc}") from exc
    try:
        output = data["outputs"][arm_index]
        state_data = data["states"][arm_index]
    except (KeyError, IndexError, TypeError) as exc:
        raise ProbeFeedbackInvalid(f"SDK 反馈结构不完整: {exc}") from exc
    if not isinstance(output, dict) or not isinstance(state_data, dict):
        raise ProbeFeedbackInvalid("SDK 反馈结构类型错误")

    joints = _finite_vector(output.get("fb_joint_pos"), 7)
    if joints is None:
        raise ProbeFeedbackInvalid("fb_joint_pos 无效")
    try:
        pose = xyzabc_from_joints(kk, joints.tolist())
    except Exception as exc:  # noqa: BLE001
        raise ProbeFeedbackInvalid(f"当前关节正解失败: {exc}") from exc

    snapshot = {
        "timestamp": time.time(),
        "state": _as_int(state_data.get("cur_state")),
        "err_code": _as_int(state_data.get("err_code")),
        "traj_state": traj_state_value(output.get("traj_state")),
        "low_speed_flag": bool(_as_int(output.get("low_speed_flag"))),
        "fb_joint_pos": joints,
        "fb_joint_vel": _finite_vector(output.get("fb_joint_vel"), 7),
        "fb_joint_posE": _finite_vector(output.get("fb_joint_posE"), 7),
        "fb_joint_cmd": _finite_vector(output.get("fb_joint_cmd"), 7),
        "fb_joint_cToq": _finite_vector(output.get("fb_joint_cToq"), 7),
        "fb_joint_sToq": _finite_vector(output.get("fb_joint_sToq"), 7),
        "est_joint_force": _finite_vector(output.get("est_joint_force"), 7),
        "est_cart_fn": _finite_vector(output.get("est_cart_fn"), 6),
        "pose_xyzabc": np.asarray(pose, dtype=np.float64),
    }
    if gripper is not None:
        try:
            now = time.monotonic()
            cache_period = 1.0 / max(1.0, float(CONFIG.get("probe_gripper_poll_hz", 10.0)))
            cache_time = float(getattr(gripper, "_probe_feedback_time", 0.0))
            if now - cache_time >= cache_period:
                gripper._probe_feedback_pos = float(gripper.read_pos())
                gripper._probe_feedback_state = _as_int(gripper.read_state())
                gripper._probe_feedback_time = now
            snapshot["gripper_pos"] = getattr(gripper, "_probe_feedback_pos", None)
            snapshot["gripper_state"] = getattr(gripper, "_probe_feedback_state", None)
            if snapshot["gripper_pos"] is None:
                raise RuntimeError("夹爪反馈尚未刷新")
        except Exception as exc:  # noqa: BLE001
            snapshot["gripper_pos"] = None
            snapshot["gripper_state"] = None
            snapshot["gripper_error"] = str(exc)
    else:
        snapshot["gripper_pos"] = None
        snapshot["gripper_state"] = None
    return snapshot


def _capture_probe_samples(
    robot,
    kk,
    dcss,
    *,
    arm_index: int,
    gripper=None,
    duration_s: float,
    callback: Callable[[dict], None] | None = None,
) -> list[dict]:
    """按 SDK 订阅帧采样一段时间，默认约 50 Hz。"""
    period = 1.0 / max(1.0, float(CONFIG.get("probe_sample_hz", 50.0)))
    deadline = time.monotonic() + max(0.0, float(duration_s))
    next_sample = time.monotonic()
    samples: list[dict] = []
    while time.monotonic() < deadline or not samples:
        snapshot = read_probe_feedback(robot, kk, dcss, arm_index, gripper)
        samples.append(snapshot)
        if callback is not None:
            callback(snapshot)
        next_sample += period
        time.sleep(max(0.0, next_sample - time.monotonic()))
        if time.monotonic() >= deadline and samples:
            break
    return samples


def _probe_baseline(samples: list[dict], *, require_gripper: bool = False) -> dict:
    if len(samples) < 3:
        raise ProbeFeedbackInvalid(f"基线采样不足: {len(samples)}")
    for sample in samples:
        if int(sample["state"]) not in (1, 101) or int(sample["err_code"]) != 0:
            raise ProbeFeedbackInvalid(
                f"基线期间机器人状态异常: state={sample['state']} err={sample['err_code']}"
            )

    median: dict[str, np.ndarray] = {}
    mad: dict[str, np.ndarray] = {}
    valid_signal_count: dict[str, int] = {}
    for key in _PROBE_SIGNAL_KEYS:
        vectors = [sample.get(key) for sample in samples]
        vectors = [vector for vector in vectors if vector is not None]
        valid_signal_count[key] = len(vectors)
        if len(vectors) < max(3, int(0.8 * len(samples))):
            continue
        matrix = np.stack(vectors, axis=0)
        center = np.median(matrix, axis=0)
        median[key] = center
        mad[key] = np.median(np.abs(matrix - center), axis=0)

    missing_signals = [key for key in _PROBE_SIGNAL_KEYS if key not in median]
    if missing_signals:
        raise ProbeFeedbackInvalid(f"探测反馈信号持续缺失: {missing_signals}")

    unstable_signals: list[str] = []
    floors = CONFIG.get("probe_fallback_floor", {})
    jump_sigma = float(CONFIG.get("probe_baseline_jump_sigma", 12.0))
    max_outlier_ratio = float(CONFIG.get("probe_baseline_outlier_ratio", 0.2))
    for key, center in median.items():
        vectors = [sample.get(key) for sample in samples if sample.get(key) is not None]
        matrix = np.stack(vectors, axis=0)
        scale = np.maximum(1.4826 * mad[key], float(floors.get(key, 1e-3)))
        outlier = np.max(np.abs(matrix - center) / scale, axis=1) > jump_sigma
        if float(np.mean(outlier)) > max_outlier_ratio:
            unstable_signals.append(key)
    if unstable_signals:
        raise ProbeFeedbackInvalid(f"探测基线不稳定: {unstable_signals}")

    gripper_values = [sample.get("gripper_pos") for sample in samples]
    gripper_values = [float(value) for value in gripper_values if value is not None and np.isfinite(value)]
    if require_gripper and not gripper_values:
        raise ProbeFeedbackInvalid("夹爪反馈无效，无法建立滑线基线")
    return {
        "sample_count": len(samples),
        "median": median,
        "mad": mad,
        "valid_signal_count": valid_signal_count,
        "gripper_pos": float(np.median(gripper_values)) if gripper_values else None,
    }


def _load_probe_calibration() -> dict:
    path = Path(CONFIG.get("probe_calibration_path", ""))
    if not path or not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ProbeFeedbackInvalid(f"无法读取探测标定文件 {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise ProbeFeedbackInvalid(f"探测标定文件格式错误: {path}")
    return data


def _probe_signal_thresholds(baseline: dict, calibration: dict) -> dict[str, np.ndarray | float]:
    """优先使用标定阈值；没有标定时给出仅供记录/保护的基线噪声阈值。"""
    thresholds: dict[str, np.ndarray | float] = {}
    calibrated = calibration.get("signal_thresholds", {})
    disabled = calibration.get("disabled_signals", ())
    if not isinstance(disabled, (list, tuple, set)):
        disabled = ()
    floors = CONFIG.get("probe_fallback_floor", {})
    sigma = float(CONFIG.get("probe_fallback_sigma", 8.0))
    for key in _PROBE_SIGNAL_KEYS:
        if key not in baseline["median"]:
            continue
        if key in disabled:
            # 标定明确认为该反馈无法区分松/紧时，不能回退到未标定阈值，
            # 否则它仍可能在 classify 模式下误触发。
            continue
        value = calibrated.get(key) if isinstance(calibrated, dict) else None
        if value is not None:
            parsed = np.asarray(value, dtype=np.float64).reshape(-1)
            if parsed.size == 0 or not np.all(np.isfinite(parsed)) or np.any(parsed <= 0):
                raise ProbeFeedbackInvalid(f"探测信号阈值无效: {key}={value}")
            if parsed.size == 1:
                thresholds[key] = float(parsed[0])
            else:
                thresholds[key] = parsed
            continue
        center = baseline["median"][key]
        scale = 1.4826 * baseline["mad"][key]
        floor = float(floors.get(key, 1e-3))
        scale = np.maximum(scale, floor)
        thresholds[key] = sigma * scale
    return thresholds


def _probe_signal_scores(snapshot: dict, baseline: dict, thresholds: dict) -> dict[str, float]:
    scores: dict[str, float] = {}
    for key in _PROBE_SIGNAL_KEYS:
        value = snapshot.get(key)
        center = baseline["median"].get(key)
        threshold = thresholds.get(key)
        if value is None or center is None or threshold is None:
            continue
        vector = np.asarray(value, dtype=np.float64).reshape(-1)
        reference = np.asarray(center, dtype=np.float64).reshape(-1)
        if vector.size != reference.size or not np.all(np.isfinite(vector)):
            continue
        delta = np.abs(vector - reference)
        if key == "est_cart_fn":
            delta_value = float(np.linalg.norm((vector - reference)[:3]))
            threshold_value = float(np.max(np.asarray(threshold, dtype=np.float64)))
            scores[key] = delta_value / max(threshold_value, 1e-9)
        else:
            threshold_vector = np.asarray(threshold, dtype=np.float64).reshape(-1)
            if threshold_vector.size == 1:
                threshold_vector = np.full(vector.size, threshold_vector[0], dtype=np.float64)
            if threshold_vector.size != vector.size:
                continue
            scores[key] = float(np.max(delta / np.maximum(threshold_vector, 1e-9)))
    return scores


class _ProbeMonitor:
    def __init__(
        self,
        baseline: dict,
        thresholds: dict,
        gripper=None,
        *,
        required_consecutive: int | None = None,
        axis_index: int | None = None,
        start_axis: float | None = None,
        direction_sign: float = 1.0,
        required_duration_s: float | None = None,
        event_enabled: bool = True,
    ) -> None:
        self.baseline = baseline
        self.thresholds = thresholds
        self.gripper = gripper
        self.samples: list[dict] = []
        self.max_score = 0.0
        self.last_scores: dict[str, float] = {}
        self.consecutive = 0
        self.event_reason = ""
        self.event_scores: dict[str, float] = {}
        self.axis_index = axis_index
        self.start_axis = start_axis
        self.direction_sign = 1.0 if direction_sign >= 0 else -1.0
        self.onset_progress_mm: float | None = None
        self.required_duration_s = (
            None if required_duration_s is None else max(0.0, float(required_duration_s))
        )
        self.event_enabled = bool(event_enabled)
        self.threshold_started_at: float | None = None
        self.required_consecutive = max(
            1,
            int(
                required_consecutive
                if required_consecutive is not None
                else CONFIG.get("probe_event_consecutive", 3)
            ),
        )

    def __call__(self, snapshot: dict) -> None:
        self.samples.append(snapshot)
        state = int(snapshot.get("state", 0))
        err = int(snapshot.get("err_code", 0))
        if state not in (1, 101) or err != 0:
            raise ProbeFeedbackInvalid(f"探测期间机器人状态异常: state={state} err={err}")
        missing = [key for key in self.baseline["median"] if snapshot.get(key) is None]
        if missing:
            raise ProbeFeedbackInvalid(f"探测反馈信号无效: {missing}")

        baseline_gripper = self.baseline.get("gripper_pos")
        gripper_pos = snapshot.get("gripper_pos")
        if baseline_gripper is not None and gripper_pos is None:
            raise ProbeFeedbackInvalid("夹爪反馈无效")
        if baseline_gripper is not None and gripper_pos is not None:
            slip = abs(float(gripper_pos) - float(baseline_gripper))
            if slip > float(CONFIG.get("probe_gripper_slip_pos", 50)):
                raise ProbeFeedbackInvalid(f"夹爪位置变化疑似滑线: Δpos={slip:.1f}")

        scores = _probe_signal_scores(snapshot, self.baseline, self.thresholds)
        self.last_scores = scores
        score = max(scores.values(), default=0.0)
        self.max_score = max(self.max_score, score)
        if not self.event_enabled:
            return
        if score >= 1.0:
            timestamp = float(snapshot.get("timestamp", time.time()))
            if self.consecutive == 0:
                self.threshold_started_at = timestamp
            self.consecutive += 1
        else:
            self.consecutive = 0
            self.threshold_started_at = None
        elapsed = 0.0
        if self.threshold_started_at is not None:
            elapsed = max(
                0.0,
                float(snapshot.get("timestamp", time.time())) - self.threshold_started_at,
            )
        duration_ok = self.required_duration_s is None or elapsed >= self.required_duration_s
        if self.consecutive >= self.required_consecutive and duration_ok:
            self.event_reason = "load_threshold"
            self.event_scores = dict(scores)
            if self.onset_progress_mm is None and self.axis_index is not None:
                pose = snapshot.get("pose_xyzabc")
                try:
                    if self.start_axis is not None and pose is not None:
                        self.onset_progress_mm = max(
                            0.0,
                            self.direction_sign
                            * (float(pose[self.axis_index]) - float(self.start_axis)),
                        )
                except (IndexError, TypeError, ValueError):
                    self.onset_progress_mm = None
            raise ProbeStopRequested(self.event_reason, scores)


def _snapshot_for_json(value):
    if isinstance(value, np.ndarray):
        return value.astype(float).tolist()
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, dict):
        return {str(key): _snapshot_for_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_snapshot_for_json(item) for item in value]
    return value


def _probe_write_log(record: dict) -> None:
    log_dir = Path(CONFIG.get("probe_log_dir", _PROJECT_ROOT / "data" / "probe_runs"))
    try:
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        path = log_dir / f"probe_{stamp}_{int(time.time() * 1000) % 1000:03d}.json"
        path.write_text(
            json.dumps(_snapshot_for_json(record), ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        print(f"[probe] trace saved: {path}")
    except OSError as exc:
        print(f"[probe] trace save warning: {exc}")


def _probe_axis_index() -> int:
    axis = str(CONFIG.get("probe_axis", "y")).lower()
    mapping = {"x": 0, "y": 1, "z": 2}
    if axis not in mapping:
        raise ValueError(f"probe_axis 须为 x/y/z，当前={axis}")
    return mapping[axis]


def _probe_one_segment(
    robot,
    kk,
    dcss,
    *,
    arm: str,
    arm_index: int,
    gripper,
    signed_d_mm: float,
    baseline: dict,
    thresholds: dict,
    load_event_enabled: bool = True,
) -> dict:
    """沿当前实际位姿移动一个探测段，并在运动中监测反馈。"""
    axis_i = _probe_axis_index()
    axis_name = str(CONFIG.get("probe_axis", "y")).upper()
    label = f"+{axis_name}" if signed_d_mm >= 0 else f"-{axis_name}"
    cmd = abs(float(signed_d_mm))
    before_snapshot = read_probe_feedback(robot, kk, dcss, arm_index, gripper)
    before = before_snapshot["pose_xyzabc"]
    target = before.tolist()
    target[axis_i] = float(target[axis_i]) + float(signed_d_mm)
    print(
        f"[probe] {label} segment cmd={signed_d_mm:.2f} mm along base {axis_name}"
    )
    print_pose("probe_before", before)
    print_pose("probe_target", target)
    print(f"[probe] |Δxyz|_cmd={cart_distance_mm(before, target):.3f} mm")

    monitor = _ProbeMonitor(
        baseline,
        thresholds,
        gripper,
        axis_index=axis_i,
        start_axis=float(before[axis_i]),
        direction_sign=signed_d_mm,
        event_enabled=load_event_enabled,
    )
    stop_requested = False
    stop_reason = ""
    try:
        ensure_arm_ready(robot, dcss, arm, arm_index)
        move_line_cart(
            robot,
            kk,
            dcss,
            arm=arm,
            arm_index=arm_index,
            end_xyzabc=target,
            vel=CONFIG["probe_movl_vel"],
            acc=CONFIG["probe_movl_acc"],
            timeout_s=CONFIG["probe_timeout_s"],
            min_distance_mm=0.2,
            sample_callback=monitor,
            sample_gripper=gripper,
        )
    except ProbeStopRequested as exc:
        stop_requested = True
        stop_reason = exc.reason
        print(f"[probe] {label} stop requested: {exc.reason} scores={exc.scores}")
        stop_any_traj(robot, arm)
    except ProbeFeedbackInvalid as exc:
        stop_requested = True
        stop_reason = "feedback_invalid"
        print(f"[probe] {label} feedback invalid: {exc}")
        stop_any_traj(robot, arm)
    except Exception as exc:  # noqa: BLE001
        stop_reason = "motion_exception"
        print(f"[probe] {label} move incomplete: {exc}")
        # 保留异常时的状态/错误码，先判定为 INVALID，再由回停靠流程清错。
        # 如果这里立即 ensure_arm_ready，报错态会被清掉，后面可能误判为低位移 TENSION。
        try:
            stop_any_traj(robot, arm)
        except Exception as stop_exc:  # noqa: BLE001
            print(f"[probe] stop after motion exception warning: {stop_exc}")

    try:
        after_snapshot = read_probe_feedback(robot, kk, dcss, arm_index, gripper)
    except ProbeFeedbackInvalid as exc:
        return {
            "status": "INVALID",
            "reason": f"feedback_invalid_after_move: {exc}",
            "cmd_d": float(signed_d_mm),
            "actual_d": 0.0,
            "progress": 0.0,
            "ratio": 0.0,
            "samples": monitor.samples,
            "max_score": monitor.max_score,
        }
    after = after_snapshot["pose_xyzabc"]
    actual_d = float(after[axis_i] - before[axis_i])
    if signed_d_mm >= 0:
        progress = max(0.0, actual_d)
    else:
        progress = max(0.0, -actual_d)
    ratio = progress / cmd if cmd > 1e-6 else 0.0

    dwell_samples: list[dict] = []
    dwell_event = False
    dwell_monitor = _ProbeMonitor(
        baseline,
        thresholds,
        gripper,
        axis_index=axis_i,
        start_axis=float(after[axis_i]),
        direction_sign=signed_d_mm,
        required_consecutive=int(CONFIG.get("probe_event_consecutive", 3)),
        required_duration_s=float(CONFIG.get("probe_event_persist_s", 0.2)),
        event_enabled=load_event_enabled,
    )
    try:
        dwell_samples = _capture_probe_samples(
            robot,
            kk,
            dcss,
            arm_index=arm_index,
            gripper=gripper,
            duration_s=CONFIG.get("probe_dwell_s", 0.3),
            callback=dwell_monitor,
        )
    except ProbeStopRequested as exc:
        dwell_event = True
        stop_requested = True
        stop_reason = exc.reason
        print(f"[probe] {label} dwell load persists: scores={exc.scores}")
    except ProbeFeedbackInvalid as exc:
        stop_requested = True
        stop_reason = "feedback_invalid"
        print(f"[probe] {label} dwell feedback invalid: {exc}")

    samples = list(monitor.samples) + list(dwell_monitor.samples)
    max_score = max(monitor.max_score, dwell_monitor.max_score)
    signal_scores = dict(monitor.last_scores)
    for key, value in dwell_monitor.last_scores.items():
        signal_scores[key] = max(signal_scores.get(key, 0.0), value)
    movement_load_event = stop_reason == "load_threshold"
    if dwell_event:
        onset_progress = cmd
    elif monitor.onset_progress_mm is not None:
        onset_progress = min(cmd, monitor.onset_progress_mm)
    else:
        onset_progress = None
    if stop_requested and stop_reason == "feedback_invalid":
        status = "INVALID"
    elif dwell_event:
        status = "TENSION"
    elif movement_load_event:
        status = "AMBIGUOUS"
        stop_reason = "load_not_persistent"
    elif stop_reason == "motion_exception":
        state = int(after_snapshot.get("state", 0))
        err = int(after_snapshot.get("err_code", 0))
        if state not in (1, 101) or err != 0:
            status = "INVALID"
            stop_reason = "feedback_invalid"
        elif ratio < float(CONFIG.get("probe_motion_min_ratio", 0.5)):
            status = "TENSION"
            stop_reason = "motion_stall"
        else:
            status = "AMBIGUOUS"
    elif ratio < float(CONFIG.get("probe_motion_min_ratio", 0.5)):
        status = "AMBIGUOUS"
        stop_reason = "low_motion_ratio"
    else:
        status = "FREE"
        stop_reason = "segment_complete"

    print(
        f"[probe] {label} actual_d={actual_d:.2f} mm "
        f"progress={progress:.2f}/{cmd:.2f} ratio={ratio:.2f} status={status}"
    )
    return {
        "status": status,
        "reason": stop_reason,
        "label": label,
        "cmd_d": float(signed_d_mm),
        "actual_d": actual_d,
        "progress": progress,
        "ratio": ratio,
        "max_score": max_score,
        "signal_scores": signal_scores,
        "onset_progress_mm": onset_progress,
        "samples": samples,
    }


def classify_probe_directions(
    direction_records: list[dict],
    *,
    calibration: dict,
    mode: str,
) -> tuple[str, str]:
    """按方向事件综合 verdict，并返回原因。"""
    statuses = [record.get("status") for record in direction_records]

    # 线缆一端固定、另一端可能自由；任一方向确认自由即可判定未接入开关。
    # 反馈无效优先级最高，避免用不可信的 FREE 覆盖安全故障。
    if "INVALID" in statuses:
        return "unknown", "ambiguous_or_invalid"

    # 一个方向可能先完成若干自由分段、随后才耗尽松弛并出现 TENSION。
    # 按线缆语义，只要该方向曾经出现过 FREE，就已经证明开关端是自由的。
    def has_free_segment(record: dict) -> bool:
        if record.get("status") == "FREE" or record.get("free_segment_count", 0) > 0:
            return True
        return any(
            segment.get("status") == "FREE"
            for segment in record.get("segments", [])
        )

    if any(has_free_segment(record) for record in direction_records):
        return "loose", "free_direction"

    # 只有两个方向都确认受阻，才能判断线缆已接入开关。
    if len(direction_records) >= 2 and all(status == "TENSION" for status in statuses):
        return "tight", "both_blocked"

    if "AMBIGUOUS" in statuses:
        return "unknown", "ambiguous_or_invalid"
    if len(direction_records) < 2:
        return "unknown", "incomplete_probe"
    return "unknown", "incomplete_probe"


def classify_loose_result(up: dict, down: dict) -> str:
    """兼容旧调用方：把旧的 move_ok/ratio 结果映射到新分类器。"""
    records: list[dict] = []
    for item in (up, down):
        if "status" in item:
            records.append(item)
            continue
        if not bool(item.get("move_ok", False)):
            status = "TENSION"
        elif float(item.get("ratio", 0.0)) >= 0.70:
            status = "FREE"
        else:
            status = "AMBIGUOUS"
        records.append({"status": status})
    verdict, _ = classify_probe_directions(
        records,
        calibration={"max_expected_slack_mm": sum(CONFIG.get("probe_step_schedule_mm", ()))},
        mode="classify",
    )
    return verdict


def _return_to_pose(
    robot,
    kk,
    dcss,
    *,
    arm: str,
    arm_index: int,
    xyzabc: list[float],
    label: str,
) -> None:
    ensure_arm_ready(robot, dcss, arm, arm_index)
    try:
        move_line_cart(
            robot,
            kk,
            dcss,
            arm=arm,
            arm_index=arm_index,
            end_xyzabc=xyzabc,
            vel=CONFIG["probe_movl_vel"],
            acc=CONFIG["probe_movl_acc"],
            timeout_s=CONFIG["probe_timeout_s"],
        )
    except Exception as exc:  # noqa: BLE001
        print(f"[probe] {label} warning: {exc}")
        ensure_arm_ready(robot, dcss, arm, arm_index)


def run_z_loose_probe(
    robot,
    kk,
    dcss,
    *,
    arm: str,
    arm_index: int,
    hold_xyzabc: list[float],
    gripper=None,
) -> str:
    """位置模式下双向分段探测；保留旧函数名供 full_cycle/UI 调用。"""
    schedule = tuple(float(value) for value in CONFIG.get("probe_step_schedule_mm", ()))
    if not schedule or any(value <= 0 for value in schedule):
        raise ValueError("probe_step_schedule_mm 必须是正数序列")
    max_distance = float(CONFIG.get("probe_mm", sum(schedule)))
    if abs(sum(schedule) - max_distance) > 1e-6:
        print(
            f"[probe] warning: probe_mm={max_distance:g} 与 step schedule 总和 "
            f"{sum(schedule):g} 不一致，按 schedule 执行"
        )
    up_sign = float(CONFIG.get("probe_up_sign", -1))
    axis_name = str(CONFIG.get("probe_axis", "y")).upper()
    hold_actual = read_flange_xyzabc(robot, kk, dcss, arm_index)
    mode = str(CONFIG.get("probe_mode", "record")).lower()
    if mode not in ("record", "classify"):
        raise ValueError("probe_mode 必须为 record 或 classify")
    print(
        f"[probe] start segmented probe ±{sum(schedule):g} mm along base {axis_name} "
        f"(up_sign={up_sign:g}, speed={CONFIG['probe_movl_vel']:g} mm/s, mode={mode})"
    )
    print_pose("probe_hold_planned", hold_xyzabc)
    print_pose("probe_hold_actual ", hold_actual)
    print(
        f"[probe] planned vs actual |Δxyz|="
        f"{cart_distance_mm(hold_xyzabc, hold_actual):.3f} mm"
    )

    baseline_samples: list[dict] = []
    try:
        baseline_samples = _capture_probe_samples(
            robot,
            kk,
            dcss,
            arm_index=arm_index,
            gripper=gripper,
            duration_s=CONFIG.get("probe_baseline_s", 0.5),
        )
        baseline = _probe_baseline(baseline_samples, require_gripper=gripper is not None)
    except ProbeFeedbackInvalid as exc:
        print(f"[probe] baseline invalid: {exc}")
        _probe_write_log(
            {
                "schema_version": 1,
                "timestamp": time.time(),
                "mode": mode,
                "axis": axis_name,
                "step_schedule_mm": schedule,
                "max_distance_mm": max_distance,
                "hold_planned": hold_xyzabc,
                "hold_actual": hold_actual,
                "baseline_samples": baseline_samples,
                "error": f"baseline_invalid: {exc}",
                "verdict": "unknown",
            }
        )
        return "unknown"

    try:
        calibration = _load_probe_calibration()
    except ProbeFeedbackInvalid as exc:
        print(f"[probe] calibration invalid: {exc}")
        calibration = {}
    try:
        thresholds = _probe_signal_thresholds(baseline, calibration)
    except ProbeFeedbackInvalid as exc:
        print(f"[probe] calibration thresholds invalid: {exc}")
        _probe_write_log(
            {
                "schema_version": 1,
                "timestamp": time.time(),
                "mode": mode,
                "axis": axis_name,
                "step_schedule_mm": schedule,
                "max_distance_mm": max_distance,
                "hold_planned": hold_xyzabc,
                "hold_actual": hold_actual,
                "baseline": baseline,
                "error": f"threshold_invalid: {exc}",
                "verdict": "unknown",
            }
        )
        return "unknown"
    print(
        f"[probe] baseline samples={baseline['sample_count']} "
        f"signals={sorted(baseline['median'])} "
        f"calibration={'yes' if calibration else 'no'}"
    )
    if mode == "classify" and not calibration:
        print("[probe] warning: 未找到标定文件；无受力时将保持 unknown")
    if mode == "record":
        print(
            "[probe] record mode: 不产生自动 verdict；回退阈值仅用于明显受力保护，"
            f"load_stop={bool(CONFIG.get('probe_record_load_stop', True))}"
        )

    directions: list[dict] = []
    for direction_index, direction_sign in enumerate((up_sign, -up_sign), start=1):
        direction_label = f"{'+' if direction_sign >= 0 else '-'}{axis_name}"
        direction_record = {
            "direction_index": direction_index,
            "direction": direction_label,
            "signed_axis": direction_sign,
            "segments": [],
            "status": "FREE",
            "free_segment_count": 0,
            "free_progress_mm": 0.0,
            "cumulative_cmd_mm": 0.0,
            "cumulative_actual_mm": 0.0,
        }
        for segment_index, step in enumerate(schedule, start=1):
            signed_step = direction_sign * step
            segment_cmd_start = direction_record["cumulative_cmd_mm"]
            try:
                result = _probe_one_segment(
                    robot,
                    kk,
                    dcss,
                    arm=arm,
                    arm_index=arm_index,
                    gripper=gripper,
                    signed_d_mm=signed_step,
                    baseline=baseline,
                    thresholds=thresholds,
                    load_event_enabled=(
                        mode == "classify" or bool(CONFIG.get("probe_record_load_stop", True))
                    ),
                )
            except ProbeFeedbackInvalid as exc:
                print(f"[probe] {direction_label} segment feedback invalid: {exc}")
                result = {
                    "status": "INVALID",
                    "reason": f"feedback_invalid: {exc}",
                    "label": direction_label,
                    "cmd_d": float(signed_step),
                    "actual_d": 0.0,
                    "progress": 0.0,
                    "ratio": 0.0,
                    "samples": [],
                }
            result["segment_index"] = segment_index
            direction_record["segments"].append(result)
            direction_record["cumulative_cmd_mm"] += step
            direction_record["cumulative_actual_mm"] += float(result.get("progress", 0.0))
            status = result.get("status", "INVALID")
            if status == "FREE":
                direction_record["free_segment_count"] += 1
                direction_record["free_progress_mm"] += float(result.get("progress", 0.0))
            if status != "FREE":
                direction_record["status"] = status
                direction_record["reason"] = result.get("reason", "")
                onset_progress = result.get("onset_progress_mm")
                if onset_progress is None:
                    onset_progress = step
                direction_record["onset_distance_mm"] = (
                    segment_cmd_start + min(float(step), max(0.0, float(onset_progress)))
                )
                break

        _return_to_pose(
            robot,
            kk,
            dcss,
            arm=arm,
            arm_index=arm_index,
            xyzabc=hold_actual,
            label=f"return hold after {direction_label}",
        )
        directions.append(direction_record)
        if direction_record["status"] == "INVALID":
            # 反馈异常时停止整个探测，不能再使用后续方向的结果覆盖故障。
            break

    provisional, reason = classify_probe_directions(
        directions,
        calibration=calibration,
        mode=mode,
    )
    verdict = provisional if mode == "classify" else "unknown"
    record = {
        "schema_version": 1,
        "timestamp": time.time(),
        "mode": mode,
        "axis": axis_name,
        "step_schedule_mm": schedule,
        "max_distance_mm": max_distance,
        "hold_planned": hold_xyzabc,
        "hold_actual": hold_actual,
        "baseline": baseline,
        "thresholds": thresholds,
        "directions": directions,
        "provisional_verdict": provisional,
        "provisional_reason": reason,
        "verdict": verdict,
    }
    _probe_write_log(record)
    print(
        f"[probe] provisional={provisional} reason={reason} "
        f"verdict={verdict} mode={mode}"
    )
    return verdict


def init_kine(kk):
    config_path = str(CONFIG["kine_config"])
    ini_result = kk.load_config(arm_type=CONFIG["arm_type"], config_path=config_path)
    print(f"[motion] load_config: {config_path}")
    idx = CONFIG["arm_type"]
    ok = kk.initial_kine(
        robot_type=ini_result["TYPE"][idx],
        dh=ini_result["DH"][idx],
        pnva=ini_result["PNVA"][idx],
        j67=ini_result["BD"][idx],
    )
    if not ok:
        raise RuntimeError("initial_kine 失败")
    return ini_result


def maybe_confirm(message: str) -> None:
    if not CONFIG["require_enter_before_move"]:
        return
    input(f"{message}\n按回车继续，Ctrl+C 取消...")


# ---------------------------------------------------------------------------
# 视觉取点
# ---------------------------------------------------------------------------


def acquire_point_camera_mm() -> np.ndarray:
    if not CONFIG["use_live_vision"]:
        point = np.asarray(CONFIG["fallback_point_camera_mm"], dtype=np.float64)
        print(f"[motion] 使用缓存 P_camera: {point}")
        return point

    import cv2

    from vision.vision_runtime import (
        RealSenseCamera,
        WireSegmenter,
        draw_selection_preview,
        estimate_camera_point_from_mask,
        select_instance,
    )
    from vision import vision_runtime as vision_mod

    segmenter = WireSegmenter(
        vision_mod.CONFIG["model_path"],
        device=vision_mod.CONFIG["device"],
        conf=vision_mod.CONFIG["conf"],
    )
    camera = RealSenseCamera(
        width=vision_mod.CONFIG["color_width"],
        height=vision_mod.CONFIG["color_height"],
        fps=vision_mod.CONFIG["fps"],
        depth_width=vision_mod.CONFIG["depth_width"],
        depth_height=vision_mod.CONFIG["depth_height"],
    )
    window = "motion vision | green=selected | Enter=OK | Esc=cancel"
    try:
        camera.start()
        frames = None
        for _ in range(10):
            frames = camera.wait_for_frames()

        instances = segmenter.predict(frames.color_bgr)
        selected = select_instance(
            instances,
            strategy=vision_mod.CONFIG["select_strategy"],
            image_shape=frames.color_bgr.shape[:2],
        )
        if selected is None:
            preview = draw_selection_preview(
                frames.color_bgr,
                instances,
                None,
                None,
                strategy=vision_mod.CONFIG["select_strategy"],
            )
            if CONFIG.get("show_vision_preview", True):
                cv2.namedWindow(window, cv2.WINDOW_NORMAL)
                cv2.imshow(window, preview)
                print("[motion] 未检测到线缆，窗口按任意键关闭后将中止")
                cv2.waitKey(0)
                cv2.destroyWindow(window)
            raise RuntimeError("视觉未得到有效线缆点")

        camera_point = estimate_camera_point_from_mask(
            selected.mask,
            frames.depth_m,
            frames.color_intrinsics,
            min_depth_m=vision_mod.CONFIG["min_depth_m"],
            max_depth_m=vision_mod.CONFIG["max_depth_m"],
        )
        if camera_point is None:
            raise RuntimeError("选中线缆无有效深度")

        preview = draw_selection_preview(
            frames.color_bgr,
            instances,
            selected,
            camera_point,
            strategy=vision_mod.CONFIG["select_strategy"],
        )
        print(
            f"[motion] vision selected conf={selected.confidence:.3f} "
            f"among {len(instances)} instance(s); "
            f"pixel=({camera_point.u},{camera_point.v}) "
            f"P_camera={camera_point.point_camera_mm}"
        )

        if CONFIG.get("show_vision_preview", True):
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)
            cv2.imshow(window, preview)
            print("[motion] 请确认绿色高亮是否为目标线缆：Enter/Space=确认，Esc=取消")
            while True:
                key = cv2.waitKey(50) & 0xFF
                if key in (13, 32):
                    break
                if key in (27, ord("q")):
                    cv2.destroyWindow(window)
                    raise RuntimeError("用户取消了当前选中的线缆目标")
            cv2.destroyWindow(window)

        return camera_point.point_camera_mm.copy()
    finally:
        camera.stop()
        try:
            cv2.destroyAllWindows()
        except Exception:  # noqa: BLE001
            pass


def camera_to_base(point_camera_mm: np.ndarray) -> np.ndarray:
    from transform.coordinate_transform import camera_point_to_base_with_fixed_home

    point_base, _, _ = camera_point_to_base_with_fixed_home(point_camera_mm)
    print(f"[motion] P_base={point_base}")
    return point_base


def execute_full_cycle_from_camera_point(
    robot,
    kk,
    dcss,
    gripper,
    point_camera_mm: np.ndarray,
    *,
    skip_confirm: bool = False,
) -> str:
    """
    使用已给定的 P_camera 执行 full_cycle 抓取+探测（不重新视觉、不连/断臂）。
    逻辑与 run_with_robot(full_cycle=True) 中抓取段一致。
    """
    arm = CONFIG["arm"]
    arm_index = CONFIG["arm_index"]
    home_abc = list(CONFIG["home_flange_xyzabc"][3:])

    point_camera = np.asarray(point_camera_mm, dtype=np.float64).reshape(3)
    point_base = camera_to_base(point_camera)

    fb = read_fb_joints(robot, dcss, arm_index)
    fk_now = xyzabc_from_joints(kk, fb)
    pregrasp, flange_hold, _ = build_approach_poses(
        point_base,
        tuple(fk_now),
        flange_standoff_mm=CONFIG["flange_standoff_mm"],
        approach_offset_mm=CONFIG["approach_offset_mm"],
    )
    pregrasp[3:] = list(home_abc)
    flange_hold[3:] = list(home_abc)
    _print_approach_summary(
        point_base,
        pregrasp,
        flange_hold,
        CONFIG["home_flange_xyzabc"],
        flange_standoff_mm=CONFIG["flange_standoff_mm"],
        approach_offset_mm=CONFIG["approach_offset_mm"],
    )

    ensure_arm_ready(robot, dcss, arm, arm_index)
    if not skip_confirm:
        maybe_confirm("[motion] 即将直线运动到预抓取位（请确认周围安全）")
    move_line_cart(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        end_xyzabc=pregrasp,
    )
    print("[motion] arrived pregrasp")

    print("[motion] moving to flange_hold (then grip + probe) ...")
    ensure_arm_ready(robot, dcss, arm, arm_index)
    move_line_cart(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        end_xyzabc=flange_hold,
    )
    print("[motion] arrived flange_hold")
    time.sleep(0.5)

    if gripper is not None:
        print("[gripper] closing jaws ...")
        gripper.close_jaws()
    else:
        print("[motion] use_gripper=False，跳过夹紧")

    print(
        f"[motion] probe along base {CONFIG.get('probe_axis', 'y').upper()} "
        f"steps={CONFIG.get('probe_step_schedule_mm')} "
        f"mode={CONFIG.get('probe_mode')}"
    )
    verdict = run_z_loose_probe(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        hold_xyzabc=flange_hold,
        gripper=gripper,
    )
    print(f"[motion] cable looseness verdict: {verdict}")

    if gripper is not None:
        print("[gripper] release to open_pos after probe")
        gripper.open_jaws()

    # 回程按去程逆序：停靠 → 预抓取 → 初始位（笛卡尔），避免从停靠直接关节回零扫到电气柜
    print("[motion] return path: hold → pregrasp → home (cart reverse of approach)")
    ensure_arm_ready(robot, dcss, arm, arm_index)
    move_line_cart(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        end_xyzabc=flange_hold,
    )
    print("[motion] returned hold")

    ensure_arm_ready(robot, dcss, arm, arm_index)
    move_line_cart(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        end_xyzabc=pregrasp,
    )
    print("[motion] returned pregrasp")

    ensure_arm_ready(robot, dcss, arm, arm_index)
    move_line_cart(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        end_xyzabc=list(CONFIG["home_flange_xyzabc"]),
    )
    # 再用示教关节锁一次，消除笛卡尔到位误差
    ensure_arm_ready(robot, dcss, arm, arm_index)
    move_joints(robot, dcss, arm, arm_index, list(CONFIG["home_joints_deg"]))
    time.sleep(0.3)
    print(f"[motion] full_cycle done, verdict={verdict}")
    return verdict


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------


def run_dry() -> None:
    _ensure_import_paths()
    _print_hand_eye_session()
    point_camera = np.asarray(CONFIG["fallback_point_camera_mm"], dtype=np.float64)
    if CONFIG["use_live_vision"]:
        point_camera = acquire_point_camera_mm()
    point_base = camera_to_base(point_camera)
    pregrasp, flange_hold, _ = build_approach_poses(
        point_base,
        CONFIG["home_flange_xyzabc"],
        flange_standoff_mm=CONFIG["flange_standoff_mm"],
        approach_offset_mm=CONFIG["approach_offset_mm"],
    )
    print("[motion] dry_run 仅打印，不连接机械臂")
    print_pose("home       ", list(CONFIG["home_flange_xyzabc"]))
    _print_approach_summary(
        point_base,
        pregrasp,
        flange_hold,
        CONFIG["home_flange_xyzabc"],
        flange_standoff_mm=CONFIG["flange_standoff_mm"],
        approach_offset_mm=CONFIG["approach_offset_mm"],
    )


def run_with_robot(full_cycle: bool) -> None:
    _ensure_import_paths()
    _print_hand_eye_session()
    from SDK_PYTHON.fx_kine import Marvin_Kine
    from SDK_PYTHON.fx_robot import DCSS, Marvin_Robot

    try:
        from motion.dh_gripper import DhPgeGripper
    except ImportError:  # 直接在 motion/ 下运行脚本时
        from dh_gripper import DhPgeGripper

    arm = CONFIG["arm"]
    arm_index = CONFIG["arm_index"]
    home_joints = list(CONFIG["home_joints_deg"])
    home_xyzabc = list(CONFIG["home_flange_xyzabc"])

    robot = Marvin_Robot()
    dcss = DCSS()
    kk = Marvin_Kine()
    kk.log_switch(0)
    gripper: DhPgeGripper | None = None

    try:
        print(f"[motion] connecting {CONFIG['robot_ip']} arm={arm} ...")
        connect_robot(robot, dcss, CONFIG["robot_ip"], arm_index)
        robot.log_switch("1")
        robot.local_log_switch("1")
        enable_position_mode(robot, arm, CONFIG["vel_ratio"], CONFIG["acc_ratio"])
        init_kine(kk)

        if CONFIG.get("use_gripper", False):
            gripper = DhPgeGripper(
                port=CONFIG["gripper_port"],
                force=CONFIG["gripper_force"],
                vel=CONFIG["gripper_vel"],
                open_pos=CONFIG["gripper_open_pos"],
                close_pos=CONFIG["gripper_close_pos"],
                settle_s=CONFIG["gripper_settle_s"],
            )
            gripper.connect()
            print("[gripper] open jaws to open_pos (~22%) before approach")
            gripper.open_jaws()

        print("[motion] moving to home joints ...")
        ensure_arm_ready(robot, dcss, arm, arm_index)
        move_joints(robot, dcss, arm, arm_index, home_joints)
        time.sleep(0.5)
        fb_home = read_fb_joints(robot, dcss, arm_index)
        fk_home = xyzabc_from_joints(kk, fb_home)
        print(f"[motion] fb_home_joints={[round(v, 3) for v in fb_home]}")
        print_pose("fk_home ", fk_home)
        print_pose("taught_home", home_xyzabc)

        print("[motion] acquiring vision ...")
        point_camera = acquire_point_camera_mm()

        if not full_cycle:
            point_base = camera_to_base(point_camera)
            pregrasp, flange_hold, _ = build_approach_poses(
                point_base,
                tuple(fk_home),
                flange_standoff_mm=CONFIG["flange_standoff_mm"],
                approach_offset_mm=CONFIG["approach_offset_mm"],
            )
            pregrasp[3:] = list(CONFIG["home_flange_xyzabc"][3:])
            flange_hold[3:] = list(CONFIG["home_flange_xyzabc"][3:])
            _print_approach_summary(
                point_base,
                pregrasp,
                flange_hold,
                CONFIG["home_flange_xyzabc"],
                flange_standoff_mm=CONFIG["flange_standoff_mm"],
                approach_offset_mm=CONFIG["approach_offset_mm"],
            )
            ensure_arm_ready(robot, dcss, arm, arm_index)
            maybe_confirm("[motion] 即将直线运动到预抓取位（请确认周围安全）")
            move_line_cart(
                robot,
                kk,
                dcss,
                arm=arm,
                arm_index=arm_index,
                end_xyzabc=pregrasp,
            )
            print("[motion] arrived pregrasp")
            print("[motion] run_mode=to_pregrasp_only，已停止在预抓取位。")
            print("[motion] 请人工确认位置；确认无后可改 CONFIG['run_mode']='full_cycle'")
            maybe_confirm("[motion] 按回车将返回初始观测位并下使能")
            ensure_arm_ready(robot, dcss, arm, arm_index)
            move_line_cart(
                robot,
                kk,
                dcss,
                arm=arm,
                arm_index=arm_index,
                end_xyzabc=fk_home,
            )
            return

        execute_full_cycle_from_camera_point(
            robot,
            kk,
            dcss,
            gripper,
            point_camera,
            skip_confirm=False,
        )
    finally:
        if gripper is not None:
            try:
                # 异常退出也尽量松开，避免夹住线缆离开
                if gripper.connected:
                    print("[gripper] finally: open jaws")
                    gripper.open_jaws()
            except Exception as exc:  # noqa: BLE001
                print(f"[gripper] finally open warning: {exc}")
            try:
                gripper.close_port()
            except Exception as exc:  # noqa: BLE001
                print(f"[gripper] finally close warning: {exc}")
        try:
            disable_arm(robot, arm)
        except Exception as exc:  # noqa: BLE001
            print(f"[motion] disable warning: {exc}")
        try:
            robot.release_robot()
        except Exception as exc:  # noqa: BLE001
            print(f"[motion] release warning: {exc}")
        print("[motion] robot released")


def main() -> None:
    _ensure_import_paths()
    mode = CONFIG["run_mode"]
    print(f"[motion] run_mode={mode}")
    print("[motion] 下发法兰位姿；目标为夹具 TCP 对准 P_base。")
    print(f"[motion] gripper_offset_flange={CONFIG['gripper_offset_flange_mm']}")
    print(
        f"[motion] flange_standoff={CONFIG['flange_standoff_mm']}mm, "
        f"approach_offset={CONFIG['approach_offset_mm']}mm"
    )
    print(
        f"[motion] gripper use={CONFIG.get('use_gripper')} "
        f"port={CONFIG.get('gripper_port')} "
        f"open={CONFIG.get('gripper_open_pos')} close={CONFIG.get('gripper_close_pos')}"
    )
    print(
        f"[motion] probe axis={CONFIG.get('probe_axis')} "
        f"up_sign={CONFIG.get('probe_up_sign')} "
        f"steps={CONFIG.get('probe_step_schedule_mm')} "
        f"speed={CONFIG.get('probe_movl_vel')}mm/s "
        f"mode={CONFIG.get('probe_mode')}"
    )
    if mode == "dry_run":
        run_dry()
        return
    if mode == "to_pregrasp_only":
        run_with_robot(full_cycle=False)
        return
    if mode == "full_cycle":
        run_with_robot(full_cycle=True)
        return
    raise ValueError(f"未知 run_mode: {mode}")


if __name__ == "__main__":
    main()
