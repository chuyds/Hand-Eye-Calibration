"""抓取策略与运动。

流程
----
1. 连接右臂 B +（可选）大寰夹爪 COM
2. 夹爪开到 open_pos（约 22%，避免碰邻线）
3. 关节到初始观测位 → 视觉 → P_base
4. 预抓取 → 停靠位
5. full_cycle：夹紧 → 基座竖直（Y，先上后下）各 probe_mm → 判松紧
   → 松开 → 回停靠 → 沿去程直线回预抓取 → 直线回初始位
6. 下使能、关夹爪串口

末端约定：控制器仍下发法兰 xyzabc；代码用 gripper_offset_flange_mm 换算夹具 TCP。
松紧探测说明见 motion/CABLE_LOOSE_PROBE.md。
"""

from __future__ import annotations

import sys
import time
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
    "gripper_open_pos": 220,  # ~22%，多线间距约 5 mm，禁止用 1000 全开
    "gripper_close_pos": 0,
    "gripper_settle_s": 1.0,
    # --- 基座竖直方向松紧探测（full_cycle）---
    # 与法兰约定一致（ABC≈0）：基座 x右 y下 z前 → 竖直上下用 Y，不是 Z（Z 是前后）
    "probe_mm": 3.0,
    "probe_axis": "y",  # "x" | "y" | "z"
    "probe_up_sign": -1,  # 先上：沿轴乘此符号（Y 向下故上为 -1）
    "probe_movl_vel": 15.0,  # mm/s，探测用更慢
    "probe_movl_acc": 15.0,
    "probe_loose_ratio": 0.70,  # 实际/指令 ≥ 此值视为该向“能拔动”
    "probe_tight_ratio": 0.30,  # 实际/指令 ≤ 此值视为该向“卡住”
    "probe_timeout_s": 30.0,
    "min_cart_move_mm": 0.5,  # 更短的笛卡尔位移直接跳过，避免 SDK 报点数不足
    # --- 运行模式 ---
    # "dry_run"            : 只算位姿并打印，不连臂
    # "to_pregrasp_only"   : 回零+视觉+到预抓取，然后回初始位（夹爪保持 open_pos）
    # "full_cycle"         : 停靠→夹紧→Z上下探测→松开→停靠→初始位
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
) -> bool:
    """短笛卡尔位移用法兰 FK 到位判断（不依赖关节兜底）。"""
    t0 = time.time()
    last_print = 0.0
    while time.time() - t0 < timeout_s:
        pose = read_flange_xyzabc(robot, kk, dcss, arm_index)
        dist = cart_distance_mm(pose, target_xyzabc)
        now = time.time()
        if now - last_print > 0.5:
            print(f"[motion] wait_cart |Δxyz|={dist:.3f} mm (tol={tol_mm:.3f})")
            last_print = now
        if dist <= tol_mm:
            return True
        time.sleep(0.02)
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


def _probe_axis_index() -> int:
    axis = str(CONFIG.get("probe_axis", "y")).lower()
    mapping = {"x": 0, "y": 1, "z": 2}
    if axis not in mapping:
        raise ValueError(f"probe_axis 须为 x/y/z，当前={axis}")
    return mapping[axis]


def _probe_one_axis(
    robot,
    kk,
    dcss,
    *,
    arm: str,
    arm_index: int,
    base_xyzabc: list[float],
    signed_d_mm: float,
) -> dict[str, float | bool | str]:
    """
    从 base_xyzabc（通常为实到停靠）沿探测轴移动 signed_d_mm。
    默认轴为基座 Y（竖直）：上为负 Y，下为正 Y（Y 向下、Z 向前）。
    """
    axis_i = _probe_axis_index()
    axis_name = str(CONFIG.get("probe_axis", "y")).upper()
    label = f"+{axis_name}" if signed_d_mm >= 0 else f"-{axis_name}"
    cmd = abs(float(signed_d_mm))
    before = read_flange_xyzabc(robot, kk, dcss, arm_index)
    target = list(base_xyzabc)
    target[axis_i] = float(base_xyzabc[axis_i]) + float(signed_d_mm)
    print(
        f"[probe] {label} cmd={signed_d_mm:.2f} mm along base {axis_name} "
        f"(absolute from hold)"
    )
    print_pose("probe_before", before)
    print_pose("probe_target", target)
    print(f"[probe] |Δxyz|_cmd={cart_distance_mm(before, target):.3f} mm")

    move_ok = True
    err_msg = ""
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
        )
    except Exception as exc:  # noqa: BLE001
        move_ok = False
        err_msg = str(exc)
        print(f"[probe] {label} move incomplete: {exc}")
        try:
            ensure_arm_ready(robot, dcss, arm, arm_index)
        except Exception as clear_exc:  # noqa: BLE001
            print(f"[probe] clear after fail warning: {clear_exc}")

    after = read_flange_xyzabc(robot, kk, dcss, arm_index)
    actual_d = float(after[axis_i] - before[axis_i])
    if signed_d_mm >= 0:
        progress = max(0.0, actual_d)
    else:
        progress = max(0.0, -actual_d)
    ratio = progress / cmd if cmd > 1e-6 else 0.0
    # 软件报成功但法兰几乎没动 → 仍视为未拔动
    if move_ok and ratio < 0.2:
        move_ok = False
        err_msg = f"negligible motion ratio={ratio:.2f}"
        print(f"[probe] {label} fake-success rejected: {err_msg}")
    print(
        f"[probe] {label} actual_d={actual_d:.2f} mm "
        f"progress={progress:.2f}/{cmd:.2f} ratio={ratio:.2f} ok={move_ok}"
    )
    return {
        "label": label,
        "cmd_d": float(signed_d_mm),
        "actual_d": actual_d,
        "progress": progress,
        "ratio": ratio,
        "move_ok": move_ok,
        "error": err_msg,
    }


def classify_loose_result(up: dict, down: dict) -> str:
    """上下两次综合：loose / tight / unknown。"""
    loose_r = float(CONFIG["probe_loose_ratio"])
    tight_r = float(CONFIG["probe_tight_ratio"])
    up_r = float(up["ratio"])
    down_r = float(down["ratio"])
    up_ok = bool(up["move_ok"]) and up_r >= loose_r
    down_ok = bool(down["move_ok"]) and down_r >= loose_r
    up_block = (not bool(up["move_ok"])) or up_r <= tight_r
    down_block = (not bool(down["move_ok"])) or down_r <= tight_r

    if up_ok and down_ok:
        return "loose"
    if up_block or down_block:
        return "tight"
    return "unknown"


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
) -> str:
    """先上后下各 probe_mm（默认沿基座 Y），中间回到停靠；返回判定字符串。"""
    # 兼容旧键 probe_z_mm
    dist = float(CONFIG.get("probe_mm", CONFIG.get("probe_z_mm", 3.0)))
    up_sign = float(CONFIG.get("probe_up_sign", -1))
    axis_name = str(CONFIG.get("probe_axis", "y")).upper()
    hold_actual = read_flange_xyzabc(robot, kk, dcss, arm_index)
    print(
        f"[probe] start vertical probe ±{dist} mm along base {axis_name} "
        f"(up_sign={up_sign:g}, up then down)"
    )
    print_pose("probe_hold_planned", hold_xyzabc)
    print_pose("probe_hold_actual ", hold_actual)
    print(
        f"[probe] planned vs actual |Δxyz|="
        f"{cart_distance_mm(hold_xyzabc, hold_actual):.3f} mm"
    )

    up = _probe_one_axis(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        base_xyzabc=hold_actual,
        signed_d_mm=up_sign * dist,
    )
    _return_to_pose(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        xyzabc=hold_actual,
        label="return hold after up",
    )

    down = _probe_one_axis(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        base_xyzabc=hold_actual,
        signed_d_mm=-up_sign * dist,
    )
    _return_to_pose(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        xyzabc=hold_actual,
        label="return hold after down",
    )

    verdict = classify_loose_result(up, down)
    print(
        f"[probe] verdict={verdict} "
        f"up_ratio={float(up['ratio']):.2f} down_ratio={float(down['ratio']):.2f} "
        f"(loose>={CONFIG['probe_loose_ratio']}, tight<={CONFIG['probe_tight_ratio']})"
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
        f"±{CONFIG.get('probe_mm', CONFIG.get('probe_z_mm', 3))} mm (auto)"
    )
    verdict = run_z_loose_probe(
        robot,
        kk,
        dcss,
        arm=arm,
        arm_index=arm_index,
        hold_xyzabc=flange_hold,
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
        f"dist={CONFIG.get('probe_mm', CONFIG.get('probe_z_mm'))}mm "
        f"loose_ratio>={CONFIG.get('probe_loose_ratio')} "
        f"tight_ratio<={CONFIG.get('probe_tight_ratio')}"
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
