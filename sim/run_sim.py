#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
木子晓汶一代 (switchpi-dummy) 6轴机械臂 PyBullet 3D 物理仿真环境

功能:
  - 默认模式 (GUI): 打开 3D 交互窗口，支持 6 关节滑块 / 末端 XYZ 逆解拖动 / 一键触发自动抓取分拣演示
  - --headless 模式: 无头运行完整抓取分拣轨迹验证，输出数值误差报告并渲染拼接预览图 preview_muzi_v1.png

用法:
  python run_sim.py             # 启动交互式 3D GUI
  python run_sim.py --headless  # 无头验证并生成 preview_muzi_v1.png
"""

import argparse
import math
import os
import sys
import time

import pybullet as p
from PIL import Image, ImageDraw, ImageFont

from sim_config import (
    CAMERA_DEFAULT,
    CAMERA_LIMITS,
    CAMERA_PRESETS,
    app_dir,
    camera_frame,
    ensure_gpu_preference,
    is_frozen,
    load_camera_config,
    normalize_camera,
    resource_path,
    save_camera_config,
)

# ======================== 路径与参数常量 ========================

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
URDF_PATH = resource_path("model_a_dummy", "model_a_dummy_v1.urdf")
PREVIEW_PATH = os.path.join(app_dir(), "preview_muzi_v1.png")

# 真机固件限位 (弧度, 已换算至 URDF 零位系; J3_fw = J3_urdf + 90°)
JOINT_NAMES = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
JOINT_LIMITS_DEG = [
    (-170.0, 170.0),   # J1
    (-73.0,   90.0),   # J2
    (-55.0,   90.0),   # J3 (固件 35° ~ 180°)
    (-180.0, 180.0),   # J4
    (-120.0, 120.0),   # J5
    (-720.0, 720.0),   # J6
]
LOWER_LIMITS = [math.radians(lo) for lo, _ in JOINT_LIMITS_DEG]
UPPER_LIMITS = [math.radians(hi) for _, hi in JOINT_LIMITS_DEG]
JOINT_RANGES = [hi - lo for lo, hi in zip(LOWER_LIMITS, UPPER_LIMITS)]

# 真机固件坐标系限位与角度换算 (J3_fw = J3_urdf + 90°, 其余轴 1:1 一致)
FW_JOINT_LIMITS_DEG = [
    (-170.0, 170.0),   # J1
    (-73.0,   90.0),   # J2
    (35.0,   180.0),   # J3 (真机固件 35°~180°; 90°=L形, 180°=折叠)
    (-180.0, 180.0),   # J4
    (-120.0, 120.0),   # J5
    (-720.0, 720.0),   # J6
]
FW_REST_DEG = [0.0, -73.0, 180.0, 0.0, 0.0, 0.0]


def fw_deg_to_urdf_rad(fw_deg):
    """真机固件角度(度) -> URDF 仿真关节角(弧度)"""
    out = [math.radians(a) for a in fw_deg]
    out[2] = math.radians(fw_deg[2] - 90.0)
    return out


def urdf_rad_to_fw_deg(q_rad):
    """URDF 仿真关节角(弧度) -> 真机固件角度(度)"""
    out = [math.degrees(r) for r in q_rad]
    out[2] += 90.0
    return out

# 典型姿态 (弧度, URDF 坐标系)
# 待机位: 轻微后收避让俯拍相机视野，同时远离关节限位与奇异点
STANDBY_JOINTS = [0.0, math.radians(-22.0), math.radians(32.0), 0.0, math.radians(78.0), 0.0]
# L形零位 (固件 0, 0, 90, 0, 0, 0)
HOME_JOINTS = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
# 折叠休息位 (固件 0, -73, 180, 0, 0, 0)
REST_JOINTS = [0.0, math.radians(-73.0), math.radians(90.0), 0.0, 0.0, 0.0]

# 4 个彩色分拣料格配置 (全部位于机械臂舒适可达半径 r ∈ [0.20, 0.24]m 内)
BINS_CONFIG = [
    {"name": "Red_Relay",    "label": "红-继电器格", "pos": (0.075, -0.195), "rgba": (0.85, 0.22, 0.22, 1.0)},
    {"name": "Blue_Ultra",   "label": "蓝-超声波格", "pos": (0.165, -0.160), "rgba": (0.18, 0.48, 0.88, 1.0)},
    {"name": "Green_OLED",   "label": "绿-OLED格",   "pos": (0.075,  0.195), "rgba": (0.20, 0.72, 0.36, 1.0)},
    {"name": "Yellow_Buck",  "label": "黄-降压格",   "pos": (0.165,  0.160), "rgba": (0.92, 0.74, 0.14, 1.0)},
]

# 4 个待分拣虚拟工件 (放在中央抓取区, 尺寸约 30x22x16mm, 对应电子模块实物尺寸)
WORKPIECES_CONFIG = [
    {"bin_idx": 0, "pos": (0.175, -0.045, 0.009), "size": (0.028, 0.022, 0.016), "rgba": (0.92, 0.24, 0.24, 1.0)},
    {"bin_idx": 1, "pos": (0.225, -0.045, 0.009), "size": (0.032, 0.020, 0.016), "rgba": (0.20, 0.54, 0.96, 1.0)},
    {"bin_idx": 2, "pos": (0.175,  0.045, 0.009), "size": (0.026, 0.026, 0.014), "rgba": (0.22, 0.78, 0.38, 1.0)},
    {"bin_idx": 3, "pos": (0.225,  0.045, 0.009), "size": (0.030, 0.022, 0.016), "rgba": (0.96, 0.80, 0.16, 1.0)},
]

# 虚拟俯拍摄像头默认位姿由 sim_config 管理 (位置/倾角/偏航/FOV 可在界面拖动或数值设置,
# 保存在 config/camera.json), 默认值是 (155, 0, 500) mm 正俯视、图像上方朝 +X、FOV 56°。

# 60 FPS 平滑动画节拍 (每帧推进 4 个 240 Hz 物理子步 = 1/60s 精确真实墙钟)
SIM_HZ = 240
SIM_DT = 1.0 / SIM_HZ
GUI_FPS = 60
SUBSTEPS_PER_FRAME = SIM_HZ // GUI_FPS  # 4
FRAME_DT = SUBSTEPS_PER_FRAME * SIM_DT  # 1/60 s ≈ 16.67 ms


class _WinHighResTimer:
    """Windows 下临时将系统时钟粒度设为 1ms（退出自动恢复），避免 sleep 15.6ms 粗粒度抖动。"""

    def __init__(self):
        self._active = False
        self._winmm = None

    def __enter__(self):
        if sys.platform == "win32":
            try:
                import ctypes

                self._winmm = ctypes.windll.winmm
                if self._winmm.timeBeginPeriod(1) == 0:
                    self._active = True
            except Exception:
                self._active = False
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        if self._active and self._winmm is not None:
            try:
                self._winmm.timeEndPeriod(1)
            except Exception:
                pass
            self._active = False


def _sleep_until(deadline: float):
    """高精度墙钟等待至 perf_counter 截止时刻，兼顾低 CPU 占用与亚毫秒帧同步。"""
    remaining = deadline - time.perf_counter()
    if remaining <= 0.0:
        return
    if remaining > 0.002:
        time.sleep(remaining - 0.0015)
    while time.perf_counter() < deadline:
        pass


# ======================== 场景与机械臂辅助类 ========================


class _DemoCancelled(Exception):
    """用于演示过程中响应停止按钮或窗口关闭。"""


class MuziDummySim:
    def __init__(self, gui: bool = True):
        self.gui = gui
        self.client_id = p.connect(p.GUI if gui else p.DIRECT)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(1.0 / 240.0)
        p.setPhysicsEngineParameter(numSolverIterations=100)

        if gui:
            # 立即隐藏 PyBullet 自带的 GLFW 窗口：它只作为后台硬件 OpenGL 离屏渲染器，
            # 真正给用户看的 3D 画面由 Tk 单窗口右侧画布显示（任务栏/Alt-Tab 只有一个窗口）
            _hide_pybullet_window()
            # 关闭 PyBullet 自带 Gwen UI（其在高 DPI 下裁字且不支持中文），改由高分中文 Tkinter 控制台接管
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
            p.resetDebugVisualizerCamera(
                cameraDistance=0.62,
                cameraYaw=48.0,
                cameraPitch=-28.0,
                cameraTargetPosition=[0.11, 0.0, 0.14],
            )

        self.robot_id = None
        self.joint_indices = []
        self.ee_link_idx = -1
        self.workpiece_ids = []
        self.grasp_constraint = None
        self.cam_marker_id = None
        self.cam_line_ids = []

        self._build_environment()
        self._load_robot()
        self._spawn_workpieces()

    def _create_box(self, half_extents, pos, rgba, mass=0.0):
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents)
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half_extents, rgbaColor=rgba)
        return p.createMultiBody(
            baseMass=mass,
            baseCollisionShapeIndex=col,
            baseVisualShapeIndex=vis,
            basePosition=pos,
        )

    def _build_environment(self):
        # 地面 (置于工作台下方)。使用随工程打包的 assets/plane.urdf，不再依赖 pybullet_data
        p.loadURDF(resource_path("assets", "plane.urdf"), basePosition=[0, 0, -0.04])

        # 工作台桌面 (顶面精确在 z = 0.0)
        self._create_box(
            half_extents=[0.42, 0.36, 0.02],
            pos=[0.12, 0.0, -0.02],
            rgba=[0.88, 0.87, 0.84, 1.0],
            mass=0.0,
        )

        # 底座固定铝板 (视觉装饰，极薄不干扰碰撞)
        vis_pad = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[0.065, 0.065, 0.0008],
            rgbaColor=[0.28, 0.30, 0.34, 1.0],
        )
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=vis_pad, basePosition=[0.0, 0.0, 0.0008])

        # 中央视觉抓取区垫板 (浅灰蓝标定垫，视觉层)
        vis_mat = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[0.065, 0.095, 0.0006],
            rgbaColor=[0.74, 0.80, 0.86, 1.0],
        )
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=vis_mat, basePosition=[0.20, 0.0, 0.0006])

        # 4 个彩色分拣料格 (底板 + 四周矮围挡)
        bin_w = 0.068
        wall_t = 0.004
        wall_h = 0.020
        for cfg in BINS_CONFIG:
            bx, by = cfg["pos"]
            rgba = cfg["rgba"]
            floor_rgba = (
                min(1.0, rgba[0] * 0.45 + 0.55),
                min(1.0, rgba[1] * 0.45 + 0.55),
                min(1.0, rgba[2] * 0.45 + 0.55),
                1.0,
            )
            # 料格底板 (顶面 z=0.002)
            self._create_box([bin_w / 2, bin_w / 2, 0.001], [bx, by, 0.001], floor_rgba, mass=0.0)
            # 四周围墙
            self._create_box([bin_w / 2, wall_t / 2, wall_h / 2], [bx, by + bin_w / 2, wall_h / 2], rgba, mass=0.0)
            self._create_box([bin_w / 2, wall_t / 2, wall_h / 2], [bx, by - bin_w / 2, wall_h / 2], rgba, mass=0.0)
            self._create_box([wall_t / 2, bin_w / 2, wall_h / 2], [bx + bin_w / 2, by, wall_h / 2], rgba, mass=0.0)
            self._create_box([wall_t / 2, bin_w / 2, wall_h / 2], [bx - bin_w / 2, by, wall_h / 2], rgba, mass=0.0)

    def update_camera_marker(self, cam_cfg):
        """在 3D 视口中画出虚拟俯拍摄像头的位置球 + 视锥线框（仅 GUI 模式）。"""
        if not self.gui:
            return
        fr = camera_frame(cam_cfg)
        pos, fwd, up, right = fr["pos"], fr["fwd"], fr["up"], fr["right"]

        if self.cam_marker_id is None:
            vis = p.createVisualShape(
                p.GEOM_SPHERE, radius=0.022, rgbaColor=[0.18, 0.82, 1.0, 1.0],
            )
            self.cam_marker_id = p.createMultiBody(
                baseMass=0.0,
                baseCollisionShapeIndex=-1,
                baseVisualShapeIndex=vis,
                basePosition=pos,
            )
        else:
            p.resetBasePositionAndOrientation(self.cam_marker_id, pos, [0.0, 0.0, 0.0, 1.0])

        ct = max(0.05, -fwd[2])
        dist = max(0.05, pos[2] / ct)
        half_h = dist * math.tan(math.radians(fr["fov"]) / 2.0)
        half_w = half_h * (4.0 / 3.0)  # 与 300x225 预览画面的 4:3 宽高比一致
        center = [pos[i] + fwd[i] * dist for i in range(3)]
        corners = []
        for sr, su in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            corners.append([
                center[i] + right[i] * sr * half_w + up[i] * su * half_h
                for i in range(3)
            ])

        segs = []
        for c in corners:
            segs.append((pos, c))
        for i in range(4):
            segs.append((corners[i], corners[(i + 1) % 4]))

        # 用极细的实体圆柱绘制视锥线框：getCameraImage 离屏取帧不会绘制 addUserDebugLine 的调试线，
        # 只有真正的几何体才会出现在 Tk 画布的 3D 视口里。
        for old_id in self.cam_line_ids:
            try:
                p.removeBody(old_id)
            except Exception:
                pass
        ids = []
        for a, b in segs:
            vx, vy, vz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            length = math.sqrt(vx * vx + vy * vy + vz * vz)
            if length < 1e-5:
                continue
            nx, ny, nz = vx / length, vy / length, vz / length
            w = 1.0 + nz
            if w < 1e-6:
                quat = [1.0, 0.0, 0.0, 0.0]  # 180° 绕 X 轴，使 Z 轴指向 -Z
            else:
                inv = 1.0 / math.sqrt(w * w + nx * nx + ny * ny)
                quat = [-ny * inv, nx * inv, 0.0, w * inv]
            vis = p.createVisualShape(
                p.GEOM_CYLINDER, radius=0.0010, length=length, rgbaColor=[0.2, 0.85, 1.0, 0.9],
            )
            body = p.createMultiBody(
                baseMass=0.0,
                baseCollisionShapeIndex=-1,
                baseVisualShapeIndex=vis,
                basePosition=[(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5],
                baseOrientation=quat,
            )
            ids.append(body)
        self.cam_line_ids = ids

    def _load_robot(self):
        if not os.path.exists(URDF_PATH):
            raise FileNotFoundError(f"未找到 URDF 文件: {URDF_PATH}")

        self.robot_id = p.loadURDF(
            URDF_PATH,
            basePosition=[0.0, 0.0, 0.0],
            baseOrientation=[0.0, 0.0, 0.0, 1.0],
            useFixedBase=True,
            flags=p.URDF_USE_INERTIA_FROM_FILE,
        )

        num_joints = p.getNumJoints(self.robot_id)
        name_to_idx = {}
        for idx in range(num_joints):
            info = p.getJointInfo(self.robot_id, idx)
            jname = info[1].decode("utf-8")
            lname = info[12].decode("utf-8")
            name_to_idx[jname] = idx
            if lname == "ee_link":
                self.ee_link_idx = idx

        self.joint_indices = [name_to_idx[n] for n in JOINT_NAMES]
        assert len(self.joint_indices) == 6, f"期望 6 个旋转关节，实际找到 {len(self.joint_indices)}"
        assert self.ee_link_idx >= 0, "未找到末端参考连杆 ee_link"

        # 初始设为待机姿态
        self.reset_joints(STANDBY_JOINTS)

    def _spawn_workpieces(self):
        for body_id in self.workpiece_ids:
            try:
                p.removeBody(body_id)
            except Exception:
                pass
        self.workpiece_ids.clear()

        for cfg in WORKPIECES_CONFIG:
            sx, sy, sz = cfg["size"]
            wid = self._create_box(
                half_extents=[sx / 2, sy / 2, sz / 2],
                pos=list(cfg["pos"]),
                rgba=list(cfg["rgba"]),
                mass=0.035,
            )
            p.changeDynamics(wid, -1, lateralFriction=0.9, rollingFriction=0.05)
            self.workpiece_ids.append(wid)

        # 步进数帧让工件平稳落于桌面
        for _ in range(40):
            p.stepSimulation()

    def reset_scene(self):
        self.release_workpiece()
        self._spawn_workpieces()
        self.reset_joints(STANDBY_JOINTS)

    def reset_joints(self, q_rad):
        for j_idx, val in zip(self.joint_indices, q_rad):
            p.resetJointState(self.robot_id, j_idx, val, targetVelocity=0.0)
        self.set_joint_targets(q_rad)

    def get_joint_positions(self):
        return [p.getJointState(self.robot_id, j)[0] for j in self.joint_indices]

    def get_ee_pose(self):
        state = p.getLinkState(self.robot_id, self.ee_link_idx, computeForwardKinematics=True)
        return list(state[4]), list(state[5])

    def set_joint_targets(self, q_rad, max_force=150.0):
        p.setJointMotorControlArray(
            self.robot_id,
            self.joint_indices,
            p.POSITION_CONTROL,
            targetPositions=list(q_rad),
            forces=[max_force] * 6,
            positionGains=[0.45] * 6,
            velocityGains=[1.0] * 6,
        )

    def solve_ik(self, target_pos, yaw_rad=0.0, seed_joints=None):
        """
        求解末端 ee_link 垂直向下 (roll=pi, pitch=0, yaw=yaw_rad) 时的 6 轴逆解
        """
        target_orn = p.getQuaternionFromEuler([math.pi, 0.0, yaw_rad])
        rest = list(seed_joints) if seed_joints is not None else self.get_joint_positions()
        q_sol = p.calculateInverseKinematics(
            self.robot_id,
            self.ee_link_idx,
            targetPosition=list(target_pos),
            targetOrientation=target_orn,
            lowerLimits=LOWER_LIMITS,
            upperLimits=UPPER_LIMITS,
            jointRanges=JOINT_RANGES,
            restPoses=rest,
            maxNumIterations=250,
            residualThreshold=1e-5,
        )
        # 严格钳位在真机关节限位内
        q_clamped = [
            float(min(max(q_sol[i], LOWER_LIMITS[i]), UPPER_LIMITS[i]))
            for i in range(6)
        ]
        return q_clamped

    def move_to_joints(self, target_q, duration_s=0.65, realtime=False, step_cb=None):
        start_q = [float(v) for v in self.get_joint_positions()]
        end_q = [float(v) for v in target_q]
        steps = max(20, int(duration_s * SIM_HZ))
        settle_steps = 30
        total_steps = steps + settle_steps

        if not realtime:
            for k in range(1, total_steps + 1):
                if k <= steps:
                    # 五次多项式平滑插值 (S 曲线起停)
                    t = k / steps
                    s = 10 * t**3 - 15 * t**4 + 6 * t**5
                    q_cmd = [start_q[i] + s * (end_q[i] - start_q[i]) for i in range(6)]
                else:
                    q_cmd = end_q
                self.set_joint_targets(q_cmd)
                p.stepSimulation()
                if step_cb is not None and (k % SUBSTEPS_PER_FRAME == 0 or k == total_steps):
                    if step_cb() is False or not p.isConnected():
                        raise _DemoCancelled()
            return

        with _WinHighResTimer():
            next_frame_t = time.perf_counter()
            k = 0
            while k < total_steps:
                n_sub = min(SUBSTEPS_PER_FRAME, total_steps - k)
                for _ in range(n_sub):
                    k += 1
                    if k <= steps:
                        # 五次多项式平滑插值 (S 曲线起停)
                        t = k / steps
                        s = 10 * t**3 - 15 * t**4 + 6 * t**5
                        q_cmd = [start_q[i] + s * (end_q[i] - start_q[i]) for i in range(6)]
                    else:
                        q_cmd = end_q
                    self.set_joint_targets(q_cmd)
                    p.stepSimulation()

                if step_cb is not None:
                    if step_cb() is False or not p.isConnected():
                        raise _DemoCancelled()

                next_frame_t += n_sub * SIM_DT
                now = time.perf_counter()
                if now - next_frame_t > 0.05:
                    # 防止系统偶发抢占导致连续跳帧追赶
                    next_frame_t = now
                else:
                    _sleep_until(next_frame_t)

    def step_wait(self, num_steps, realtime=False, step_cb=None):
        """按 60 FPS (每帧 4 个 240Hz 物理子步) 推进固定步数并平滑响应 UI。"""
        if not realtime:
            for k in range(1, num_steps + 1):
                p.stepSimulation()
                if step_cb is not None and (k % SUBSTEPS_PER_FRAME == 0 or k == num_steps):
                    if step_cb() is False or not p.isConnected():
                        raise _DemoCancelled()
            return

        with _WinHighResTimer():
            next_frame_t = time.perf_counter()
            k = 0
            while k < num_steps:
                n_sub = min(SUBSTEPS_PER_FRAME, num_steps - k)
                for _ in range(n_sub):
                    k += 1
                    p.stepSimulation()
                if step_cb is not None:
                    if step_cb() is False or not p.isConnected():
                        raise _DemoCancelled()
                next_frame_t += n_sub * SIM_DT
                now = time.perf_counter()
                if now - next_frame_t > 0.05:
                    next_frame_t = now
                else:
                    _sleep_until(next_frame_t)

    def move_to_xyz(self, target_pos, yaw_rad=0.0, duration_s=0.65, realtime=False, step_cb=None):
        q_sol = self.solve_ik(target_pos, yaw_rad=yaw_rad)
        self.move_to_joints(q_sol, duration_s=duration_s, realtime=realtime, step_cb=step_cb)
        actual_pos, _ = self.get_ee_pose()
        err_mm = math.sqrt(sum((float(actual_pos[i]) - float(target_pos[i])) ** 2 for i in range(3))) * 1000.0
        return q_sol, actual_pos, err_mm

    def attach_workpiece(self, workpiece_id):
        """使用物理固定约束模拟夹爪闭合夹持工件"""
        self.release_workpiece()
        ee_pos, ee_orn = self.get_ee_pose()
        obj_pos, obj_orn = p.getBasePositionAndOrientation(workpiece_id)
        inv_ee_pos, inv_ee_orn = p.invertTransform(list(ee_pos), list(ee_orn))
        rel_pos, rel_orn = p.multiplyTransforms(inv_ee_pos, inv_ee_orn, obj_pos, obj_orn)
        self.grasp_constraint = p.createConstraint(
            parentBodyUniqueId=self.robot_id,
            parentLinkIndex=self.ee_link_idx,
            childBodyUniqueId=workpiece_id,
            childLinkIndex=-1,
            jointType=p.JOINT_FIXED,
            jointAxis=[0, 0, 0],
            parentFramePosition=rel_pos,
            childFramePosition=[0, 0, 0],
            parentFrameOrientation=rel_orn,
        )

    def release_workpiece(self):
        if self.grasp_constraint is not None:
            try:
                p.removeConstraint(self.grasp_constraint)
            except Exception:
                pass
            self.grasp_constraint = None

    def render_camera(self, eye, target, up=(0, 0, 1), width=640, height=480, fov=50.0, renderer=None):
        if renderer is None:
            renderer = p.ER_BULLET_HARDWARE_OPENGL if self.gui else p.ER_TINY_RENDERER
        view_mat = p.computeViewMatrix(eye, target, up)
        proj_mat = p.computeProjectionMatrixFOV(fov=fov, aspect=width / height, nearVal=0.02, farVal=3.0)
        flags = p.ER_NO_SEGMENTATION_MASK if renderer == p.ER_BULLET_HARDWARE_OPENGL else 0
        _, _, rgba, _, _ = p.getCameraImage(
            width=width,
            height=height,
            viewMatrix=view_mat,
            projectionMatrix=proj_mat,
            renderer=renderer,
            flags=flags,
            lightDirection=[0.4, -0.5, 1.0],
            lightColor=[1.0, 1.0, 1.0],
            lightAmbientCoeff=0.55,
            lightDiffuseCoeff=0.65,
            lightSpecularCoeff=0.25,
        )
        rgba_bytes = bytes(rgba)
        img = Image.frombuffer("RGBA", (width, height), rgba_bytes, "raw", "RGBA", 0, 1)
        return img.convert("RGB")

    def run_pick_and_place_demo(
        self,
        workpiece_indices=(0, 1),
        realtime=False,
        capture_frames=False,
        step_cb=None,
        status_cb=None,
        camera_cfg=None,
    ):
        """
        执行完整「待机 → 工件上方 → 降落抓取 → 抬起搬运 → 目标料格释放 → 回待机」验证
        """
        logs = []
        frames = {}
        cam_fr = camera_frame(camera_cfg or CAMERA_DEFAULT)

        def _notify(msg: str):
            if status_cb is not None:
                status_cb(msg)

        # 1. 待机位
        _notify("正在移动至安全待机位...")
        self.move_to_joints(STANDBY_JOINTS, duration_s=0.45, realtime=realtime, step_cb=step_cb)
        ee_pos, _ = self.get_ee_pose()
        logs.append(("待机位 Standby", None, ee_pos, 0.0))
        if capture_frames:
            frames["standby_iso"] = self.render_camera(
                eye=[0.52, -0.42, 0.40], target=[0.10, 0.0, 0.16], fov=50.0
            )
            frames["overhead_before"] = self.render_camera(
                eye=cam_fr["pos"], target=cam_fr["target"], up=cam_fr["up"], fov=cam_fr["fov"]
            )

        for idx_num, wp_idx in enumerate(workpiece_indices):
            wp_id = self.workpiece_ids[wp_idx]
            bin_cfg = BINS_CONFIG[WORKPIECES_CONFIG[wp_idx]["bin_idx"]]
            wp_pos, _ = p.getBasePositionAndOrientation(wp_id)
            bx, by = bin_cfg["pos"]

            # 2. 工件正上方 (预抓取)
            _notify(f"工件 {wp_idx + 1}/4 [{bin_cfg['label']}]：移至上方")
            above_pick = [wp_pos[0], wp_pos[1], 0.095]
            _, act, err = self.move_to_xyz(
                above_pick, yaw_rad=0.0, duration_s=0.55, realtime=realtime, step_cb=step_cb
            )
            logs.append((f"工件{wp_idx}上方 Pre-Pick", above_pick, act, err))

            # 3. 降落抓取
            _notify(f"工件 {wp_idx + 1}/4 [{bin_cfg['label']}]：下探抓取")
            pick_pos = [wp_pos[0], wp_pos[1], wp_pos[2] + 0.008]
            _, act, err = self.move_to_xyz(
                pick_pos, yaw_rad=0.0, duration_s=0.45, realtime=realtime, step_cb=step_cb
            )
            logs.append((f"工件{wp_idx}抓取 Pick", pick_pos, act, err))
            self.attach_workpiece(wp_id)

            # 4. 抬起搬运
            _notify(f"工件 {wp_idx + 1}/4 [{bin_cfg['label']}]：垂直抬升")
            lift_pos = [wp_pos[0], wp_pos[1], 0.115]
            _, act, err = self.move_to_xyz(
                lift_pos, yaw_rad=0.0, duration_s=0.40, realtime=realtime, step_cb=step_cb
            )
            logs.append((f"工件{wp_idx}抬起 Lift", lift_pos, act, err))

            if capture_frames and idx_num == 0:
                frames["mid_carry"] = self.render_camera(
                    eye=[0.50, -0.40, 0.38], target=[0.11, -0.02, 0.15], fov=50.0
                )

            # 5. 移动至目标料格上方
            _notify(f"工件 {wp_idx + 1}/4 [{bin_cfg['label']}]：搬往目标格")
            above_bin = [bx, by, 0.115]
            _, act, err = self.move_to_xyz(
                above_bin, yaw_rad=0.0, duration_s=0.65, realtime=realtime, step_cb=step_cb
            )
            logs.append((f"料格{wp_idx}上方 Pre-Place", above_bin, act, err))

            # 6. 降落释放
            _notify(f"工件 {wp_idx + 1}/4 [{bin_cfg['label']}]：放置释放")
            place_pos = [bx, by, 0.042]
            _, act, err = self.move_to_xyz(
                place_pos, yaw_rad=0.0, duration_s=0.40, realtime=realtime, step_cb=step_cb
            )
            logs.append((f"料格{wp_idx}放置 Place", place_pos, act, err))
            self.release_workpiece()
            self.step_wait(60, realtime=realtime, step_cb=step_cb)

            # 7. 退避抬起
            _notify(f"工件 {wp_idx + 1}/4 [{bin_cfg['label']}]：抬起退避")
            _, act, err = self.move_to_xyz(
                above_bin, yaw_rad=0.0, duration_s=0.35, realtime=realtime, step_cb=step_cb
            )
            logs.append((f"料格{wp_idx}退避 Retreat", above_bin, act, err))

        # 8. 返回待机位
        _notify("4 件分拣完成，正在返回待机位...")
        self.move_to_joints(STANDBY_JOINTS, duration_s=0.55, realtime=realtime, step_cb=step_cb)
        ee_pos, _ = self.get_ee_pose()
        logs.append(("返回待机位 Standby", None, ee_pos, 0.0))

        if capture_frames:
            frames["after_side"] = self.render_camera(
                eye=[0.14, -0.62, 0.28], target=[0.10, 0.0, 0.15], fov=50.0
            )
            frames["overhead_after"] = self.render_camera(
                eye=cam_fr["pos"], target=cam_fr["target"], up=cam_fr["up"], fov=cam_fr["fov"]
            )

        return logs, frames


# ======================== 预览图拼接 ========================

def _load_font(size=20):
    candidates = [
        r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        r"C:\Windows\Fonts\arial.ttf",
    ]
    for path in candidates:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size=size)
            except Exception:
                pass
    return ImageFont.load_default()


def save_preview_composite(frames: dict, output_path: str):
    panels = [
        ("1. 3D 透视视图 - 待机姿态 (木子晓汶一代)", frames["standby_iso"]),
        ("2. 3D 透视视图 - 逆解抓取搬运过程",       frames["mid_carry"]),
        ("3. 3D 正侧视图 - 分拣完成入格状态",       frames["after_side"]),
        ("4. 500mm 虚拟俯拍摄像头视角 (分拣后)",    frames["overhead_after"]),
    ]
    w, h = panels[0][1].size
    header_h = 38
    pad = 8
    canvas_w = w * 2 + pad * 3
    canvas_h = (h + header_h) * 2 + pad * 3
    canvas = Image.new("RGB", (canvas_w, canvas_h), (24, 28, 34))
    draw = ImageDraw.Draw(canvas)
    font = _load_font(19)

    for i, (title, img) in enumerate(panels):
        col = i % 2
        row = i // 2
        x0 = pad + col * (w + pad)
        y0 = pad + row * (h + header_h + pad)
        # 标题条
        draw.rectangle([x0, y0, x0 + w, y0 + header_h], fill=(38, 45, 56))
        draw.text((x0 + 12, y0 + 8), title, fill=(235, 240, 248), font=font)
        canvas.paste(img, (x0, y0 + header_h))

    canvas.save(output_path)


# ======================== 运行模式 ========================

def run_headless():
    print("=" * 68)
    print("木子晓汶一代 (switchpi-dummy) PyBullet 无头仿真与装配验收")
    print("=" * 68)
    sim = MuziDummySim(gui=False)

    # 1. 打印 URDF 加载与关节清单
    num_joints = p.getNumJoints(sim.robot_id)
    print(f"[URDF] 加载成功: {URDF_PATH}")
    print(f"[URDF] 总关节/固定连接数: {num_joints} | 识别可动旋转关节: {len(sim.joint_indices)} | ee_link 索引: {sim.ee_link_idx}")
    for i, j_idx in enumerate(sim.joint_indices):
        info = p.getJointInfo(sim.robot_id, j_idx)
        jname = info[1].decode("utf-8")
        lo_deg = math.degrees(info[8])
        hi_deg = math.degrees(info[9])
        print(f"  - {jname}: index={j_idx}, type=REVOLUTE, limits=[{lo_deg:+.1f}°, {hi_deg:+.1f}°]")

    # 2. 检查底座包围盒和零位尺寸
    sim.reset_joints(HOME_JOINTS)
    base_aabb_min, base_aabb_max = p.getAABB(sim.robot_id, 0)
    ee_home_pos, _ = sim.get_ee_pose()
    _r4 = lambda xs: [round(float(x), 4) for x in xs]
    print(f"[尺寸核对] base_link AABB min={_r4(base_aabb_min)}, max={_r4(base_aabb_max)}")
    print(f"[尺寸核对] L形零位 (q=0) ee_link TCP 位置: {_r4(ee_home_pos)} m")

    # 3. 执行全部 4 个工件完整分拣演示 (红/蓝/绿/黄四格全覆盖, 俯拍使用已保存的相机位姿)
    camera_cfg = load_camera_config()
    cam_fr = camera_frame(camera_cfg)
    print(
        f"[虚拟摄像头] 位置=({camera_cfg['x_mm']:.0f}, {camera_cfg['y_mm']:.0f}, {camera_cfg['z_mm']:.0f}) mm"
        f" | 倾角={camera_cfg['tilt_deg']:.1f}° | 偏航={camera_cfg['yaw_deg']:.1f}° | FOV={camera_cfg['fov_deg']:.1f}°"
        f" | 对准桌面点=({cam_fr['target'][0]*1000:.0f}, {cam_fr['target'][1]*1000:.0f}) mm"
    )
    logs, frames = sim.run_pick_and_place_demo(
        workpiece_indices=(0, 1, 2, 3),
        realtime=False,
        capture_frames=True,
        camera_cfg=camera_cfg,
    )

    print("\n[轨迹与逆解误差验收]")
    max_err_mm = 0.0
    for step_name, tgt, act, err_mm in logs:
        if tgt is None:
            print(f"  {step_name:<22s} | 实际={_r4(act)}")
        else:
            max_err_mm = max(max_err_mm, err_mm)
            print(f"  {step_name:<22s} | 目标={_r4(tgt)} | 实际={_r4(act)} | 误差={err_mm:5.2f} mm")

    # 4. 校验全部 4 个工件落入目标料格中心距离
    print("\n[入格落点校验]")
    for wp_idx in (0, 1, 2, 3):
        wp_pos, _ = p.getBasePositionAndOrientation(sim.workpiece_ids[wp_idx])
        bx, by = BINS_CONFIG[WORKPIECES_CONFIG[wp_idx]["bin_idx"]]["pos"]
        xy_dist_mm = math.hypot(wp_pos[0] - bx, wp_pos[1] - by) * 1000.0
        status = "PASS" if xy_dist_mm < 25.0 else "FAIL"
        print(f"  工件{wp_idx} -> 目标格中心({bx:.3f}, {by:.3f}) | 实际({wp_pos[0]:.3f}, {wp_pos[1]:.3f}, z={wp_pos[2]:.3f}) | 偏差={xy_dist_mm:.1f} mm [{status}]")

    # 5. 保存拼接预览图
    save_preview_composite(frames, PREVIEW_PATH)
    print(f"\n[渲染] 4视图拼接预览图已保存: {PREVIEW_PATH}")
    print(f"[验收汇总] 逆解轨迹最大位置误差: {max_err_mm:.2f} mm")

    p.disconnect()


# ======================== Windows: 单窗口后台渲染 ========================

def _find_pybullet_hwnd(pid, exclude_hwnd=0):
    import ctypes
    from ctypes import wintypes

    user32 = ctypes.windll.user32
    found = []

    @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
    def _enum_cb(hwnd, lparam):
        try:
            if hwnd == exclude_hwnd or not user32.IsWindowVisible(hwnd):
                return True
            wpid = wintypes.DWORD()
            user32.GetWindowThreadProcessId(hwnd, ctypes.byref(wpid))
            if wpid.value != pid:
                return True
            title_buf = ctypes.create_unicode_buffer(256)
            user32.GetWindowTextW(hwnd, title_buf, 256)
            found.append((int(hwnd), title_buf.value))
        except Exception:
            pass
        return True

    try:
        user32.EnumWindows(_enum_cb, 0)
    except Exception:
        return 0
    for h, title in found:
        if "Bullet" in title or "ExampleBrowser" in title:
            return h
    return found[0][0] if found else 0


def _hide_pybullet_window(timeout=3.0):
    """隐藏 PyBullet 自带的 GLFW 顶层窗口，只把它当作后台硬件 OpenGL 渲染器。

    这样任务栏和 Alt-Tab 里只有 Tk 主窗口一个窗口；3D 画面由 Tk 右侧画布通过
    getCameraImage(ER_BULLET_HARDWARE_OPENGL) 离屏取帧显示，鼠标旋转/缩放/平移
    也由 Tk 画布自己处理，不再依赖第二个原生窗口。
    """
    if sys.platform != "win32":
        return 0
    import ctypes

    user32 = ctypes.windll.user32
    user32.GetWindowLongPtrW.argtypes = [ctypes.c_void_p, ctypes.c_int]
    user32.GetWindowLongPtrW.restype = ctypes.c_void_p
    user32.SetWindowLongPtrW.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
    user32.SetWindowLongPtrW.restype = ctypes.c_void_p
    user32.ShowWindow.argtypes = [ctypes.c_void_p, ctypes.c_int]
    user32.ShowWindow.restype = ctypes.c_bool

    GWL_EXSTYLE = -20
    WS_EX_TOOLWINDOW = 0x00000080
    WS_EX_APPWINDOW = 0x00040000

    deadline = time.perf_counter() + timeout
    hwnd = 0
    while time.perf_counter() < deadline:
        hwnd = _find_pybullet_hwnd(os.getpid(), 0)
        if hwnd:
            break
        time.sleep(0.03)
    if not hwnd:
        print("[GUI] 未找到 PyBullet 渲染窗口，3D 视口可能空白", flush=True)
        return 0
    try:
        ex = int(user32.GetWindowLongPtrW(hwnd, GWL_EXSTYLE) or 0)
        ex = (ex & ~WS_EX_APPWINDOW) | WS_EX_TOOLWINDOW
        user32.SetWindowLongPtrW(hwnd, GWL_EXSTYLE, ex)
        user32.ShowWindow(hwnd, 0)  # SW_HIDE：不进任务栏、不进 Alt-Tab
        print(f"[GUI] PyBullet 后台渲染器已就绪并隐藏: 0x{hwnd:X}", flush=True)
    except Exception as exc:
        print(f"[GUI] 隐藏 PyBullet 窗口失败(不影响 3D 渲染): {exc}", flush=True)
    return hwnd


# ======================== GUI ========================

def run_gui():
    import ctypes
    import tkinter as tk
    from PIL import ImageTk

    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    sim = MuziDummySim(gui=True)
    camera_cfg = load_camera_config()
    sim.update_camera_marker(camera_cfg)
    print("[GUI] 木子晓汶一代 3D 纯净视口 + 高清中文控制台已启动！", flush=True)

    root = tk.Tk()
    root.title("木子晓汶一代 机械臂仿真控制台")
    root.configure(bg="#11161f")
    try:
        from ctypes import wintypes

        _rect = wintypes.RECT()
        _u32 = ctypes.windll.user32
        _u32.SystemParametersInfoW.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint]
        _u32.SystemParametersInfoW(48, 0, ctypes.byref(_rect), 0)  # SPI_GETWORKAREA
        _work_w = (_rect.right - _rect.left) or root.winfo_screenwidth()
        _work_h = (_rect.bottom - _rect.top) or root.winfo_screenheight()
        _win_w = max(1100, min(_work_w - 12, 1780))
        _win_h = max(700, min(_work_h - 44, 980))
        root.geometry(f"{_win_w}x{_win_h}+{max(4, _rect.left + 6)}+{_rect.top + 4}")
        print(f"[GUI] 主窗口布局: 工作区={_work_w}x{_work_h} 窗口={_win_w}x{_win_h}", flush=True)
    except Exception:
        root.geometry("1600x900+10+8")
    root.minsize(1100, 700)

    font_title = ("Microsoft YaHei UI", 11, "bold")
    font_norm = ("Microsoft YaHei UI", 9)
    font_bold = ("Microsoft YaHei UI", 9, "bold")
    font_small = ("Microsoft YaHei UI", 8)
    font_mono = ("Consolas", 9)
    font_mono_s = ("Consolas", 8)

    state = {
        "closed": False,
        "demo_running": False,
        "cancel_demo": False,
        "last_cam_t": 0.0,
        "photo": None,
        "cam_cfg": dict(camera_cfg),
        "cam_save_job": None,
        "preview_rect": (0, 0, 300, 225),
        # 右侧 3D 视口：由隐藏的 PyBullet OpenGL 上下文硬件离屏取帧，画在同一 Tk 窗口里
        "view": {
            "yaw": 48.0, "pitch": -28.0, "dist": 0.62,
            "target": [0.11, 0.0, 0.14],
        },
        "view_drag": None,
        "view_photo": None,
        "view_item": None,
        "view_size": (0, 0),
        "view_dirty": True,
        "last_view_t": 0.0,
    }

    def on_close():
        state["closed"] = True
        state["cancel_demo"] = True

    root.protocol("WM_DELETE_WINDOW", on_close)

    # ---- 单窗口双栏布局：左侧 Tk 控制台，右侧同一窗口内的 3D 画布视口 ----
    left_panel = tk.Frame(root, bg="#11161f", width=566)
    left_panel.pack(side="left", fill="y")
    left_panel.pack_propagate(False)

    right_panel = tk.Frame(root, bg="#0b0e14")
    right_panel.pack(side="left", fill="both", expand=True, padx=(0, 6), pady=6)
    right_head = tk.Frame(right_panel, bg="#11161f")
    right_head.pack(fill="x")
    tk.Label(
        right_head, text="3D 视口 · 左键旋转 / 右键平移 / 滚轮缩放 / 双击复位", bg="#11161f", fg="#94a3b8",
        font=("Microsoft YaHei UI", 9, "bold"),
    ).pack(side="left", padx=10, pady=4)
    view_canvas = tk.Canvas(
        right_panel, bg="#0b0e14", highlightbackground="#283548", highlightthickness=1, bd=0,
        cursor="fleur",
    )
    view_canvas.pack(fill="both", expand=True, pady=(4, 0))

    # ---- 顶部状态与实时末端坐标 ----
    top_card = tk.Frame(left_panel, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=10, pady=4)
    top_card.pack(fill="x", padx=10, pady=(4, 2))

    tk.Label(
        top_card, text="木子晓汶一代 · 6轴机械臂仿真控制台", bg="#18202c", fg="#e6edf7", font=font_title
    ).pack(anchor="w")

    status_var = tk.StringVar(value="就绪：可拖动滑块或点击自动演示")
    tcp_var = tk.StringVar(value="末端 TCP: X=--- mm  Y=--- mm  Z=--- mm")
    tk.Label(top_card, textvariable=status_var, bg="#18202c", fg="#34d399", font=font_bold).pack(anchor="w", pady=(2, 1))
    tk.Label(top_card, textvariable=tcp_var, bg="#18202c", fg="#94a3b8", font=font_mono).pack(anchor="w")

    # ---- 控制模式切换 ----
    mode_card = tk.Frame(left_panel, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=10, pady=2)
    mode_card.pack(fill="x", padx=10, pady=2)

    mode_var = tk.StringVar(value="joint")
    tk.Label(mode_card, text="控制模式：", bg="#18202c", fg="#cbd5e1", font=font_bold).pack(side="left")

    def on_mode_change():
        if mode_var.get() == "ik":
            ee_pos, _ = sim.get_ee_pose()
            ik_vars[0].set(round(float(ee_pos[0]) * 1000.0, 1))
            ik_vars[1].set(round(float(ee_pos[1]) * 1000.0, 1))
            ik_vars[2].set(round(float(ee_pos[2]) * 1000.0, 1))
            status_var.set("已切换：末端 XYZ 逆解手控")
        else:
            fw_cur = urdf_rad_to_fw_deg(sim.get_joint_positions())
            for i in range(6):
                joint_vars[i].set(round(fw_cur[i], 1))
            status_var.set("已切换：关节角手控 (J1~J6)")

    for text, val in [("关节角手控 (J1~J6)", "joint"), ("末端 XYZ 逆解手控", "ik")]:
        tk.Radiobutton(
            mode_card,
            text=text,
            variable=mode_var,
            value=val,
            command=on_mode_change,
            bg="#18202c",
            fg="#e6edf7",
            selectcolor="#0f172a",
            activebackground="#18202c",
            activeforeground="#34d399",
            font=font_norm,
        ).pack(side="left", padx=8)

    # ---- 6 关节中文滑块区 (与真机固件角度 1:1 对齐) ----
    joint_card = tk.Frame(left_panel, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=10, pady=3)
    joint_card.pack(fill="x", padx=10, pady=2)
    tk.Label(
        joint_card, text="关节角控制 (真机固件度，J3: 90°=L形 / 180°=折叠)", bg="#18202c", fg="#94a3b8", font=font_bold
    ).pack(anchor="w", pady=(0, 1))

    joint_cn = [
        "J1 底座旋转",
        "J2 大臂俯仰",
        "J3 小臂俯仰",
        "J4 腕部旋转",
        "J5 腕部俯仰",
        "J6 法兰旋转",
    ]
    joint_vars = []
    cmd_multi_var = tk.StringVar()
    cmd_single_var = tk.StringVar()

    def update_serial_hint(fw_vals=None):
        if fw_vals is None:
            fw_vals = [float(v.get()) for v in joint_vars]
        cmd_multi_var.set("真机多轴: >" + ",".join(f"{x:.1f}" for x in fw_vals) + ",20")
        deltas = [fw_vals[i] - FW_REST_DEG[i] for i in range(6)]
        cmd_single_var.set(
            "相对折叠(#SET_ANGLE): " + " ".join(f"{i+1}:{deltas[i]:+.0f}" for i in range(6))
        )

    for idx, (label_cn, (lo, hi), init_fw_deg) in enumerate(
        zip(joint_cn, FW_JOINT_LIMITS_DEG, urdf_rad_to_fw_deg(STANDBY_JOINTS))
    ):
        s_lo, s_hi = (-360.0, 360.0) if idx == 5 else (lo, hi)
        row = tk.Frame(joint_card, bg="#18202c")
        row.pack(fill="x")
        tk.Label(row, text=label_cn, width=11, anchor="w", bg="#18202c", fg="#e2e8f0", font=font_norm).pack(side="left")
        var = tk.DoubleVar(value=round(init_fw_deg, 1))
        joint_vars.append(var)
        val_lbl = tk.Label(row, text=f"{var.get():6.1f}°", width=7, anchor="e", bg="#18202c", fg="#38bdf8", font=font_mono)
        val_lbl.pack(side="right")

        def _make_lbl_cb(v, lbl):
            def _cb(*_):
                lbl.config(text=f"{v.get():6.1f}°")
                if mode_var.get() == "joint" and len(joint_vars) == 6:
                    update_serial_hint()
            return _cb

        var.trace_add("write", _make_lbl_cb(var, val_lbl))
        tk.Scale(
            row,
            from_=s_lo,
            to=s_hi,
            resolution=0.5,
            orient="horizontal",
            variable=var,
            showvalue=False,
            length=150,
            width=8,
            sliderlength=16,
            bg="#18202c",
            fg="#e2e8f0",
            troughcolor="#0b1018",
            highlightthickness=0,
            bd=0,
            sliderrelief="flat",
        ).pack(side="right", fill="x", expand=True, padx=4)

    update_serial_hint()
    hint_box = tk.Frame(joint_card, bg="#0f172a", padx=6, pady=3)
    hint_box.pack(fill="x", pady=(2, 0))
    tk.Entry(
        hint_box, textvariable=cmd_multi_var, state="readonly",
        readonlybackground="#0f172a", fg="#34d399", font=font_mono_s,
        relief="flat", bd=0, highlightthickness=0
    ).pack(fill="x")
    tk.Entry(
        hint_box, textvariable=cmd_single_var, state="readonly",
        readonlybackground="#0f172a", fg="#38bdf8", font=font_mono_s,
        relief="flat", bd=0, highlightthickness=0
    ).pack(fill="x")

    # ---- 末端 XYZ 逆解滑块区 (mm) ----
    ik_card = tk.Frame(left_panel, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=10, pady=3)
    ik_card.pack(fill="x", padx=10, pady=2)
    tk.Label(ik_card, text="末端位置逆解控制 (毫米 / 度)", bg="#18202c", fg="#94a3b8", font=font_bold).pack(anchor="w", pady=(0, 1))

    ee_init, _ = sim.get_ee_pose()
    ik_specs = [
        ("前后 X (mm)", 80.0, 280.0, round(float(ee_init[0]) * 1000.0, 1), "mm"),
        ("左右 Y (mm)", -220.0, 220.0, round(float(ee_init[1]) * 1000.0, 1), "mm"),
        ("高度 Z (mm)", 20.0, 280.0, round(float(ee_init[2]) * 1000.0, 1), "mm"),
        ("偏航 Yaw (°)", -180.0, 180.0, 0.0, "°"),
    ]
    ik_vars = []
    for label_cn, lo, hi, init_val, unit in ik_specs:
        row = tk.Frame(ik_card, bg="#18202c")
        row.pack(fill="x")
        tk.Label(row, text=label_cn, width=11, anchor="w", bg="#18202c", fg="#e2e8f0", font=font_norm).pack(side="left")
        var = tk.DoubleVar(value=init_val)
        ik_vars.append(var)
        val_lbl = tk.Label(row, text=f"{var.get():6.1f}{unit}", width=8, anchor="e", bg="#18202c", fg="#fbbf24", font=font_mono)
        val_lbl.pack(side="right")

        def _make_ik_cb(v, lbl, u):
            return lambda *_: lbl.config(text=f"{v.get():6.1f}{u}")

        var.trace_add("write", _make_ik_cb(var, val_lbl, unit))
        tk.Scale(
            row,
            from_=lo,
            to=hi,
            resolution=1.0,
            orient="horizontal",
            variable=var,
            showvalue=False,
            length=150,
            width=8,
            sliderlength=16,
            bg="#18202c",
            fg="#e2e8f0",
            troughcolor="#0b1018",
            highlightthickness=0,
            bd=0,
            sliderrelief="flat",
        ).pack(side="right", fill="x", expand=True, padx=4)

    # ---- 操作按钮区 ----
    btn_card = tk.Frame(left_panel, bg="#11161f", pady=2)
    btn_card.pack(fill="x", padx=10)

    def sync_sliders_from_sim():
        fw_cur = urdf_rad_to_fw_deg(sim.get_joint_positions())
        for i in range(6):
            joint_vars[i].set(round(fw_cur[i], 1))
        update_serial_hint(fw_cur)
        ee_pos, _ = sim.get_ee_pose()
        ik_vars[0].set(round(float(ee_pos[0]) * 1000.0, 1))
        ik_vars[1].set(round(float(ee_pos[1]) * 1000.0, 1))
        ik_vars[2].set(round(float(ee_pos[2]) * 1000.0, 1))

    # ---- 摄像头 / 预览相关（占位，稍后下方实现） ----
    preview_var = tk.BooleanVar(value=True)

    def update_overhead_preview(force=False):
        return

    # ---- 按钮回调 ----
    def update_ui_tick():
        if state["closed"] or not p.isConnected():
            return False
        try:
            ee_pos, _ = sim.get_ee_pose()
            tcp_var.set(
                f"末端 TCP: X={ee_pos[0]*1000:5.1f}  Y={ee_pos[1]*1000:5.1f}  Z={ee_pos[2]*1000:5.1f} mm"
            )
            update_overhead_preview()
            update_3d_view()
            root.update()
        except tk.TclError:
            state["closed"] = True
            return False
        return not state["cancel_demo"]

    def set_buttons_busy(busy: bool):
        demo_btn.config(state=("disabled" if busy else "normal"))
        stop_btn.config(state=("normal" if busy else "disabled"))
        fold_btn.config(state=("disabled" if busy else "normal"))
        standby_btn.config(state=("disabled" if busy else "normal"))
        home_btn.config(state=("disabled" if busy else "normal"))
        reset_btn.config(state=("disabled" if busy else "normal"))

    def on_run_demo():
        if state["demo_running"]:
            return
        state["demo_running"] = True
        state["cancel_demo"] = False
        set_buttons_busy(True)
        try:
            sim.reset_scene()
            sim.run_pick_and_place_demo(
                workpiece_indices=(0, 1, 2, 3),
                realtime=True,
                capture_frames=False,
                step_cb=update_ui_tick,
                status_cb=lambda msg: status_var.set(msg),
                camera_cfg=state["cam_cfg"],
            )
            status_var.set("自动 4 格分拣演示完成！")
        except _DemoCancelled:
            sim.release_workpiece()
            status_var.set("演示已停止，可继续手动控制")
        finally:
            state["demo_running"] = False
            state["cancel_demo"] = False
            if not state["closed"]:
                sync_sliders_from_sim()
                set_buttons_busy(False)

    def on_stop_demo():
        state["cancel_demo"] = True
        status_var.set("正在停止演示...")

    def on_go_pose(pose_rad, label_txt):
        if state["demo_running"]:
            return
        sim.release_workpiece()
        mode_var.set("joint")
        fw_target = urdf_rad_to_fw_deg(pose_rad)
        for i in range(6):
            joint_vars[i].set(round(fw_target[i], 1))
        sim.set_joint_targets(pose_rad)
        status_var.set(label_txt)

    def on_reset_scene():
        if state["demo_running"]:
            return
        sim.reset_scene()
        sync_sliders_from_sim()
        update_overhead_preview(force=True)
        status_var.set("场景与 4 个工件已重置")

    row_btn1 = tk.Frame(btn_card, bg="#11161f")
    row_btn1.pack(fill="x", pady=(0, 3))
    demo_btn = tk.Button(
        row_btn1, text="▶ 自动演示 4 格分拣", command=on_run_demo,
        bg="#10b981", fg="#052e16", activebackground="#34d399", font=font_bold, relief="flat", pady=5
    )
    demo_btn.pack(side="left", fill="x", expand=True, padx=(0, 6))
    stop_btn = tk.Button(
        row_btn1, text="⏹ 停止", command=on_stop_demo, state="disabled",
        bg="#ef4444", fg="#ffffff", disabledforeground="#94a3b8", font=font_bold, relief="flat", width=8, pady=5
    )
    stop_btn.pack(side="right")

    row_btn2 = tk.Frame(btn_card, bg="#11161f")
    row_btn2.pack(fill="x")
    fold_btn = tk.Button(
        row_btn2, text="折叠位(!RESET)", command=lambda: on_go_pose(REST_JOINTS, "已切换：折叠位 (!RESET: 0,-73,180,0,0,0)"),
        bg="#1e293b", fg="#e2e8f0", font=font_norm, relief="flat", pady=4
    )
    fold_btn.pack(side="left", fill="x", expand=True, padx=(0, 3))
    home_btn = tk.Button(
        row_btn2, text="L形零位(!HOME)", command=lambda: on_go_pose(HOME_JOINTS, "已切换：L形零位 (!HOME: 0,0,90,0,0,0)"),
        bg="#1e293b", fg="#e2e8f0", font=font_norm, relief="flat", pady=4
    )
    home_btn.pack(side="left", fill="x", expand=True, padx=3)
    standby_btn = tk.Button(
        row_btn2, text="待机位", command=lambda: on_go_pose(STANDBY_JOINTS, "已切换：待机位"),
        bg="#1e293b", fg="#e2e8f0", font=font_norm, relief="flat", pady=4
    )
    standby_btn.pack(side="left", fill="x", expand=True, padx=3)
    reset_btn = tk.Button(
        row_btn2, text="重置场景", command=on_reset_scene,
        bg="#1e293b", fg="#e2e8f0", font=font_norm, relief="flat", pady=4
    )
    reset_btn.pack(side="left", fill="x", expand=True, padx=(3, 0))

    # ---- 虚拟俯拍摄像头：视角预览 + 位姿控制 ----
    cam_card = tk.Frame(left_panel, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=8, pady=4)
    cam_card.pack(fill="both", expand=True, padx=10, pady=(3, 6))
    cam_head = tk.Frame(cam_card, bg="#18202c")
    cam_head.pack(fill="x", pady=(0, 2))
    tk.Label(cam_head, text="虚拟俯拍摄像头 · 可拖动", bg="#18202c", fg="#94a3b8", font=font_bold).pack(side="left")
    tk.Checkbutton(
        cam_head, text="实时刷新", variable=preview_var,
        bg="#18202c", fg="#cbd5e1", selectcolor="#0f172a", activebackground="#18202c", font=font_norm
    ).pack(side="right")

    # 预览画布：固定 4:3 等比缩放居中显示，不再被窗口裁切
    canvas = tk.Canvas(cam_card, bg="#0b0e14", height=158, highlightthickness=0, bd=0)
    canvas.pack(fill="both", expand=True, pady=(2, 3))

    def _schedule_camera_save():
        if state["cam_save_job"] is not None:
            try:
                root.after_cancel(state["cam_save_job"])
            except Exception:
                pass
        def _do():
            state["cam_save_job"] = None
            try:
                save_camera_config(state["cam_cfg"])
            except Exception:
                pass
        state["cam_save_job"] = root.after(450, _do)

    def update_overhead_preview(force=False):
        if state["closed"] or not preview_var.get():
            return
        now = time.perf_counter()
        if not force and (now - state["last_cam_t"] < 0.2):
            return
        state["last_cam_t"] = now
        try:
            fr = camera_frame(state["cam_cfg"])
            try:
                pil_img = sim.render_camera(
                    fr["pos"], fr["target"], up=fr["up"], width=300, height=225, fov=fr["fov"],
                    renderer=p.ER_BULLET_HARDWARE_OPENGL,
                )
            except Exception:
                pil_img = sim.render_camera(
                    fr["pos"], fr["target"], up=fr["up"], width=300, height=225, fov=fr["fov"],
                    renderer=p.ER_TINY_RENDERER,
                )
            cw, ch = canvas.winfo_width(), canvas.winfo_height()
            if cw < 20 or ch < 20:
                cw, ch = 304, 228
            scale = min(cw / 300.0, ch / 225.0)
            nw, nh = max(1, int(300 * scale)), max(1, int(225 * scale))
            if (nw, nh) != (300, 225):
                pil_img = pil_img.resize((nw, nh), Image.BILINEAR)
            photo = ImageTk.PhotoImage(pil_img)
            state["photo"] = photo
            canvas.delete("all")
            cx, cy = cw // 2, ch // 2
            canvas.create_image(cx, cy, image=photo, anchor="center")
            state["preview_rect"] = (cx - nw // 2, cy - nh // 2, nw, nh)
        except Exception:
            pass

    # 摄像头数值输入框（两行三列，紧凑排列；也可直接在预览画布上拖动）
    cam_vars = {k: tk.StringVar(value=f"{state['cam_cfg'][k]:.1f}") for k in CAMERA_DEFAULT}
    cam_steps = {"x_mm": 5.0, "y_mm": 5.0, "z_mm": 10.0, "tilt_deg": 1.0, "yaw_deg": 5.0, "fov_deg": 1.0}

    def set_camera_state(cfg, save=False):
        cfg = normalize_camera(cfg)
        state["cam_cfg"] = cfg
        for k in CAMERA_DEFAULT:
            cam_vars[k].set(f"{cfg[k]:.1f}")
        sim.update_camera_marker(cfg)
        update_overhead_preview(force=True)
        if save:
            if state["cam_save_job"] is not None:
                try:
                    root.after_cancel(state["cam_save_job"])
                except Exception:
                    pass
                state["cam_save_job"] = None
            try:
                save_camera_config(cfg)
            except Exception:
                pass
        else:
            _schedule_camera_save()

    def on_cam_spin_commit(*_):
        try:
            vals = {k: float(cam_vars[k].get()) for k in CAMERA_DEFAULT}
        except Exception:
            for k in CAMERA_DEFAULT:
                cam_vars[k].set(f"{state['cam_cfg'][k]:.1f}")
            return
        cfg = normalize_camera(vals)
        cur = state["cam_cfg"]
        if all(abs(cfg[k] - cur[k]) < 1e-9 for k in CAMERA_DEFAULT):
            for k in CAMERA_DEFAULT:
                cam_vars[k].set(f"{cfg[k]:.1f}")
            return
        set_camera_state(cfg, save=True)
        status_var.set(
            f"摄像头位姿已更新: ({cfg['x_mm']:.0f}, {cfg['y_mm']:.0f}, {cfg['z_mm']:.0f}) mm"
            f" 倾角 {cfg['tilt_deg']:.1f}° 偏航 {cfg['yaw_deg']:.1f}° FOV {cfg['fov_deg']:.0f}°"
        )

    cam_grid = tk.Frame(cam_card, bg="#18202c")
    cam_grid.pack(fill="x", pady=(0, 1))
    for c in range(3):
        cam_grid.grid_columnconfigure(c, weight=1, uniform="camcol")
    for idx, k in enumerate(("x_mm", "y_mm", "z_mm", "tilt_deg", "yaw_deg", "fov_deg")):
        r, c = divmod(idx, 3)
        cell = tk.Frame(cam_grid, bg="#18202c")
        cell.grid(row=r, column=c, sticky="ew", padx=1, pady=1)
        label_text = {
            "x_mm": "X mm", "y_mm": "Y mm", "z_mm": "Z mm",
            "tilt_deg": "倾角 °", "yaw_deg": "偏航 °", "fov_deg": "FOV °",
        }[k]
        tk.Label(cell, text=label_text, bg="#18202c", fg="#94a3b8", font=font_small, width=5, anchor="w").pack(side="left")
        lo, hi = CAMERA_LIMITS[k]
        sb = tk.Spinbox(
            cell, from_=lo, to=hi, increment=cam_steps[k],
            textvariable=cam_vars[k], width=6, font=font_mono_s,
            bg="#0f172a", fg="#e2e8f0", buttonbackground="#1e293b",
            relief="flat", highlightthickness=0, insertbackground="#e2e8f0",
            justify="right", command=on_cam_spin_commit,
        )
        sb.pack(side="right", padx=(1, 2))
        sb.bind("<Return>", on_cam_spin_commit)
        sb.bind("<KP_Enter>", on_cam_spin_commit)
        sb.bind("<FocusOut>", on_cam_spin_commit)

    tk.Label(
        cam_card,
        text="预览内：左键拖动转视角 · 右键拖动平移 · 滚轮升降 ｜ 数值框可直接输入回车生效",
        bg="#18202c", fg="#64748b", font=font_small, anchor="w",
    ).pack(fill="x")

    def apply_preset(name):
        cfg = dict(CAMERA_PRESETS[name])
        set_camera_state(cfg, save=True)
        status_var.set(
            "摄像头已恢复：" + ("默认 500mm 正俯拍" if name == "default" else "全景（含四格料格）")
        )

    cam_btn_row = tk.Frame(cam_card, bg="#18202c")
    cam_btn_row.pack(fill="x", pady=(2, 0))
    tk.Button(
        cam_btn_row, text="默认 500mm 俯拍", command=lambda: apply_preset("default"),
        bg="#1e293b", fg="#e2e8f0", font=font_small, relief="flat", pady=3,
    ).pack(side="left", fill="x", expand=True, padx=(0, 3))
    tk.Button(
        cam_btn_row, text="全景（含四格）", command=lambda: apply_preset("full"),
        bg="#1e293b", fg="#e2e8f0", font=font_small, relief="flat", pady=3,
    ).pack(side="left", fill="x", expand=True, padx=(3, 0))

    # ---- 预览画布上的鼠标拖动交互 ----
    drag = {"mode": None, "x": 0, "y": 0}

    def _canvas_world_per_px():
        fr = camera_frame(state["cam_cfg"])
        rect = state.get("preview_rect") or (0, 0, 300, 225)
        disp_h = max(1, rect[3])
        z = fr["cfg"]["z_mm"] / 1000.0
        return 2.0 * z * math.tan(math.radians(fr["fov"]) / 2.0) / disp_h, fr

    def on_cam_press(event, mode):
        drag["mode"] = mode
        drag["x"], drag["y"] = event.x, event.y
        try:
            canvas.config(cursor="fleur")
        except Exception:
            pass

    def on_cam_drag(event):
        mode = drag["mode"]
        if not mode:
            return
        dx, dy = event.x - drag["x"], event.y - drag["y"]
        drag["x"], drag["y"] = event.x, event.y
        cfg = dict(state["cam_cfg"])
        if mode == "orbit":
            cfg["yaw_deg"] = cfg["yaw_deg"] + dx * 0.35
            cfg["tilt_deg"] = cfg["tilt_deg"] + dy * 0.25
            set_camera_state(cfg, save=False)
        elif mode == "pan":
            wpp, fr = _canvas_world_per_px()
            # 拖拽方向与画面内容移动方向一致：沿画面上/下(up)与右(right)反推相机平移
            for i, key in ((0, "x_mm"), (1, "y_mm")):
                delta_m = fr["up"][i] * dy * wpp - fr["right"][i] * dx * wpp
                cfg[key] = cfg[key] + delta_m * 1000.0
            set_camera_state(cfg, save=False)

    def on_cam_release(_event=None):
        if drag["mode"]:
            drag["mode"] = None
            try:
                canvas.config(cursor="crosshair")
            except Exception:
                pass
            set_camera_state(state["cam_cfg"], save=True)

    def on_cam_wheel(event):
        step = getattr(event, "delta", 0)
        if step == 0:
            return "break"
        factor = 0.92 if step > 0 else 1.0 / 0.92
        cfg = dict(state["cam_cfg"])
        cfg["z_mm"] = cfg["z_mm"] * factor
        set_camera_state(cfg, save=False)
        _schedule_camera_save()
        return "break"

    last_size = {"w": 0, "h": 0}

    def on_canvas_configure(event):
        if (event.width, event.height) != (last_size["w"], last_size["h"]):
            last_size["w"], last_size["h"] = event.width, event.height
            update_overhead_preview(force=True)

    canvas.config(cursor="crosshair")
    canvas.bind("<ButtonPress-1>", lambda e: on_cam_press(e, "orbit"))
    canvas.bind("<B1-Motion>", on_cam_drag)
    canvas.bind("<ButtonRelease-1>", on_cam_release)
    canvas.bind("<ButtonPress-3>", lambda e: on_cam_press(e, "pan"))
    canvas.bind("<B3-Motion>", on_cam_drag)
    canvas.bind("<ButtonRelease-3>", on_cam_release)
    canvas.bind("<MouseWheel>", on_cam_wheel)
    canvas.bind("<Configure>", on_canvas_configure)

    # ================= 3D 视口：同一 Tk 窗口内画布 + 隐藏 PyBullet 硬件离屏渲染 =================
    VIEW_HOME = {"yaw": 48.0, "pitch": -28.0, "dist": 0.62, "target": [0.11, 0.0, 0.14]}

    def _view_eye_target():
        v = state["view"]
        yaw = math.radians(v["yaw"])
        pitch = math.radians(v["pitch"])
        d = v["dist"]
        t = v["target"]
        eye = [
            t[0] + d * math.cos(pitch) * math.sin(yaw),
            t[1] - d * math.cos(pitch) * math.cos(yaw),
            t[2] - d * math.sin(pitch),
        ]
        return eye, list(t)

    def update_3d_view(force=False):
        if state["closed"]:
            return
        cw, ch = view_canvas.winfo_width(), view_canvas.winfo_height()
        if cw < 40 or ch < 40:
            return
        now = time.perf_counter()
        if not force and not state["view_dirty"] and (now - state["last_view_t"] < 1.0 / 28.0):
            return
        state["last_view_t"] = now
        state["view_dirty"] = False
        state["view_size"] = (cw, ch)
        eye, target = _view_eye_target()
        try:
            img = sim.render_camera(
                eye, target, up=(0, 0, 1), width=cw, height=ch, fov=90.0,
                renderer=p.ER_BULLET_HARDWARE_OPENGL,
            )
        except Exception:
            try:
                img = sim.render_camera(
                    eye, target, up=(0, 0, 1), width=cw, height=ch, fov=90.0,
                    renderer=p.ER_TINY_RENDERER,
                )
            except Exception:
                return
        try:
            photo = ImageTk.PhotoImage(img, master=root)
            state["view_photo"] = photo
            if state["view_item"] is None:
                state["view_item"] = view_canvas.create_image(0, 0, anchor="nw", image=photo)
            else:
                view_canvas.itemconfig(state["view_item"], image=photo)
                view_canvas.coords(state["view_item"], 0, 0)
        except Exception:
            pass

    def on_view_press(event):
        kind = "orbit" if getattr(event, "num", 1) == 1 else "pan"
        state["view_drag"] = (kind, event.x, event.y)
        state["view_dirty"] = True

    def on_view_drag(event):
        drag = state["view_drag"]
        if not drag:
            return
        kind, lx, ly = drag
        dx, dy = event.x - lx, event.y - ly
        state["view_drag"] = (kind, event.x, event.y)
        v = state["view"]
        if kind == "orbit":
            v["yaw"] = (v["yaw"] - dx * 0.35) % 360.0
            v["pitch"] = max(-89.0, min(-5.0, v["pitch"] + dy * 0.25))
        else:
            yaw = math.radians(v["yaw"])
            pitch = math.radians(v["pitch"])
            # f = 相机指向目标的单位向量；right = f × world_up；up2 = right × f
            fx = -math.cos(pitch) * math.sin(yaw)
            fy = math.cos(pitch) * math.cos(yaw)
            fz = math.sin(pitch)
            rx, ry = fy, -fx
            rl = math.hypot(rx, ry) or 1.0
            rx, ry = rx / rl, ry / rl
            ux, uy, uz = ry * fz, -rx * fz, rx * fy - ry * fx
            k = 2.0 * math.tan(math.radians(45.0)) * v["dist"] / max(1, view_canvas.winfo_height())
            v["target"][0] += -rx * dx * k + ux * dy * k
            v["target"][1] += -ry * dx * k + uy * dy * k
            v["target"][2] += uz * dy * k
        state["view_dirty"] = True

    def on_view_release(_event=None):
        state["view_drag"] = None

    def on_view_wheel(event):
        delta = getattr(event, "delta", 0)
        if delta:
            factor = 0.9 if delta > 0 else 1.0 / 0.9
            v = state["view"]
            v["dist"] = max(0.15, min(4.0, v["dist"] * factor))
            state["view_dirty"] = True
        return "break"

    def on_view_reset(_event=None):
        v = state["view"]
        v["yaw"] = VIEW_HOME["yaw"]
        v["pitch"] = VIEW_HOME["pitch"]
        v["dist"] = VIEW_HOME["dist"]
        v["target"] = list(VIEW_HOME["target"])
        state["view_dirty"] = True

    def on_view_configure(_event=None):
        state["view_dirty"] = True

    view_canvas.bind("<ButtonPress-1>", on_view_press)
    view_canvas.bind("<B1-Motion>", on_view_drag)
    view_canvas.bind("<ButtonRelease-1>", on_view_release)
    view_canvas.bind("<ButtonPress-3>", on_view_press)
    view_canvas.bind("<B3-Motion>", on_view_drag)
    view_canvas.bind("<ButtonRelease-3>", on_view_release)
    view_canvas.bind("<MouseWheel>", on_view_wheel)
    view_canvas.bind("<Double-Button-1>", on_view_reset)
    view_canvas.bind("<Configure>", on_view_configure)

    # 初始渲染：单窗口内左侧控制台 + 右侧 3D 视口
    root.update_idletasks()
    root.update()
    update_overhead_preview(force=True)
    update_3d_view(force=True)
    root.after(120, lambda: (update_overhead_preview(force=True), update_3d_view(force=True)))

    smoke_sec = float(os.environ.get("SIM_SMOKE_SEC", "0") or 0)
    t_start = time.perf_counter()

    try:
        with _WinHighResTimer():
            next_frame_t = time.perf_counter()
            while not state["closed"] and p.isConnected():
                if smoke_sec > 0 and (time.perf_counter() - t_start) >= smoke_sec:
                    print(f"[GUI-SMOKE] {smoke_sec:.1f}s 冒烟通过，正常退出", flush=True)
                    break

                if mode_var.get() == "joint":
                    q_cmd = fw_deg_to_urdf_rad([v.get() for v in joint_vars])
                    sim.set_joint_targets(q_cmd)
                else:
                    tx = ik_vars[0].get() / 1000.0
                    ty = ik_vars[1].get() / 1000.0
                    tz = ik_vars[2].get() / 1000.0
                    tyaw = math.radians(ik_vars[3].get())
                    q_cmd = sim.solve_ik([tx, ty, tz], yaw_rad=tyaw)
                    sim.set_joint_targets(q_cmd)
                    update_serial_hint(urdf_rad_to_fw_deg(sim.get_joint_positions()))

                for _ in range(SUBSTEPS_PER_FRAME):
                    p.stepSimulation()

                ee_pos, _ = sim.get_ee_pose()
                tcp_var.set(
                    f"末端 TCP: X={ee_pos[0]*1000:5.1f}  Y={ee_pos[1]*1000:5.1f}  Z={ee_pos[2]*1000:5.1f} mm"
                )
                update_overhead_preview()
                update_3d_view()
                try:
                    root.update()
                except tk.TclError:
                    break

                next_frame_t += FRAME_DT
                now = time.perf_counter()
                if now - next_frame_t > 0.05:
                    next_frame_t = now
                else:
                    _sleep_until(next_frame_t)
    except p.error:
        pass
    finally:
        try:
            save_camera_config(state["cam_cfg"])
        except Exception:
            pass
        try:
            root.destroy()
        except Exception:
            pass
        if p.isConnected():
            p.disconnect()


def main():
    parser = argparse.ArgumentParser(description="木子晓汶一代 (switchpi-dummy) 6轴机械臂 3D 物理仿真")
    parser.add_argument("--headless", action="store_true", help="无头运行验收并生成 preview_muzi_v1.png")
    parser.add_argument(
        "--gpu-reset", "--select-gpu", dest="gpu_reset", action="store_true",
        help="重新弹出渲染显卡选择（仅打包后的 exe 生效）",
    )
    args = parser.parse_args()

    if not args.headless and (is_frozen() or os.environ.get("MUZISIM_FORCE_GPU") == "1"):
        try:
            _gpu_cfg, relaunched = ensure_gpu_preference(force_reset=args.gpu_reset)
            if relaunched:
                return
        except Exception as exc:
            import traceback

            tb = traceback.format_exc()
            print(f"[GPU] 显卡选择/首选项写入失败(继续使用默认): {exc}\n{tb}", flush=True)
            try:
                with open(os.path.join(app_dir(), "gpu_error.log"), "w", encoding="utf-8") as f:
                    f.write(tb)
            except Exception:
                pass

    try:
        if args.headless:
            run_headless()
        else:
            run_gui()
    except Exception:
        import traceback

        tb = traceback.format_exc()
        try:
            with open(os.path.join(app_dir(), "error.log"), "w", encoding="utf-8") as f:
                f.write(tb)
        except Exception:
            pass
        print(tb, flush=True)
        if not args.headless and not os.environ.get("SIM_SMOKE_SEC") and os.environ.get("MUZISIM_NO_MSGBOX") != "1":
            try:
                from tkinter import Tk, messagebox

                _r = Tk()
                _r.withdraw()
                messagebox.showerror("木子仿真启动失败", tb[-1200:])
                _r.destroy()
            except Exception:
                pass
        raise


if __name__ == "__main__":
    main()