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

import numpy as np
import pybullet as p
import pybullet_data
from PIL import Image, ImageDraw, ImageFont

# ======================== 路径与参数常量 ========================

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
URDF_PATH = os.path.join(SIM_DIR, "model_a_dummy", "model_a_dummy_v1.urdf")
PREVIEW_PATH = os.path.join(SIM_DIR, "preview_muzi_v1.png")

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

# 500mm 高度虚拟俯拍摄像头配置 (模拟 ESP32-CAM 俯拍机位)
OVERHEAD_CAM_EYE = [0.155, 0.0, 0.50]
OVERHEAD_CAM_TARGET = [0.155, 0.0, 0.0]
OVERHEAD_CAM_UP = [1.0, 0.0, 0.0]  # 图像上方朝 +X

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
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(1.0 / 240.0)
        p.setPhysicsEngineParameter(numSolverIterations=100)

        if gui:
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
        # 地面 (置于工作台下方)
        p.loadURDF("plane.urdf", basePosition=[0, 0, -0.04])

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
        return np.array(state[4], dtype=float), np.array(state[5], dtype=float)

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
            float(np.clip(q_sol[i], LOWER_LIMITS[i], UPPER_LIMITS[i]))
            for i in range(6)
        ]
        return q_clamped

    def move_to_joints(self, target_q, duration_s=0.65, realtime=False, step_cb=None):
        start_q = np.array(self.get_joint_positions(), dtype=float)
        end_q = np.array(target_q, dtype=float)
        steps = max(20, int(duration_s * SIM_HZ))
        settle_steps = 30
        total_steps = steps + settle_steps

        if not realtime:
            for k in range(1, total_steps + 1):
                if k <= steps:
                    # 五次多项式平滑插值 (S 曲线起停)
                    t = k / steps
                    s = 10 * t**3 - 15 * t**4 + 6 * t**5
                    q_cmd = start_q + s * (end_q - start_q)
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
                        q_cmd = start_q + s * (end_q - start_q)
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
        err_mm = float(np.linalg.norm(actual_pos - np.array(target_pos)) * 1000.0)
        return q_sol, actual_pos, err_mm

    def attach_workpiece(self, workpiece_id):
        """使用物理固定约束模拟夹爪闭合夹持工件"""
        self.release_workpiece()
        ee_pos, ee_orn = self.get_ee_pose()
        obj_pos, obj_orn = p.getBasePositionAndOrientation(workpiece_id)
        inv_ee_pos, inv_ee_orn = p.invertTransform(ee_pos.tolist(), ee_orn.tolist())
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
        rgb = np.asarray(rgba, dtype=np.uint8).reshape((height, width, 4))[:, :, :3]
        return Image.fromarray(rgb)

    def run_pick_and_place_demo(
        self,
        workpiece_indices=(0, 1),
        realtime=False,
        capture_frames=False,
        step_cb=None,
        status_cb=None,
    ):
        """
        执行完整「待机 → 工件上方 → 降落抓取 → 抬起搬运 → 目标料格释放 → 回待机」验证
        """
        logs = []
        frames = {}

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
                eye=OVERHEAD_CAM_EYE, target=OVERHEAD_CAM_TARGET, up=OVERHEAD_CAM_UP, fov=56.0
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
                eye=OVERHEAD_CAM_EYE, target=OVERHEAD_CAM_TARGET, up=OVERHEAD_CAM_UP, fov=56.0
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
    print(f"[尺寸核对] base_link AABB min={np.round(base_aabb_min, 4)}, max={np.round(base_aabb_max, 4)}")
    print(f"[尺寸核对] L形零位 (q=0) ee_link TCP 位置: {np.round(ee_home_pos, 4)} m")

    # 3. 执行全部 4 个工件完整分拣演示 (红/蓝/绿/黄四格全覆盖)
    logs, frames = sim.run_pick_and_place_demo(workpiece_indices=(0, 1, 2, 3), realtime=False, capture_frames=True)

    print("\n[轨迹与逆解误差验收]")
    max_err_mm = 0.0
    for step_name, tgt, act, err_mm in logs:
        if tgt is None:
            print(f"  {step_name:<22s} | 实际={np.round(act, 4)}")
        else:
            max_err_mm = max(max_err_mm, err_mm)
            print(f"  {step_name:<22s} | 目标={np.round(tgt, 4)} | 实际={np.round(act, 4)} | 误差={err_mm:5.2f} mm")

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


def run_gui():
    import ctypes
    import tkinter as tk
    from PIL import ImageTk

    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    sim = MuziDummySim(gui=True)
    print("[GUI] 木子晓汶一代 3D 纯净视口 + 高清中文控制台已启动！", flush=True)

    root = tk.Tk()
    root.title("木子晓汶一代 机械臂仿真控制台")
    root.configure(bg="#11161f")
    root.geometry("460x890+24+20")
    root.minsize(420, 760)

    font_title = ("Microsoft YaHei UI", 11, "bold")
    font_norm = ("Microsoft YaHei UI", 9)
    font_bold = ("Microsoft YaHei UI", 9, "bold")
    font_mono = ("Consolas", 9)

    state = {
        "closed": False,
        "demo_running": False,
        "cancel_demo": False,
        "last_cam_t": 0.0,
        "photo": None,
    }

    def on_close():
        state["closed"] = True
        state["cancel_demo"] = True

    root.protocol("WM_DELETE_WINDOW", on_close)

    # ---- 顶部状态与实时末端坐标 ----
    top_card = tk.Frame(root, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=12, pady=10)
    top_card.pack(fill="x", padx=12, pady=(10, 6))

    tk.Label(
        top_card, text="木子晓汶一代 · 6轴机械臂仿真控制台", bg="#18202c", fg="#e6edf7", font=font_title
    ).pack(anchor="w")

    status_var = tk.StringVar(value="就绪：可拖动滑块或点击自动演示")
    tcp_var = tk.StringVar(value="末端 TCP: X=--- mm  Y=--- mm  Z=--- mm")
    tk.Label(top_card, textvariable=status_var, bg="#18202c", fg="#34d399", font=font_bold).pack(anchor="w", pady=(4, 2))
    tk.Label(top_card, textvariable=tcp_var, bg="#18202c", fg="#94a3b8", font=font_mono).pack(anchor="w")

    # ---- 控制模式切换 ----
    mode_card = tk.Frame(root, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=12, pady=8)
    mode_card.pack(fill="x", padx=12, pady=4)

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
    joint_card = tk.Frame(root, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=12, pady=8)
    joint_card.pack(fill="x", padx=12, pady=4)
    tk.Label(
        joint_card, text="关节角控制 (真机固件度，J3: 90°=L形 / 180°=折叠)", bg="#18202c", fg="#94a3b8", font=font_bold
    ).pack(anchor="w", pady=(0, 4))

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
        row.pack(fill="x", pady=1)
        tk.Label(row, text=label_cn, width=12, anchor="w", bg="#18202c", fg="#e2e8f0", font=font_norm).pack(side="left")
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
            length=190,
            bg="#18202c",
            fg="#e2e8f0",
            troughcolor="#0b1018",
            highlightthickness=0,
            bd=0,
            sliderrelief="flat",
        ).pack(side="right", fill="x", expand=True, padx=4)

    update_serial_hint()
    hint_box = tk.Frame(joint_card, bg="#0f172a", padx=6, pady=4)
    hint_box.pack(fill="x", pady=(6, 0))
    tk.Entry(
        hint_box, textvariable=cmd_multi_var, state="readonly",
        readonlybackground="#0f172a", fg="#34d399", font=("Consolas", 8),
        relief="flat", bd=0, highlightthickness=0
    ).pack(fill="x")
    tk.Entry(
        hint_box, textvariable=cmd_single_var, state="readonly",
        readonlybackground="#0f172a", fg="#38bdf8", font=("Consolas", 8),
        relief="flat", bd=0, highlightthickness=0
    ).pack(fill="x")

    # ---- 末端 XYZ 逆解滑块区 (mm) ----
    ik_card = tk.Frame(root, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=12, pady=8)
    ik_card.pack(fill="x", padx=12, pady=4)
    tk.Label(ik_card, text="末端位置逆解控制 (毫米 / 度)", bg="#18202c", fg="#94a3b8", font=font_bold).pack(anchor="w", pady=(0, 4))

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
        row.pack(fill="x", pady=1)
        tk.Label(row, text=label_cn, width=12, anchor="w", bg="#18202c", fg="#e2e8f0", font=font_norm).pack(side="left")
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
            length=180,
            bg="#18202c",
            fg="#e2e8f0",
            troughcolor="#0b1018",
            highlightthickness=0,
            bd=0,
            sliderrelief="flat",
        ).pack(side="right", fill="x", expand=True, padx=4)

    # ---- 操作按钮区 ----
    btn_card = tk.Frame(root, bg="#11161f", pady=4)
    btn_card.pack(fill="x", padx=12)

    def sync_sliders_from_sim():
        fw_cur = urdf_rad_to_fw_deg(sim.get_joint_positions())
        for i in range(6):
            joint_vars[i].set(round(fw_cur[i], 1))
        update_serial_hint(fw_cur)
        ee_pos, _ = sim.get_ee_pose()
        ik_vars[0].set(round(float(ee_pos[0]) * 1000.0, 1))
        ik_vars[1].set(round(float(ee_pos[1]) * 1000.0, 1))
        ik_vars[2].set(round(float(ee_pos[2]) * 1000.0, 1))

    def update_overhead_preview(force=False):
        if state["closed"] or not preview_var.get():
            return
        now = time.perf_counter()
        if not force and (now - state["last_cam_t"] < 0.25):
            return
        state["last_cam_t"] = now
        try:
            pil_img = sim.render_camera(
                OVERHEAD_CAM_EYE, OVERHEAD_CAM_TARGET, up=OVERHEAD_CAM_UP, width=300, height=225, fov=56.0
            )
            photo = ImageTk.PhotoImage(pil_img)
            state["photo"] = photo
            cam_lbl.config(image=photo)
        except Exception:
            pass

    def update_ui_tick():
        if state["closed"] or not p.isConnected():
            return False
        try:
            ee_pos, _ = sim.get_ee_pose()
            tcp_var.set(
                f"末端 TCP: X={ee_pos[0]*1000:5.1f}  Y={ee_pos[1]*1000:5.1f}  Z={ee_pos[2]*1000:5.1f} mm"
            )
            update_overhead_preview()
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
    row_btn1.pack(fill="x", pady=(0, 5))
    demo_btn = tk.Button(
        row_btn1, text="▶ 自动演示 4 格分拣", command=on_run_demo,
        bg="#10b981", fg="#052e16", activebackground="#34d399", font=font_bold, relief="flat", pady=6
    )
    demo_btn.pack(side="left", fill="x", expand=True, padx=(0, 6))
    stop_btn = tk.Button(
        row_btn1, text="⏹ 停止", command=on_stop_demo, state="disabled",
        bg="#ef4444", fg="#ffffff", disabledforeground="#94a3b8", font=font_bold, relief="flat", width=8, pady=6
    )
    stop_btn.pack(side="right")

    row_btn2 = tk.Frame(btn_card, bg="#11161f")
    row_btn2.pack(fill="x")
    fold_btn = tk.Button(
        row_btn2, text="折叠位(!RESET)", command=lambda: on_go_pose(REST_JOINTS, "已切换：折叠位 (!RESET: 0,-73,180,0,0,0)"),
        bg="#1e293b", fg="#e2e8f0", font=font_norm, relief="flat", pady=5
    )
    fold_btn.pack(side="left", fill="x", expand=True, padx=(0, 3))
    home_btn = tk.Button(
        row_btn2, text="L形零位(!HOME)", command=lambda: on_go_pose(HOME_JOINTS, "已切换：L形零位 (!HOME: 0,0,90,0,0,0)"),
        bg="#1e293b", fg="#e2e8f0", font=font_norm, relief="flat", pady=5
    )
    home_btn.pack(side="left", fill="x", expand=True, padx=3)
    standby_btn = tk.Button(
        row_btn2, text="待机位", command=lambda: on_go_pose(STANDBY_JOINTS, "已切换：待机位"),
        bg="#1e293b", fg="#e2e8f0", font=font_norm, relief="flat", pady=5
    )
    standby_btn.pack(side="left", fill="x", expand=True, padx=3)
    reset_btn = tk.Button(
        row_btn2, text="重置场景", command=on_reset_scene,
        bg="#1e293b", fg="#e2e8f0", font=font_norm, relief="flat", pady=5
    )
    reset_btn.pack(side="left", fill="x", expand=True, padx=(3, 0))

    # ---- 500mm 俯拍摄像头实时预览小窗 ----
    cam_card = tk.Frame(root, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=10, pady=8)
    cam_card.pack(fill="both", expand=True, padx=12, pady=(6, 10))
    cam_head = tk.Frame(cam_card, bg="#18202c")
    cam_head.pack(fill="x", pady=(0, 4))
    tk.Label(cam_head, text="500mm 虚拟俯拍摄像头视角", bg="#18202c", fg="#94a3b8", font=font_bold).pack(side="left")
    preview_var = tk.BooleanVar(value=True)
    tk.Checkbutton(
        cam_head, text="实时刷新", variable=preview_var,
        bg="#18202c", fg="#cbd5e1", selectcolor="#0f172a", activebackground="#18202c", font=font_norm
    ).pack(side="right")

    cam_lbl = tk.Label(cam_card, bg="#0b0e14")
    cam_lbl.pack(expand=True)
    update_overhead_preview(force=True)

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
            root.destroy()
        except Exception:
            pass
        if p.isConnected():
            p.disconnect()


def main():
    parser = argparse.ArgumentParser(description="木子晓汶一代 (switchpi-dummy) 6轴机械臂 3D 物理仿真")
    parser.add_argument("--headless", action="store_true", help="无头运行验收并生成 preview_muzi_v1.png")
    args = parser.parse_args()

    if args.headless:
        run_headless()
    else:
        run_gui()


if __name__ == "__main__":
    main()
