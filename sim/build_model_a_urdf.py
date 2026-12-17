#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
将 SolidWorks 装配体导出的木子晓汶/普赢真机全套零件 (research/dummy/model/A/STL文件（全）)
自动转换为 1:1 高保真 PyBullet 仿真 URDF (model_a_dummy_v1.urdf)。

核心工程保证：
1. 右手系刚体坐标变换 (det = +1，无镜像翻转)：
     x_r = (z_sw - 64.8) * 0.001   (机械臂正前方 +X)
     y_r = (x_sw - 55.6) * 0.001   (机械臂左侧 +Y)
     z_r = (y_sw - 1.3)  * 0.001   (竖直向上 +Z，底座平贴 z=0)
2. 保留真实 42/35 步进电机、普赢 minif-11-50/min8-50 谐波减速器、同步带与同步轮、F103 绿驱动板；
3. 规避 PyBullet OpenGL3 单 link 多 visual 颜色覆盖 Bug：每种材质拆分为独立单色 fixed 视觉子连杆，
   确保 Purple/Blue/Silver/Black/Green/Red 色彩精准还原。
"""

import os
import sys
import numpy as np
import trimesh

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = r"d:\code\GraduationProject\research\dummy\model\A\STL文件（全）"
OUT_DIR = os.path.join(SIM_DIR, "model_a_dummy")
MESH_OUT_DIR = os.path.join(OUT_DIR, "meshes")
URDF_OUT_PATH = os.path.join(OUT_DIR, "model_a_dummy_v1.urdf")

# SolidWorks 装配体参考原点 (mm)
SW_X0 = 55.6
SW_Y0 = 1.3
SW_Z0 = 64.8

# 各连杆坐标系原点在机器人世界坐标中的位置 (m)
LINK_ORIGINS = {
    "base_link": np.array([0.0000, 0.0, 0.0000]),
    "link1":     np.array([0.0000, 0.0, 0.0955]),
    "link2":     np.array([0.0350, 0.0, 0.1265]),
    "link3":     np.array([0.0350, 0.0, 0.2725]),
    "link4":     np.array([0.0350, 0.0, 0.3245]),
    "link5":     np.array([0.1520, 0.0, 0.3245]),
    "link6":     np.array([0.2145, 0.0, 0.3245]),
}

SKIP_KEYWORDS = ("螺丝", "垫片", "hex nuts", "螺母", "Dummy-0012", "Dummy-0007")


def sw_to_robot(verts_mm: np.ndarray) -> np.ndarray:
    """SolidWorks (x, y, z) mm -> Robot right-handed (x_r, y_r, z_r) m."""
    out = np.empty_like(verts_mm, dtype=np.float64)
    out[:, 0] = (verts_mm[:, 2] - SW_Z0) * 0.001
    out[:, 1] = (verts_mm[:, 0] - SW_X0) * 0.001
    out[:, 2] = (verts_mm[:, 1] - SW_Y0) * 0.001
    return out


def classify_stl(fname: str):
    """返回 (link_name, group_key) 或 None(跳过)。"""
    if not fname.lower().endswith(".stl"):
        return None
    for kw in SKIP_KEYWORDS:
        if kw in fname:
            return None

    # 1. BASE Moudle + 35-47-7 轴承
    if fname.startswith("Dummy - BASE Moudle") or fname.startswith("Dummy - 35-47-7"):
        if any(k in fname for k in ("Dummy-0004", "Dummy-0006", "Dummy-0016", "Dummy-0037", "Dummy-0017", "Dummy-0035")):
            return ("base_link", "base_body")
        if any(k in fname for k in ("42-34步进电机", "Dummy-0019", "DC5V_JACK")):
            return ("base_link", "base_motor")
        if "Dummy-0018" in fname:
            return ("base_link", "base_pcb")
        if any(k in fname for k in ("减速机", "35-47-7轴承", "Power Push Button")):
            return ("base_link", "base_metal")
        return ("base_link", "base_metal")

    # 2. J1
    if fname.startswith("Dummy - J1-1"):
        return ("link1", "link1_body")

    # 3. J2&J3 (大臂双42电机+绿板+双minif-11-50+同步带轮)
    if fname.startswith("Dummy - J2&J3-1"):
        if "Dummy-0019" in fname:
            # 去掉电机后塑料罩，露出木子绿 F103 驱动板
            return None
        if "Dummy-0009" in fname:
            return ("link2", "link2_body")
        if "步进电机" in fname:
            return ("link2", "link2_motor")
        if "Dummy-0018" in fname:
            return ("link2", "link2_pcb")
        if "同步带" in fname:
            return ("link2", "link2_belt")
        return ("link2", "link2_metal")

    # 4. J4 (肘部: 35-28电机+绿板+红尾盖+minif-11-50)
    if fname.startswith("Dummy - J4-1"):
        if any(k in fname for k in ("Dummy-0008", "Dummy-0022")):
            return ("link3", "link3_body")
        if "步进电机" in fname:
            return ("link3", "link3_motor")
        if "Dummy-0020" in fname:
            return ("link3", "link3_pcb")
        if "Dummy-0021" in fname:
            return ("link3", "link3_cap")
        return ("link3", "link3_metal")

    # 5. J5 (小臂: 35-20电机+绿板+同步带轮+min8-50减速器)
    if fname.startswith("Dummy - J5-1"):
        if "Dummy-0021" in fname:
            # 去掉驱动后罩，露出绿驱动板
            return None
        if any(k in fname for k in ("Dummy-0002", "Dummy-0011")):
            return ("link4", "link4_body")
        if "步进电机" in fname:
            return ("link4", "link4_motor")
        if "Dummy-0020" in fname:
            return ("link4", "link4_pcb")
        if "同步带" in fname:
            return ("link4", "link4_belt")
        return ("link4", "link4_metal")

    # 6. J6 (腕部 U 型架 + 35-20电机 + 绿板)
    if fname.startswith("Dummy - J6-1"):
        if "Dummy-0021" in fname:
            return None
        if "Dummy-0003" in fname:
            return ("link5", "link5_body")
        if "步进电机" in fname:
            return ("link5", "link5_motor")
        if "Dummy-0020" in fname:
            return ("link5", "link5_pcb")
        return ("link5", "link5_metal")

    return None


def main():
    if not os.path.isdir(SRC_DIR):
        raise FileNotFoundError(f"未找到源模型目录: {SRC_DIR}")

    os.makedirs(MESH_OUT_DIR, exist_ok=True)
    # 清理旧 STL 避免残留
    for old_f in os.listdir(MESH_OUT_DIR):
        if old_f.lower().endswith(".stl"):
            os.remove(os.path.join(MESH_OUT_DIR, old_f))

    buckets = {}
    counts = {"used": 0, "skipped": 0}
    unmatched = []

    for fname in sorted(os.listdir(SRC_DIR)):
        if not fname.lower().endswith(".stl"):
            continue
        res = classify_stl(fname)
        if res is None:
            counts["skipped"] += 1
            continue
        link_name, group_key = res
        fpath = os.path.join(SRC_DIR, fname)
        mesh = trimesh.load(fpath, force="mesh")
        if isinstance(mesh, trimesh.Scene):
            mesh = trimesh.util.concatenate(tuple(mesh.geometry.values()))
        # 变换到右手系机器人坐标，并平移至所属连杆原点
        verts = sw_to_robot(mesh.vertices) - LINK_ORIGINS[link_name]
        transformed = trimesh.Trimesh(vertices=verts, faces=mesh.faces, process=False)
        buckets.setdefault((link_name, group_key), []).append(transformed)
        counts["used"] += 1

    print(f"[Model-A] 解析完成: 纳入 {counts['used']} 个精细零件, 跳过 {counts['skipped']} 个紧固件/护盖")
    if unmatched:
        print("[警告] 未归类零件:", unmatched)

    exported = {}
    total_faces = 0
    total_col_faces = 0
    for (link_name, group_key), mesh_list in sorted(buckets.items()):
        merged = trimesh.util.concatenate(mesh_list)
        out_name = f"{group_key}.stl"
        out_path = os.path.join(MESH_OUT_DIR, out_name)
        merged.export(out_path)
        exported[group_key] = (link_name, out_name, len(merged.faces))
        total_faces += len(merged.faces)
        col_info = ""
        if group_key.endswith("_body"):
            col_mesh = merged.convex_hull
            col_name = f"{group_key[:-5]}_col.stl"
            col_path = os.path.join(MESH_OUT_DIR, col_name)
            col_mesh.export(col_path)
            total_col_faces += len(col_mesh.faces)
            col_info = f" | 凸包碰撞={len(col_mesh.faces):4d}面 ({col_name})"
        print(f"  导出 {out_name:<18s} -> {link_name:<10s} | 面数={len(merged.faces):6d} | 尺寸(mm)={ (merged.extents*1000).round(1).tolist() }{col_info}")

    print(f"[Model-A] 合并后共导出 {len(exported)} 个视觉网格(总面数={total_faces}) + 6 个轻量凸包碰撞网格(总碰撞面数={total_col_faces})")

    # 配置各视觉子连杆材质
    SUBLINK_MATS = {
        "base_motor": "motor_black",
        "base_pcb": "pcb_green",
        "base_metal": "silver_metal",
        "link2_motor": "motor_black",
        "link2_pcb": "pcb_green",
        "link2_belt": "belt_black",
        "link2_metal": "silver_metal",
        "link3_motor": "motor_black",
        "link3_pcb": "pcb_green",
        "link3_cap": "j4_red_cap",
        "link3_metal": "silver_metal",
        "link4_motor": "motor_black",
        "link4_pcb": "pcb_green",
        "link4_belt": "belt_black",
        "link4_metal": "silver_metal",
        "link5_motor": "motor_black",
        "link5_pcb": "pcb_green",
        "link5_metal": "silver_metal",
    }

    sublink_xml = []
    for group_key, (parent_link, stl_name, _) in sorted(exported.items()):
        if group_key.endswith("_body"):
            continue
        mat = SUBLINK_MATS[group_key]
        sublink_xml.append(
            f"""  <link name="{group_key}_vis">
    <inertial><origin xyz="0 0 0"/><mass value="0.0001"/><inertia ixx="1e-8" iyy="1e-8" izz="1e-8" ixy="0" iyz="0" ixz="0"/></inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/{stl_name}"/></geometry>
      <material name="{mat}"/>
    </visual>
  </link>
  <joint name="{group_key}_joint" type="fixed">
    <parent link="{parent_link}"/><child link="{group_key}_vis"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>"""
        )

    urdf_text = f"""<?xml version="1.0" encoding="utf-8"?>
<!--
  木子晓汶/普赢真机全套 CAD 模型 (来源: research/dummy/model/A/STL文件（全）)
  由 build_model_a_urdf.py 自动转换生成，1:1 保留全部真实电机、普赢谐波减速器、同步带与同步轮。
  关节限位对齐固件 dummy_robot.cpp:
    J1: ±170°, J2: -73~90°, J3: -55~90°(固件35~180°), J4: ±180°, J5: ±120°, J6: ±720°
-->
<robot name="model_a_dummy_v1">

  <material name="muzi_purple"><color rgba="0.39 0.23 0.56 1.0"/></material>
  <material name="muzi_blue"><color rgba="0.33 0.45 0.68 1.0"/></material>
  <material name="silver_metal"><color rgba="0.82 0.85 0.89 1.0"/></material>
  <material name="motor_black"><color rgba="0.11 0.12 0.14 1.0"/></material>
  <material name="pcb_green"><color rgba="0.08 0.52 0.28 1.0"/></material>
  <material name="belt_black"><color rgba="0.07 0.08 0.10 1.0"/></material>
  <material name="j4_red_cap"><color rgba="0.68 0.16 0.18 1.0"/></material>
  <material name="gripper_dark"><color rgba="0.22 0.25 0.30 1.0"/></material>
  <material name="gripper_accent"><color rgba="0.18 0.52 0.85 1.0"/></material>

  <link name="world"/>
  <joint name="world_joint" type="fixed">
    <parent link="world"/>
    <child link="base_link"/>
    <origin xyz="0.0 0.0 0.0" rpy="0 0 0"/>
  </joint>

  <!-- 底座 base_link (紫) -->
  <link name="base_link">
    <inertial>
      <origin xyz="0.0 0.0 0.05" rpy="0 0 0"/>
      <mass value="3.4"/>
      <inertia ixx="0.0063" iyy="0.0064" izz="0.0067" ixy="0" iyz="0" ixz="0"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/base_body.stl"/></geometry>
      <material name="muzi_purple"/>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/base_col.stl"/></geometry>
    </collision>
  </link>

  <!-- 连杆 1 (J1 腰部转台，钢蓝) -->
  <link name="link1">
    <inertial>
      <origin xyz="0.01 0.0 0.015" rpy="0 0 0"/>
      <mass value="0.40"/>
      <inertia ixx="0.0002" iyy="0.0002" izz="0.00025" ixy="0" iyz="0" ixz="0"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link1_body.stl"/></geometry>
      <material name="muzi_blue"/>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link1_col.stl"/></geometry>
    </collision>
  </link>

  <!-- 连杆 2 (J2&J3 大臂 L=0.146m，紫) -->
  <link name="link2">
    <inertial>
      <origin xyz="0.0 0.0 0.073" rpy="0 0 0"/>
      <mass value="0.96"/>
      <inertia ixx="0.0038" iyy="0.0038" izz="0.0005" ixy="0" iyz="0" ixz="0"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link2_body.stl"/></geometry>
      <material name="muzi_purple"/>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link2_col.stl"/></geometry>
    </collision>
  </link>

  <!-- 连杆 3 (J4 肘部 D=0.052m，钢蓝) -->
  <link name="link3">
    <inertial>
      <origin xyz="0.0 0.0 0.03" rpy="0 0 0"/>
      <mass value="0.38"/>
      <inertia ixx="0.00033" iyy="0.00037" izz="0.00015" ixy="0" iyz="0" ixz="0"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link3_body.stl"/></geometry>
      <material name="muzi_blue"/>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link3_col.stl"/></geometry>
    </collision>
  </link>

  <!-- 连杆 4 (J5 小臂 L=0.117m，钢蓝) -->
  <link name="link4">
    <inertial>
      <origin xyz="0.07 0.0 0.0" rpy="0 0 0"/>
      <mass value="0.44"/>
      <inertia ixx="0.00012" iyy="0.0011" izz="0.0011" ixy="0" iyz="0" ixz="0"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link4_body.stl"/></geometry>
      <material name="muzi_blue"/>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link4_col.stl"/></geometry>
    </collision>
  </link>

  <!-- 连杆 5 (J6 腕部 U 形架，紫) -->
  <link name="link5">
    <inertial>
      <origin xyz="0.035 0.0 0.0" rpy="0 0 0"/>
      <mass value="0.14"/>
      <inertia ixx="0.00004" iyy="0.00015" izz="0.00015" ixy="0" iyz="0" ixz="0"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link5_body.stl"/></geometry>
      <material name="muzi_purple"/>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/link5_col.stl"/></geometry>
    </collision>
  </link>

  <!-- 连杆 6 (末端银色法兰盘) -->
  <link name="link6">
    <inertial>
      <origin xyz="0.012 0.0 0.0" rpy="0 0 0"/>
      <mass value="0.015"/>
      <inertia ixx="1e-6" iyy="1e-6" izz="1e-6" ixy="0" iyz="0" ixz="0"/>
    </inertial>
    <visual>
      <origin xyz="0.015 0.0 0.0" rpy="0 1.5707963268 0"/>
      <geometry><cylinder radius="0.012" length="0.006"/></geometry>
      <material name="silver_metal"/>
    </visual>
  </link>

  <!-- 末端 TCP 参考点 ee_link (+Z 沿法兰外法线指向工件) -->
  <link name="ee_link">
    <inertial>
      <origin xyz="0 0 -0.02" rpy="0 0 0"/>
      <mass value="0.025"/>
      <inertia ixx="2e-6" iyy="2e-6" izz="2e-6" ixy="0" iyz="0" ixz="0"/>
    </inertial>
    <visual>
      <origin xyz="0 0 -0.034" rpy="0 0 0"/>
      <geometry><box size="0.038 0.018 0.016"/></geometry>
      <material name="gripper_dark"/>
    </visual>
  </link>

  <link name="ee_finger_left_vis">
    <inertial><origin xyz="0 0 0"/><mass value="0.0001"/><inertia ixx="1e-8" iyy="1e-8" izz="1e-8" ixy="0" iyz="0" ixz="0"/></inertial>
    <visual><origin xyz="0 0 0"/><geometry><box size="0.005 0.010 0.026"/></geometry><material name="gripper_accent"/></visual>
  </link>
  <joint name="ee_finger_left_joint" type="fixed">
    <parent link="ee_link"/><child link="ee_finger_left_vis"/>
    <origin xyz="-0.015 0 -0.013" rpy="0 0 0"/>
  </joint>

  <link name="ee_finger_right_vis">
    <inertial><origin xyz="0 0 0"/><mass value="0.0001"/><inertia ixx="1e-8" iyy="1e-8" izz="1e-8" ixy="0" iyz="0" ixz="0"/></inertial>
    <visual><origin xyz="0 0 0"/><geometry><box size="0.005 0.010 0.026"/></geometry><material name="gripper_accent"/></visual>
  </link>
  <joint name="ee_finger_right_joint" type="fixed">
    <parent link="ee_link"/><child link="ee_finger_right_vis"/>
    <origin xyz="0.015 0 -0.013" rpy="0 0 0"/>
  </joint>

  <!-- ==================== 6 个旋转关节 ==================== -->
  <joint name="Joint1" type="revolute">
    <origin xyz="0.0 0.0 0.0955" rpy="0 0 0"/>
    <parent link="base_link"/><child link="link1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.9671" upper="2.9671" effort="150" velocity="3.15"/>
    <dynamics damping="0.1" friction="0.05"/>
  </joint>

  <joint name="Joint2" type="revolute">
    <origin xyz="0.0350 0.0 0.0310" rpy="0 0 0"/>
    <parent link="link1"/><child link="link2"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.2741" upper="1.5708" effort="150" velocity="3.15"/>
    <dynamics damping="0.1" friction="0.05"/>
  </joint>

  <joint name="Joint3" type="revolute">
    <origin xyz="0.0 0.0 0.1460" rpy="0 0 0"/>
    <parent link="link2"/><child link="link3"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.9599" upper="1.5708" effort="150" velocity="3.15"/>
    <dynamics damping="0.1" friction="0.05"/>
  </joint>

  <joint name="Joint4" type="revolute">
    <origin xyz="0.0 0.0 0.0520" rpy="0 0 0"/>
    <parent link="link3"/><child link="link4"/>
    <axis xyz="1 0 0"/>
    <limit lower="-3.1416" upper="3.1416" effort="150" velocity="3.15"/>
    <dynamics damping="0.08" friction="0.02"/>
  </joint>

  <joint name="Joint5" type="revolute">
    <origin xyz="0.1170 0.0 0.0" rpy="0 0 0"/>
    <parent link="link4"/><child link="link5"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.0944" upper="2.0944" effort="150" velocity="3.15"/>
    <dynamics damping="0.08" friction="0.02"/>
  </joint>

  <joint name="Joint6" type="revolute">
    <origin xyz="0.0625 0.0 0.0" rpy="0 0 0"/>
    <parent link="link5"/><child link="link6"/>
    <axis xyz="1 0 0"/>
    <limit lower="-12.5664" upper="12.5664" effort="150" velocity="3.15"/>
    <dynamics damping="0.05" friction="0.01"/>
  </joint>

  <joint name="ee_fixed_joint" type="fixed">
    <origin xyz="0.056 0.0 0.0" rpy="0.0 1.5707963268 0.0"/>
    <parent link="link6"/><child link="ee_link"/>
  </joint>

  <!-- ==================== 独立单色 CAD 视觉子连杆 (电机/减速器/同步带/绿PCB) ==================== -->
{chr(10).join(sublink_xml)}

</robot>
"""
    with open(URDF_OUT_PATH, "w", encoding="utf-8") as f:
        f.write(urdf_text)
    print(f"[Model-A] URDF 已生成: {URDF_OUT_PATH}")


if __name__ == "__main__":
    main()
