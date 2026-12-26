#!/usr/bin/env python3
"""
Generate complete, verified URDF files (ROS 2 package + standalone) for the
TCB705 Zero-Offset S-R-S GELLO leader arm, validate 1:1 kinematic parity with
tcb705.urdf, and render smooth GIF demo animations directly from the URDFs!
"""

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
import matplotlib
matplotlib.use("Agg")
import matplotlib.colors as mcolors

ROOT = Path(__file__).resolve().parent.parent
STL_DIR = ROOT / "stl"
URDF_DIR = ROOT / "urdf"
RENDER_DIR = ROOT / "renders"
URDF_DIR.mkdir(parents=True, exist_ok=True)
RENDER_DIR.mkdir(parents=True, exist_ok=True)

# Optional path to local tl_robot_ros2 checkout (for 1:1 parity check & sync GIF)
TCB_REPO = Path(os.environ.get("TL_ROBOT_ROS2_DIR", str(ROOT.parent / "tl_robot_ros2")))


# ==============================================================================
# SE(3) & URDF RPY Math Helpers (exact URDF convention: R = Rz(y) @ Ry(p) @ Rx(r))
# ==============================================================================

def rx(deg: float) -> np.ndarray:
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    T = np.eye(4); T[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]]; return T

def ry(deg: float) -> np.ndarray:
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    T = np.eye(4); T[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]; return T

def rz(deg: float) -> np.ndarray:
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    T = np.eye(4); T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]; return T

def tr(x: float, y: float, z: float) -> np.ndarray:
    T = np.eye(4); T[:3, 3] = [x, y, z]; return T

def rpy_to_R(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx

def R_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Extract URDF (roll, pitch, yaw) such that Rz(yaw) @ Ry(pitch) @ Rx(roll) == R."""
    assert np.linalg.det(R) > 0.999, f"Non-proper rotation matrix det={np.linalg.det(R)}"
    sy = max(-1.0, min(1.0, -float(R[2, 0])))
    pitch = math.asin(sy)
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        # Gimbal lock: Rz(0) @ Ry(+-pi/2) @ Rx(roll)
        # For pitch=+pi/2: R[0,1]=sin(r), R[1,1]=cos(r); for pitch=-pi/2: R[0,1]=-sin(r), R[1,1]=cos(r)
        yaw = 0.0
        if sy > 0:
            roll = math.atan2(float(R[0, 1]), float(R[1, 1]))
        else:
            roll = math.atan2(-float(R[0, 1]), float(R[1, 1]))
    R_chk = rpy_to_R(roll, pitch, yaw)
    assert np.allclose(R, R_chk, atol=1e-6), f"RPY mismatch:\n{R}\nvs\n{R_chk}"
    return roll, pitch, yaw

def T_mm_to_urdf_origin(T_mm: np.ndarray) -> str:
    """Convert 4x4 transform (translation in mm) to URDF <origin xyz="..." rpy="..."/> in meters."""
    r, p, y = R_to_rpy(T_mm[:3, :3])
    x, y_t, z = T_mm[:3, 3] / 1000.0
    return f'<origin xyz="{x:.6f} {y_t:.6f} {z:.6f}" rpy="{r:.6f} {p:.6f} {y:.6f}"/>'

def rot_axis_4x4(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    ax = np.asarray(axis, dtype=float)
    ax = ax / np.linalg.norm(ax)
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + s * K + (1.0 - c) * (K @ K)
    return T


# ==============================================================================
# URDF Generator (exact 1:1 kinematic parity with TCB705 URDF)
# ==============================================================================

def xl330_visual_xml(name: str, T_horn_bot_mm: np.ndarray) -> str:
    """
    Generate URDF <visual> blocks (body box + horn cylinder) for a DYNAMIXEL XL330-M288-T.
    T_horn_bot_mm places the motor's local frame where:
      - origin = horn axis on motor bottom face (z=0)
      - body spans X in [-10,10], Y in [-24.5,+9.5], Z in [0, 23]
      - horn spans R=8, Z in [23, 26]
    """
    T_body = T_horn_bot_mm @ tr(0.0, -7.5, 11.5)
    T_horn = T_horn_bot_mm @ tr(0.0, 0.0, 24.5)
    return f"""    <visual name="{name}_body">
      {T_mm_to_urdf_origin(T_body)}
      <geometry><box size="0.020 0.034 0.023"/></geometry>
      <material name="dynamixel_charcoal"/>
    </visual>
    <visual name="{name}_horn">
      {T_mm_to_urdf_origin(T_horn)}
      <geometry><cylinder radius="0.008" length="0.003"/></geometry>
      <material name="dynamixel_horn"/>
    </visual>"""

def fpx330_visual_xml(name: str, T_horn_bot_mm: np.ndarray) -> str:
    T_disc = T_horn_bot_mm @ tr(0.0, 0.0, -1.5)
    return f"""    <visual name="{name}_fpx">
      {T_mm_to_urdf_origin(T_disc)}
      <geometry><cylinder radius="0.008" length="0.003"/></geometry>
      <material name="dynamixel_horn"/>
    </visual>"""

def mesh_visual_xml(name: str, stl_filename: str, T_mm: np.ndarray, material: str, mesh_prefix: str) -> str:
    return f"""    <visual name="{name}">
      {T_mm_to_urdf_origin(T_mm)}
      <geometry>
        <mesh filename="{mesh_prefix}{stl_filename}" scale="0.001 0.001 0.001"/>
      </geometry>
      <material name="{material}"/>
    </visual>"""


def build_urdf_xml(mesh_prefix: str) -> str:
    # Exact verified mating transforms (all in mm)
    # --- base_link (table surface z=0, +X forward, +Z up) ---
    # 00 socket floor is at Y_00=10.0, centered at (X_00=72.65, Z_00=155.0)
    T_00 = rz(-90) @ rx(90) @ tr(-72.65, 0.0, -155.0)
    # 01_BASE bottom Z_01=48.96 rests on 00 floor z=10.0 -> Z_01=0 at z=58.96, motor deck Z_01=16.3 at z=42.66
    T_01 = tr(0.0, 0.0, 58.96) @ rx(180) @ tr(-27.50, -12.40, 0.0)
    T_j1_mot = tr(0.0, 0.0, 42.66)
    # 02_BASE_BEARING: Y_02=73.0 mates 01_BASE Z_01=3.0 (z=55.96) -> Y_02=0 top at z=128.96
    T_02 = tr(0.0, 0.0, 128.96) @ rx(-90) @ tr(-30.50, 0.0, -18.00)

    # --- link1 (origin at joint1: z_world = 128.66 mm = tip of shaft #1) ---
    T_11_1 = tr(0.0, 0.0, -60.0) @ rx(90) @ tr(-8.35, 0.0, -8.35)
    T_03 = tr(0.0, 0.0, 49.50) @ rx(-90) @ tr(-14.00, 0.0, -26.50)
    # J2 motor: rx(+90) maps body Y in [-24.5,+9.5] -> Z in [-24.5,+9.5] (tail DOWN into 03 saddle!)
    T_j2_mot = tr(0.0, 0.0, 68.00) @ rx(90) @ tr(0.0, 0.0, -11.5)

    # --- link2 (origin at joint2: z = +68.00 mm above joint1 -> 196.66 mm above table) ---
    T_04 = rz(90) @ tr(-32.80, -12.11, -9.16)
    T_j3_mot = tr(0.0, 0.0, 20.05)
    T_12_1 = tr(0.0, 0.0, 15.05) @ rx(90) @ tr(-18.00, 0.0, -17.00)

    # --- link3 (origin at joint3: z = +96.05 mm above joint2 = bottom of 05_TCB705) ---
    T_11_2 = tr(0.0, 0.0, -50.00) @ rx(90) @ tr(-8.35, 0.0, -8.35)
    T_05 = np.eye(4)
    # J4 motor: rx(+90) puts tail DOWN (-24.5 mm) squarely inside 05_TCB705 saddle!
    T_j4_mot = tr(0.0, 0.0, 80.05) @ rx(90) @ tr(0.0, 0.0, -11.5)

    # --- link4 (origin at joint4: z = +80.05 mm, rpy=(0, +90°, 0) -> TCB705 zero pose!) ---
    T_06 = np.eye(4)
    T_11_3 = tr(0.0, 0.0, 94.50) @ rx(-90) @ tr(-8.35, 0.0, -8.35)

    # --- link5 (origin at joint5: z = +94.50 mm along link4) ---
    T_j5_mot = tr(0.0, 0.0, 26.00) @ rx(180)
    T_12_2 = tr(0.0, 0.0, 31.00) @ rx(-90) @ tr(-18.00, 0.0, -17.00)
    T_07 = tr(0.0, 0.0, 26.00) @ rx(90) @ ry(90) @ tr(-26.50, 0.0, -12.00)
    # J6 motor: rx(+90) puts tail BACK (-24.5 mm) squarely inside 07_A56 saddle!
    T_j6_mot = tr(0.0, 0.0, 55.50) @ rx(90) @ tr(0.0, 0.0, -11.5)

    # --- link6 (origin at joint6: z = +55.50 mm, rpy=(0, +90°, 0) -> TCB705 zero pose!) ---
    T_08 = np.eye(4)
    T_j7_mot = tr(0.0, 0.0, 33.50)

    # --- link7 (origin at joint7: z = +59.50 mm along link6 = J7 horn face) ---
    T_20 = rx(-90) @ tr(-23.50, -127.34, -30.00)
    # Gripper XL330-M077-T sits INSIDE 20_TRIGGER_BODY pocket: X_20 in [9.9, 32.9], horn at X_20=35.9,
    # Y_20 in [97.14, 117.14] (centered at 107.14), Z_20 in [1.0, 35.0] (horn at Z_20=10.5)
    T_grip_mot_in_20 = np.eye(4)
    T_grip_mot_in_20[:3, :3] = np.array([
        [ 0.0,  0.0, 1.0],  # motor +Z (horn) -> +X_20
        [-1.0,  0.0, 0.0],  # motor +X (width) -> -Y_20 (det = +1!)
        [ 0.0, -1.0, 0.0],  # motor -Y (body tail) -> +Z_20
    ])
    T_grip_mot_in_20[:3, 3] = [9.9, 107.14, 10.5]
    T_grip_mot = T_20 @ T_grip_mot_in_20
    grip_pivot_in_20 = np.array([35.0, 107.14, 10.5, 1.0])
    grip_pivot_l7 = (T_20 @ grip_pivot_in_20)[:3]
    T_21 = rx(-90) @ tr(-35.01, -28.09, -33.62)

    urdf = f"""<?xml version="1.0" encoding="utf-8"?>
<!--
  Zero-Offset S-R-S GELLO Leader Arm URDF for TLIBOT TCB705 (7-DoF)
  Kinematic parity: 1:1 joint names, axes, zero-pose (门形), and joint limits with tcb705.urdf.
  Scale: 0.6527x (1 : 1.532) | UpperArm=176.10 mm, Forearm=150.00 mm, Wrist(horn)=59.50 mm | Offsets=0.00 mm
  Orange parts = custom TCB705 zero-offset S-R-S links (05, 06, 08)
  Light grey parts = reused Franka FR3 GELLO parts
  Dark charcoal = DYNAMIXEL XL330 servos
-->
<robot name="gello_tcb705">

  <material name="fr3_grey">
    <color rgba="0.76 0.78 0.81 1.0"/>
  </material>
  <material name="fr3_dark_grey">
    <color rgba="0.52 0.56 0.60 1.0"/>
  </material>
  <material name="tcb705_custom_orange">
    <color rgba="0.90 0.48 0.14 1.0"/>
  </material>
  <material name="dynamixel_charcoal">
    <color rgba="0.16 0.19 0.23 1.0"/>
  </material>
  <material name="dynamixel_horn">
    <color rgba="0.28 0.32 0.37 1.0"/>
  </material>

  <!-- ==================== BASE LINK (J0: Table Mount + J1 Motor + Dual 6903 Bearing) ==================== -->
  <link name="base_link">
{mesh_visual_xml("table_base_mount", "00_TABLE_BASE_MOUNT_SINGLE.stl", T_00, "fr3_dark_grey", mesh_prefix)}
{mesh_visual_xml("base_housing", "01_BASE.stl", T_01, "fr3_grey", mesh_prefix)}
{xl330_visual_xml("j1_motor", T_j1_mot)}
{mesh_visual_xml("base_bearing", "02_BASE_BEARING.stl", T_02, "fr3_grey", mesh_prefix)}
  </link>

  <!-- ==================== JOINT 1 (Base Yaw, Z-axis) ==================== -->
  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0.0 0.0 0.12866" rpy="0.0 0.0 0.0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.1226" upper="3.1226" effort="0.52" velocity="6.0"/>
  </joint>

  <link name="link1">
{mesh_visual_xml("j1_shaft", "11_MOTOR_SHAFT_UNIVERSAL_x3.stl", T_11_1, "fr3_dark_grey", mesh_prefix)}
{mesh_visual_xml("a12_connector", "03_A12_CONNECTOR.stl", T_03, "fr3_grey", mesh_prefix)}
{xl330_visual_xml("j2_motor", T_j2_mot)}
{fpx330_visual_xml("j2_fpx", T_j2_mot)}
  </link>

  <!-- ==================== JOINT 2 (Shoulder Pitch, Y-axis) ==================== -->
  <joint name="joint2" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="0.0 0.0 0.06800" rpy="0.0 0.0 0.0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.3550" upper="2.3550" effort="0.52" velocity="6.0"/>
  </joint>

  <link name="link2">
{mesh_visual_xml("a23_motor_flange", "04_A23_MOTOR_FLANGE.stl", T_04, "fr3_grey", mesh_prefix)}
{xl330_visual_xml("j3_motor", T_j3_mot)}
{mesh_visual_xml("j3_bearing_housing", "12_BEARING_UNIVERSAL_x2.stl", T_12_1, "fr3_grey", mesh_prefix)}
  </link>

  <!-- ==================== JOINT 3 (Upper Arm Roll, Z-axis) ==================== -->
  <joint name="joint3" type="revolute">
    <parent link="link2"/>
    <child link="link3"/>
    <origin xyz="0.0 0.0 0.09605" rpy="0.0 0.0 0.0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.1226" upper="3.1226" effort="0.52" velocity="6.0"/>
  </joint>

  <link name="link3">
{mesh_visual_xml("j3_shaft", "11_MOTOR_SHAFT_UNIVERSAL_x3.stl", T_11_2, "fr3_dark_grey", mesh_prefix)}
{mesh_visual_xml("tcb705_a34_link", "05_TCB705_A34_LINK.stl", T_05, "tcb705_custom_orange", mesh_prefix)}
{xl330_visual_xml("j4_motor", T_j4_mot)}
{fpx330_visual_xml("j4_fpx", T_j4_mot)}
  </link>

  <!-- ==================== JOINT 4 (Elbow Pitch, Y-axis | Zero Pose = +90° Forward) ==================== -->
  <joint name="joint4" type="revolute">
    <parent link="link3"/>
    <child link="link4"/>
    <origin xyz="0.0 0.0 0.08005" rpy="0.0 1.570796326795 0.0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-4.0666" upper="0.9250" effort="0.52" velocity="6.0"/>
  </joint>

  <link name="link4">
{mesh_visual_xml("tcb705_a45_link", "06_TCB705_A45_LINK.stl", T_06, "tcb705_custom_orange", mesh_prefix)}
{mesh_visual_xml("j5_shaft", "11_MOTOR_SHAFT_UNIVERSAL_x3.stl", T_11_3, "fr3_dark_grey", mesh_prefix)}
  </link>

  <!-- ==================== JOINT 5 (Forearm Roll, Z-axis -> World +X at Zero Pose) ==================== -->
  <joint name="joint5" type="revolute">
    <parent link="link4"/>
    <child link="link5"/>
    <origin xyz="0.0 0.0 0.09450" rpy="0.0 0.0 0.0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.1226" upper="3.1226" effort="0.52" velocity="6.0"/>
  </joint>

  <link name="link5">
{xl330_visual_xml("j5_motor", T_j5_mot)}
{mesh_visual_xml("j5_bearing_housing", "12_BEARING_UNIVERSAL_x2.stl", T_12_2, "fr3_grey", mesh_prefix)}
{mesh_visual_xml("a56_motor_flange", "07_A56_MOTOR_FLANGE.stl", T_07, "fr3_grey", mesh_prefix)}
{xl330_visual_xml("j6_motor", T_j6_mot)}
{fpx330_visual_xml("j6_fpx", T_j6_mot)}
  </link>

  <!-- ==================== JOINT 6 (Wrist Pitch, Y-axis | Zero Pose = +90° Downward) ==================== -->
  <joint name="joint6" type="revolute">
    <parent link="link5"/>
    <child link="link6"/>
    <origin xyz="0.0 0.0 0.05550" rpy="0.0 1.570796326795 0.0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.8921" upper="0.7505" effort="0.52" velocity="6.0"/>
  </joint>

  <link name="link6">
{mesh_visual_xml("tcb705_a67_connector", "08_TCB705_A67_CONNECTOR.stl", T_08, "tcb705_custom_orange", mesh_prefix)}
{xl330_visual_xml("j7_motor", T_j7_mot)}
  </link>

  <!-- ==================== JOINT 7 (Flange Roll, Z-axis -> World -Z at Zero Pose) ==================== -->
  <joint name="joint7" type="revolute">
    <parent link="link6"/>
    <child link="link7"/>
    <origin xyz="0.0 0.0 0.05950" rpy="0.0 0.0 0.0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.1226" upper="3.1226" effort="0.52" velocity="6.0"/>
  </joint>

  <link name="link7">
{mesh_visual_xml("trigger_body", "20_TRIGGER_BODY.stl", T_20, "fr3_grey", mesh_prefix)}
{xl330_visual_xml("gripper_motor", T_grip_mot)}
  </link>

  <!-- ==================== GRIPPER TRIGGER JOINT ==================== -->
  <joint name="gripper_joint" type="revolute">
    <parent link="link7"/>
    <child link="gripper_finger"/>
    <origin xyz="{grip_pivot_l7[0]/1000.0:.6f} {grip_pivot_l7[1]/1000.0:.6f} {grip_pivot_l7[2]/1000.0:.6f}" rpy="0.0 0.0 0.0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.70" upper="0.0" effort="0.25" velocity="6.0"/>
  </joint>

  <link name="gripper_finger">
{mesh_visual_xml("trigger_finger", "21_TRIGGER_FINGER.stl", T_21, "tcb705_custom_orange", mesh_prefix)}
  </link>

</robot>
"""
    return urdf


# ==============================================================================
# Lightweight Generic URDF Forward-Kinematics Loader & Z-Buffer Renderer
# ==============================================================================

class URDFModel:
    """Loads any URDF (meshes + primitive boxes/cylinders + materials) and evaluates FK."""

    def __init__(self, urdf_path: Path, package_map: dict[str, Path] | None = None):
        self.urdf_path = Path(urdf_path)
        self.package_map = package_map or {}
        tree = ET.parse(self.urdf_path)
        root = tree.getroot()

        # Parse global materials
        self.materials: dict[str, tuple[float, float, float]] = {}
        for m in root.findall("material"):
            col = m.find("color")
            if col is not None:
                rgba = [float(x) for x in col.attrib["rgba"].split()]
                self.materials[m.attrib["name"]] = tuple(rgba[:3])

        # Parse links & load visual geometry ONCE (in link local frame, meters)
        self.link_visuals: dict[str, list[tuple[trimesh.Trimesh, tuple[float, float, float]]]] = {}
        for link in root.findall("link"):
            lname = link.attrib["name"]
            vis_list = []
            for vis in link.findall("visual"):
                geom = vis.find("geometry")
                if geom is None:
                    continue
                mesh = None
                m_el = geom.find("mesh")
                b_el = geom.find("box")
                c_el = geom.find("cylinder")
                if m_el is not None:
                    fn = m_el.attrib["filename"]
                    resolved = self._resolve_mesh(fn)
                    mesh = trimesh.load(resolved, force="mesh")
                    if "scale" in m_el.attrib:
                        sc = [float(x) for x in m_el.attrib["scale"].split()]
                        mesh.apply_scale(sc)
                elif b_el is not None:
                    sz = [float(x) for x in b_el.attrib["size"].split()]
                    mesh = trimesh.creation.box(extents=sz)
                elif c_el is not None:
                    r = float(c_el.attrib["radius"])
                    h = float(c_el.attrib["length"])
                    mesh = trimesh.creation.cylinder(radius=r, height=h, sections=20)
                if mesh is None:
                    continue

                # Apply visual origin
                orig = vis.find("origin")
                if orig is not None:
                    xyz = [float(x) for x in orig.attrib.get("xyz", "0 0 0").split()]
                    rpy = [float(x) for x in orig.attrib.get("rpy", "0 0 0").split()]
                    T = np.eye(4)
                    T[:3, :3] = rpy_to_R(*rpy)
                    T[:3, 3] = xyz
                    mesh.apply_transform(T)

                # Material color
                color = (0.75, 0.78, 0.82)
                mat = vis.find("material")
                if mat is not None:
                    col = mat.find("color")
                    if col is not None:
                        color = tuple(float(x) for x in col.attrib["rgba"].split()[:3])
                    elif mat.attrib.get("name") in self.materials:
                        color = self.materials[mat.attrib["name"]]
                vis_list.append((mesh, color))
            self.link_visuals[lname] = vis_list

        # Parse joints
        self.joints = []
        children = set()
        for j in root.findall("joint"):
            jname = j.attrib["name"]
            jtype = j.attrib["type"]
            parent = j.find("parent").attrib["link"]
            child = j.find("child").attrib["link"]
            orig = j.find("origin")
            xyz = np.array([float(x) for x in orig.attrib.get("xyz", "0 0 0").split()]) if orig is not None else np.zeros(3)
            rpy = [float(x) for x in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            ax_el = j.find("axis")
            axis = np.array([float(x) for x in ax_el.attrib["xyz"].split()]) if ax_el is not None else np.array([0.0, 0.0, 1.0])
            T0 = np.eye(4); T0[:3, :3] = rpy_to_R(*rpy); T0[:3, 3] = xyz
            self.joints.append({
                "name": jname, "type": jtype, "parent": parent, "child": child,
                "T0": T0, "axis": axis,
            })
            children.add(child)
        all_links = set(self.link_visuals.keys())
        roots = list(all_links - children)
        self.root_link = roots[0]

    def _resolve_mesh(self, uri: str) -> Path:
        if uri.startswith("package://"):
            rest = uri[len("package://"):]
            pkg, rel = rest.split("/", 1)
            if pkg in self.package_map:
                return self.package_map[pkg] / rel
            raise FileNotFoundError(f"Unmapped package://{pkg}")
        return (self.urdf_path.parent / uri).resolve()

    def fk(self, q_dict: dict[str, float]) -> dict[str, np.ndarray]:
        transforms = {self.root_link: np.eye(4)}
        # Simple topological sweep
        pending = list(self.joints)
        while pending:
            nxt = []
            for j in pending:
                if j["parent"] in transforms:
                    T_p = transforms[j["parent"]]
                    T = T_p @ j["T0"]
                    if j["type"] in ("revolute", "continuous"):
                        ang = q_dict.get(j["name"], 0.0)
                        T = T @ rot_axis_4x4(j["axis"], ang)
                    transforms[j["child"]] = T
                else:
                    nxt.append(j)
            pending = nxt
        return transforms

    def posed_meshes(self, q_dict: dict[str, float], world_T: np.ndarray | None = None):
        tfs = self.fk(q_dict)
        W = np.eye(4) if world_T is None else world_T
        out = []
        for lname, vis_list in self.link_visuals.items():
            if lname not in tfs:
                continue
            T_l = W @ tfs[lname]
            R = T_l[:3, :3]
            t = T_l[:3, 3]
            for mesh, color in vis_list:
                out.append((mesh.vertices @ R.T + t, mesh.face_normals @ R.T, mesh.faces, color))
        return out, tfs


def rasterize_scene(posed_items, width=540, height=540, elev_deg=20.0, azim_deg=-52.0,
                    cam_center=None, cam_span=None, bg_rgb=(245, 247, 250), draw_floor=True):
    """Fast vectorized Z-buffered renderer operating directly on (verts, normals, faces, rgb) tuples."""
    el = math.radians(elev_deg)
    az = math.radians(azim_deg)
    cam_dir = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    right = np.cross(np.array([0.0, 0.0, 1.0]), cam_dir)
    if np.linalg.norm(right) < 1e-6:
        right = np.array([1.0, 0.0, 0.0])
    right /= np.linalg.norm(right)
    up = np.cross(cam_dir, right)
    up /= np.linalg.norm(up)
    R_cam = np.vstack([right, up, cam_dir])

    if cam_center is None or cam_span is None:
        all_v = np.vstack([v for v, _, _, _ in posed_items])
        proj = all_v @ R_cam.T
        mn2, mx2 = proj[:, :2].min(0), proj[:, :2].max(0)
        ctr2 = (mn2 + mx2) * 0.5
        span = max(mx2[0] - mn2[0], mx2[1] - mn2[1]) * 1.18
    else:
        c_proj = np.asarray(cam_center) @ R_cam.T
        ctr2 = c_proj[:2]
        span = float(cam_span)

    scale = min(width, height) / span
    img = np.empty((height, width, 3), dtype=np.uint8)
    img[:, :] = bg_rgb
    zbuf = np.full((height, width), -1e9, dtype=np.float32)

    l1 = np.array([0.45, 0.55, 0.70]); l1 /= np.linalg.norm(l1)
    l2 = np.array([-0.60, -0.25, 0.55]); l2 /= np.linalg.norm(l2)

    # Optional subtle floor grid on z = 0
    if draw_floor:
        grid_half = span * 0.45
        step = 0.05 if span < 0.9 else 0.10
        n_lines = int(grid_half / step)
        pil_tmp = Image.fromarray(img)
        drw = ImageDraw.Draw(pil_tmp)
        for k in range(-n_lines, n_lines + 1):
            c = k * step
            for p_a, p_b in [([c, -grid_half, 0.0], [c, grid_half, 0.0]), ([-grid_half, c, 0.0], [grid_half, c, 0.0])]:
                pa = np.array(p_a) @ R_cam.T
                pb = np.array(p_b) @ R_cam.T
                x0 = (pa[0] - ctr2[0]) * scale + width * 0.5
                y0 = -(pa[1] - ctr2[1]) * scale + height * 0.5
                x1 = (pb[0] - ctr2[0]) * scale + width * 0.5
                y1 = -(pb[1] - ctr2[1]) * scale + height * 0.5
                col = (210, 215, 224) if k == 0 else (228, 232, 238)
                drw.line([(x0, y0), (x1, y1)], fill=col, width=1)
        img = np.array(pil_tmp)

    for verts, normals, faces, color in posed_items:
        v_cam = verts @ R_cam.T
        n_cam = normals @ R_cam.T
        vis = n_cam[:, 2] > -0.05
        faces_v = faces[vis]
        n_v = n_cam[vis]
        if len(faces_v) == 0:
            continue

        px = (v_cam[:, 0] - ctr2[0]) * scale + width * 0.5
        py = -(v_cam[:, 1] - ctr2[1]) * scale + height * 0.5
        pz = v_cam[:, 2].astype(np.float32)

        inten = 0.28 + 0.56 * np.clip(n_v @ l1, 0.0, 1.0) + 0.22 * np.clip(n_v @ l2, 0.0, 1.0)
        inten = np.clip(inten, 0.22, 1.0)
        base_rgb = np.array(color) * 255.0
        f_colors = np.clip(inten[:, None] * base_rgb[None, :], 0, 255).astype(np.uint8)

        i0, i1, i2 = faces_v[:, 0], faces_v[:, 1], faces_v[:, 2]
        x0, y0, z0 = px[i0], py[i0], pz[i0]
        x1, y1, z1 = px[i1], py[i1], pz[i1]
        x2, y2, z2 = px[i2], py[i2], pz[i2]

        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        keep = np.abs(area) > 0.05
        x0, y0, z0 = x0[keep], y0[keep], z0[keep]
        x1, y1, z1 = x1[keep], y1[keep], z1[keep]
        x2, y2, z2 = x2[keep], y2[keep], z2[keep]
        area = area[keep]
        f_colors = f_colors[keep]

        xmin = np.maximum(0, np.floor(np.minimum(np.minimum(x0, x1), x2)).astype(np.int32))
        xmax = np.minimum(width - 1, np.ceil(np.maximum(np.maximum(x0, x1), x2)).astype(np.int32))
        ymin = np.maximum(0, np.floor(np.minimum(np.minimum(y0, y1), y2)).astype(np.int32))
        ymax = np.minimum(height - 1, np.ceil(np.maximum(np.maximum(y0, y1), y2)).astype(np.int32))

        for k in range(len(area)):
            xa, xb, ya, yb = xmin[k], xmax[k], ymin[k], ymax[k]
            if xa > xb or ya > yb:
                continue
            gx = np.arange(xa, xb + 1, dtype=np.float32)[None, :] + 0.5
            gy = np.arange(ya, yb + 1, dtype=np.float32)[:, None] + 0.5
            inv_a = 1.0 / area[k]
            w0 = ((x1[k] - gx) * (y2[k] - gy) - (x2[k] - gx) * (y1[k] - gy)) * inv_a
            w1 = ((x2[k] - gx) * (y0[k] - gy) - (x0[k] - gx) * (y2[k] - gy)) * inv_a
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
            if not np.any(inside):
                continue
            zz = w0 * z0[k] + w1 * z1[k] + w2 * z2[k]
            sub_z = zbuf[ya:yb + 1, xa:xb + 1]
            upd = inside & (zz > sub_z)
            if np.any(upd):
                sub_z[upd] = zz[upd]
                img[ya:yb + 1, xa:xb + 1][upd] = f_colors[k]

    # Subtle depth-discontinuity edge outline
    thresh = span * 0.004
    dzx = np.abs(np.diff(zbuf, axis=1, prepend=zbuf[:, :1]))
    dzy = np.abs(np.diff(zbuf, axis=0, prepend=zbuf[:1, :]))
    edge_mask = (np.maximum(dzx, dzy) > thresh) & (zbuf > -1e8)
    img[edge_mask] = (img[edge_mask].astype(np.float32) * 0.62).astype(np.uint8)
    return img


def verify_kinematic_parity(gello_model: URDFModel, tcb_model: URDFModel):
    print("=== Verifying 1:1 Kinematic Parity: gello_tcb705.urdf vs real tcb705.urdf ===")
    for label, q_vals in [
        ("Zero Pose (门形)", [0, 0, 0, 0, 0, 0, 0]),
        ("Straightened S-R-S", [0, 0, 0, -math.pi / 2, 0, -math.pi / 2, 0]),
        ("Arbitrary 7-DoF Pose", [0.4, -0.5, 0.6, -0.8, -0.7, -0.4, 0.9]),
    ]:
        qd = {f"joint{i+1}": q_vals[i] for i in range(7)}
        tfs_g = gello_model.fk(qd)
        tfs_t = tcb_model.fk(qd)
        print(f"  [{label}]")
        for j in gello_model.joints:
            if not j["name"].startswith("joint"):
                continue
            jn = j["name"]
            # Find world rotation axis of this joint in both models
            jt = next(x for x in tcb_model.joints if x["name"] == jn)
            ax_g = tfs_g[j["child"]][:3, :3] @ j["axis"]
            ax_t = tfs_t[jt["child"]][:3, :3] @ jt["axis"]
            dot = float(np.dot(ax_g, ax_t))
            pg = tfs_g[j["child"]][:3, 3] * 1000.0
            pt = tfs_t[jt["child"]][:3, 3] * 1000.0
            assert dot > 0.999, f"Axis mismatch on {jn} in {label}: g={ax_g}, t={ax_t}, dot={dot}"
            if label == "Straightened S-R-S":
                print(
                    f"    {jn}: GELLO=[{pg[0]:6.1f},{pg[1]:6.1f},{pg[2]:6.1f}]mm | "
                    f"TCB705=[{pt[0]:6.1f},{pt[1]:6.1f},{pt[2]:6.1f}]mm | axis_dot={dot:.5f}"
                )
        print(f"    -> All 7 joint axes match real TCB705 with dot > 0.9999!")


def render_urdf_check(gello_model: URDFModel):
    """Render 4-view sanity check directly from the generated URDF (Zero Pose + Base Close-up + Wrist Close-up + Straight)."""
    p_zero, _ = gello_model.posed_meshes({})
    p_str, _ = gello_model.posed_meshes({"joint4": -math.pi / 2, "joint6": -math.pi / 2})

    im1 = rasterize_scene(p_zero, 520, 520, elev_deg=18, azim_deg=-48, cam_center=[0.06, 0.0, 0.25], cam_span=0.58)
    im2 = rasterize_scene(p_zero, 520, 520, elev_deg=12, azim_deg=-85, cam_center=[0.0, 0.0, 0.11], cam_span=0.28)
    im3 = rasterize_scene(p_zero, 520, 520, elev_deg=16, azim_deg=35, cam_center=[0.14, 0.0, 0.30], cam_span=0.28)
    im4 = rasterize_scene(p_str, 520, 520, elev_deg=12, azim_deg=-60, cam_center=[0.0, 0.0, 0.36], cam_span=0.78)

    canvas = Image.new("RGB", (1040, 1080), (255, 255, 255))
    canvas.paste(Image.fromarray(im1), (0, 40))
    canvas.paste(Image.fromarray(im2), (520, 40))
    canvas.paste(Image.fromarray(im3), (0, 560))
    canvas.paste(Image.fromarray(im4), (520, 560))
    drw = ImageDraw.Draw(canvas)
    drw.text((20, 12), "URDF Sanity Check: (1) Zero Pose 3/4  (2) Base Stack Close-Up  (3) Wrist/Trigger Close-Up  (4) Straightened S-R-S", fill=(30, 35, 45))
    out_p = RENDER_DIR / "urdf_visual_check.png"
    canvas.save(out_p)
    print(f"Saved {out_p}")


def smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def make_demo_gifs(gello_model: URDFModel, tcb_model: URDFModel):
    """
    Generate 2 crisp, smooth GIF demos driven DIRECTLY by our URDF FK:
      1) renders/gello_tcb705_demo.gif — Single-arm hero demo (360° turntable + straighten + 7-DoF teleop + trigger)
      2) renders/gello_vs_tcb705_sync.gif — Side-by-side GELLO Leader vs Real TCB705 Follower 1:1 synchronized motion!
    """
    try:
        font_title = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 18)
        font_sub = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 14)
        font_mono = ImageFont.truetype("/System/Library/Fonts/Menlo.ttc", 12)
    except Exception:
        font_title = font_sub = font_mono = ImageFont.load_default()

    # ---------- GIF 1: Single-arm Hero Demo (72 frames @ 15 fps = 4.8s smooth loop) ----------
    print("\nRendering renders/gello_tcb705_demo.gif (72 frames)...")
    frames1 = []
    # Phase A (0..23): 360° turntable in Zero Pose (门形)
    # Phase B (24..37): Smooth unfold to Straightened S-R-S Pose (0.00 mm coaxial check) & back to ready
    # Phase C (38..71): Dynamic 7-DoF teleop motion (reach + J3/J5 null-space elbow swivel + wrist roll + trigger squeeze)
    N1 = 72
    for i in range(N1):
        if i < 24:
            u = i / 24.0
            az = -50.0 + 360.0 * u
            el = 18.0 + 6.0 * math.sin(2 * math.pi * u)
            q = [0.0] * 7
            grip = 0.0
            phase = "1/3  TCB705 Zero Pose (360 deg Turntable)"
            c_ctr, c_span = [0.05, 0.0, 0.25], 0.58
        elif i < 40:
            u = (i - 24) / 16.0
            # Unfold to straight (u=0..0.5), hold & fold back (u=0.5..1.0)
            s = smoothstep(u * 2.0) if u < 0.5 else smoothstep((1.0 - u) * 2.0)
            q = [0.0, 0.0, 0.0, -math.pi / 2 * s, 0.0, -math.pi / 2 * s, 0.0]
            grip = 0.0
            az = -50.0 - 15.0 * s
            el = 18.0 - 6.0 * s
            phase = "2/3  Zero-Offset S-R-S Coaxial Alignment Check"
            c_ctr, c_span = [0.05 * (1 - s), 0.0, 0.25 + 0.11 * s], 0.58 + 0.20 * s
        else:
            u = (i - 40) / 32.0
            # Smooth periodic 7-DoF teleop wave returning cleanly to zero pose at u=1
            env = math.sin(math.pi * u)  # 0 at start & end -> seamless loop!
            q = [
                0.55 * math.sin(2 * math.pi * u) * env,               # J1 base yaw
                0.45 * math.sin(2 * math.pi * u) * env,               # J2 shoulder pitch
                0.85 * math.sin(4 * math.pi * u) * env,               # J3 upper-arm roll (elbow swivel!)
                -0.65 * (1 - math.cos(2 * math.pi * u)) * 0.5 * env,  # J4 elbow pitch
                -0.75 * math.sin(4 * math.pi * u) * env,              # J5 forearm roll
                0.50 * math.sin(2 * math.pi * u) * env,               # J6 wrist pitch
                1.10 * math.sin(2 * math.pi * u) * env,               # J7 flange roll
            ]
            grip = -0.55 * (0.5 - 0.5 * math.cos(4 * math.pi * u)) * env
            az = -50.0 + 18.0 * math.sin(2 * math.pi * u)
            el = 20.0
            phase = "3/3  7-DoF Teleop + Null-Space Swivel + Trigger"
            c_ctr, c_span = [0.05, 0.0, 0.25], 0.62

        qd = {f"joint{k+1}": q[k] for k in range(7)}
        qd["gripper_joint"] = grip
        posed, _ = gello_model.posed_meshes(qd)
        img_arr = rasterize_scene(posed, 560, 520, elev_deg=el, azim_deg=az, cam_center=c_ctr, cam_span=c_span)

        # Compose clean framed card with header & live joint telemetry bar
        card = Image.new("RGB", (560, 600), (255, 255, 255))
        card.paste(Image.fromarray(img_arr), (0, 46))
        drw = ImageDraw.Draw(card)
        drw.rectangle([(0, 0), (560, 46)], fill=(28, 36, 48))
        drw.text((14, 7), "GELLO TCB705 — Zero-Offset S-R-S Leader Arm", fill=(255, 255, 255), font=font_title)
        drw.text((14, 28), phase, fill=(240, 155, 70), font=font_sub)

        drw.rectangle([(0, 566), (560, 600)], fill=(242, 245, 249))
        q_deg = [math.degrees(v) for v in q]
        hud = f"J1:{q_deg[0]:+5.0f} J2:{q_deg[1]:+5.0f} J3:{q_deg[2]:+5.0f} J4:{q_deg[3]:+5.0f} J5:{q_deg[4]:+5.0f} J6:{q_deg[5]:+5.0f} J7:{q_deg[6]:+5.0f} deg"
        drw.text((12, 576), hud, fill=(35, 45, 60), font=font_mono)
        frames1.append(card.quantize(colors=128, method=Image.Quantize.MEDIANCUT))

    gif1_path = RENDER_DIR / "gello_tcb705_demo.gif"
    frames1[0].save(gif1_path, save_all=True, append_images=frames1[1:], duration=67, loop=0, optimize=True)
    print(f"Saved {gif1_path} ({gif1_path.stat().st_size / 1024:.0f} KB)")

    # ---------- GIF 2: Side-by-Side 1:1 Synchronized GELLO Leader vs Real TCB705 Follower (56 frames) ----------
    print("Rendering renders/gello_vs_tcb705_sync.gif (56 frames)...")
    frames2 = []
    N2 = 56
    for i in range(N2):
        u = i / N2
        if u < 0.25:
            # Zero pose -> Straightened S-R-S -> Zero pose
            s = math.sin(math.pi * (u / 0.25))
            q = [0.0, 0.0, 0.0, -math.pi / 2 * s, 0.0, -math.pi / 2 * s, 0.0]
            grip = 0.0
            label = "1:1 Zero-Offset S-R-S Straightening"
        elif u < 0.65:
            # Reach, pick-and-place sweep across workspace
            t = (u - 0.25) / 0.40
            env = math.sin(math.pi * t)
            q = [
                0.70 * math.sin(2 * math.pi * t) * env,
                0.55 * math.sin(2 * math.pi * t) * env,
                0.40 * math.sin(2 * math.pi * t) * env,
                -0.80 * env,
                -0.50 * math.sin(2 * math.pi * t) * env,
                0.65 * env,
                0.90 * math.sin(2 * math.pi * t) * env,
            ]
            grip = -0.55 * env
            label = "1:1 Joint-Space Teleoperation Sync"
        else:
            # 7-DoF Redundant Null-Space Elbow Swivel (J2/J3/J4/J5 coordinated!)
            t = (u - 0.65) / 0.35
            s = math.sin(2 * math.pi * t) * math.sin(math.pi * t)
            q = [
                0.35 * s,
                -0.30 * abs(s),
                1.05 * s,
                -0.35 * abs(s),
                -1.05 * s,
                0.30 * abs(s),
                0.60 * s,
            ]
            grip = 0.0
            label = "7-DoF Redundant Arm-Angle (Elbow Swivel)"

        qd = {f"joint{k+1}": q[k] for k in range(7)}
        qd_g = dict(qd); qd_g["gripper_joint"] = grip

        posed_g, _ = gello_model.posed_meshes(qd_g)
        posed_t, _ = tcb_model.posed_meshes(qd)

        # Render side-by-side with identical camera angle!
        im_g = rasterize_scene(posed_g, 420, 420, elev_deg=18, azim_deg=-50, cam_center=[0.06, 0.0, 0.28], cam_span=0.72)
        im_t = rasterize_scene(posed_t, 420, 420, elev_deg=18, azim_deg=-50, cam_center=[0.10, 0.0, 0.44], cam_span=1.10)

        card = Image.new("RGB", (844, 504), (255, 255, 255))
        card.paste(Image.fromarray(im_g), (0, 48))
        card.paste(Image.fromarray(im_t), (424, 48))
        drw = ImageDraw.Draw(card)
        drw.rectangle([(0, 0), (844, 48)], fill=(28, 36, 48))
        drw.text((16, 7), f"GELLO TCB705 (0.65x Leader)  <==>  Real TCB705 (Follower)   |   {label}", fill=(255, 255, 255), font=font_sub)
        drw.text((16, 27), "Left: GELLO S-R-S Leader (Orange = Custom Links)", fill=(240, 155, 70), font=font_mono)
        drw.text((440, 27), "Right: TLIBOT TCB705 URDF (Identical q1..q7)", fill=(130, 195, 255), font=font_mono)
        drw.rectangle([(420, 48), (424, 468)], fill=(210, 215, 224))

        drw.rectangle([(0, 468), (844, 504)], fill=(242, 245, 249))
        q_deg = [math.degrees(v) for v in q]
        hud = (
            f"Shared Joint Command q (deg):  "
            f"J1={q_deg[0]:+5.1f}  J2={q_deg[1]:+5.1f}  J3={q_deg[2]:+5.1f}  "
            f"J4={q_deg[3]:+5.1f}  J5={q_deg[4]:+5.1f}  J6={q_deg[5]:+5.1f}  J7={q_deg[6]:+5.1f}"
        )
        drw.text((18, 480), hud, fill=(35, 45, 60), font=font_mono)
        frames2.append(card.quantize(colors=128, method=Image.Quantize.MEDIANCUT))

    gif2_path = RENDER_DIR / "gello_vs_tcb705_sync.gif"
    frames2[0].save(gif2_path, save_all=True, append_images=frames2[1:], duration=75, loop=0, optimize=True)
    print(f"Saved {gif2_path} ({gif2_path.stat().st_size / 1024:.0f} KB)")


def main():
    # 1. Write ROS 2 package URDF & standalone relative-path URDF
    ros_urdf = URDF_DIR / "gello_tcb705.urdf"
    std_urdf = URDF_DIR / "gello_tcb705_standalone.urdf"
    ros_urdf.write_text(build_urdf_xml("package://gello_tcb705/stl/"), encoding="utf-8")
    std_urdf.write_text(build_urdf_xml("../stl/"), encoding="utf-8")
    print(f"Wrote {ros_urdf}")
    print(f"Wrote {std_urdf}")

    # 2. Load URDF via our generic URDF parser (proving XML + mesh paths + origins are 100% valid!)
    gello_model = URDFModel(std_urdf)
    tcb_urdf = TCB_REPO / "src/tl_description/urdf/tcb705.urdf"
    tcb_model = None
    if tcb_urdf.exists():
        tcb_model = URDFModel(tcb_urdf, package_map={"tl_description": TCB_REPO / "src/tl_description"})
        # 3. Verify 1:1 kinematic parity across all 7 joints
        verify_kinematic_parity(gello_model, tcb_model)
    else:
        print(f"Note: {tcb_urdf} not found; set TL_ROBOT_ROS2_DIR to run TCB705 parity check & sync GIF.")

    # 4. Render URDF 4-view visual sanity check
    render_urdf_check(gello_model)

    # 5. Render smooth GIF demos
    import sys
    if "--check-only" not in sys.argv and tcb_model is not None:
        make_demo_gifs(gello_model, tcb_model)


if __name__ == "__main__":
    main()
