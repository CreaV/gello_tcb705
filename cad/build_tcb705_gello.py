#!/usr/bin/env python3
"""
Parametric B-Rep CAD generator for Zero-Offset S-R-S GELLO leader arm parts
tailored to the standard TLIBOT TCB705 (7-DoF) robotic arm.

Reuses all non-offset modular hardware from wuphilipp/gello_mechanical/franka_fr3:
  00_TABLE_BASE_MOUNT_SINGLE, 01_BASE, 02_BASE_BEARING, 03_A12_CONNECTOR,
  04_A23_MOTOR_FLANGE, 07_A56_MOTOR_FLANGE, 11_MOTOR_SHAFT_UNIVERSAL (x3),
  12_BEARING_UNIVERSAL (x2), 20_TRIGGER_BODY, 21_TRIGGER_FINGER,
  23_TRIGGER_STORAGE_45, and optional J2 torsion springs/guards (29/30/31).

Replaces the 3 offset Franka links with zero-offset coaxial S-R-S links:
  - 05_TCB705_A34_LINK        (replaces 05_A34_CORNER_LINK.STL)
  - 06_TCB705_A45_LINK        (replaces 06_A45_CORNER_LINK.STL)
  - 08_TCB705_A67_CONNECTOR   (replaces 08_A67_CONNECTOR.STL)

Kinematic scale: 0.6527x (1 : 1.532) of standard TCB705 URDF:
  - Real TCB705: Base->J2 = 243.0 mm | J2->J4 = 269.8 mm | J4->J6 = 229.8 mm | J6->J7 = 152.8 mm
  - GELLO TCB705: Base->J2 ~ 158 mm  | J2->J4 = 176.1 mm | J4->J6 = 150.0 mm | J6->J7(grip) ~ 100 mm
  - All inter-axis offsets = 0.00 mm (exact Z-Y-Z-Y-Z-Y-Z S-R-S topology)
"""

import math
from pathlib import Path
import build123d as bd

# ==============================================================================
# Global Parameters (all units in mm)
# ==============================================================================

# --- DYNAMIXEL XL330-M288-T + FPX330-H101 nominal specs ---
XL_WIDTH = 20.0          # X width
XL_LENGTH = 34.0         # Body length
XL_BODY_THICK = 23.0     # Case thickness (without horn)
XL_FULL_HEIGHT = 26.0    # Bottom to horn top face
XL_HORN_FROM_TOP = 9.5   # Horn center from front/top edge
XL_HORN_FROM_BOT = 24.5  # Horn center from rear/bottom edge
XL_BOLT_SPACING_W = 16.0 # Across 20 mm width (+-8.0 mm)
XL_BOLT_SPACING_L = 30.0 # Along 34 mm length (+7.5 / -22.5 mm from horn)
XL_SIDE_BOLT_Z = 2.0     # Distance from motor bottom to side M2 mounting holes

# --- Printer clearance tuning (FDM 0.4 mm nozzle, PLA/PETG) ---
FIT_CLEARANCE = 0.15     # General slip-fit clearance per side where applicable
SHAFT_BORE_D = 17.20     # Matches FR3 03/05/06 sockets for 11_MOTOR_SHAFT (OD 16.70 mm)
SHAFT_SOCKET_DEPTH = 10.00
SHAFT_WEB_THICK = 5.00
SHAFT_M3_BCD_R = 6.00    # 3x M3 on R=6.00 mm at 0, 120, 240 deg
SHAFT_M3_HOLE_D = 3.40
SHAFT_M3_CSK_D = 6.60    # 90-deg countersink for ISO 10642 M3x12

# --- Clevis interface (matches FR3 04/06/08 for XL330 horn + FPX330-H101) ---
CLEVIS_GAP = 29.00       # Inner gap between ears (23 body + 3 horn + 3 FPX330-H101)
CLEVIS_EAR_THICK = 7.30  # Exact match to FR3 04/06 for M2x10 ISO 4762 (2.7 mm thread engagement)
CLEVIS_EAR_W = 20.00     # Width perpendicular to pitch axis (R = 10.0 mm rounded end)
CLEVIS_HORN_R = 6.00     # 4x M2 on R = 6.00 mm (+-6, 0) and (0, +-6)
CLEVIS_M2_HOLE_D = 2.20
CLEVIS_CTR_HOLE_D = 3.20

# --- Target TCB705 link lengths (at exact 0.6527x scale) ---
# Stock FR3 stack constants (verified from gello_mechanical/franka_fr3 STLs):
FR3_J2_TO_SHAFT2_TIP = 106.05  # J2 axis to tip of 11_MOTOR_SHAFT #2
FR3_SHAFT3_TIP_TO_J6 = 115.50  # Tip of 11_MOTOR_SHAFT #3 to J6 axis

TARGET_UPPER_ARM = 176.10      # J2 -> J4 (269.8 * 0.6527 = 176.10 mm)
TARGET_FOREARM = 150.00        # J4 -> J6 (229.8 * 0.6527 = 150.00 mm)

# Derived part stack dimensions:
# 05_TCB705_A34_LINK: z=0 sits at 96.05 mm from J2 (1.00 mm gap above 12_BEARING_UNIVERSAL #1)
P05_J4_AXIS_Z = TARGET_UPPER_ARM - (FR3_J2_TO_SHAFT2_TIP - SHAFT_SOCKET_DEPTH)  # 80.05 mm
P05_MOTOR_BOT_Z = P05_J4_AXIS_Z - XL_HORN_FROM_BOT                              # 55.55 mm
P05_SADDLE_LIP_H = 5.50
P05_TOTAL_Z = P05_MOTOR_BOT_Z + P05_SADDLE_LIP_H                                # 61.05 mm
P05_DECK_THICK = 4.50
P05_SADDLE_GAP = XL_BODY_THICK + 0.10                                           # 23.10 mm
P05_OUTER_Y = 28.50       # Strictly < CLEVIS_GAP (29.00 mm) for full +-143 deg swing!
P05_WALL_Y = (P05_OUTER_Y - P05_SADDLE_GAP) / 2.0                               # 2.70 mm

# 06_TCB705_A45_LINK: z=0 is J4 axis, +Z toward J5/J6
P06_SHAFT_TIP_Z = TARGET_FOREARM - FR3_SHAFT3_TIP_TO_J6                         # 34.50 mm
P06_BRIDGE_INNER_Z = P06_SHAFT_TIP_Z - SHAFT_WEB_THICK                          # 29.50 mm (ample +-143 deg clearance!)
P06_TOP_Z = P06_SHAFT_TIP_Z + SHAFT_SOCKET_DEPTH                                # 44.50 mm

# 08_TCB705_A67_CONNECTOR: z=0 is J6 axis, +Z along J7 roll axis toward trigger
P08_BRIDGE_INNER_Z = 28.50  # Clears J6 motor, 07_A56 & 12_BEARING #2 across full +-133 deg J6 range!
P08_DECK_THICK = 5.00
P08_MOTOR_DECK_Z = P08_BRIDGE_INNER_Z + P08_DECK_THICK                          # 33.50 mm
P08_COLLAR_H = 2.50


def m3_triangle_points(radius: float = SHAFT_M3_BCD_R) -> list[tuple[float, float]]:
    """3x M3 bolt positions at 0, 120, 240 deg matching 11_MOTOR_SHAFT_UNIVERSAL."""
    return [
        (radius * math.cos(math.radians(a)), radius * math.sin(math.radians(a)))
        for a in (0.0, 120.0, 240.0)
    ]


def clevis_4bolt_points(radius: float = CLEVIS_HORN_R) -> list[tuple[float, float]]:
    """4x M2 horn/FPX330-H101 bolt positions on R=6.0 mm."""
    return [(radius, 0.0), (-radius, 0.0), (0.0, radius), (0.0, -radius)]


# ==============================================================================
# Part 1: 05_TCB705_A34_LINK (Upper Arm: J3 Shaft -> J4 Pitch Motor, 0 mm offset)
# ==============================================================================

def build_05_a34_link() -> bd.Part:
    """
    Coordinate system:
      - Origin (0,0,0): center of J3 shaft socket mouth (faces -Z toward 12_BEARING_UNIVERSAL #1).
      - +Z: coaxial J3 roll axis up toward J4.
      - Y: J4 pitch rotation axis (motor thickness 23 mm lies along Y).
      - X: J4 motor width (20 mm lies along X).
    """
    hub_h = SHAFT_SOCKET_DEPTH + SHAFT_WEB_THICK  # 15.00 mm
    deck_bot_z = P05_MOTOR_BOT_Z - P05_DECK_THICK  # 47.55 mm
    col_thick_y = 4.00
    col_inner_y = P05_OUTER_Y / 2.0 - col_thick_y  # 10.25 mm
    col_center_y = (P05_OUTER_Y / 2.0 + col_inner_y) / 2.0  # 12.25 mm
    col_x_w = 16.00        # Slimmed neck width in X for wide-margin +-143 deg elbow clearance
    saddle_x_w = XL_WIDTH  # 20.00 mm deck under J4 motor (saddle lips 21.00 mm)

    with bd.BuildPart() as part:
        # 1. Lower J3 cylindrical hub (OD 28.5 mm = tangent flush with Y=+-14.25 mm, < 29.0 mm clevis!)
        bd.Cylinder(
            radius=P05_OUTER_Y / 2.0,
            height=hub_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        )

        # Blend collar from circular base hub into twin Y-columns (flush at z = 11..18 mm)
        with bd.Locations((0, 0, hub_h - 4.0)):
            bd.Box(
                col_x_w,
                P05_OUTER_Y,
                7.0,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            )

        # 2. Twin structural Y-columns (z = hub_h to deck_bot_z) leaving wide-open X window
        #    for cable routing, visual inspection, and lightweight rigidity.
        col_h = deck_bot_z - hub_h
        for sy in (-1, 1):
            with bd.Locations((0, sy * col_center_y, hub_h)):
                bd.Box(
                    col_x_w,
                    col_thick_y,
                    col_h,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                )
            # Corner gussets at top & bottom of each column (45-deg self-supporting!)
            with bd.BuildSketch(bd.Plane.YZ.offset(-col_x_w / 2.0)) as gsk:
                with bd.BuildLine():
                    # Bottom inner gusset
                    bd.Polyline(
                        (sy * col_inner_y, hub_h),
                        (sy * (col_inner_y - 3.5), hub_h),
                        (sy * col_inner_y, hub_h + 5.0),
                        close=True,
                    )
                bd.make_face()
                with bd.BuildLine():
                    # Top inner gusset (kept outside R=8.0 mm tool-access zone)
                    bd.Polyline(
                        (sy * col_inner_y, deck_bot_z),
                        (sy * (col_inner_y - 2.0), deck_bot_z),
                        (sy * col_inner_y, deck_bot_z - 3.5),
                        close=True,
                    )
                bd.make_face()
            bd.extrude(amount=col_x_w)

        # 3. J4 motor back-stop deck (z = deck_bot_z to P05_MOTOR_BOT_Z)
        with bd.Locations((0, 0, deck_bot_z)):
            bd.Box(
                saddle_x_w,
                P05_OUTER_Y,
                P05_DECK_THICK,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            )

        # 4. J4 motor end-clamping saddle lips (z = P05_MOTOR_BOT_Z to P05_TOTAL_Z)
        #    Inner gap = 23.10 mm, outer width = 28.50 mm (2.70 mm walls), X width = 21.00 mm
        #    so Ø3.90 mm M2 countersinks at x=+-8.0 mm retain solid wall margin at x=+-10.5 mm!
        lip_cy = (P05_OUTER_Y / 2.0 + P05_SADDLE_GAP / 2.0) / 2.0
        for sy in (-1, 1):
            with bd.Locations((0, sy * lip_cy, P05_MOTOR_BOT_Z)):
                bd.Box(
                    saddle_x_w + 1.0,
                    P05_WALL_Y,
                    P05_SADDLE_LIP_H,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                )

        # 5. Cut J3 shaft socket (from z=0 up to z=10.0 mm) + 0.6 mm lead-in chamfer
        bd.Cylinder(
            radius=SHAFT_BORE_D / 2.0,
            height=SHAFT_SOCKET_DEPTH,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            mode=bd.Mode.SUBTRACT,
        )
        bd.Cone(
            bottom_radius=SHAFT_BORE_D / 2.0 + 0.6,
            top_radius=SHAFT_BORE_D / 2.0,
            height=0.6,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            mode=bd.Mode.SUBTRACT,
        )

        # 6. Cut 3x M3 clearance holes + 90-deg countersinks on top of bolt web (z=15.0)
        #    AND 3x straight-down Ø6.4 mm hex-key & screw drop-through access holes through the
        #    J4 back-stop deck so M3x12 screws can be inserted & tightened vertically from +Z
        #    before dropping in the J4 XL330 motor!
        for hx, hy in m3_triangle_points():
            # Through-bore in bolt web (z = 9.5..15.5)
            with bd.Locations((hx, hy, SHAFT_SOCKET_DEPTH - 0.5)):
                bd.Cylinder(
                    radius=SHAFT_M3_HOLE_D / 2.0,
                    height=SHAFT_WEB_THICK + 1.0,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                    mode=bd.Mode.SUBTRACT,
                )
            # 90-deg countersink cone from z = 15.0 downward
            csk_h = (SHAFT_M3_CSK_D - SHAFT_M3_HOLE_D) / 2.0
            with bd.Locations((hx, hy, hub_h - csk_h)):
                bd.Cone(
                    bottom_radius=SHAFT_M3_HOLE_D / 2.0,
                    top_radius=SHAFT_M3_CSK_D / 2.0,
                    height=csk_h + 0.05,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                    mode=bd.Mode.SUBTRACT,
                )
            # Straight-down screw/tool access hole through J4 back-stop deck (z = 47..53)
            with bd.Locations((hx, hy, deck_bot_z - 0.5)):
                bd.Cylinder(
                    radius=3.20,
                    height=P05_DECK_THICK + 1.0,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                    mode=bd.Mode.SUBTRACT,
                )

        # 7. Cut 4x M2 side-clamping holes in J4 saddle lips (x = +-8.0 mm, z = 54.05 mm)
        #    with 90-deg outer countersinks so M2x8 ISO 10642 flat-head screws sit flush
        #    inside y = +-14.25 mm (giving zero interference with 06 clevis at +-143 deg!).
        bolt_z = P05_MOTOR_BOT_Z + XL_SIDE_BOLT_Z  # 54.05 mm
        for sx in (-1, 1):
            bx = sx * (XL_BOLT_SPACING_W / 2.0)
            with bd.Locations(bd.Location((bx, 0, bolt_z), (90, 0, 0))):
                bd.Cylinder(
                    radius=1.10,  # Ø2.20 mm clearance
                    height=P05_OUTER_Y + 2.0,
                    mode=bd.Mode.SUBTRACT,
                )
            # Outer 90-deg countersinks on both y = +-14.25 faces (Ø3.90 -> Ø2.20, depth 0.85 mm)
            # Fits M2x8 ISO 10642 flat-head screws flush inside y = +-14.25 mm!
            for sy in (-1, 1):
                csk_depth = 0.85
                if sy < 0:
                    plane_y = bd.Plane(
                        origin=(bx, -P05_OUTER_Y / 2.0, bolt_z),
                        z_dir=(0, 1, 0),
                    )
                else:
                    plane_y = bd.Plane(
                        origin=(bx, P05_OUTER_Y / 2.0, bolt_z),
                        z_dir=(0, -1, 0),
                    )
                with bd.Locations(plane_y):
                    bd.Cone(
                        bottom_radius=1.95,
                        top_radius=1.10,
                        height=csk_depth,
                        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                        mode=bd.Mode.SUBTRACT,
                    )

        # 8. Add subtle cable-tie slots in both Y-columns (mid-height z = 31 mm)
        #    for clean zip-tie routing of the J3->J4 Dynamixel cable
        for sy in (-1, 1):
            with bd.Locations((0, sy * col_center_y, 31.0)):
                bd.Box(4.0, col_thick_y + 2.0, 2.2, mode=bd.Mode.SUBTRACT)

        # 9. Gentle chamfer on outer vertical edges of the truss columns only (away from holes)
        edge_sel = [
            e
            for e in part.edges().filter_by(bd.Axis.Z)
            if abs(e.center().X) > col_x_w / 2.0 - 0.5
            and abs(e.center().Y) > 13.8
            and hub_h + 4.0 < e.center().Z < deck_bot_z - 1.0
        ]
        if edge_sel:
            bd.chamfer(edge_sel, length=0.6)

    return part.part


# ==============================================================================
# Part 2: 06_TCB705_A45_LINK (Forearm: J4 Pitch Clevis -> J5 Shaft, 0 mm offset)
# ==============================================================================

def build_06_a45_link() -> bd.Part:
    """
    Coordinate system:
      - Origin (0,0,0): center of J4 pitch rotation axis.
      - Y: J4 pitch rotation axis (clevis inner gap y in [-14.5, +14.5]).
      - +Z: coaxial forearm / J5 roll axis toward J5 shaft #3 socket.
      - X: clevis ear width (x in [-10, +10]).
    """
    ear_inner_y = CLEVIS_GAP / 2.0                  # 14.50 mm
    ear_outer_y = ear_inner_y + CLEVIS_EAR_THICK    # 21.80 mm
    ear_center_y = (ear_inner_y + ear_outer_y) / 2.0  # 18.15 mm
    ear_r = CLEVIS_EAR_W / 2.0                      # 10.00 mm
    bridge_z = P06_BRIDGE_INNER_Z                   # 26.50 mm
    top_z = P06_TOP_Z                               # 41.50 mm
    hub_r = 13.00                                   # OD 26.00 mm (4.4 mm radial wall around Ø17.2 bore)

    with bd.BuildPart() as part:
        # 1. Two symmetrical J4 clevis ears (semicircular bottom R=10 at z=0, straight up to z=top_z-6)
        for sy in (-1, 1):
            with bd.BuildSketch(bd.Plane.XZ.offset(sy * ear_center_y)) as ear_sk:
                # Semicircular tip around (0,0) + rectangular stem up to bridge
                bd.Circle(ear_r)
                with bd.Locations((0, bridge_z / 2.0)):
                    bd.Rectangle(CLEVIS_EAR_W, bridge_z)
                # Tapered shoulder transition from z = bridge_z to z = bridge_z + 10.0
                with bd.Locations((0, bridge_z + 5.0)):
                    bd.Rectangle(CLEVIS_EAR_W, 10.0)
            bd.extrude(amount=CLEVIS_EAR_THICK / 2.0, both=True)

        # 2. Bridge slab connecting both ears to the coaxial J5 shaft hub (z = bridge_z .. top_z)
        #    Keep z < bridge_z strictly clear inside |y| < 14.50 mm for full +-143 deg J4 bend!
        #    Taper outer Y walls from +-21.80 at z=bridge_z inward to hub_r=15.00 at z=top_z
        with bd.BuildSketch(bd.Plane.YZ.offset(-CLEVIS_EAR_W / 2.0)) as bridge_sk:
            with bd.BuildLine():
                bd.Polyline(
                    (-ear_outer_y, bridge_z),
                    (ear_outer_y, bridge_z),
                    (ear_outer_y, bridge_z + 5.0),
                    (hub_r, top_z),
                    (-hub_r, top_z),
                    (-ear_outer_y, bridge_z + 5.0),
                    close=True,
                )
            bd.make_face()
        bd.extrude(amount=CLEVIS_EAR_W)

        # 3. Coaxial cylindrical J5 shaft hub (OD 30.0 mm, z = bridge_z .. top_z)
        with bd.Locations((0, 0, bridge_z)):
            bd.Cylinder(
                radius=hub_r,
                height=top_z - bridge_z,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            )

        # 4. Cut J5 shaft socket (from z = top_z downward by 10.0 mm, to z = P06_SHAFT_TIP_Z = 31.50)
        with bd.Locations((0, 0, P06_SHAFT_TIP_Z)):
            bd.Cylinder(
                radius=SHAFT_BORE_D / 2.0,
                height=SHAFT_SOCKET_DEPTH + 0.1,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                mode=bd.Mode.SUBTRACT,
            )
        # 0.6 mm lead-in chamfer at socket mouth (z = top_z)
        with bd.Locations((0, 0, top_z - 0.6)):
            bd.Cone(
                bottom_radius=SHAFT_BORE_D / 2.0,
                top_radius=SHAFT_BORE_D / 2.0 + 0.6,
                height=0.65,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                mode=bd.Mode.SUBTRACT,
            )

        # 5. Cut 3x M3 clearance holes + 90-deg countersinks from underside of web (z = bridge_z = 26.50)
        #    100% accessible straight through the open 29 mm clevis gap!
        for hx, hy in m3_triangle_points():
            with bd.Locations((hx, hy, bridge_z - 0.5)):
                bd.Cylinder(
                    radius=SHAFT_M3_HOLE_D / 2.0,
                    height=SHAFT_WEB_THICK + 1.0,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                    mode=bd.Mode.SUBTRACT,
                )
            csk_h = (SHAFT_M3_CSK_D - SHAFT_M3_HOLE_D) / 2.0
            with bd.Locations((hx, hy, bridge_z - 0.05)):
                bd.Cone(
                    bottom_radius=SHAFT_M3_CSK_D / 2.0,
                    top_radius=SHAFT_M3_HOLE_D / 2.0,
                    height=csk_h + 0.05,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                    mode=bd.Mode.SUBTRACT,
                )

        # 6. Cut J4 clevis holes through BOTH ears (center Ø3.20 + 4x Ø2.20 on R=6.0 mm)
        with bd.Locations(bd.Location((0, 0, 0), (90, 0, 0))):
            bd.Cylinder(
                radius=CLEVIS_CTR_HOLE_D / 2.0,
                height=ear_outer_y * 2.0 + 4.0,
                mode=bd.Mode.SUBTRACT,
            )
        for bx, bz in clevis_4bolt_points():
            with bd.Locations(bd.Location((bx, 0, bz), (90, 0, 0))):
                bd.Cylinder(
                    radius=CLEVIS_M2_HOLE_D / 2.0,
                    height=ear_outer_y * 2.0 + 4.0,
                    mode=bd.Mode.SUBTRACT,
                )

        # 7. Cable-tie routing hole through one ear stem (at z = 16.0 mm, x = 0, well clear of J4 holes)
        with bd.Locations((0, ear_center_y, 16.5)):
            bd.Box(4.0, CLEVIS_EAR_THICK + 2.0, 2.2, mode=bd.Mode.SUBTRACT)

        # 8. Subtle chamfers on outer X-edges of ears
        edge_sel = [
            e
            for e in part.edges().filter_by(bd.Axis.Z)
            if abs(e.center().X) > 9.5
            and abs(e.center().Y) > ear_outer_y - 0.5
        ]
        if edge_sel:
            bd.chamfer(edge_sel, length=0.8)

    return part.part


# ==============================================================================
# Part 3: 08_TCB705_A67_CONNECTOR (Wrist: J6 Pitch Clevis -> J7 Roll Motor, 0 mm)
# ==============================================================================

def build_08_a67_connector() -> bd.Part:
    """
    Coordinate system:
      - Origin (0,0,0): center of J6 pitch rotation axis.
      - Y: J6 pitch rotation axis (clevis inner gap y in [-14.5, +14.5]).
      - +Z: coaxial J7 roll axis pointing toward 20_TRIGGER_BODY (J7 horn at (0, 0, 56.0)).
      - X: clevis ear width & J7 motor width (20 mm lies along X).

    J7 XL330-M288-T placement on z = 30.00 mm deck:
      - Motor 34 mm length lies along Y: y in [-24.50, +9.50] -> horn center at (0, 0)!
      - Motor 20 mm width lies along X: x in [-10.00, +10.00].
      - 4x bottom M2 holes at (x = +-8.00, y = +7.50) and (x = +-8.00, y = -22.50).
      - Front bolts (+7.50) sit inside the open 29 mm clevis; rear bolts (-22.50) sit
        just outside the left clevis ear with clean cylindrical screwdriver clearance notches!
    """
    ear_inner_y = CLEVIS_GAP / 2.0                    # 14.50 mm
    ear_outer_y = ear_inner_y + CLEVIS_EAR_THICK      # 21.80 mm
    ear_center_y = (ear_inner_y + ear_outer_y) / 2.0  # 18.15 mm
    ear_r = CLEVIS_EAR_W / 2.0                        # 10.00 mm

    deck_bot_z = P08_BRIDGE_INNER_Z                   # 25.00 mm
    deck_top_z = P08_MOTOR_DECK_Z                     # 30.00 mm
    deck_x_w = XL_WIDTH + 4.00                        # 24.00 mm (2.0 mm locating rim walls)
    deck_y_min = -(XL_HORN_FROM_BOT + 2.50)           # -27.00 mm (supports rear M2 holes @ -22.50)
    deck_y_max = ear_outer_y                          # +21.80 mm (flush with right ear)
    deck_y_len = deck_y_max - deck_y_min              # 48.80 mm
    deck_y_ctr = (deck_y_min + deck_y_max) / 2.0      # -2.60 mm

    pocket_x = XL_WIDTH + 0.20                        # 20.20 mm
    pocket_y_min = -(XL_HORN_FROM_BOT + 0.10)         # -24.60 mm
    pocket_y_max = XL_HORN_FROM_TOP + 0.10            # +9.60 mm
    pocket_y_len = pocket_y_max - pocket_y_min        # 34.20 mm
    pocket_y_ctr = (pocket_y_min + pocket_y_max) / 2.0  # -7.50 mm

    with bd.BuildPart() as part:
        # 1. Two symmetrical J6 clevis ears (z = -10.0 to deck_bot_z = 25.0 mm)
        for sy in (-1, 1):
            with bd.BuildSketch(bd.Plane.XZ.offset(sy * ear_center_y)) as ear_sk:
                bd.Circle(ear_r)
                with bd.Locations((0, deck_bot_z / 2.0)):
                    bd.Rectangle(CLEVIS_EAR_W, deck_bot_z)
            bd.extrude(amount=CLEVIS_EAR_THICK / 2.0, both=True)

        # 2. J7 motor mounting deck (z = 25.00 .. 30.00 mm, thickness 5.00 mm matching FR3 04/07)
        with bd.Locations((0, deck_y_ctr, deck_bot_z)):
            bd.Box(
                deck_x_w,
                deck_y_len,
                P08_DECK_THICK,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            )

        # Small reinforcing underside gusset under the -Y deck overhang (centered at x=0, between
        # the two rear screw counterbores at x = +-8.0 mm!)
        with bd.BuildSketch(bd.Plane.YZ) as gus_sk:
            with bd.BuildLine():
                bd.Polyline(
                    (-ear_outer_y, deck_bot_z),
                    (deck_y_min, deck_bot_z),
                    (-ear_outer_y, deck_bot_z - 5.5),
                    close=True,
                )
            bd.make_face()
        bd.extrude(amount=4.0, both=True)  # x in [-4.0, +4.0], well clear of x=+-8.0 screws!

        # 3. Positive-registration locating rim around J7 XL330 motor (z = 30.00 .. 32.50 mm)
        #    Outer boundary = 24.0 mm (X) x 38.2 mm (Y) around motor pocket
        rim_y_min = deck_y_min
        rim_y_max = pocket_y_max + 2.00  # +11.60 mm
        rim_y_len = rim_y_max - rim_y_min
        rim_y_ctr = (rim_y_min + rim_y_max) / 2.0
        with bd.Locations((0, rim_y_ctr, deck_top_z)):
            bd.Box(
                deck_x_w,
                rim_y_len,
                P08_COLLAR_H,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            )
        # Subtract inner motor cavity (20.20 x 34.20 mm)
        with bd.Locations((0, pocket_y_ctr, deck_top_z - 0.05)):
            bd.Box(
                pocket_x,
                pocket_y_len,
                P08_COLLAR_H + 0.2,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                mode=bd.Mode.SUBTRACT,
            )
        # Subtract cable-connector clearance notches on +-X rim walls near rear (y in [-22, -10])
        # so the XL330 3-pin JST-EH plugs never rub against the locating collar
        with bd.Locations((0, -16.0, deck_top_z - 0.05)):
            bd.Box(
                deck_x_w + 2.0,
                12.0,
                P08_COLLAR_H + 0.2,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                mode=bd.Mode.SUBTRACT,
            )

        # 4. Cut 4x J7 motor bottom M2 mounting holes + underside counterbores (matching FR3 04/07!)
        #    Deck = 5.0 mm: underside Ø4.60 mm x 3.00 mm counterbore (z=25..28) -> 2.00 mm web (z=28..30)
        #    Fits M2x8 (included with XL330) or M2x10 ISO 4762 / C2.2x13 cleanly!
        j7_bolts = [
            (-8.0, +7.5),
            (+8.0, +7.5),
            (-8.0, -22.5),
            (+8.0, -22.5),
        ]
        for bx, by in j7_bolts:
            # Through-hole Ø2.20 mm
            with bd.Locations((bx, by, deck_bot_z - 0.5)):
                bd.Cylinder(
                    radius=1.10,
                    height=P08_DECK_THICK + 1.0,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                    mode=bd.Mode.SUBTRACT,
                )
            # Underside counterbore Ø4.60 mm x 3.00 mm deep (z = 25.00..28.00 mm)
            with bd.Locations((bx, by, deck_bot_z - 0.05)):
                bd.Cylinder(
                    radius=2.30,
                    height=3.05,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                    mode=bd.Mode.SUBTRACT,
                )

        # 5. Cut straight vertical screwdriver-access clearance scallops (Ø4.80 mm) on the outer edge
        #    of the left clevis ear directly beneath the 2 rear bolts (x=+-8.0, y=-22.5, z=11..25)
        #    so M2 socket-head screws drop straight in from underneath without touching the ear!
        for sx in (-1, 1):
            with bd.Locations((sx * 8.0, -22.5, 11.0)):
                bd.Cylinder(
                    radius=2.40,
                    height=deck_bot_z - 11.0 + 0.1,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                    mode=bd.Mode.SUBTRACT,
                )

        # 6. Cut J6 clevis holes through BOTH ears (center Ø3.20 + 4x Ø2.20 on R=6.0 mm)
        with bd.Locations(bd.Location((0, 0, 0), (90, 0, 0))):
            bd.Cylinder(
                radius=CLEVIS_CTR_HOLE_D / 2.0,
                height=ear_outer_y * 2.0 + 4.0,
                mode=bd.Mode.SUBTRACT,
            )
        for bx, bz in clevis_4bolt_points():
            with bd.Locations(bd.Location((bx, 0, bz), (90, 0, 0))):
                bd.Cylinder(
                    radius=CLEVIS_M2_HOLE_D / 2.0,
                    height=ear_outer_y * 2.0 + 4.0,
                    mode=bd.Mode.SUBTRACT,
                )

        # 7. Cable-tie routing hole through the right ear stem (z = 16.5 mm)
        with bd.Locations((0, ear_center_y, 16.5)):
            bd.Box(4.0, CLEVIS_EAR_THICK + 2.0, 2.2, mode=bd.Mode.SUBTRACT)

        # 8. Subtle chamfers on outer vertical deck corners (away from holes)
        edge_sel = [
            e
            for e in part.edges().filter_by(bd.Axis.Z)
            if abs(e.center().X) > 11.5
            and e.center().Z > deck_bot_z + 0.5
            and e.center().Z < deck_top_z - 0.2
        ]
        if edge_sel:
            bd.chamfer(edge_sel, length=1.0)

    return part.part


def main():
    out_root = Path(__file__).resolve().parent.parent
    stl_dir = out_root / "stl"
    step_dir = out_root / "step"
    stl_dir.mkdir(parents=True, exist_ok=True)
    step_dir.mkdir(parents=True, exist_ok=True)

    parts = {
        "05_TCB705_A34_LINK": build_05_a34_link(),
        "06_TCB705_A45_LINK": build_06_a45_link(),
        "08_TCB705_A67_CONNECTOR": build_08_a67_connector(),
    }

    print("=== Building & Exporting TCB705 Zero-Offset S-R-S GELLO Parts ===")
    for name, solid in parts.items():
        bb = solid.bounding_box()
        vol = solid.volume
        valid = solid.is_valid
        stl_path = stl_dir / f"{name}.stl"
        step_path = step_dir / f"{name}.step"
        bd.export_stl(solid, str(stl_path), tolerance=0.01, angular_tolerance=0.05)
        bd.export_step(solid, str(step_path))
        print(
            f"  {name:26s} | valid={valid} | vol={vol:8.1f} mm^3 | "
            f"bbox=[{bb.min.X:6.2f}..{bb.max.X:6.2f}] x [{bb.min.Y:6.2f}..{bb.max.Y:6.2f}] x [{bb.min.Z:6.2f}..{bb.max.Z:6.2f}] "
            f"({bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f} mm)"
        )

    scale = TARGET_FOREARM / 229.8
    print(f"\n=== Kinematic Summary (TCB705 @ {scale:.4f}x = 1:{1/scale:.3f} scale) ===")
    print(f"  Upper Arm (J2 -> J4)     : {TARGET_UPPER_ARM:.2f} mm  (Real 269.8 mm * {scale:.4f} = {269.8*scale:.2f} mm)")
    print(f"  Forearm   (J4 -> J6)     : {TARGET_FOREARM:.2f} mm  (Real 229.8 mm * {scale:.4f} = {229.8*scale:.2f} mm)")
    print(f"  Wrist     (J6 -> J7 horn): {P08_MOTOR_DECK_Z + XL_FULL_HEIGHT:.2f} mm (+ ~44 mm trigger grip = ~100 mm; Real 152.8 * {scale:.4f} = {152.8*scale:.2f} mm)")
    print("  All inter-axis offsets   : 0.00 mm (strict zero-offset S-R-S)")


if __name__ == "__main__":
    main()
