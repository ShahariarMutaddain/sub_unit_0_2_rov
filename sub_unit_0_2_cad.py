"""
Build123d STEP assembly generator for sub_unit_0_2 Underwater ROV.
Matches the exact Fusion 360 sub_unit_0 assembly dimensions (millimeters):
- 2020 octagonal frame (400 x 400 x 200 mm)
- Center pressure hull + front/rear domes + cradles + top clamps + internal electronics
- 4 ballast tanks (2 upper at y=+-87, z=+36; 2 lower at y=+-91, z=-36) with caps, vents, saddles
- 8 ballast pumps (4 upper side-bay + 4 lower rear-mounted) with shelves, hangers, pipes, impellers
- 4 syntactic foam buoyancy blocks with brackets
- 4 vectored thrusters (FL/FR at +-168 deg; RL/RR rotated 180 deg + 45 deg inward to -135/+135 deg)
- Front gripper claw assembly
"""

import math
from pathlib import Path
from build123d import (
    Align,
    Axis,
    Box,
    Color,
    Compound,
    Cylinder,
    Location,
    Pos,
    Rot,
    Sphere,
    export_step,
)

OUTPUT_STEP = Path(__file__).resolve().with_name("sub_unit_0_2.step")

C_FRAME = Color(0.16, 0.17, 0.19, 1.0)
C_HULL = Color(0.70, 0.78, 0.84, 0.65)
C_TANK = Color(0.75, 0.80, 0.85, 0.75)
C_GREY = Color(0.45, 0.48, 0.52, 1.0)
C_WHITE = Color(0.92, 0.93, 0.95, 1.0)
C_BLUE = Color(0.18, 0.42, 0.78, 1.0)
C_YELLOW = Color(0.90, 0.72, 0.18, 1.0)
C_LIME = Color(0.48, 0.80, 0.18, 1.0)
C_RED = Color(0.85, 0.18, 0.14, 1.0)
C_ORANGE = Color(0.95, 0.42, 0.10, 1.0)
C_PCB = Color(0.15, 0.45, 0.25, 1.0)


def labeled(shape, name: str, color: Color | None = None):
    shape.label = name
    if color is not None:
        shape.color = color
    return shape


def make_beam_between(p0, p1, width=20.0):
    x0, y0, z0 = p0
    x1, y1, z1 = p1
    dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    yaw = math.degrees(math.atan2(dy, dx))
    cx, cy, cz = (x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0
    return Pos(cx, cy, cz) * Rot(0, 0, yaw) * Box(length, width, width)


def build_frame():
    bars = []
    # Longitudinal side rails
    for y in (-190.0, 190.0):
        for z in (-90.0, 90.0):
            bars.append(Pos(0.0, y, z) * Box(230.0, 20.0, 20.0))
    # Transverse crossbars
    for x in (-85.0, 85.0):
        for z in (-90.0, 90.0):
            bars.append(Pos(x, 0.0, z) * Box(20.0, 360.0, 20.0))
    # Front and rear end bars
    for z in (-90.0, 90.0):
        bars.append(Pos(190.0, 0.0, z) * Box(20.0, 150.0, 20.0))
        bars.append(Pos(-190.0, 0.0, z) * Box(20.0, 190.0, 20.0))
    # 8 Vertical corner posts
    for x, y in [
        (190.0, 85.0), (190.0, -85.0),
        (115.0, 190.0), (115.0, -190.0),
        (-115.0, 190.0), (-115.0, -190.0),
        (-190.0, 105.0), (-190.0, -105.0),
    ]:
        bars.append(Pos(x, y, 0.0) * Box(20.0, 20.0, 200.0))
    # 8 Diagonal corner bars
    for z in (-90.0, 90.0):
        for sy in (-1.0, 1.0):
            bars.append(make_beam_between((115.0, sy * 190.0, z), (190.0, sy * 85.0, z), 20.0))
            bars.append(make_beam_between((-115.0, sy * 190.0, z), (-190.0, sy * 105.0, z), 20.0))
    frame_compound = bars[0]
    for b in bars[1:]:
        frame_compound = frame_compound + b
    return labeled(frame_compound, "Frame_2020_Chassis", C_FRAME)


def build_center_hull():
    parts = []
    # Main tube (hollow)
    tube = (Pos(0, 0, 0) * Rot(0, 90, 0) * Cylinder(57.0, 220.0)) - (
        Pos(0, 0, 0) * Rot(0, 90, 0) * Cylinder(52.0, 220.0)
    )
    parts.append(labeled(tube, "Hull_Main_Tube", C_HULL))

    # Front & rear flanges
    for name, cx in [("Hull_Front_Flange", 116.0), ("Hull_Rear_Flange", -116.0)]:
        flange = (Pos(cx, 0, 0) * Rot(0, 90, 0) * Cylinder(60.0, 12.0)) - (
            Pos(cx, 0, 0) * Rot(0, 90, 0) * Cylinder(51.8, 12.0)
        )
        parts.append(labeled(flange, name, C_FRAME))

    # Front & rear domes (hollow hemispheres approximated cleanly as thin spherical shells)
    front_dome = (Pos(122.0, 0, 0) * Sphere(57.0) - Pos(122.0, 0, 0) * Sphere(53.0)) & (
        Pos(122.0 + 30.0, 0, 0) * Box(60.0, 120.0, 120.0)
    )
    rear_dome = (Pos(-122.0, 0, 0) * Sphere(57.0) - Pos(-122.0, 0, 0) * Sphere(53.0)) & (
        Pos(-122.0 - 30.0, 0, 0) * Box(60.0, 120.0, 120.0)
    )
    parts.append(labeled(front_dome, "Front_Camera_Dome", C_HULL))
    parts.append(labeled(rear_dome, "Rear_Transparent_Dome", C_HULL))

    # Cradles & top clamps
    hull_cut = Pos(0, 0, 0) * Rot(0, 90, 0) * Cylinder(57.0, 240.0)
    for tag, cx in [("Front", 85.0), ("Rear", -85.0)]:
        cradle = (Pos(cx, 0, -47.5) * Box(20.0, 130.0, 65.0)) - hull_cut
        clamp = (Pos(cx, 0, 68.4) * Box(20.0, 60.0, 23.2)) - hull_cut
        parts.append(labeled(cradle, f"Hull_Cradle_{tag}", C_FRAME))
        parts.append(labeled(clamp, f"Hull_Top_Clamp_{tag}", C_FRAME))

    # Internal electronics sled, battery, standoffs, Pi5, upper deck, Pixhawk, Camera
    parts.append(labeled(Pos(0.0, 0.0, -10.0) * Box(208.0, 86.0, 4.0), "Electronics_Sled_Tray", C_GREY))
    parts.append(labeled(Pos(-14.5, 0.0, -26.0) * Box(135.0, 44.0, 28.0), "Battery_Pack_4S", C_BLUE))
    for rx in (8.0, 86.0):
        for ry in (-24.0, 24.0):
            parts.append(labeled(Pos(rx, ry, -5.5) * Cylinder(2.0, 5.0), f"RPi_Standoff_{int(rx)}_{int(ry)}", C_GREY))
    parts.append(labeled(Pos(47.5, 0.0, -2.0) * Box(85.0, 56.0, 2.0), "RaspberryPi5_PCB", C_PCB))
    for dx in (-92.0, -18.0):
        for dy in (-30.0, 30.0):
            parts.append(labeled(Pos(dx, dy, 3.5) * Cylinder(2.5, 23.0), f"Deck_Standoff_{int(dx)}_{int(dy)}", C_GREY))
    parts.append(labeled(Pos(-55.0, 0.0, 16.5) * Box(82.0, 68.0, 3.0), "Avionics_Upper_Deck", C_FRAME))
    parts.append(labeled(Pos(-50.0, 0.0, 26.0) * Box(80.0, 44.0, 16.0), "Pixhawk_6_FC", C_FRAME))
    parts.append(labeled(Pos(113.0, 0.0, 0.0) * Box(18.0, 32.0, 32.0), "Camera_Body", C_FRAME))
    parts.append(labeled(Pos(134.0, 0.0, 0.0) * Rot(0, 90, 0) * Cylinder(11.5, 24.0), "Camera_Lens_Barrel", C_FRAME))

    return Compound(children=parts, label="Center_Hull")


def make_pump(name_prefix: str, px: float, py: float, z_volute_bot: float, pipe_axis: str, pipe_target: float, sea_end: float):
    parts = []
    z_vol_c = z_volute_bot + 9.5
    volute = (Pos(px, py, z_vol_c) * Cylinder(17.5, 19.0)) - (Pos(px, py, z_vol_c) * Cylinder(14.2, 19.0))
    motor = Pos(px, py, z_volute_bot + 19.0 + 17.5) * Cylinder(15.5, 35.0)
    cap = Pos(px, py, z_volute_bot + 54.0 + 4.0) * Cylinder(14.5, 8.0)
    # Impeller + shaft fused so it mounts cleanly to motor bottom
    impeller = (Pos(px, py, z_vol_c) * Cylinder(12.5, 10.0)) + (
        Pos(px, py, z_volute_bot + 14.25) * Cylinder(2.5, 9.5)
    )

    parts.append(labeled(volute, f"{name_prefix}_VoluteWall", C_HULL))
    parts.append(labeled(motor, f"{name_prefix}_12V_MotorBody", C_WHITE))
    parts.append(labeled(cap, f"{name_prefix}_MotorCap", C_BLUE))
    parts.append(labeled(impeller, f"{name_prefix}_Impeller", C_RED))

    if pipe_axis == "y":
        y_sign = 1.0 if py > 0 else -1.0
        # TankPipe from inner volute face toward tank
        y_vol_in = py - y_sign * 17.5
        tp_len = abs(y_vol_in - pipe_target)
        tp_c = (y_vol_in + pipe_target) / 2.0
        tp = (Pos(px, tp_c, z_vol_c) * Rot(90, 0, 0) * Cylinder(4.5, tp_len)) - (
            Pos(px, tp_c, z_vol_c) * Rot(90, 0, 0) * Cylinder(2.5, tp_len)
        )
        # SeaPort from outer volute face outward
        y_vol_out = py + y_sign * 17.5
        sp_len = abs(sea_end - y_vol_out)
        sp_c = (y_vol_out + sea_end) / 2.0
        sp = (Pos(px, sp_c, z_vol_c) * Rot(90, 0, 0) * Cylinder(4.5, sp_len)) - (
            Pos(px, sp_c, z_vol_c) * Rot(90, 0, 0) * Cylinder(2.5, sp_len)
        )
    else:
        # pipe_axis == "x" (lower rear pumps)
        x_vol_front = px + 17.5
        tp_len = abs(pipe_target - x_vol_front)
        tp_c = (x_vol_front + pipe_target) / 2.0
        tp = (Pos(tp_c, py, z_vol_c) * Rot(0, 90, 0) * Cylinder(4.5, tp_len)) - (
            Pos(tp_c, py, z_vol_c) * Rot(0, 90, 0) * Cylinder(2.5, tp_len)
        )
        x_vol_back = px - 17.5
        sp_len = abs(x_vol_back - sea_end)
        sp_c = (x_vol_back + sea_end) / 2.0
        sp = (Pos(sp_c, py, z_vol_c) * Rot(0, 90, 0) * Cylinder(4.5, sp_len)) - (
            Pos(sp_c, py, z_vol_c) * Rot(0, 90, 0) * Cylinder(2.5, sp_len)
        )

    parts.append(labeled(tp, f"{name_prefix}_TankPipe", C_GREY))
    parts.append(labeled(sp, f"{name_prefix}_SeaPort", C_GREY))
    return parts


def build_ballast_system():
    parts = []
    # Upper 2 tanks (y = +-87, z = +36)
    for side, ys in [("Left", 1.0), ("Right", -1.0)]:
        yc = ys * 87.0
        zc = 36.0
        tank = (Pos(0, yc, zc) * Rot(0, 90, 0) * Cylinder(24.0, 220.0)) - (
            Pos(0, yc, zc) * Rot(0, 90, 0) * Cylinder(20.8, 220.0)
        )
        cap_f = Pos(112.5, yc, zc) * Rot(0, 90, 0) * Cylinder(25.5, 5.0)
        cap_r = Pos(-112.5, yc, zc) * Rot(0, 90, 0) * Cylinder(25.5, 5.0)
        vent = (Pos(0, yc, 66.0) * Cylinder(4.5, 12.0)) - (Pos(0, yc, 66.0) * Cylinder(2.0, 12.0))
        parts.extend([
            labeled(tank, f"Ballast_Tank_{side}", C_TANK),
            labeled(cap_f, f"Ballast_CapFront_{side}", C_FRAME),
            labeled(cap_r, f"Ballast_CapRear_{side}", C_FRAME),
            labeled(vent, f"Ballast_Vent_{side}", C_GREY),
        ])
        tank_cut = Pos(0, yc, zc) * Rot(0, 90, 0) * Cylinder(24.0, 240.0)
        for fb, cx in [("Front", 85.0), ("Rear", -85.0)]:
            sad = (Pos(cx, yc, 58.0) * Box(20.0, 57.0, 44.0)) - tank_cut
            parts.append(labeled(sad, f"Ballast_Saddle_{side}_{fb}", C_FRAME))

        # Upper pump shelf & hanger
        parts.append(labeled(Pos(0.0, ys * 150.0, 20.0) * Box(80.0, 60.0, 4.0), f"Pump_Shelf_{side}", C_FRAME))
        parts.append(labeled(Pos(0.0, ys * 177.5, 56.0) * Box(80.0, 5.0, 68.0), f"Pump_ShelfHanger_{side}", C_FRAME))

        s_short = "L" if ys > 0 else "R"
        parts.extend(make_pump(f"Pump_{s_short}_In", -20.0, ys * 142.0, 22.0, "y", ys * 111.0, ys * 175.0))
        parts.extend(make_pump(f"Pump_{s_short}_Out", 20.0, ys * 142.0, 22.0, "y", ys * 111.0, ys * 175.0))

    # Lower 2 tanks (y = +-91, z = -36)
    for side, ys in [("Left", 1.0), ("Right", -1.0)]:
        yc = ys * 91.0
        zc = -36.0
        tank = (Pos(0, yc, zc) * Rot(0, 90, 0) * Cylinder(24.0, 220.0)) - (
            Pos(0, yc, zc) * Rot(0, 90, 0) * Cylinder(20.8, 220.0)
        )
        cap_f = Pos(112.5, yc, zc) * Rot(0, 90, 0) * Cylinder(25.5, 5.0)
        cap_r = Pos(-112.5, yc, zc) * Rot(0, 90, 0) * Cylinder(25.5, 5.0)
        vent = (Pos(0, yc, -6.0) * Cylinder(4.5, 12.0)) - (Pos(0, yc, -6.0) * Cylinder(2.0, 12.0))
        parts.extend([
            labeled(tank, f"Ballast_Tank_Lower_{side}", C_TANK),
            labeled(cap_f, f"Ballast_CapFront_Lower_{side}", C_FRAME),
            labeled(cap_r, f"Ballast_CapRear_Lower_{side}", C_FRAME),
            labeled(vent, f"Ballast_Vent_Lower_{side}", C_GREY),
        ])
        tank_cut = Pos(0, yc, zc) * Rot(0, 90, 0) * Cylinder(24.0, 240.0)
        y_in = ys * 65.5
        y_out = ys * 119.5
        y_mid = (y_in + y_out) / 2.0
        w_sad = abs(y_out - y_in)
        for fb, cx in [("Front", 85.0), ("Rear", -85.0)]:
            sad = (Pos(cx, y_mid, -58.0) * Box(20.0, w_sad, 44.0)) - tank_cut
            parts.append(labeled(sad, f"Ballast_Saddle_Lower_{side}_{fb}", C_FRAME))

        # Lower rear pump shelf & hanger
        parts.append(labeled(Pos(-147.5, ys * 84.75, -56.0) * Box(65.0, 65.5, 4.0), f"Pump_Shelf_Lower_{side}", C_FRAME))
        parts.append(labeled(Pos(-182.5, ys * 73.5, -67.0) * Box(5.0, 43.0, 26.0), f"Pump_ShelfHanger_Lower_{side}", C_FRAME))

        s_short = "L" if ys > 0 else "R"
        parts.extend(make_pump(f"Pump_Lower_{s_short}_In", -134.5, ys * 100.0, -54.0, "x", -115.0, -179.5))
        parts.extend(make_pump(f"Pump_Lower_{s_short}_Out", -161.5, ys * 70.0, -54.0, "x", -115.0, -185.0))

    return Compound(children=parts, label="Ballast_System")


def build_buoyancy_system():
    parts = []
    for tag, sx, sy in [("FL", 1, 1), ("RL", -1, 1), ("FR", 1, -1), ("RR", -1, -1)]:
        parts.append(labeled(Pos(sx * 73.5, sy * 145.0, 49.0) * Box(57.0, 54.0, 58.0), f"Foam_{tag}", C_YELLOW))
        parts.append(labeled(Pos(sx * 85.0, sy * 145.0, 79.0) * Box(20.0, 54.0, 2.0), f"Foam_{tag}_TopBracket", C_FRAME))
        parts.append(labeled(Pos(sx * 85.0, sy * 176.0, 75.0) * Box(20.0, 8.0, 10.0), f"Foam_{tag}_SideStrap", C_FRAME))
    return Compound(children=parts, label="Buoyancy_System")


def build_claw():
    parts = [
        labeled(Pos(187.5, 0.0, -102.5) * Box(25.0, 64.0, 5.0), "Claw_Frame_MountPlate", C_FRAME),
        labeled(Pos(181.5, 0.0, -119.0) * Box(47.0, 44.0, 28.0), "Claw_Servo_Housing", C_FRAME),
        labeled(Pos(214.5, 0.0, -111.5) * Box(19.0, 56.0, 5.0), "Claw_Clevis_Top", C_FRAME),
        labeled(Pos(214.5, 0.0, -126.5) * Box(19.0, 56.0, 5.0), "Claw_Clevis_Bot", C_FRAME),
        labeled(Pos(215.0, 18.0, -119.0) * Cylinder(2.8, 10.0), "Claw_PivotPin_Left", C_GREY),
        labeled(Pos(215.0, -18.0, -119.0) * Cylinder(2.8, 10.0), "Claw_PivotPin_Right", C_GREY),
    ]
    for side, ys in [("Left", 1.0), ("Right", -1.0)]:
        jaw = (
            Pos(235.0, ys * 23.0, -119.0) * Box(40.0, 14.0, 9.0)
            + Pos(262.0, ys * 15.0, -119.0) * Rot(0, 0, -ys * 28.0) * Box(30.0, 11.0, 9.0)
        ) - (Pos(215.0, ys * 18.0, -119.0) * Cylinder(2.9, 12.0))
        parts.append(labeled(jaw, f"Claw_Jaw_{side}", C_ORANGE))
    return Compound(children=parts, label="Claw_Assembly")


def build_thruster(tag: str, cx: float, cy: float, cz: float, yaw_deg: float, mount_target_xy):
    parts = []
    T = Pos(cx, cy, cz) * Rot(0, 0, yaw_deg)

    shroud = (Rot(0, 90, 0) * Cylinder(35.0, 62.0)) - (Rot(0, 90, 0) * Cylinder(31.0, 62.0))
    motor = Pos(-14.5, 0, 0) * Rot(0, 90, 0) * Cylinder(14.2, 23.0)
    lug = Pos(0.0, 0.0, -37.0) * Box(24.0, 14.0, 4.0)
    shroud_assy = shroud + lug

    # 3 Stator struts
    stators = None
    for a in (0.0, 120.0, 240.0):
        st = Rot(a, 0, 0) * Pos(-19.5, 0.0, 22.35) * Box(7.0, 4.0, 16.3)
        stators = st if stators is None else (stators + st)

    # 4-Blade propeller + spinner cone (flush shaft to MotorCan at x=-3, blades clear MotorCan)
    prop = Pos(7.0, 0, 0) * Rot(0, 90, 0) * Cylinder(7.0, 12.0)
    for a in (0.0, 90.0, 180.0, 270.0):
        blade = Pos(7.5, 0, 0) * Rot(a, 0, 0) * Pos(0.0, 0.0, 17.5) * Rot(0, 28.0, 0) * Box(12.0, 2.5, 20.0)
        prop = prop + blade
    shaft = Pos(-1.0, 0, 0) * Rot(0, 90, 0) * Cylinder(2.5, 4.0)
    prop = prop + shaft
    cone = Pos(19.75, 0, 0) * Rot(0, 90, 0) * Cylinder(9.8, 13.5)

    # MountArm + MountPost in world coords connecting lug (z=-71.0) to diagonal rail (z=-80.0)
    mx, my = mount_target_xy
    dx, dy = mx - cx, my - cy
    arm_len = math.hypot(dx, dy) + 13.0
    arm_yaw = math.degrees(math.atan2(dy, dx))
    arm = Pos((cx + mx) / 2.0, (cy + my) / 2.0, -74.25) * Rot(0, 0, arm_yaw) * Box(arm_len, 13.0, 6.5)
    post = Pos(mx, my, -78.75) * Rot(0, 0, yaw_deg) * Box(14.0, 14.0, 2.5)

    parts.append(labeled(T * shroud_assy, f"{tag}_Shroud", C_LIME))
    parts.append(labeled(T * motor, f"{tag}_MotorCan", C_FRAME))
    parts.append(labeled(T * stators, f"{tag}_Stators", C_FRAME))
    parts.append(labeled(arm, f"{tag}_MountArm", C_FRAME))
    parts.append(labeled(post, f"{tag}_MountPost", C_FRAME))
    parts.append(labeled(T * prop, f"{tag}_Propeller_4Blade", C_GREY))
    parts.append(labeled(T * cone, f"{tag}_SpinnerCone_Red", C_RED))
    return Compound(children=parts, label=f"Thruster_{tag}")


def build_all():
    assy = Compound(
        children=[
            build_frame(),
            build_center_hull(),
            build_ballast_system(),
            build_buoyancy_system(),
            build_claw(),
            build_thruster("FL", 162.0, 162.0, -32.0, 168.0, (144.0, 149.4)),
            build_thruster("FR", 162.0, -162.0, -32.0, -168.0, (144.0, -149.4)),
            build_thruster("RL", -162.0, 164.0, -32.0, -135.0, (-162.0, 136.7)),
            build_thruster("RR", -162.0, -164.0, -32.0, 135.0, (-162.0, -136.7)),
        ],
        label="sub_unit_0_2",
    )
    export_step(assy, str(OUTPUT_STEP))
    print(f"Exported {OUTPUT_STEP} ({OUTPUT_STEP.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    build_all()
