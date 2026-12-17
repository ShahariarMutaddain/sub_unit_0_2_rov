"""
URDF Design Ledger for sub_unit_0_2 (Gazebo Harmonic Underwater ROV)
==================================================================

Robot Metadata:
- Robot name: sub_unit_0_2
- Target consumers: Gazebo Harmonic (gz sim 8+), robosub_pond.sdf, sub_control.py, RViz, robot_state_publisher
- Unit convention: meters (m), kilograms (kg), seconds (s), radians (rad)
- Frame convention: Right-handed REP-103 (+X forward toward camera dome & claw, +Y port/left, +Z up)
- Mesh unit convention: Binary STL meshes exported directly from Autodesk Fusion in MeterMeshUnit (scale = 1 1 1)
- Source of dimensions: Autodesk Fusion CAD model "sub_unit_0"

Buoyancy & Mass Calibration Ledger (for gz-sim-buoyancy-system, water rho = 1000 kg/m^3, g = 9.81 m/s^2):
- Realistic ROV materials (Aluminum 6061-T6 frame, Acrylic hull/ballast, Syntactic foam, Delrin claw):
  - Total collision volume V_col = 0.009919 m^3 (9.919 L) -> submerged buoyant force = +97.31 N
  - Total robot mass M_total = 9.868 kg -> weight = -96.81 N -> constant net buoyancy = +0.50 N
  - Press E (Surface, 0 N wrench): +0.50 N gentle upward buoyancy
  - Press R (Neutral Hover, -0.50 N wrench): +0.50 - 0.50 = 0.00 N exact neutral hover at depth
  - Press Q (Dive, -3.50 N wrench): +0.50 - 3.50 = -3.00 N smooth dive
- Stability: Overall COM_x == COB_x (zero pitch trim), COM_y == COB_y == 0 (zero roll trim),
  COB_z - COM_z = +0.035 m (+35 mm metacentric righting arm for level upright attitude).

Link Ledger (19 links):
- base_link (root): Frame_2020, Center_Hull, Ballast_System (4 tanks + 8 pump housings), Buoyancy_System, Claw_Base.
- thruster_{fl,fr,rl,rr}_body_link (4 links, fixed joints with preserveFixedJoint=true): Thruster shrouds & mounts.
- thruster_{fl,fr,rl,rr}_prop_link (4 links, continuous joints): 4-blade propellers + spinner cones.
- pump_{left,right}_{in,out}_impeller_link (4 upper links, continuous joints): Upper side-bay pump impellers.
- pump_back_{left,right}_{in,out}_impeller_link (4 lower rear links, continuous joints): Lower rear pump impellers.
- claw_jaw_{left,right}_link (2 links, revolute joints): Gripper jaws.

Joint Ledger (18 joints):
- thruster_{fl,fr,rl,rr}_body_joint (fixed):
  - FL: (0.162, 0.162, -0.032), yaw=+168 deg; FR: (0.162, -0.162, -0.032), yaw=-168 deg
  - RL: (-0.162, 0.164, -0.032), yaw=-135 deg (225 deg); RR: (-0.162, -0.164, -0.032), yaw=+135 deg
- thruster_{fl,fr,rl,rr}_prop_joint (continuous, axis="1 0 0"):
  - All 4 have local +X pointing aft (-X world component > -0.707); negative cmd_thrust drives robot forward (+X).
  - Controlled via gz::sim::systems::Thruster (/model/sub_unit_0_2/joint/<joint>/cmd_thrust).
- pump_{left,right,back_left,back_right}_{in,out}_impeller_joint (8 continuous joints, axis="0 0 1"):
  - Controlled via gz::sim::systems::JointController (/model/sub_unit_0_2/joint/<joint>/cmd_vel).
- claw_jaw_left_joint (revolute, axis="0 0 1", [-0.20, 0.75] rad), claw_jaw_right_joint (revolute, axis="0 0 1", [-0.75, 0.20] rad):
  - +cmd_pos on left and -cmd_pos on right opens both jaws symmetrically.
  - Controlled via gz::sim::systems::JointPositionController (/model/sub_unit_0_2/joint/<joint>/cmd_pos).

Assumption Ledger:
- Effort/velocity limits, thruster_coefficient (0.004422), and Hydrodynamics damping coefficients are nominal
  engineering values tuned for Gazebo Harmonic underwater ROV stability.
"""

from pathlib import Path
import math
import xml.etree.ElementTree as ET

ROBOT_NAME = "sub_unit_0_2"
MESH_DIR = "sub_unit_0_2_meshes"
OUTPUT_URDF = Path(__file__).resolve().with_name(f"{ROBOT_NAME}.urdf")

# Nominal actuator and plugin constants
THRUSTER_EFFORT_NM = 10.0
THRUSTER_MAX_VEL_RAD_S = 300.0
THRUSTER_DIAMETER_M = 0.0556
THRUSTER_COEFF = 0.004422
WATER_DENSITY_KG_M3 = 1000.0

PUMP_EFFORT_NM = 2.0
PUMP_MAX_VEL_RAD_S = 400.0

CLAW_LEFT_LOWER_RAD = -0.11
CLAW_LEFT_UPPER_RAD = 0.75
CLAW_RIGHT_LOWER_RAD = -0.75
CLAW_RIGHT_UPPER_RAD = 0.11
CLAW_EFFORT_NM = 5.0
CLAW_MAX_VEL_RAD_S = 2.5
NET_BUOYANCY_N = 0.50


def fmt_vec(vals):
    return " ".join(f"{v:.6f}" for v in vals)


def add_material_defs(robot):
    mats = [
        ("anodized_black", (0.14, 0.14, 0.16, 1.0)),
        ("hull_slate_clear", (0.72, 0.78, 0.82, 0.55)),
        ("ballast_grey", (0.48, 0.52, 0.56, 0.85)),
        ("buoyancy_yellow", (0.95, 0.76, 0.15, 1.0)),
        ("thruster_lime", (0.48, 0.84, 0.18, 1.0)),
        ("prop_red", (0.90, 0.18, 0.14, 1.0)),
        ("claw_orange", (1.00, 0.44, 0.08, 1.0)),
    ]
    for name, rgba in mats:
        m = ET.SubElement(robot, "material", {"name": name})
        ET.SubElement(m, "color", {"rgba": " ".join(f"{c:.3f}" for c in rgba)})


def add_inertial(link_el, mass, com_xyz, i_tuple):
    ixx, iyy, izz, ixy, iyz, ixz = i_tuple
    iner = ET.SubElement(link_el, "inertial")
    ET.SubElement(iner, "origin", {"xyz": fmt_vec(com_xyz), "rpy": "0 0 0"})
    ET.SubElement(iner, "mass", {"value": f"{mass:.6f}"})
    ET.SubElement(
        iner,
        "inertia",
        {
            "ixx": f"{ixx:.8f}",
            "ixy": f"{ixy:.8f}",
            "ixz": f"{ixz:.8f}",
            "iyy": f"{iyy:.8f}",
            "iyz": f"{iyz:.8f}",
            "izz": f"{izz:.8f}",
        },
    )


def add_visual_mesh(link_el, name, mesh_file, material_name, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    vis = ET.SubElement(link_el, "visual", {"name": name})
    ET.SubElement(vis, "origin", {"xyz": fmt_vec(xyz), "rpy": fmt_vec(rpy)})
    geom = ET.SubElement(vis, "geometry")
    ET.SubElement(geom, "mesh", {"filename": f"{MESH_DIR}/{mesh_file}", "scale": "1 1 1"})
    ET.SubElement(vis, "material", {"name": material_name})


def add_collision_box(link_el, name, size_xyz, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    col = ET.SubElement(link_el, "collision", {"name": name})
    ET.SubElement(col, "origin", {"xyz": fmt_vec(xyz), "rpy": fmt_vec(rpy)})
    geom = ET.SubElement(col, "geometry")
    ET.SubElement(geom, "box", {"size": fmt_vec(size_xyz)})
    return size_xyz[0] * size_xyz[1] * size_xyz[2], xyz[0], xyz[1], xyz[2]


def add_collision_cyl(link_el, name, radius, length, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    col = ET.SubElement(link_el, "collision", {"name": name})
    ET.SubElement(col, "origin", {"xyz": fmt_vec(xyz), "rpy": fmt_vec(rpy)})
    geom = ET.SubElement(col, "geometry")
    ET.SubElement(geom, "cylinder", {"radius": f"{radius:.6f}", "length": f"{length:.6f}"})
    return math.pi * radius * radius * length, xyz[0], xyz[1], xyz[2]


def add_transmission(robot, joint_name, interface_type):
    tr = ET.SubElement(robot, "transmission", {"name": f"{joint_name}_trans"})
    ET.SubElement(tr, "type").text = "transmission_interface/SimpleTransmission"
    j_el = ET.SubElement(tr, "joint", {"name": joint_name})
    ET.SubElement(j_el, "hardwareInterface").text = f"hardware_interface/{interface_type}"
    act = ET.SubElement(tr, "actuator", {"name": f"{joint_name}_motor"})
    ET.SubElement(act, "mechanicalReduction").text = "1"


def add_gazebo_thruster_plugin(robot, joint_name):
    gz = ET.SubElement(robot, "gazebo")
    pl = ET.SubElement(
        gz,
        "plugin",
        {"filename": "gz-sim-thruster-system", "name": "gz::sim::systems::Thruster"},
    )
    ET.SubElement(pl, "namespace").text = ROBOT_NAME
    ET.SubElement(pl, "joint_name").text = joint_name
    ET.SubElement(pl, "use_angvel_cmd").text = "0"
    ET.SubElement(pl, "thrust_coefficient").text = f"{THRUSTER_COEFF}"
    ET.SubElement(pl, "fluid_density").text = f"{WATER_DENSITY_KG_M3:.0f}"
    ET.SubElement(pl, "propeller_diameter").text = f"{THRUSTER_DIAMETER_M}"
    ET.SubElement(pl, "velocity_control").text = "true"


def add_gazebo_joint_vel_plugin(robot, joint_name):
    gz = ET.SubElement(robot, "gazebo")
    pl = ET.SubElement(
        gz,
        "plugin",
        {"filename": "gz-sim-joint-controller-system", "name": "gz::sim::systems::JointController"},
    )
    ET.SubElement(pl, "joint_name").text = joint_name
    ET.SubElement(pl, "initial_velocity").text = "0.0"


def add_gazebo_joint_pos_plugin(robot, joint_name):
    gz = ET.SubElement(robot, "gazebo")
    pl = ET.SubElement(
        gz,
        "plugin",
        {
            "filename": "gz-sim-joint-position-controller-system",
            "name": "gz::sim::systems::JointPositionController",
        },
    )
    ET.SubElement(pl, "joint_name").text = joint_name
    ET.SubElement(pl, "topic").text = f"/model/{ROBOT_NAME}/joint/{joint_name}/cmd_pos"
    ET.SubElement(pl, "use_velocity_commands").text = "true"
    ET.SubElement(pl, "initial_position").text = "0.0"
    ET.SubElement(pl, "cmd_max").text = f"{CLAW_MAX_VEL_RAD_S}"
    ET.SubElement(pl, "cmd_min").text = f"{-CLAW_MAX_VEL_RAD_S}"


def add_gazebo_hydrodynamics(robot):
    gz = ET.SubElement(robot, "gazebo")
    pl = ET.SubElement(
        gz,
        "plugin",
        {"filename": "gz-sim-hydrodynamics-system", "name": "gz::sim::systems::Hydrodynamics"},
    )
    ET.SubElement(pl, "link_name").text = "base_link"
    params = {
        "xUabsU": "-28.0",
        "xU": "-4.0",
        "yVabsV": "-32.0",
        "yV": "-4.0",
        "zWabsW": "-55.0",
        "zW": "-6.0",
        "kPabsP": "-1.2",
        "kP": "-0.3",
        "mQabsQ": "-1.5",
        "mQ": "-0.3",
        "nRabsR": "-1.8",
        "nR": "-0.4",
    }
    for tag, val in params.items():
        ET.SubElement(pl, tag).text = val


def add_gazebo_joint_state_publisher(robot):
    gz = ET.SubElement(robot, "gazebo")
    ET.SubElement(
        gz,
        "plugin",
        {"filename": "gz-sim-joint-state-publisher-system", "name": "gz::sim::systems::JointStatePublisher"},
    )


def build_urdf():
    robot = ET.Element("robot", {"name": ROBOT_NAME})
    add_material_defs(robot)

    col_entries = []  # (vol_m3, world_x, world_y, world_z)

    # 1. base_link (inertial populated after summing exact collision volume for buoyancy calibration)
    base = ET.SubElement(robot, "link", {"name": "base_link"})
    base_inertial_placeholder = ET.SubElement(base, "inertial")

    add_visual_mesh(base, "frame_2020_visual", "frame_2020.stl", "anodized_black")
    add_visual_mesh(base, "center_hull_visual", "center_hull.stl", "hull_slate_clear")
    add_visual_mesh(base, "ballast_system_visual", "ballast_system.stl", "ballast_grey")
    add_visual_mesh(base, "buoyancy_system_visual", "buoyancy_system.stl", "buoyancy_yellow")
    add_visual_mesh(base, "claw_base_visual", "claw_base.stl", "anodized_black")

    # Primitive collisions on base_link (clean ODE contacts + accurate Gazebo Buoyancy volume)
    col_entries.append(add_collision_cyl(base, "center_hull_collision", 0.058, 0.358, (0.0, 0.0, 0.0), (0.0, math.pi / 2.0, 0.0)))
    for tag, yy, zz in [("ul", 0.087, 0.036), ("ur", -0.087, 0.036), ("ll", 0.091, -0.036), ("lr", -0.091, -0.036)]:
        col_entries.append(add_collision_cyl(base, f"ballast_tank_{tag}_collision", 0.025, 0.225, (0.0, yy, zz), (0.0, math.pi / 2.0, 0.0)))
    for tag, xx, yy in [("fl", 0.0735, 0.145), ("fr", 0.0735, -0.145), ("rl", -0.0735, 0.145), ("rr", -0.0735, -0.145)]:
        col_entries.append(add_collision_box(base, f"foam_{tag}_collision", (0.057, 0.054, 0.058), (xx, yy, 0.049)))
    for tag, px, py, pz in [
        ("l_in", -0.020, 0.142, 0.053), ("l_out", 0.020, 0.142, 0.053),
        ("r_in", -0.020, -0.142, 0.053), ("r_out", 0.020, -0.142, 0.053),
        ("bl_in", -0.1345, 0.100, -0.023), ("bl_out", -0.1615, 0.070, -0.023),
        ("br_in", -0.1345, -0.100, -0.023), ("br_out", -0.1615, -0.070, -0.023),
    ]:
        col_entries.append(add_collision_cyl(base, f"pump_housing_{tag}_collision", 0.017, 0.062, (px, py, pz)))

    for tag, yy, zz in [("tl", 0.19, 0.09), ("tr", -0.19, 0.09), ("bl", 0.19, -0.09), ("br", -0.19, -0.09)]:
        col_entries.append(add_collision_box(base, f"frame_rail_{tag}_collision", (0.23, 0.02, 0.02), (0.0, yy, zz)))
    for tag, xx, zz in [("tf", 0.085, 0.09), ("tr", -0.085, 0.09), ("bf", 0.085, -0.09), ("br", -0.085, -0.09)]:
        col_entries.append(add_collision_box(base, f"frame_cross_{tag}_collision", (0.02, 0.36, 0.02), (xx, 0.0, zz)))
    for tag, xx, zz in [("tf", 0.19, 0.09), ("tr", -0.19, 0.09), ("bf", 0.19, -0.09), ("br", -0.19, -0.09)]:
        col_entries.append(add_collision_box(base, f"frame_end_{tag}_collision", (0.02, 0.19, 0.02), (xx, 0.0, zz)))
    for idx, (xx, yy) in enumerate([
        (0.19, 0.085), (0.19, -0.085), (-0.19, 0.105), (-0.19, -0.105),
        (0.115, 0.19), (0.115, -0.19), (-0.115, 0.19), (-0.115, -0.19),
    ]):
        col_entries.append(add_collision_box(base, f"frame_vpost_{idx}_collision", (0.02, 0.02, 0.16), (xx, yy, 0.0)))
    # Split Claw_Base into non-overlapping mount, servo housing, and upper/lower clevis plates
    # so the jaw pivot slot (z in [-0.124, -0.114], x >= 0.2085) stays completely unobstructed
    col_entries.append(add_collision_box(base, "claw_mount_plate_collision", (0.025, 0.064, 0.005), (0.1875, 0.0, -0.1025)))
    col_entries.append(add_collision_box(base, "claw_servo_collision", (0.047, 0.044, 0.028), (0.1815, 0.0, -0.119)))
    col_entries.append(add_collision_box(base, "claw_clevis_top_collision", (0.019, 0.056, 0.004), (0.2145, 0.0, -0.1110)))
    col_entries.append(add_collision_box(base, "claw_clevis_bot_collision", (0.019, 0.056, 0.004), (0.2145, 0.0, -0.1270)))

    # 2. Thrusters (4 fixed body links + 4 continuous propeller links)
    thrusters = [
        ("fl", (0.162, 0.162, -0.032), math.radians(168.0), "thruster_fl_body.stl"),
        ("fr", (0.162, -0.162, -0.032), math.radians(-168.0), "thruster_fr_body.stl"),
        ("rl", (-0.162, 0.164, -0.032), math.radians(-135.0), "thruster_rl_body.stl"),
        ("rr", (-0.162, -0.164, -0.032), math.radians(135.0), "thruster_rr_body.stl"),
    ]

    # Scaled thruster body & prop inertial properties (realistic aluminum/plastic mass)
    m_thr_body = 0.250
    m_thr_prop = 0.025
    child_mass_moments = []  # (mass, wx, wy, wz)

    controllable_vel_joints = []
    controllable_pos_joints = []

    for tid, xyz, yaw, mesh in thrusters:
        body_link_name = f"thruster_{tid}_body_link"
        prop_link_name = f"thruster_{tid}_prop_link"
        body_joint_name = f"thruster_{tid}_body_joint"
        prop_joint_name = f"thruster_{tid}_prop_joint"

        b_link = ET.SubElement(robot, "link", {"name": body_link_name})
        add_inertial(
            b_link,
            mass=m_thr_body,
            com_xyz=(-0.0016, 0.0, -0.0035),
            i_tuple=(0.000230, 0.000202, 0.000172, 0.0, 0.0, 0.000009),
        )
        add_visual_mesh(b_link, f"thruster_{tid}_body_visual", mesh, "thruster_lime")
        vol_b, *_ = add_collision_cyl(
            b_link,
            f"thruster_{tid}_shroud_collision",
            radius=0.035,
            length=0.062,
            xyz=(0.0, 0.0, 0.0),
            rpy=(0.0, math.pi / 2.0, 0.0),
        )
        col_entries.append((vol_b, xyz[0], xyz[1], xyz[2]))
        child_mass_moments.append((m_thr_body, xyz[0], xyz[1], xyz[2] - 0.0035))

        bj = ET.SubElement(robot, "joint", {"name": body_joint_name, "type": "fixed"})
        ET.SubElement(bj, "parent", {"link": "base_link"})
        ET.SubElement(bj, "child", {"link": body_link_name})
        ET.SubElement(bj, "origin", {"xyz": fmt_vec(xyz), "rpy": fmt_vec((0.0, 0.0, yaw))})

        gz_fixed = ET.SubElement(robot, "gazebo", {"reference": body_joint_name})
        ET.SubElement(gz_fixed, "preserveFixedJoint").text = "true"

        p_link = ET.SubElement(robot, "link", {"name": prop_link_name})
        add_inertial(
            p_link,
            mass=m_thr_prop,
            com_xyz=(0.00773, 0.0, 0.0),
            i_tuple=(0.00000332, 0.00000246, 0.00000246, 0.0, 0.0, 0.0),
        )
        add_visual_mesh(p_link, f"thruster_{tid}_prop_visual", "thruster_prop.stl", "prop_red")
        vol_p, *_ = add_collision_cyl(
            p_link,
            f"thruster_{tid}_prop_collision",
            radius=0.0278,
            length=0.029,
            xyz=(0.012, 0.0, 0.0),
            rpy=(0.0, math.pi / 2.0, 0.0),
        )
        col_entries.append((vol_p, xyz[0] + 0.012 * math.cos(yaw), xyz[1] + 0.012 * math.sin(yaw), xyz[2]))
        child_mass_moments.append((m_thr_prop, xyz[0] + 0.00773 * math.cos(yaw), xyz[1] + 0.00773 * math.sin(yaw), xyz[2]))

        pj = ET.SubElement(robot, "joint", {"name": prop_joint_name, "type": "continuous"})
        ET.SubElement(pj, "parent", {"link": body_link_name})
        ET.SubElement(pj, "child", {"link": prop_link_name})
        ET.SubElement(pj, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(pj, "axis", {"xyz": "1 0 0"})
        ET.SubElement(pj, "limit", {"effort": f"{THRUSTER_EFFORT_NM}", "velocity": f"{THRUSTER_MAX_VEL_RAD_S}"})
        add_transmission(robot, prop_joint_name, "VelocityJointInterface")
        add_gazebo_thruster_plugin(robot, prop_joint_name)
        controllable_vel_joints.append(prop_joint_name)

    # 3. 8 Ballast Pump Impellers (exact names expected by sub_control.py)
    pumps = [
        ("pump_left_in",        (-0.0200,  0.1420,  0.0315)),
        ("pump_left_out",       ( 0.0200,  0.1420,  0.0315)),
        ("pump_right_in",       (-0.0200, -0.1420,  0.0315)),
        ("pump_right_out",      ( 0.0200, -0.1420,  0.0315)),
        ("pump_back_left_in",   (-0.1345,  0.1000, -0.0445)),
        ("pump_back_left_out",  (-0.1615,  0.0700, -0.0445)),
        ("pump_back_right_in",  (-0.1345, -0.1000, -0.0445)),
        ("pump_back_right_out", (-0.1615, -0.0700, -0.0445)),
    ]
    m_imp = 0.004

    for pid, p_xyz in pumps:
        imp_link_name = f"{pid}_impeller_link"
        imp_joint_name = f"{pid}_impeller_joint"

        ilink = ET.SubElement(robot, "link", {"name": imp_link_name})
        add_inertial(
            ilink,
            mass=m_imp,
            com_xyz=(0.0, 0.0, 0.0),
            i_tuple=(0.00000010, 0.00000010, 0.00000015, 0.0, 0.0, 0.0),
        )
        add_visual_mesh(ilink, f"{pid}_impeller_visual", "pump_impeller.stl", "prop_red")
        vol_i, *_ = add_collision_cyl(ilink, f"{pid}_impeller_collision", radius=0.013, length=0.010)
        col_entries.append((vol_i, p_xyz[0], p_xyz[1], p_xyz[2]))
        child_mass_moments.append((m_imp, p_xyz[0], p_xyz[1], p_xyz[2]))

        ij = ET.SubElement(robot, "joint", {"name": imp_joint_name, "type": "continuous"})
        ET.SubElement(ij, "parent", {"link": "base_link"})
        ET.SubElement(ij, "child", {"link": imp_link_name})
        ET.SubElement(ij, "origin", {"xyz": fmt_vec(p_xyz), "rpy": "0 0 0"})
        ET.SubElement(ij, "axis", {"xyz": "0 0 1"})
        ET.SubElement(ij, "limit", {"effort": f"{PUMP_EFFORT_NM}", "velocity": f"{PUMP_MAX_VEL_RAD_S}"})
        add_transmission(robot, imp_joint_name, "VelocityJointInterface")
        add_gazebo_joint_vel_plugin(robot, imp_joint_name)
        controllable_vel_joints.append(imp_joint_name)

    # 4. 2 Claw Jaws (revolute joints matching sub_control.py +open_rad / -open_rad convention)
    m_jaw = 0.030
    jaws = [
        (
            "left",
            (0.215, 0.018, -0.119),
            (0.029667, 0.004735, 0.0),
            (0.00000147, 0.00001271, 0.00001377, 0.00000111, 0.0, 0.0),
            CLAW_LEFT_LOWER_RAD,
            CLAW_LEFT_UPPER_RAD,
            "claw_jaw_left.stl",
            (0.036, 0.002, 0.0),
        ),
        (
            "right",
            (0.215, -0.018, -0.119),
            (0.029667, -0.004735, 0.0),
            (0.00000147, 0.00001271, 0.00001377, -0.00000111, 0.0, 0.0),
            CLAW_RIGHT_LOWER_RAD,
            CLAW_RIGHT_UPPER_RAD,
            "claw_jaw_right.stl",
            (0.036, -0.002, 0.0),
        ),
    ]

    for jside, jxyz, jcom, jiner, jlo, jhi, jmesh, jcol_off in jaws:
        jlink_name = f"claw_jaw_{jside}_link"
        jjoint_name = f"claw_jaw_{jside}_joint"

        jl = ET.SubElement(robot, "link", {"name": jlink_name})
        add_inertial(jl, mass=m_jaw, com_xyz=jcom, i_tuple=jiner)
        add_visual_mesh(jl, f"claw_jaw_{jside}_visual", jmesh, "claw_orange")
        vol_j, *_ = add_collision_box(jl, f"claw_jaw_{jside}_collision", (0.054, 0.020, 0.007), xyz=jcol_off)
        col_entries.append((vol_j, jxyz[0] + jcol_off[0], jxyz[1] + jcol_off[1], jxyz[2] + jcol_off[2]))
        child_mass_moments.append((m_jaw, jxyz[0] + jcom[0], jxyz[1] + jcom[1], jxyz[2] + jcom[2]))

        jj = ET.SubElement(robot, "joint", {"name": jjoint_name, "type": "revolute"})
        ET.SubElement(jj, "parent", {"link": "base_link"})
        ET.SubElement(jj, "child", {"link": jlink_name})
        ET.SubElement(jj, "origin", {"xyz": fmt_vec(jxyz), "rpy": "0 0 0"})
        ET.SubElement(jj, "axis", {"xyz": "0 0 1"})
        ET.SubElement(
            jj,
            "limit",
            {
                "lower": f"{jlo:.4f}",
                "upper": f"{jhi:.4f}",
                "effort": f"{CLAW_EFFORT_NM}",
                "velocity": f"{CLAW_MAX_VEL_RAD_S}",
            },
        )
        add_transmission(robot, jjoint_name, "PositionJointInterface")
        add_gazebo_joint_pos_plugin(robot, jjoint_name)
        controllable_pos_joints.append(jjoint_name)

    # 4b. Front RGB-D Camera optical link (just outside the front dome apex, pitched 8 deg down)
    cam_link = ET.SubElement(robot, "link", {"name": "camera_link"})
    add_inertial(cam_link, mass=0.005, com_xyz=(0.0, 0.0, 0.0), i_tuple=(1e-6, 1e-6, 1e-6, 0.0, 0.0, 0.0))
    cam_joint = ET.SubElement(robot, "joint", {"name": "camera_joint", "type": "fixed"})
    ET.SubElement(cam_joint, "parent", {"link": "base_link"})
    ET.SubElement(cam_joint, "child", {"link": "camera_link"})
    ET.SubElement(cam_joint, "origin", {"xyz": "0.185000 0.000000 0.000000", "rpy": "0.000000 0.140000 0.000000"})
    child_mass_moments.append((0.005, 0.185, 0.0, 0.0))

    gz_cam_joint = ET.SubElement(robot, "gazebo", {"reference": "camera_joint"})
    ET.SubElement(gz_cam_joint, "preserveFixedJoint").text = "true"

    gz_cam = ET.SubElement(robot, "gazebo", {"reference": "camera_link"})
    sensor = ET.SubElement(gz_cam, "sensor", {"name": "front_rgbd_camera", "type": "rgbd_camera"})
    ET.SubElement(sensor, "topic").text = f"/{ROBOT_NAME}/camera"
    ET.SubElement(sensor, "update_rate").text = "15"
    ET.SubElement(sensor, "always_on").text = "1"
    ET.SubElement(sensor, "visualize").text = "true"
    cam_cfg = ET.SubElement(sensor, "camera")
    ET.SubElement(cam_cfg, "horizontal_fov").text = "1.396263"  # 80 deg (aligned RGB + Depth)
    img_cfg = ET.SubElement(cam_cfg, "image")
    ET.SubElement(img_cfg, "width").text = "640"
    ET.SubElement(img_cfg, "height").text = "480"
    ET.SubElement(img_cfg, "format").text = "R8G8B8"
    clip_cfg = ET.SubElement(cam_cfg, "clip")
    ET.SubElement(clip_cfg, "near").text = "0.05"
    ET.SubElement(clip_cfg, "far").text = "15.0"
    d_cfg = ET.SubElement(cam_cfg, "depth_camera")
    d_clip = ET.SubElement(d_cfg, "clip")
    ET.SubElement(d_clip, "near").text = "0.08"
    ET.SubElement(d_clip, "far").text = "15.0"

    # 5. Finalize base_link inertial to match +0.50 N constant buoyancy & 35 mm upright righting arm
    v_total = sum(v for v, _, _, _ in col_entries)
    cob_x = sum(v * x for v, x, _, _ in col_entries) / v_total
    cob_z = sum(v * z for v, _, _, z in col_entries) / v_total
    m_total = v_total * WATER_DENSITY_KG_M3 - (NET_BUOYANCY_N / 9.81)
    m_children = sum(m for m, _, _, _ in child_mass_moments)
    m_base = m_total - m_children

    target_com_x = cob_x
    target_com_z = cob_z - 0.035  # 35 mm below COB for passive pitch/roll stability
    mx_ch = sum(m * x for m, x, _, _ in child_mass_moments)
    mz_ch = sum(m * z for m, _, _, z in child_mass_moments)
    base_com_x = (m_total * target_com_x - mx_ch) / m_base
    base_com_z = (m_total * target_com_z - mz_ch) / m_base

    # Scale Fusion CAD inertia tensor of base_link proportionally from 40.72835 kg to m_base
    scale_i = m_base / 40.72835
    base_i = (
        0.668772 * scale_i,
        0.628402 * scale_i,
        0.979687 * scale_i,
        0.0,
        0.0,
        0.005650 * scale_i,
    )
    ET.SubElement(base_inertial_placeholder, "origin", {"xyz": fmt_vec((base_com_x, 0.0, base_com_z)), "rpy": "0 0 0"})
    ET.SubElement(base_inertial_placeholder, "mass", {"value": f"{m_base:.6f}"})
    ET.SubElement(
        base_inertial_placeholder,
        "inertia",
        {
            "ixx": f"{base_i[0]:.8f}",
            "ixy": f"{base_i[3]:.8f}",
            "ixz": f"{base_i[5]:.8f}",
            "iyy": f"{base_i[1]:.8f}",
            "iyz": f"{base_i[4]:.8f}",
            "izz": f"{base_i[2]:.8f}",
        },
    )

    # 6. Hydrodynamics & JointStatePublisher Gazebo Harmonic plugins
    add_gazebo_hydrodynamics(robot)
    add_gazebo_joint_state_publisher(robot)

    # 7. ros2_control hardware block
    r2c = ET.SubElement(robot, "ros2_control", {"name": f"{ROBOT_NAME}_hardware", "type": "system"})
    hw = ET.SubElement(r2c, "hardware")
    ET.SubElement(hw, "plugin").text = "gz_ros2_control/GazeboSimSystem"
    for jname in controllable_vel_joints:
        je = ET.SubElement(r2c, "joint", {"name": jname})
        ET.SubElement(je, "command_interface", {"name": "velocity"})
        ET.SubElement(je, "state_interface", {"name": "position"})
        ET.SubElement(je, "state_interface", {"name": "velocity"})
    for jname in controllable_pos_joints:
        je = ET.SubElement(r2c, "joint", {"name": jname})
        ET.SubElement(je, "command_interface", {"name": "position"})
        ET.SubElement(je, "state_interface", {"name": "position"})
        ET.SubElement(je, "state_interface", {"name": "velocity"})

    tree = ET.ElementTree(robot)
    ET.indent(tree, space="  ")
    tree.write(OUTPUT_URDF, encoding="unicode", xml_declaration=True)
    print(
        f"Wrote {OUTPUT_URDF} | V_col={v_total*1000:.3f}L | M_total={m_total:.4f}kg "
        f"| COB=({cob_x:+.4f},0,{cob_z:+.4f}) | base_com=({base_com_x:+.4f},0,{base_com_z:+.4f})"
    )


if __name__ == "__main__":
    build_urdf()
