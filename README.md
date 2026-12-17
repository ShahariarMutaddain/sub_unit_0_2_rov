# sub_unit_0_2 Underwater ROV

4-thruster vectored underwater ROV with 4 ballast tanks, 8 ballast pumps, syntactic foam buoyancy blocks, and a 2-jaw front gripper claw — packaged with analytic STEP CAD, Gazebo Harmonic URDF/SDF simulation, and a WSL2 teleop controller.

---

## Which File Is For What

| File / Folder | Purpose |
|---|---|
| `sub_unit_0_2.step` | **Analytic B-Rep STEP CAD assembly** (156 solids, zero interferences) for opening in Fusion 360, SolidWorks, FreeCAD, or any mechanical CAD tool. |
| `sub_unit_0_2_cad.py` | **CAD generator script** (`build123d`) that builds `sub_unit_0_2.step` parametrically from exact millimeter dimensions and exports labeled, color-coded solids. |
| `sub_unit_0_2.urdf` | **Robot description (URDF)** for Gazebo Harmonic (`gz sim`) and ROS 2. Defines 19 links, 18 joints, mass/inertia properties, collision volumes (`+0.50 N` submerged buoyancy), hydrodynamic damping, and all Gazebo actuator/sensor plugins. |
| `sub_unit_0_2.py` | **URDF generator script** that programmatically writes `sub_unit_0_2.urdf`, calibrates mass/COB/COM for `+0.50 N` buoyancy and a `35 mm` upright righting arm, and sets joint limits and Gazebo plugins. |
| `robosub_pond.sdf` | **Gazebo Harmonic test pond world** (`40 × 30 × 1.5 m` water volume at `z = 0` surface). Loads `Buoyancy`, `ApplyLinkWrench`, `Physics`, `Sensors`, `UserCommands`, `SceneBroadcaster`, `sub_unit_0_2.urdf` (spawned underwater at `z = -0.45 m`), a `robosub_gate`, and a `grab_target_marker`. |
| `sub_control.py` | **Interactive WSL2 / Linux teleop controller** for driving thrusters (default `30%` PWM), holding dive/rise depth via ballast pumps + vertical wrench, and opening/closing the front claw. |
| `sub_unit_0_2_meshes/` | **Binary STL visual meshes** (units in meters, `scale="1 1 1"`) referenced by `sub_unit_0_2.urdf`. |
| `.gitignore` | Ignores Python cache (`__pycache__/`, `*.pyc`), log files, and zip archives. |

---

## Mesh Directory (`sub_unit_0_2_meshes/`)

| Mesh File | What It Is |
|---|---|
| `frame_2020.stl` | `400 × 400 × 200 mm` octagonal 2020 aluminum extrusion chassis frame. |
| `center_hull.stl` | Main waterproof pressure hull tube, front/rear flanges, transparent domes, mounting cradles, and internal electronics stack. |
| `ballast_system.stl` | 4 cylindrical ballast tanks (2 upper, 2 lower), end caps, top vents, mounting saddles, 8 pump housings/motors, shelves, hangers, and piping. |
| `buoyancy_system.stl` | 4 upper corner syntactic foam buoyancy blocks and their frame mounting brackets/straps. |
| `claw_base.stl` | Front gripper mounting plate, servo housing, and upper/lower clevis bracket. |
| `claw_jaw_left.stl` | Left articulated gripper jaw finger. |
| `claw_jaw_right.stl` | Right articulated gripper jaw finger. |
| `thruster_fl_body.stl` | Front-left vectored thruster shroud, motor can, stators, and frame mount arm (`+168°` yaw). |
| `thruster_fr_body.stl` | Front-right vectored thruster shroud, motor can, stators, and frame mount arm (`-168°` yaw). |
| `thruster_rl_body.stl` | Rear-left vectored thruster shroud, motor can, stators, and frame mount arm (`-135°` yaw). |
| `thruster_rr_body.stl` | Rear-right vectored thruster shroud, motor can, stators, and frame mount arm (`+135°` yaw). |
| `thruster_prop.stl` | 4-blade thruster propeller + spinner cone (shared by all 4 thrusters). |
| `pump_impeller.stl` | Centrifugal pump impeller disc (shared by all 8 ballast pumps). |

---

## ROV Subsystems & How They Work

1. **Structural Frame (`Frame_2020`)**
   - Octagonal `20 × 20 mm` aluminum extrusion cage (`400 × 400 × 200 mm`) carrying all mounts and protecting the hull and thrusters.
2. **Center Pressure Hull & Avionics (`Center_Hull`)**
   - Sealed cylindrical main tube (`Ø114 mm OD`) with front camera dome, rear dome, battery pack, Raspberry Pi 5, Pixhawk 6 flight controller, and forward camera.
3. **Ballast & Pumping System (`Ballast_System`)**
   - **2 Upper Tanks** (`y = ±87 mm, z = +36 mm`) paired with **4 upper side-bay pumps** (`2` intake, `2` drain).
   - **2 Lower Tanks** (`y = ±91 mm, z = -36 mm`) paired with **4 lower rear-mounted pumps** (`2` intake, `2` drain).
   - **Buoyancy Calibration:** Total robot mass is `9.7921 kg` vs `9.8431 L` collision volume, giving **`+0.50 N` constant submerged buoyancy** with `COM` aligned horizontally to `COB` and `35 mm` below `COB` for passive upright pitch/roll stability.
4. **Buoyancy Foam (`Buoyancy_System`)**
   - 4 syntactic foam blocks at the upper corners (`(±73.5, ±145, +49) mm`) providing high `COB` for self-righting stability.
5. **Vectored Thrusters (`Thruster_FL/FR/RL/RR`)**
   - 4 shrouded thrusters in an X-vectored horizontal layout (`±168°` front, `±135°` rear) for forward/reverse surge and differential yaw.
   - `sub_control.py` scales thruster output to **`30%` PWM** by default (`1.35 N` per thruster at full stick) for smooth indoor/pond handling.
6. **Front Gripper Claw (`Claw_Assembly`)**
   - 2 opposing revolute jaws (`claw_jaw_left_joint`, `claw_jaw_right_joint`) driven by Gazebo `JointPositionController` in velocity-command mode (`±2.5 rad/s`) with non-overlapping clevis and finger collision boxes.

---

## Gazebo Harmonic Plugins & Topics

| Plugin | Target | Topic / Role |
|---|---|---|
| `gz::sim::systems::Buoyancy` | World (`robosub_pond`) | Computes Archimedes buoyancy per submerged collision shape (`ρ = 1000 kg/m³` below `z = 0`). |
| `gz::sim::systems::Hydrodynamics` | `base_link` | Linear & quadratic hydrodynamic drag + added mass damping. |
| `gz::sim::systems::Thruster` | `thruster_{fl,fr,rl,rr}_prop_joint` | `/model/sub_unit_0_2/joint/thruster_<id>_prop_joint/cmd_thrust` (`gz.msgs.Double`, Newtons). |
| `gz::sim::systems::JointController` | `pump_*_impeller_joint` (×8) | `/model/sub_unit_0_2/joint/<pump_joint>/cmd_vel` (`gz.msgs.Double`, `rad/s`). |
| `gz::sim::systems::JointPositionController` | `claw_jaw_{left,right}_joint` | `/model/sub_unit_0_2/joint/claw_jaw_{left,right}_joint/cmd_pos` (`gz.msgs.Double`, `rad`). |
| `gz::sim::systems::ApplyLinkWrench` | World (`robosub_pond`) | `/world/robosub_pond/wrench/persistent` & `/wrench/clear` — applies net vertical ballast trim (`-0.50 N` hover, `-4.50 N` dive, `+3.50 N` rise). |
| `gz::sim::systems::JointStatePublisher` | Model (`sub_unit_0_2`) | Publishes live joint states for all 14 moving joints. |

---

## How to Run (WSL2 / Ubuntu 24.04 + Gazebo Harmonic)

### 1. Launch Gazebo

```bash
rm -rf sub_unit_0_2_rov && git clone https://github.com/ShahariarMutaddain/sub_unit_0_2_rov.git<img width="900" height="675" alt="top" src="https://github.com/user-attachments/assets/3b114df1-35e4-460c-a4f7-4216617eca5f" />
<img width="900" height="675" alt="front" src="https://github.com/user-attachments/assets/063a08bd-b102-4b01-bcde-73368ba2ea6e" />
<img width="900" height="675" alt="right" src="https://github.com/user-attachments/assets/9cf50a95-fe3f-47e6-a8dc-f3b3f14a8a85" />
<img width="900" height="675" alt="iso" src="https://github.com/user-attachments/assets/58fda146-2d4f-4752-b1f7-1a013ae06ef0" />
<img width="900" height="675" alt="section_y" src="https://github.com/user-attachments/assets/1d5913d8-1d8d-43c4-a764-856f83112428" />
<img width="900" height="675" alt="back" src="https://github.com/user-attachments/assets/4212dccc-5629-4525-9271-1760e26fb45f" />


https://github.com/user-attachments/assets/9de5b07b-dd25-485c-8d1f-c8d4efe784f5


cd sub_unit_0_2_rov
export GZ_SIM_RESOURCE_PATH="$PWD:${GZ_SIM_RESOURCE_PATH}"
gz sim -r robosub_pond.sdf
```

### 2. Start the Controller (Second Terminal)

```bash
cd sub_unit_0_2_rov
python3 sub_control.py
```

### Keyboard Controls

| Key | Action |
|---|---|
| `W` / `S` | Forward / Reverse (all 4 thrusters at `30%` PWM = `1.35 N` each) |
| `A` / `D` | Yaw Left / Yaw Right (differential vectored thrusters) |
| `1` - `4` | Test individual thruster `FL` / `FR` / `RL` / `RR` |
| `Q` (Hold) | **Dive while held:** spins all 4 intake pumps (`45 rad/s`) and applies `-4.50 N` downward wrench; releasing stops pumps and holds current depth (`-0.50 N` trim) |
| `E` (Hold) | **Rise while held:** spins all 4 drain pumps (`45 rad/s`) and applies `+3.50 N` upward wrench; releasing stops pumps and holds current depth (`-0.50 N` trim) |
| `R` | Reset / Hold neutral hover (`-0.50 N` trim, pumps OFF) |
| `O` / `C` | Open (`±0.65 rad`) / Close (`∓0.10 rad`) claw jaws |
| `Space` / `X` | Stop thrusters & pumps and hold current depth |
| `Ctrl+C` / `Esc` | Stop and quit |

### One-Shot CLI Examples

```bash
python3 sub_control.py --cmd dive --duration 1.5
python3 sub_control.py --cmd rise --duration 1.0
python3 sub_control.py --cmd open
python3 sub_control.py --cmd close
python3 sub_control.py --pwm 0.50 --cmd forward
python3 sub_control.py --thrusters -4.5 -4.5 -4.5 -4.5
```
