

https://github.com/user-attachments/assets/a7504863-0f69-49fa-b737-e6dae739a19b

# sub_unit_0_2 Underwater ROV (CAD + URDF + Gazebo Harmonic)

4-thruster vectored underwater ROV with 4 ballast tanks (2 upper, 2 lower), 8 ballast pumps (4 upper side-bay, 4 lower rear-mounted), and a 2-jaw front gripper claw.

## Repository Contents

- `sub_unit_0_2.step` - Analytic B-Rep STEP CAD assembly (`build123d` source in `sub_unit_0_2_cad.py`), verified with zero interferences and zero floating parts.
- `sub_unit_0_2.urdf` - Gazebo Harmonic & ROS 2 URDF (generated from `sub_unit_0_2.py`) with 19 links, 18 joints, calibrated `+0.50 N` constant submerged buoyancy (`9.792 kg` mass vs `9.843 L` displacement), hydrodynamic damping, `Thruster`, `JointController`, `JointPositionController`, and `JointStatePublisher` plugins.
- `sub_unit_0_2_meshes/` - Binary STL visual meshes in meters (`scale="1 1 1"`).
- `robosub_pond.sdf` - Gazebo Harmonic (`gz sim`) test pond world with `Buoyancy`, `ApplyLinkWrench`, `robosub_gate`, and `grab_target_marker`.
- `sub_control.py` - WSL2 / Linux teleop controller (`30%` PWM thruster scaling, hold-to-dive `Q` / hold-to-rise `E` depth control, claw `O`/`C`, individual thruster tests `1`-`4`).

## Running in Gazebo Harmonic (WSL2 / Ubuntu 24.04)

### 1. Launch Gazebo (Terminal-1)

```bash
rm -rf sub_unit_0_2_rov && git clone https://github.com/ShahariarMutaddain/sub_unit_0_2_rov.git
cd sub_unit_0_2_rov
export GZ_SIM_RESOURCE_PATH="$PWD:${GZ_SIM_RESOURCE_PATH}"
gz sim -r robosub_pond.sdf
```

### 2. Run the Teleop Controller (Terminal-2)

```bash
cd sub_unit_0_2_rov
python3 sub_control.py
```

### Controls

- `W` / `S`: Forward / Reverse (all 4 thrusters at 30% PWM = `1.35 N` each)
- `A` / `D`: Yaw Left / Yaw Right (all 4 vectored thrusters differential)
- `1` - `4`: Test individual thrusters `FL` / `FR` / `RL` / `RR`
- `Q` (Hold): Dive while held (4 intake pumps ON, `-4.50 N` wrench; releasing stops pumps and holds current depth at `-0.50 N` trim)
- `E` (Hold): Rise while held (4 drain pumps ON, `+3.50 N` wrench; releasing stops pumps and holds current depth at `-0.50 N` trim)
- `R`: Reset to neutral hover (`-0.50 N` trim, pumps OFF)
- `O` / `C`: Open / Close claw jaws
- `Space` / `X`: Stop thrusters and pumps (hold depth)
- `Ctrl+C` / `Esc`: Quit

One-shot CLI examples:

```bash
python3 sub_control.py --cmd dive --duration 1.5
python3 sub_control.py --cmd rise --duration 1.0
python3 sub_control.py --cmd open
python3 sub_control.py --pwm 0.50 --cmd forward
```
