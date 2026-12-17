#!/usr/bin/env python3
"""
Interactive WSL2 Gazebo Harmonic Teleop Controller for sub_unit_0_2 in robosub_pond.sdf.

Controls all 4 thrusters (at 30% PWM by default), all 8 ballast water pumps
(4 upper + 4 lower rear), hold-to-dive / hold-to-rise depth control via ApplyLinkWrench,
and both claw jaws.

Dive (Q) and Rise (E) behavior:
  - Pumps spin and vertical dive/rise force is active ONLY while Q or E is held down.
  - Releasing Q or E immediately stops the pumps and holds neutral buoyancy (-0.50 N trim)
    at the current depth without sinking to the bottom or rising to the surface.
  - Uses gz-transport Python bindings when available for <1 ms persistent publishing,
    falling back to a non-blocking coalescing background worker for `gz topic`.

Usage in WSL2 Linux terminal (while `gz sim -r robosub_pond.sdf` is running):
  python3 sub_control.py
  python3 sub_control.py --cmd dive --duration 1.5
  python3 sub_control.py --cmd rise --duration 1.0
"""

import argparse
import os
import select
import subprocess
import sys
import termios
import threading
import time
import tty

from sub_autonomy import AutonomousMission

MODEL = "sub_unit_0_2"
WORLD = "robosub_pond"
THRUSTER_PWM_SCALE = 0.30  # 30% thruster output scaling

# Buoyancy calibration for sub_unit_0_2 (submerged net buoyancy = +0.50 N):
#   -0.50 N wrench ->  0.00 N net (neutral hover)
#   -4.50 N wrench -> -4.00 N net (smooth dive while Q held)
#   +3.50 N wrench -> +4.00 N net (smooth rise while E held)
HOVER_TRIM_N = -0.50
DIVE_WRENCH_N = -4.50
RISE_WRENCH_N = 3.50

# Two-stage hold watchdog for terminal stdin (evaluated in non-blocking loop):
# Bridges Windows/WSL2 initial key-repeat delay (~350-500 ms), stops in 160 ms on release.
INITIAL_HOLD_TIMEOUT_S = 0.65
REPEAT_HOLD_TIMEOUT_S = 0.16

THRUSTER_TOPICS = {
    "fl": f"/model/{MODEL}/joint/thruster_fl_prop_joint/cmd_thrust",
    "fr": f"/model/{MODEL}/joint/thruster_fr_prop_joint/cmd_thrust",
    "rl": f"/model/{MODEL}/joint/thruster_rl_prop_joint/cmd_thrust",
    "rr": f"/model/{MODEL}/joint/thruster_rr_prop_joint/cmd_thrust",
}

PUMP_IN_TOPICS = [
    f"/model/{MODEL}/joint/pump_left_in_impeller_joint/cmd_vel",
    f"/model/{MODEL}/joint/pump_right_in_impeller_joint/cmd_vel",
    f"/model/{MODEL}/joint/pump_back_left_in_impeller_joint/cmd_vel",
    f"/model/{MODEL}/joint/pump_back_right_in_impeller_joint/cmd_vel",
]

PUMP_OUT_TOPICS = [
    f"/model/{MODEL}/joint/pump_left_out_impeller_joint/cmd_vel",
    f"/model/{MODEL}/joint/pump_right_out_impeller_joint/cmd_vel",
    f"/model/{MODEL}/joint/pump_back_left_out_impeller_joint/cmd_vel",
    f"/model/{MODEL}/joint/pump_back_right_out_impeller_joint/cmd_vel",
]

CLAW_LEFT_TOPIC = f"/model/{MODEL}/joint/claw_jaw_left_joint/cmd_pos"
CLAW_RIGHT_TOPIC = f"/model/{MODEL}/joint/claw_jaw_right_joint/cmd_pos"

WRENCH_PERSISTENT_TOPIC = f"/world/{WORLD}/wrench/persistent"
WRENCH_CLEAR_TOPIC = f"/world/{WORLD}/wrench/clear"


class GzTransportBackend:
    """Fast persistent publisher using gz.transport if installed, else async subprocess fallback."""

    def __init__(self):
        self._native = False
        self._pubs = {}
        self._wrench_lock = threading.Lock()
        self._wrench_event = threading.Event()
        self._pending_fz = None
        self._stop_worker = False

        try:
            import gz.transport13 as gz_t
            import gz.msgs10.double_pb2 as double_pb2
            import gz.msgs10.entity_pb2 as entity_pb2
            import gz.msgs10.entity_wrench_pb2 as entity_wrench_pb2

            self._gz_t = gz_t
            self._double_pb2 = double_pb2
            self._entity_pb2 = entity_pb2
            self._entity_wrench_pb2 = entity_wrench_pb2
            self._node = gz_t.Node()
            for t in (
                list(THRUSTER_TOPICS.values())
                + PUMP_IN_TOPICS
                + PUMP_OUT_TOPICS
                + [CLAW_LEFT_TOPIC, CLAW_RIGHT_TOPIC]
            ):
                self._pubs[t] = self._node.advertise(t, double_pb2.Double)
            self._pub_clear = self._node.advertise(WRENCH_CLEAR_TOPIC, entity_pb2.Entity)
            self._pub_wrench = self._node.advertise(WRENCH_PERSISTENT_TOPIC, entity_wrench_pb2.EntityWrench)
            time.sleep(0.15)  # brief discovery settle once at startup
            self._native = True
        except Exception:
            self._native = False

        if not self._native:
            self._worker = threading.Thread(target=self._wrench_worker, daemon=True)
            self._worker.start()

    def pub_double(self, topic: str, value: float):
        if self._native:
            msg = self._double_pb2.Double()
            msg.data = float(value)
            self._pubs[topic].publish(msg)
        else:
            subprocess.Popen(
                ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {value:.4f}"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )

    def _apply_wrench_subprocess(self, fz_newtons: float):
        clear_payload = f'name: "{MODEL}", type: MODEL'
        subprocess.run(
            ["gz", "topic", "-t", WRENCH_CLEAR_TOPIC, "-m", "gz.msgs.Entity", "-p", clear_payload],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0,
            check=False,
        )
        if abs(fz_newtons) > 1e-4:
            time.sleep(0.03)
            wrench_payload = (
                f'entity: {{name: "{MODEL}", type: MODEL}}, '
                f'wrench: {{force: {{x: 0.0, y: 0.0, z: {fz_newtons:.4f}}}}}'
            )
            subprocess.run(
                ["gz", "topic", "-t", WRENCH_PERSISTENT_TOPIC, "-m", "gz.msgs.EntityWrench", "-p", wrench_payload],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=2.0,
                check=False,
            )

    def _wrench_worker(self):
        while not self._stop_worker:
            self._wrench_event.wait(timeout=0.2)
            with self._wrench_lock:
                fz = self._pending_fz
                self._pending_fz = None
                self._wrench_event.clear()
            if fz is not None:
                self._apply_wrench_subprocess(fz)

    def set_ballast_force(self, fz_newtons: float, sync: bool = False):
        if self._native:
            clr = self._entity_pb2.Entity()
            clr.name = MODEL
            clr.type = self._entity_pb2.Entity.MODEL
            self._pub_clear.publish(clr)
            if abs(fz_newtons) > 1e-4:
                time.sleep(0.01)
                ew = self._entity_wrench_pb2.EntityWrench()
                ew.entity.name = MODEL
                ew.entity.type = self._entity_pb2.Entity.MODEL
                ew.wrench.force.x = 0.0
                ew.wrench.force.y = 0.0
                ew.wrench.force.z = float(fz_newtons)
                self._pub_wrench.publish(ew)
        elif sync:
            self._apply_wrench_subprocess(fz_newtons)
        else:
            with self._wrench_lock:
                self._pending_fz = float(fz_newtons)
                self._wrench_event.set()

    def close(self):
        self._stop_worker = True
        self._wrench_event.set()


GZ = GzTransportBackend()


def set_thrusters(fl: float, fr: float, rl: float, rr: float, pwm_scale: float = THRUSTER_PWM_SCALE):
    GZ.pub_double(THRUSTER_TOPICS["fl"], fl * pwm_scale)
    GZ.pub_double(THRUSTER_TOPICS["fr"], fr * pwm_scale)
    GZ.pub_double(THRUSTER_TOPICS["rl"], rl * pwm_scale)
    GZ.pub_double(THRUSTER_TOPICS["rr"], rr * pwm_scale)


def set_pumps(in_vel: float, out_vel: float):
    for t in PUMP_IN_TOPICS:
        GZ.pub_double(t, in_vel)
    for t in PUMP_OUT_TOPICS:
        GZ.pub_double(t, out_vel)


def set_ballast_force(fz_newtons: float, sync: bool = False):
    GZ.set_ballast_force(fz_newtons, sync=sync)


def set_claw(open_rad: float):
    GZ.pub_double(CLAW_LEFT_TOPIC, open_rad)
    GZ.pub_double(CLAW_RIGHT_TOPIC, -open_rad)


def print_help(pwm_scale: float):
    pct = int(round(pwm_scale * 100))
    mode = "native gz.transport13" if GZ._native else "async gz topic worker"
    print(
        f"\n=== {MODEL} Gazebo Controller (Thruster PWM: {pct}% | {mode}) ===\n"
        f"  W : Forward (4 thrusters @ {pct}% PWM = {-4.5 * pwm_scale:.2f} N each)\n"
        f"  S : Reverse (4 thrusters @ {pct}% PWM = {4.5 * pwm_scale:+.2f} N each)\n"
        f"  A : Yaw Left (4 vectored thrusters @ {pct}% PWM)\n"
        f"  D : Yaw Right (4 vectored thrusters @ {pct}% PWM)\n"
        "  Q (Hold) : Dive while held (intake pumps ON; release to stop & hold depth)\n"
        "  E (Hold) : Rise while held (drain pumps ON; release to stop & hold depth)\n"
        "  R : Neutral Hover (-0.50 N trim, pumps OFF)\n"
        "  O : Open Claw Jaws\n"
        "  C : Close Claw Jaws\n"
        "  P : Toggle Manual <-> Autonomous Mode (scout -> ask target -> pick & surface)\n"
        f"  1-4 : Test individual thrusters FL / FR / RL / RR (@ {pct}% PWM)\n"
        "  Space / X : Stop Thrusters & Pumps (hold depth)\n"
        "  Ctrl+C / Esc : Quit\n"
    )


def interactive_loop(pwm_scale: float = THRUSTER_PWM_SCALE):
    print_help(pwm_scale)
    pct = int(round(pwm_scale * 100))
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    depth_state = "hover"  # "hover" | "diving" | "rising"
    hold_deadline = 0.0
    hold_start = 0.0
    mode_lock = threading.Lock()
    print_lock = threading.Lock()
    auto_mode = False

    def tprint(msg: str):
        with print_lock:
            sys.stdout.write("\r" + msg.replace("\n", "\r\n") + "\r\n")
            sys.stdout.flush()

    def on_auto_finished(msg: str):
        nonlocal auto_mode, depth_state
        with mode_lock:
            auto_mode = False
            depth_state = "hover"
        tprint(msg)

    auto = AutonomousMission(
        set_thrusters=lambda fl, fr, rl, rr: set_thrusters(fl, fr, rl, rr, pwm_scale),
        set_pumps=set_pumps,
        set_ballast_force=lambda fz: set_ballast_force(fz, sync=False),
        set_claw=set_claw,
        tprint=tprint,
        on_exit_to_manual=on_auto_finished,
        hover_trim_n=HOVER_TRIM_N,
        dive_wrench_n=DIVE_WRENCH_N,
        rise_wrench_n=RISE_WRENCH_N,
    )

    # Initialize neutral hover so sub holds depth immediately on start
    set_pumps(0.0, 0.0)
    set_ballast_force(HOVER_TRIM_N, sync=False)

    try:
        tty.setraw(fd)
        while True:
            now = time.monotonic()

            with mode_lock:
                in_auto = auto_mode

            # Check if Q or E was released (manual mode only)
            if not in_auto and depth_state in ("diving", "rising") and now >= hold_deadline:
                elapsed = now - hold_start
                set_pumps(0.0, 0.0)
                set_ballast_force(HOVER_TRIM_N, sync=False)
                depth_state = "hover"
                with print_lock:
                    sys.stdout.write(
                        f"\r[CMD] Depth Held (pumps OFF after {elapsed:.2f}s, -0.50 N hover)   "
                    )
                    sys.stdout.flush()

            r, _, _ = select.select([fd], [], [], 0.02)
            if not r:
                continue

            raw_bytes = os.read(fd, 1024)
            if not raw_bytes:
                continue
            chars = raw_bytes.decode("utf-8", errors="ignore").lower()
            now = time.monotonic()

            quit_requested = False
            for ch in chars:
                if ch in ("\x03", "\x1b"):  # Ctrl+C or Esc
                    quit_requested = True
                    break

                if ch == "p":
                    with mode_lock:
                        auto_mode = not auto_mode
                        new_auto = auto_mode
                        depth_state = "hover"
                    if new_auto:
                        set_thrusters(0.0, 0.0, 0.0, 0.0, pwm_scale)
                        set_pumps(0.0, 0.0)
                        set_ballast_force(HOVER_TRIM_N, sync=False)
                        tprint("\n[MODE] AUTONOMOUS CONTROL ON (press P anytime to return to Manual)")
                        auto.start()
                    else:
                        auto.stop()
                        tprint("\n[MODE] MANUAL CONTROL ON (autonomous stopped)")
                    continue

                with mode_lock:
                    in_auto = auto_mode

                if in_auto:
                    if ch in (" ", "x"):
                        with mode_lock:
                            auto_mode = False
                            depth_state = "hover"
                        auto.stop()
                        tprint("\n[MODE] Emergency Stop -> MANUAL CONTROL ON")
                    elif auto.awaiting_choice and (ch.isdigit() or ch == "s"):
                        auto.submit_choice(ch)
                    continue

                if ch == "q":
                    if depth_state != "diving":
                        depth_state = "diving"
                        hold_start = now
                        set_pumps(45.0, 0.0)
                        set_ballast_force(DIVE_WRENCH_N, sync=False)
                        hold_deadline = time.monotonic() + INITIAL_HOLD_TIMEOUT_S
                        with print_lock:
                            sys.stdout.write("\r[CMD] Diving (intake pumps ON while Q held)...        ")
                            sys.stdout.flush()
                    else:
                        hold_deadline = now + REPEAT_HOLD_TIMEOUT_S
                elif ch == "e":
                    if depth_state != "rising":
                        depth_state = "rising"
                        hold_start = now
                        set_pumps(0.0, 45.0)
                        set_ballast_force(RISE_WRENCH_N, sync=False)
                        hold_deadline = time.monotonic() + INITIAL_HOLD_TIMEOUT_S
                        with print_lock:
                            sys.stdout.write("\r[CMD] Rising (drain pumps ON while E held)...         ")
                            sys.stdout.flush()
                    else:
                        hold_deadline = now + REPEAT_HOLD_TIMEOUT_S
                elif ch == "r":
                    depth_state = "hover"
                    set_pumps(0.0, 0.0)
                    set_ballast_force(HOVER_TRIM_N, sync=False)
                    with print_lock:
                        sys.stdout.write("\r[CMD] Neutral Hover (-0.50 N trim, pumps OFF)         ")
                        sys.stdout.flush()
                elif ch == "w":
                    set_thrusters(-4.5, -4.5, -4.5, -4.5, pwm_scale)
                    with print_lock:
                        sys.stdout.write(f"\r[CMD] Forward ({pct}% PWM = {-4.5*pwm_scale:.2f} N)               ")
                        sys.stdout.flush()
                elif ch == "s":
                    set_thrusters(4.5, 4.5, 4.5, 4.5, pwm_scale)
                    with print_lock:
                        sys.stdout.write(f"\r[CMD] Reverse ({pct}% PWM = {4.5*pwm_scale:+.2f} N)               ")
                        sys.stdout.flush()
                elif ch == "a":
                    set_thrusters(3.5, -5.0, 3.5, -5.0, pwm_scale)
                    with print_lock:
                        sys.stdout.write(f"\r[CMD] Yaw Left ({pct}% PWM)                             ")
                        sys.stdout.flush()
                elif ch == "d":
                    set_thrusters(-5.0, 3.5, -5.0, 3.5, pwm_scale)
                    with print_lock:
                        sys.stdout.write(f"\r[CMD] Yaw Right ({pct}% PWM)                            ")
                        sys.stdout.flush()
                elif ch == "1":
                    set_thrusters(-4.5, 0.0, 0.0, 0.0, pwm_scale)
                    with print_lock:
                        sys.stdout.write(f"\r[CMD] Thruster FL only ({pct}% PWM = {-4.5*pwm_scale:.2f} N)        ")
                        sys.stdout.flush()
                elif ch == "2":
                    set_thrusters(0.0, -4.5, 0.0, 0.0, pwm_scale)
                    with print_lock:
                        sys.stdout.write(f"\r[CMD] Thruster FR only ({pct}% PWM = {-4.5*pwm_scale:.2f} N)        ")
                        sys.stdout.flush()
                elif ch == "3":
                    set_thrusters(0.0, 0.0, -4.5, 0.0, pwm_scale)
                    with print_lock:
                        sys.stdout.write(f"\r[CMD] Thruster RL only ({pct}% PWM = {-4.5*pwm_scale:.2f} N)        ")
                        sys.stdout.flush()
                elif ch == "4":
                    set_thrusters(0.0, 0.0, 0.0, -4.5, pwm_scale)
                    with print_lock:
                        sys.stdout.write(f"\r[CMD] Thruster RR only ({pct}% PWM = {-4.5*pwm_scale:.2f} N)        ")
                        sys.stdout.flush()
                elif ch == "o":
                    set_claw(0.65)
                    with print_lock:
                        sys.stdout.write("\r[CMD] Claw Open                                        ")
                        sys.stdout.flush()
                elif ch == "c":
                    set_claw(-0.10)
                    with print_lock:
                        sys.stdout.write("\r[CMD] Claw Closed                                      ")
                        sys.stdout.flush()
                elif ch in (" ", "x"):
                    depth_state = "hover"
                    set_thrusters(0.0, 0.0, 0.0, 0.0, pwm_scale)
                    set_pumps(0.0, 0.0)
                    set_ballast_force(HOVER_TRIM_N, sync=False)
                    with print_lock:
                        sys.stdout.write("\r[CMD] Stopped & Holding Depth (-0.50 N trim)           ")
                        sys.stdout.flush()

            if quit_requested:
                auto.stop()
                set_thrusters(0.0, 0.0, 0.0, 0.0, pwm_scale)
                set_pumps(0.0, 0.0)
                set_ballast_force(HOVER_TRIM_N, sync=True)
                break
    finally:
        auto.stop(quiet=True)
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        GZ.close()
        print()


def main():
    parser = argparse.ArgumentParser(description=f"WSL2 Gazebo teleop for {MODEL}")
    parser.add_argument(
        "--cmd",
        choices=["forward", "reverse", "left", "right", "dive", "rise", "surface", "hover", "open", "close", "stop"],
    )
    parser.add_argument("--duration", type=float, default=1.0, help="Hold duration in seconds for --cmd dive/rise (default: 1.0)")
    parser.add_argument("--pwm", type=float, default=THRUSTER_PWM_SCALE, help="Thruster PWM scale 0.0..1.0 (default: 0.30)")
    parser.add_argument("--thrusters", nargs=4, type=float, metavar=("FL", "FR", "RL", "RR"), help="Set 4 thruster thrusts (N, scaled by --pwm)")
    parser.add_argument("--pumps", nargs=2, type=float, metavar=("IN_VEL", "OUT_VEL"), help="Set intake and drain pump velocities (rad/s)")
    args = parser.parse_args()
    pwm = max(0.0, min(1.0, args.pwm))

    if args.thrusters is not None:
        set_thrusters(*args.thrusters, pwm_scale=pwm)
    elif args.pumps is not None:
        set_pumps(*args.pumps)
    elif args.cmd == "forward":
        set_thrusters(-4.5, -4.5, -4.5, -4.5, pwm)
    elif args.cmd == "reverse":
        set_thrusters(4.5, 4.5, 4.5, 4.5, pwm)
    elif args.cmd == "left":
        set_thrusters(3.5, -5.0, 3.5, -5.0, pwm)
    elif args.cmd == "right":
        set_thrusters(-5.0, 3.5, -5.0, 3.5, pwm)
    elif args.cmd == "dive":
        set_pumps(45.0, 0.0)
        set_ballast_force(DIVE_WRENCH_N, sync=True)
        time.sleep(max(0.05, args.duration))
        set_pumps(0.0, 0.0)
        set_ballast_force(HOVER_TRIM_N, sync=True)
    elif args.cmd in ("rise", "surface"):
        set_pumps(0.0, 45.0)
        set_ballast_force(RISE_WRENCH_N, sync=True)
        time.sleep(max(0.05, args.duration))
        set_pumps(0.0, 0.0)
        set_ballast_force(HOVER_TRIM_N, sync=True)
    elif args.cmd == "hover":
        set_pumps(0.0, 0.0)
        set_ballast_force(HOVER_TRIM_N, sync=True)
    elif args.cmd == "open":
        set_claw(0.65)
    elif args.cmd == "close":
        set_claw(-0.10)
    elif args.cmd == "stop":
        set_thrusters(0.0, 0.0, 0.0, 0.0, pwm)
        set_pumps(0.0, 0.0)
        set_ballast_force(HOVER_TRIM_N, sync=True)
    else:
        interactive_loop(pwm)
    GZ.close()


if __name__ == "__main__":
    main()
