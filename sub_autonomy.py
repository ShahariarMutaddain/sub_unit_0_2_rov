#!/usr/bin/env python3
"""
Autonomous Scout, Target-Selection, Visual-Servo Pick & Surface State Machine for sub_unit_0_2.

Runs inside sub_control.py when the user toggles Autonomous Mode with `P`:
  1. SCOUTING       : Rotates 360 deg in clean camera-settle steps and catalogs all visible objects.
  2. ASK_TARGET     : Reports everything seen with distances and asks which target to pick & surface.
  3. REACQUIRE      : Yaws back to the chosen target's sector until locked in camera view.
  4. APPROACH       : Visual-servo yaw, depth (ballast pumps), and forward surge to target.
  5. PICK & SURFACE : Closes claw jaws on target, activates drain pumps, and surfaces.

Pressing `P` at ANY point immediately cancels autonomy, stops thrusters/pumps, and returns to Manual.
"""

import json
import os
import threading
import time
from typing import Callable, Dict, List, Optional


class VisionStateReader:
    """Reads latest object detections written by sub_vision.py (or gz topic if present)."""

    def __init__(self, vision_file: str = "/tmp/sub_unit_0_2_vision.json", max_age_s: float = 1.5):
        self.vision_file = vision_file
        self.max_age_s = max_age_s

    def read(self) -> Optional[dict]:
        if not os.path.exists(self.vision_file):
            return None
        try:
            with open(self.vision_file, "r", encoding="utf-8") as f:
                data = json.load(f)
            age = time.time() - float(data.get("timestamp", 0.0))
            if age > self.max_age_s:
                return None
            return data
        except Exception:
            return None


class AutonomousMission:
    """Background autonomous state machine with instant cancellation via `P`."""

    def __init__(
        self,
        set_thrusters: Callable[[float, float, float, float], None],
        set_pumps: Callable[[float, float], None],
        set_ballast_force: Callable[[float], None],
        set_claw: Callable[[float], None],
        tprint: Callable[[str], None],
        on_exit_to_manual: Callable[[str], None],
        hover_trim_n: float = -0.50,
        dive_wrench_n: float = -4.50,
        rise_wrench_n: float = 3.50,
        vision_file: str = "/tmp/sub_unit_0_2_vision.json",
    ):
        self.set_thrusters = set_thrusters
        self.set_pumps = set_pumps
        self.set_ballast_force = set_ballast_force
        self.set_claw = set_claw
        self.tprint = tprint
        self.on_exit_to_manual = on_exit_to_manual
        self.hover_trim_n = hover_trim_n
        self.dive_wrench_n = dive_wrench_n
        self.rise_wrench_n = rise_wrench_n

        self.vision = VisionStateReader(vision_file=vision_file)
        self._cancel = threading.Event()
        self._choice_lock = threading.Lock()
        self._choice_event = threading.Event()
        self._user_choice: Optional[str] = None
        self._thread: Optional[threading.Thread] = None

        self.phase = "IDLE"  # IDLE | SCOUTING | ASK_TARGET | REACQUIRE | APPROACH | PICK | SURFACE
        self.catalog: List[dict] = []

    @property
    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def awaiting_choice(self) -> bool:
        return self.is_running and self.phase == "ASK_TARGET"

    def start(self):
        self.stop(quiet=True)
        self._cancel.clear()
        self._choice_event.clear()
        with self._choice_lock:
            self._user_choice = None
        self.phase = "SCOUTING"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self, quiet: bool = False):
        self._cancel.set()
        self._choice_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        self.phase = "IDLE"
        if not quiet:
            self.set_thrusters(0.0, 0.0, 0.0, 0.0)
            self.set_pumps(0.0, 0.0)
            self.set_ballast_force(self.hover_trim_n)

    def submit_choice(self, ch: str):
        with self._choice_lock:
            self._user_choice = ch
            self._choice_event.set()

    def _sleep_cancelable(self, seconds: float, step: float = 0.05) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self._cancel.is_set():
                return False
            time.sleep(min(step, max(0.0, end - time.monotonic())))
        return not self._cancel.is_set()

    def _stop_motion(self):
        self.set_thrusters(0.0, 0.0, 0.0, 0.0)
        self.set_pumps(0.0, 0.0)
        self.set_ballast_force(self.hover_trim_n)

    def _scout_360(self) -> List[dict]:
        """Rotate in 8 steps, recording every distinct object class and closest range."""
        self.phase = "SCOUTING"
        self.set_claw(0.65)
        self._stop_motion()

        # Confirm vision stream is live
        warned = False
        for _ in range(25):
            if self._cancel.is_set():
                return []
            if self.vision.read() is not None:
                break
            if not warned:
                self.tprint("[AUTO] Waiting for camera feed from `python3 sub_vision.py`...")
                warned = True
            if not self._sleep_cancelable(0.1):
                return []

        if self.vision.read() is None:
            self.tprint("[AUTO] No live vision feed detected in /tmp/sub_unit_0_2_vision.json.")
            self.tprint("       Start `python3 sub_vision.py --source gazebo` in another terminal, then press S to scout.")
            return []

        self.tprint("[AUTO] Scouting 360 deg around the submarine (press P anytime to take manual control)...")
        seen: Dict[str, dict] = {}
        num_sectors = 8

        for sector in range(num_sectors):
            if self._cancel.is_set():
                return []

            # Hold briefly at each sector so camera frames are sharp
            sample_end = time.monotonic() + 0.65
            while time.monotonic() < sample_end:
                if self._cancel.is_set():
                    return []
                state = self.vision.read()
                if state:
                    for det in state.get("detections", []):
                        lbl = det.get("label", "unknown")
                        dist = det.get("distance_m")
                        brg = float(det.get("bearing_deg", 0.0))
                        est_yaw = sector * (360.0 / num_sectors) + brg
                        entry = seen.get(lbl)
                        if entry is None:
                            seen[lbl] = {
                                "label": lbl,
                                "closest_m": dist,
                                "last_bearing_deg": brg,
                                "sector": sector,
                                "est_yaw_deg": est_yaw,
                                "hits": 1,
                            }
                        else:
                            entry["hits"] += 1
                            entry["last_bearing_deg"] = brg
                            if dist is not None and (entry["closest_m"] is None or dist < entry["closest_m"]):
                                entry["closest_m"] = dist
                                entry["sector"] = sector
                                entry["est_yaw_deg"] = est_yaw
                time.sleep(0.06)

            if sector < num_sectors - 1:
                # Yaw right pulse (~45 deg per sector at 30% PWM scale)
                self.set_thrusters(-4.2, 3.0, -4.2, 3.0)
                if not self._sleep_cancelable(0.75):
                    return []
                self.set_thrusters(0.0, 0.0, 0.0, 0.0)
                if not self._sleep_cancelable(0.25):
                    return []

        self._stop_motion()
        catalog = sorted(
            seen.values(),
            key=lambda e: (e["closest_m"] is None, e["closest_m"] if e["closest_m"] is not None else 999.0),
        )
        return catalog

    def _ask_user_target(self, catalog: List[dict]) -> Optional[dict]:
        self.phase = "ASK_TARGET"
        self._stop_motion()
        self.catalog = catalog

        if not catalog:
            self.tprint("\n=== AUTONOMOUS SCOUT REPORT ===")
            self.tprint("No objects were detected during the 360 deg scan.")
            self.tprint("Press [S] to scout again, or [P] to return to Manual Control.")
        else:
            self.tprint("\n=== AUTONOMOUS SCOUT REPORT ===")
            self.tprint("I spotted the following objects:")
            for idx, item in enumerate(catalog[:9], start=1):
                d_str = f"{item['closest_m']:.2f} m" if item["closest_m"] is not None else "unknown dist"
                self.tprint(
                    f"  [{idx}] {item['label']:<18} | closest: {d_str:<8} | sector ~{item['est_yaw_deg']:+.0f} deg"
                )
            self.tprint(f"Which object should I pick and surface? Press [1-{min(9, len(catalog))}], [S] rescout, or [P] manual:")

        while not self._cancel.is_set():
            self._choice_event.wait(timeout=0.1)
            if self._cancel.is_set():
                return None
            if not self._choice_event.is_set():
                continue
            with self._choice_lock:
                ch = self._user_choice
                self._user_choice = None
                self._choice_event.clear()
            if ch is None:
                continue
            if ch == "s":
                return {"action": "rescout"}
            if ch.isdigit():
                idx = int(ch)
                if 1 <= idx <= min(9, len(catalog)):
                    return catalog[idx - 1]
                self.tprint(f"[AUTO] Invalid choice '{ch}'. Enter 1-{min(9, len(catalog))}, S, or P.")
        return None

    def _find_target_in_frame(self, label: str) -> Optional[dict]:
        state = self.vision.read()
        if not state:
            return None
        matches = [d for d in state.get("detections", []) if d.get("label") == label]
        if not matches:
            return None
        matches.sort(key=lambda d: (d.get("distance_m") is None, d.get("distance_m") or 999.0))
        return matches[0]

    def _approach_pick_and_surface(self, target: dict):
        label = target["label"]
        self.phase = "REACQUIRE"
        self.tprint(f"\n[AUTO] Target locked: '{label}'. Re-acquiring in camera view...")
        self.set_claw(0.65)

        # 1. Re-acquire by yawing toward target if not immediately visible
        if self._find_target_in_frame(label) is None:
            yaw_dir = 1.0 if target.get("est_yaw_deg", 180.0) <= 180.0 else -1.0
            search_end = time.monotonic() + 14.0
            while time.monotonic() < search_end and not self._cancel.is_set():
                if yaw_dir > 0:
                    self.set_thrusters(-3.8, 2.8, -3.8, 2.8)
                else:
                    self.set_thrusters(2.8, -3.8, 2.8, -3.8)
                if self._find_target_in_frame(label) is not None:
                    break
                if not self._sleep_cancelable(0.08):
                    return
            self.set_thrusters(0.0, 0.0, 0.0, 0.0)

        if self._cancel.is_set():
            return
        if self._find_target_in_frame(label) is None:
            self.tprint(f"[AUTO] Could not re-acquire '{label}'. Returning to scout menu.")
            return

        # 2. Visual-servo approach (yaw + depth + surge)
        self.phase = "APPROACH"
        self.tprint(f"[AUTO] Approaching '{label}'...")
        lost_frames = 0
        last_bearing = 0.0
        last_dist = target.get("closest_m") or 2.0
        depth_mode = "hover"

        while not self._cancel.is_set():
            det = self._find_target_in_frame(label)
            if det is None:
                lost_frames += 1
                # If we were already very close (<0.36 m), target likely passed just below camera FOV into claw pocket
                if last_dist is not None and last_dist < 0.36 and lost_frames >= 4:
                    self.tprint(f"[AUTO] '{label}' is at the claw pocket (<0.36 m) — engaging grip!")
                    break
                if lost_frames > 30:
                    self.tprint(f"[AUTO] Lost sight of '{label}' during approach.")
                    self._stop_motion()
                    return
                # Gently yaw toward last-known bearing to re-center
                if last_bearing >= 0:
                    self.set_thrusters(-3.0, 2.2, -3.0, 2.2)
                else:
                    self.set_thrusters(2.2, -3.0, 2.2, -3.0)
                if not self._sleep_cancelable(0.08):
                    return
                continue

            lost_frames = 0
            brg = float(det.get("bearing_deg", 0.0))
            elv = float(det.get("elevation_deg", 0.0))
            dist = det.get("distance_m")
            last_bearing = brg
            if dist is not None:
                last_dist = float(dist)

            # Stop and grab once within claw reach (~0.30 m from camera lens)
            if dist is not None and dist <= 0.30 and abs(brg) < 15.0:
                self.tprint(f"[AUTO] Reached '{label}' at {dist:.2f} m! Preparing to pick...")
                break

            # Depth alignment via ballast pumps + wrench
            if elv < -14.0:
                if depth_mode != "dive":
                    self.set_pumps(45.0, 0.0)
                    self.set_ballast_force(self.dive_wrench_n)
                    depth_mode = "dive"
            elif elv > 12.0:
                if depth_mode != "rise":
                    self.set_pumps(0.0, 45.0)
                    self.set_ballast_force(self.rise_wrench_n)
                    depth_mode = "rise"
            else:
                if depth_mode != "hover":
                    self.set_pumps(0.0, 0.0)
                    self.set_ballast_force(self.hover_trim_n)
                    depth_mode = "hover"

            # Proportional surge + yaw mixing (remember negative command = forward in sub_control)
            if abs(brg) > 18.0:
                surge = -1.5
            elif dist is not None and dist < 0.65:
                surge = -2.8
            else:
                surge = -4.2

            yaw_cmd = max(-3.5, min(3.5, 0.14 * brg))
            fl = surge - yaw_cmd
            fr = surge + yaw_cmd
            rl = surge - yaw_cmd
            rr = surge + yaw_cmd
            self.set_thrusters(fl, fr, rl, rr)

            if not self._sleep_cancelable(0.08):
                return

        if self._cancel.is_set():
            return

        # 3. Pick with claw
        self.phase = "PICK"
        self.set_pumps(0.0, 0.0)
        self.set_ballast_force(self.hover_trim_n)
        self.set_thrusters(-2.5, -2.5, -2.5, -2.5)
        if not self._sleep_cancelable(0.35):
            return
        self.set_thrusters(0.0, 0.0, 0.0, 0.0)
        self.tprint(f"[AUTO] Closing claw jaws on '{label}'...")
        self.set_claw(-0.10)
        if not self._sleep_cancelable(1.1):
            return

        # 4. Surface with drain pumps
        self.phase = "SURFACE"
        self.tprint("[AUTO] Surfacing with payload (drain pumps ON)...")
        self.set_pumps(0.0, 45.0)
        self.set_ballast_force(self.rise_wrench_n)
        if not self._sleep_cancelable(4.0):
            return

        self._stop_motion()
        self.on_exit_to_manual(f"[AUTO] Pick & Surface complete for '{label}'! Switched to MANUAL mode.")

    def _run(self):
        try:
            while not self._cancel.is_set():
                catalog = self._scout_360()
                if self._cancel.is_set():
                    return
                choice = self._ask_user_target(catalog)
                if self._cancel.is_set() or choice is None:
                    return
                if choice.get("action") == "rescout":
                    continue
                self._approach_pick_and_surface(choice)
                return
        finally:
            self.phase = "IDLE"
