"""
Autonomous collector brain (own thread; camera + detector keep running in parallel).

Every cycle (robot idle):
  1. no target            -> SEARCH (rotate; after a full scan optionally PATROL forward, safely)
  2. target not centered  -> ALIGN  (short turn)
  3. target centered      -> MEASURE ultrasonic (median) + camera range, FUSE them
        blocked (something nearer than the target) -> AVOID  -> reset ("start from zero")
        farther than reach                         -> APPROACH (ESP32 stops the car at the pick distance)
        nearer than reach                          -> back up a little
        inside the reach window                    -> DECIDE: PICK or SKIP -> reset ("start from zero")
RESET = forget the target, clear counters, back to SEARCH (SKIP also backs up + turns away + cooldown).
"""
import statistics
import threading
import time
from collections import deque

from .config import cfg
from .distance import fuse, range_map


class Planner:
    def __init__(self, cam, det, robot):
        self.cam, self.det, self.robot = cam, det, robot
        self.auto = False
        self.state = "IDLE"
        self.collected = 0
        self.skipped = 0
        self.blocked = 0
        self.avoid_dir = "R"
        self.has_sonar = False          # set from the ESP32 /status ("sonar": true/false)
        self._warned_patrol = False
        self.cooldown_until = 0.0
        self.info = {}
        self.logs = deque(maxlen=80)
        self._reset_state()

    # ---------------- utils ----------------
    def log(self, m):
        self.logs.appendleft(f"{time.strftime('%H:%M:%S')}  {m}")

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def set_auto(self, on):
        self.auto = on
        if on:
            self.blocked = 0
        self._reset_state()
        if not on:
            self.state = "IDLE"
            self.robot.stop()
        self.log("AUTO ON" if on else "AUTO OFF")

    def _reset_state(self):
        self.lost = 0
        self.scan_steps = 0
        self.steps = 0          # approach / back-up chunks for the current target
        self.align_steps = 0
        self.cycles = 0         # all cycles for the current target
        self.info = {}
        self.det.hud = ""

    def _flip(self):
        self.avoid_dir = "L" if self.avoid_dir == "R" else "R"
        return self.avoid_dir

    def _wait(self, key, timeout):
        t = time.time()
        while time.time() - t < timeout and self.auto:
            s = self.robot.status()
            if not s.get("online"):
                return False
            if not s.get(key):
                return True
            time.sleep(0.05)
        return False

    def _move(self, d, speed, ms, stop=None):
        """Send a move, wait for the ESP32 'done' signal, let the camera settle. Returns final status or None."""
        r = self.robot.move(d, speed, ms, stop)
        if not r.get("ok"):
            self.log(f"move failed: {r.get('error', 'unknown')}")
            time.sleep(0.5)
            return None
        self._wait("chassis_busy", ms / 1000 + 2)
        s = self.robot.status()
        time.sleep(cfg["SETTLE_S"])
        t = time.time()
        while (not self.det.latest or self.det.latest["frame_ts"] < t) and time.time() - t < 1.5:
            time.sleep(0.03)
        return s

    def _read_us(self):
        """Median of several fresh ultrasonic samples (car is standing still). None = no usable echo."""
        if not self.has_sonar:
            return None                  # no distance sensor installed: camera-only distance
        vals = []
        n = max(1, int(cfg["MEASURE_SAMPLES"]))
        for _ in range(n):
            s = self.robot.status()
            if not s.get("online"):
                return None
            d, age = s.get("dist_cm", -1), s.get("dist_age_ms", 99999)
            if d is not None and 2 <= d <= cfg["US_MAX_CM"] and age < 600:
                vals.append(d)
            time.sleep(0.12)
        if len(vals) < max(1, (n + 1) // 2):
            return None
        return statistics.median(vals)

    def _block_exceeded(self):
        if self.blocked > cfg["AVOID_MAX"]:
            self.log("BLOCKED too many times -> AUTO stopped, please move the robot")
            self.auto = False
            self.state = "BLOCKED"
            self.robot.stop()
            return True
        return False

    # ---------------- main loop ----------------
    def _loop(self):
        while True:
            time.sleep(0.1)
            if not self.auto:
                continue
            try:
                self._step()
            except Exception as e:
                self.log(f"error: {e}")
                time.sleep(1)

    def _reset(self, why, maneuver=False):
        """'Start from zero'."""
        self.log(f"RESET ({why})")
        self._reset_state()
        self.state = "SEARCH"
        if maneuver:                                   # leave the object that we did not pick
            self._move("B", cfg["SPEED"], cfg["BACK_MS"])
            self._move(self._flip(), cfg["TURN_SPEED"], cfg["AVOID_TURN_MS"])
            self.cooldown_until = time.time() + cfg["SKIP_COOLDOWN_S"]

    def _skip(self, why):
        self.skipped += 1
        self.log(f"SKIP: {why}")
        self._reset("skipped", maneuver=True)

    def _avoid(self, us):
        self.blocked += 1
        self.state = "AVOID"
        self.log(f"obstacle at {us:.0f} cm in front of the target -> avoid ({self.blocked})")
        if self._block_exceeded():
            return
        self._move("B", cfg["SPEED"], cfg["BACK_MS"])
        self._move(self._flip(), cfg["TURN_SPEED"], cfg["AVOID_TURN_MS"])
        self._reset("avoid")

    def _search(self):
        self.lost += 1
        self.state = "SEARCHING"
        if self.lost < cfg["LOST_LIMIT"]:
            return
        if cfg["PATROL"] and not self.has_sonar and not self._warned_patrol:
            self._warned_patrol = True
            self.log("patrol ignored: no distance sensor installed (unsafe to drive blind)")
        if cfg["PATROL"] and self.has_sonar and self.scan_steps >= cfg["SCAN_STEPS"]:
            self.scan_steps = 0
            self.state = "PATROL"
            us = self._read_us()
            if us is not None and us <= cfg["CLEAR_CM"]:        # wall / obstacle ahead
                self.blocked += 1
                self.log(f"patrol: obstacle at {us:.0f} cm -> turn away")
                if self._block_exceeded():
                    return
                self._move(self._flip(), cfg["TURN_SPEED"], cfg["AVOID_TURN_MS"] + 300)
                return
            res = self._move("F", cfg["SPEED"], cfg["PATROL_MS"])      # ESP32 guard stops at SAFE_CM
            if res and res.get("last_stop") == "D":
                self.blocked += 1
                self.log("patrol: stopped by obstacle -> turn away")
                if self._block_exceeded():
                    return
                self._move(self._flip(), cfg["TURN_SPEED"], cfg["AVOID_TURN_MS"])
            else:
                self.blocked = 0
            return
        if cfg["SEARCH"]:
            self._move("R", cfg["TURN_SPEED"], 250)
            self.scan_steps += 1

    def _step(self):
        rs = self.robot.status()
        self.has_sonar = bool(rs.get("sonar"))
        if not rs.get("online"):
            self.state = "ROBOT_OFFLINE"
            time.sleep(1)
            return
        if rs.get("arm_busy") or rs.get("chassis_busy"):
            self.state = "BUSY"
            return
        d = self.det.latest
        if not d or time.time() - d["frame_ts"] > 2:
            self.state = "NO_CAMERA"
            return

        tgt = None if time.time() < self.cooldown_until else self.det.best_target(d["dets"])
        if tgt is None:
            return self._search()
        self.lost = 0
        self.scan_steps = 0
        self.cycles += 1
        if self.cycles > cfg["TARGET_MAX_CYCLES"]:
            return self._skip("too many cycles for this target")

        W, H = d["w"], d["h"]
        err = (tgt["cx"] - W / 2) / (W / 2)

        # ---- ALIGN ----
        if abs(err) > cfg["ALIGN_TOL"]:
            self.align_steps += 1
            if self.align_steps > cfg["ALIGN_MAX"]:
                return self._skip("cannot center the target")
            self.state = f"ALIGN {tgt['label']}"
            ms = int(min(cfg["TURN_MS_MAX"], max(80, abs(err) * cfg["TURN_MS_MAX"])))
            self._move("R" if err > 0 else "L", cfg["TURN_SPEED"], ms)
            return
        self.align_steps = 0

        # ---- MEASURE + FUSE ----
        self.state = f"MEASURE {tgt['label']}"
        us = self._read_us()
        cam_cm = range_map.cm(tgt["y2"] / H)
        dist, src, flag = fuse(cam_cm, us)
        self.info = {"label": tgt["label"], "conf": round(tgt["conf"], 2),
                     "cam_cm": round(cam_cm, 1), "us_cm": None if us is None else round(us, 1),
                     "dist_cm": round(dist, 1), "src": src, "flag": flag, "err": round(err, 2)}
        if self.has_sonar:
            self.det.hud = (f"US {'-' if us is None else int(us)}cm  CAM {int(cam_cm)}cm  "
                            f"-> {int(dist)}cm [{flag}]")
        else:
            self.det.hud = f"CAM-ONLY distance {int(cam_cm)}cm"

        if flag == "blocked":
            return self._avoid(us)

        lo, hi = cfg["PICK_CM"] - cfg["PICK_TOL_CM"], cfg["PICK_CM"] + cfg["PICK_TOL_CM"]

        # ---- APPROACH / BACK UP ----
        if dist > hi or dist < lo:
            self.steps += 1
            if self.steps > cfg["APPROACH_MAX"]:
                return self._skip("no progress while approaching")
            if dist > hi:
                self.state = f"APPROACH {tgt['label']} {dist:.0f}cm"
                gap = dist - cfg["PICK_CM"]
                ms = gap / max(1.0, cfg["CM_PER_S"]) * 1000
                if flag != "agree":
                    ms *= 0.7                     # distance only estimated -> take smaller steps
                ms = int(min(cfg["MAX_MOVE_MS"], max(cfg["MIN_MOVE_MS"], ms)))
                stop = (cfg["PICK_CM"] + cfg["COAST_CM"]) if flag == "agree" else None
                res = self._move("F", cfg["SPEED"], ms, stop)
                if res and res.get("last_stop") == "D" and stop is None:
                    self.log("guard stop (something close ahead)")
            else:
                self.state = f"TOO CLOSE {dist:.0f}cm"
                gap = cfg["PICK_CM"] - dist
                ms = int(min(cfg["BACK_MS"] * 2, max(cfg["MIN_MOVE_MS"], gap / max(1.0, cfg["CM_PER_S"]) * 1000)))
                self._move("B", cfg["SPEED"], ms)       # no rear sensor: keep it short
            return

        # ---- DECIDE: PICK or NOT ----
        reasons = []
        if tgt["conf"] < cfg["PICK_CONF"]:
            reasons.append(f"low confidence {tgt['conf']:.2f}")
        if flag in ("camonly", "us_far") and not cfg["ALLOW_CAMERA_ONLY"]:
            reasons.append("distance not confirmed by ultrasonic")
        if reasons:
            return self._skip(", ".join(reasons))

        self.state = f"PICKING {tgt['label']}"
        self.log(f"PICK {tgt['label']} conf={tgt['conf']:.2f} dist={dist:.0f}cm ({src})")
        self.robot.arm("pick")
        if self._wait("arm_busy", 25):
            self.collected += 1
            self.blocked = 0
            self.log(f"picked, total={self.collected}")
        time.sleep(0.3)
        self._reset("picked")
