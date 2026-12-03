"""
Autonomous collector brain (runs in its own thread, camera + detector keep running in parallel).
loop: SEARCH -> ALIGN -> APPROACH -> PICK -> (arm returns home) -> SEARCH ...
"""
import threading, time
from collections import deque
from .config import cfg


class Planner:
    def __init__(self, cam, det, robot):
        self.cam, self.det, self.robot = cam, det, robot
        self.auto = False
        self.state = "IDLE"
        self.collected = 0
        self.lost = 0
        self.logs = deque(maxlen=60)

    def log(self, m):
        self.logs.appendleft(f"{time.strftime('%H:%M:%S')}  {m}")

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def set_auto(self, on):
        self.auto = on
        self.lost = 0
        if not on:
            self.state = "IDLE"
            self.robot.stop()
        self.log("AUTO ON" if on else "AUTO OFF")

    # ---------- helpers ----------
    def _wait(self, key, timeout):
        """Wait until robot status[key] is False (the 'done' signal from ESP32)."""
        t = time.time()
        while time.time() - t < timeout and self.auto:
            s = self.robot.status()
            if not s.get("online"):
                return False
            if not s.get(key):
                return True
            time.sleep(0.05)
        return False

    def _move(self, d, speed, ms):
        r = self.robot.move(d, speed, ms)
        if not r.get("ok"):
            self.log(f"move failed: {r.get('error', 'unknown')}")
            time.sleep(0.5)
            return
        self._wait("chassis_busy", ms / 1000 + 2)
        time.sleep(cfg["SETTLE_S"])                     # let camera show a fresh image
        t = time.time()
        while (not self.det.latest or self.det.latest["frame_ts"] < t) and time.time() - t < 1.5:
            time.sleep(0.03)

    # ---------- main loop ----------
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

    def _step(self):
        rs = self.robot.status()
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

        tgt = self.det.best_target(d["dets"])
        W, H = d["w"], d["h"]

        if tgt is None:
            self.lost += 1
            self.state = "SEARCHING"
            if cfg["SEARCH"] and self.lost >= cfg["LOST_LIMIT"]:
                self._move("R", cfg["TURN_SPEED"], 250)
            return
        self.lost = 0

        err = (tgt["cx"] - W / 2) / (W / 2)             # -1 (left) .. +1 (right)
        if abs(err) > cfg["ALIGN_TOL"]:
            self.state = f"ALIGN {tgt['label']}"
            ms = int(min(cfg["TURN_MS_MAX"], max(80, abs(err) * cfg["TURN_MS_MAX"])))
            self._move("R" if err > 0 else "L", cfg["TURN_SPEED"], ms)
        elif tgt["y2"] / H < cfg["PICK_Y"]:
            self.state = f"APPROACH {tgt['label']}"
            self._move("F", cfg["SPEED"], cfg["FWD_MS"])
        else:
            self.state = f"PICKING {tgt['label']}"
            self.log(f"pick {tgt['label']} ({tgt['conf']:.2f})")
            self.robot.arm("pick")
            if self._wait("arm_busy", 25):
                self.collected += 1
                self.log(f"done, total={self.collected}")
            time.sleep(0.3)
            self.lost = 0
