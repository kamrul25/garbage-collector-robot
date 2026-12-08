import time
import requests
from .config import cfg


class Robot:
    """HTTP client for the main ESP32 (IP is read from cfg on every call)."""

    def __init__(self):
        self.s = requests.Session()
        self.online = False
        self.last_ok = 0.0

    def _get(self, path, params=None, timeout=1.5):
        try:
            r = self.s.get(f"http://{cfg['ROBOT_IP']}{path}", params=params, timeout=timeout)
            try:
                data = r.json()
            except Exception:
                data = {}
            data["ok"] = r.ok
            data["online"] = True
            self.online = True
            self.last_ok = time.time()
            return data
        except Exception as e:
            self.online = False
            return {"ok": False, "online": False, "error": str(e)}

    def status(self):
        return self._get("/status")

    def move(self, d, speed, ms, stop=None):
        p = {"dir": d, "speed": int(speed), "ms": int(ms)}
        if stop and int(stop) > 0:
            p["stop"] = int(stop)          # forward only: the ESP32 stops the car at <stop> cm
        return self._get("/move", p)

    def stop(self):
        return self._get("/stop")

    def arm(self, action, **extra):
        params = {"action": action}
        params.update({k: v for k, v in extra.items() if v is not None})
        return self._get("/arm", params)

    def calib(self, params=None):
        return self._get("/calib", params or None)
