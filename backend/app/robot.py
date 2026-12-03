import requests
from .config import cfg


class Robot:
    """HTTP client for the main ESP32."""

    def __init__(self):
        self.s = requests.Session()

    def _get(self, path, params=None, timeout=1.5):
        try:
            r = self.s.get(f"http://{cfg['ROBOT_IP']}{path}", params=params, timeout=timeout)
            try:
                data = r.json()
            except Exception:
                data = {}
            data["ok"] = r.ok
            data["online"] = True
            return data
        except Exception as e:
            return {"ok": False, "online": False, "error": str(e)}

    def status(self):
        return self._get("/status")

    def move(self, d, speed, ms):
        return self._get("/move", {"dir": d, "speed": int(speed), "ms": int(ms)})

    def stop(self):
        return self._get("/stop")

    def arm(self, action):
        return self._get("/arm", {"action": action})
