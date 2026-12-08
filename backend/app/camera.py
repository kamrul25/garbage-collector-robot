"""
ESP32-CAM reader. The camera sends RGB565 320x240 converted to JPEG on the board
(RHYX M21-45 / GC2145), so it is slower than a normal OV2640.
CAM_MODE: stream   -> MJPEG  http://<cam>:81/stream
          snapshot -> poll   http://<cam>/capture
          auto     -> stream first, if it fails 3 times fall back to snapshot for 30 s, then retry stream
"""
import threading
import time

import cv2
import numpy as np
import requests

from .config import cfg


class CameraReader:
    def __init__(self):
        self.frame = None
        self.ts = 0.0
        self.fps = 0.0
        self.online = False
        self.mode = "-"
        self._lock = threading.Lock()
        self._n, self._t0 = 0, time.time()

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def _publish(self, f):
        with self._lock:
            self.frame, self.ts = f, time.time()
        self.online = True
        self._n += 1
        if time.time() - self._t0 >= 1:
            self.fps = self._n / (time.time() - self._t0)
            self._n, self._t0 = 0, time.time()

    def _open_stream(self, url):
        try:
            return cv2.VideoCapture(url, cv2.CAP_FFMPEG,
                                    [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 4000,
                                     cv2.CAP_PROP_READ_TIMEOUT_MSEC, 4000])
        except TypeError:
            return cv2.VideoCapture(url)

    def _run_stream(self):
        ip = cfg["CAM_IP"]
        cap = self._open_stream(f"http://{ip}:81/stream")
        got = 0
        if cap.isOpened():
            while ip == cfg["CAM_IP"] and cfg["CAM_MODE"] != "snapshot":
                ok, f = cap.read()
                if not ok:
                    break
                self.mode = "stream"
                self._publish(f)
                got += 1
        cap.release()
        self.online = False
        return got > 0

    def _run_snapshot(self, duration=None):
        ip = cfg["CAM_IP"]
        sess = requests.Session()
        t_end = time.time() + duration if duration else None
        errors = 0
        while ip == cfg["CAM_IP"] and (t_end is None or time.time() < t_end):
            if cfg["CAM_MODE"] == "stream":
                break
            try:
                r = sess.get(f"http://{ip}/capture", timeout=3)
                f = cv2.imdecode(np.frombuffer(r.content, np.uint8), cv2.IMREAD_COLOR)
                if f is None:
                    raise ValueError("bad jpeg")
                self.mode = "snapshot"
                self._publish(f)
                errors = 0
            except Exception:
                errors += 1
                if errors >= 5:
                    break
                time.sleep(0.3)
            time.sleep(0.03)
        self.online = False

    def _loop(self):
        fails = 0
        while True:
            mode = cfg["CAM_MODE"]
            if mode in ("stream", "auto"):
                if self._run_stream():
                    fails = 0
                    time.sleep(0.5)
                    continue
                fails += 1
                if mode == "stream" or fails < 3:
                    time.sleep(1.5)
                    continue
            self._run_snapshot(duration=30 if mode == "auto" else None)
            fails = 0
            time.sleep(0.5)

    def get(self):
        with self._lock:
            return (None if self.frame is None else self.frame.copy()), self.ts

    def jpeg(self):
        f, _ = self.get()
        if f is None:
            return None
        ok, buf = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None
