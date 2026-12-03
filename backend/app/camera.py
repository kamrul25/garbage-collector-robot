import threading, time
import cv2
from .config import cfg


class CameraReader:
    """Continuously reads the ESP32-CAM MJPEG stream (latest frame only, no lag)."""

    def __init__(self):
        self.frame = None
        self.ts = 0.0
        self.fps = 0.0
        self.online = False
        self._lock = threading.Lock()

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            url = f"http://{cfg['CAM_IP']}:81/stream"
            cap = cv2.VideoCapture(url)
            if not cap.isOpened():
                self.online = False
                time.sleep(2)
                continue
            n, t0 = 0, time.time()
            while True:
                ok, f = cap.read()
                if not ok:
                    break
                with self._lock:
                    self.frame, self.ts = f, time.time()
                self.online = True
                n += 1
                if time.time() - t0 >= 1:
                    self.fps, n, t0 = n / (time.time() - t0), 0, time.time()
            cap.release()
            self.online = False
            time.sleep(1)

    def get(self):
        with self._lock:
            return (None if self.frame is None else self.frame.copy()), self.ts

    def jpeg(self):
        f, _ = self.get()
        if f is None:
            return None
        ok, buf = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None
