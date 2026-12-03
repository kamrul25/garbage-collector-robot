"""
AI part. Default: Ultralytics YOLO (.pt trained on Kaggle, classes like 'plastic', 'paper').
Using a custom torchvision/PyTorch model? Only edit `infer()` - it must return a list of
{"label": str, "conf": float, "x1","y1","x2","y2": float}.
"""
import threading, time
import cv2
from .config import cfg


class Detector:
    def __init__(self, cam):
        self.cam = cam
        self.model = None
        self.model_error = None
        self.latest = None         # dict: dets, w, h, frame_ts, jpeg
        self.fps = 0.0

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def _load(self):
        try:
            from ultralytics import YOLO
            self.model = YOLO(cfg["MODEL_PATH"])
            self.model_error = None
        except Exception as e:
            self.model_error = f"model not loaded: {e}"

    def infer(self, frame):
        if self.model is None:
            return []
        r = self.model.predict(frame, conf=cfg["CONF"], imgsz=cfg["IMGSZ"], verbose=False)[0]
        out = []
        for b in r.boxes:
            x1, y1, x2, y2 = b.xyxy[0].tolist()
            out.append({"label": r.names[int(b.cls[0])], "conf": float(b.conf[0]),
                        "x1": x1, "y1": y1, "x2": x2, "y2": y2})
        return out

    @staticmethod
    def is_target(label):
        return any(k in label.lower() for k in cfg["TARGET_KEYWORDS"])

    def best_target(self, dets):
        """Closest target = the one whose bbox bottom is lowest in the image."""
        c = [d for d in dets if self.is_target(d["label"])]
        if not c:
            return None
        t = max(c, key=lambda d: d["y2"])
        return {**t, "cx": (t["x1"] + t["x2"]) / 2, "cy": (t["y1"] + t["y2"]) / 2}

    def _draw(self, frame, dets):
        h, w = frame.shape[:2]
        cv2.line(frame, (w // 2, 0), (w // 2, h), (255, 255, 0), 1)
        y = int(h * cfg["PICK_Y"])
        cv2.line(frame, (0, y), (w, y), (0, 0, 255), 1)          # pick line
        for d in dets:
            col = (0, 200, 0) if self.is_target(d["label"]) else (180, 180, 180)
            p1, p2 = (int(d["x1"]), int(d["y1"])), (int(d["x2"]), int(d["y2"]))
            cv2.rectangle(frame, p1, p2, col, 2)
            cv2.putText(frame, f"{d['label']} {d['conf']:.2f}", (p1[0], max(15, p1[1] - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
        return frame

    def _loop(self):
        self._load()
        last, n, t0 = 0.0, 0, time.time()
        while True:
            frame, ts = self.cam.get()
            if frame is None or ts == last:
                time.sleep(0.02)
                continue
            last = ts
            dets = self.infer(frame)
            h, w = frame.shape[:2]
            vis = self._draw(frame, dets)
            ok, buf = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 75])
            self.latest = {"dets": dets, "w": w, "h": h, "frame_ts": ts,
                           "jpeg": buf.tobytes() if ok else None}
            n += 1
            if time.time() - t0 >= 1:
                self.fps, n, t0 = n / (time.time() - t0), 0, time.time()
