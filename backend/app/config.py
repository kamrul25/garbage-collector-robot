import os
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent

# Live-editable settings (changed from the web panel through /api/config)
cfg = {
    "CAM_IP": os.getenv("CAM_IP", "192.168.0.107"),        # ESP32-CAM
    "ROBOT_IP": os.getenv("ROBOT_IP", "192.168.0.111"),    # ESP32 main
    "MODEL_PATH": os.getenv("MODEL_PATH", str(BASE / "models" / "best.pt")),
    "TARGET_KEYWORDS": ["plastic", "paper"],   # class names containing these are collected
    "IMGSZ": 640,
    "CONF": 0.45,          # detection confidence
    "ALIGN_TOL": 0.12,     # |x error| (0..1) allowed before moving forward
    "PICK_Y": 0.85,        # bbox bottom / frame height >= this -> object is under the gripper
    "SPEED": 170,          # forward speed 0-255
    "TURN_SPEED": 200,     # turning speed 0-255
    "FWD_MS": 350,         # forward pulse length
    "TURN_MS_MAX": 300,    # max turn pulse length
    "SETTLE_S": 0.35,      # wait after a move before looking again (camera latency)
    "SEARCH": True,        # rotate slowly when nothing is seen
    "LOST_LIMIT": 8,       # cycles without target before searching
}
EDITABLE = {k for k in cfg if k not in ("MODEL_PATH",)}
