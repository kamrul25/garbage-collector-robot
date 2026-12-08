import os
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent

# Live-editable settings (changed from the web panel through /api/config)
cfg = {
    "CAM_IP": os.getenv("CAM_IP", "10.108.49.37"),        # ESP32-CAM
    "ROBOT_IP": os.getenv("ROBOT_IP", "10.108.49.98"),    # ESP32 main
    "AUTO_DISCOVER": True,   # find ESP32 IPs automatically (UDP broadcast, port 4210)
    "CAM_MODE": "auto",      # auto | stream | snapshot   (snapshot = poll /capture)
    "MODEL_PATH": os.getenv("MODEL_PATH", str(BASE / "models" / "best.pt")),
    "TARGET_KEYWORDS": ["plastic", "paper"],   # class names containing these are collected
    "IMGSZ": 640,
    "CONF": 0.45,          # detection confidence
    "ALIGN_TOL": 0.12,     # |x error| (0..1) allowed before moving forward
    "SPEED": 170,          # forward speed 0-255
    "TURN_SPEED": 200,     # turning speed 0-255
    "FWD_MS": 350,         # forward pulse length
    "TURN_MS_MAX": 300,    # max turn pulse length
    "SETTLE_S": 0.35,      # wait after a move before looking again (camera latency)
    # ---- distance (HC-SR04 on the main ESP32 + camera range) ----
    "RANGE_POINTS": [[0.55, 70.0], [0.70, 35.0], [0.85, 20.0], [0.95, 12.0]],  # y2/H -> cm  (PLACEHOLDER: calibrate in the panel)
    "PICK_CM": 14,          # ultrasonic distance (sensor -> object) where the gripper can reach
    "PICK_TOL_CM": 3,       # +/- window around PICK_CM that counts as "in reach"
    "COAST_CM": 3,          # the ESP32 stops the car this much early (it keeps rolling a little)
    "PICK_CONF": 0.55,      # below this confidence -> do NOT pick
    "CM_PER_S": 18.0,       # how many cm the car drives per second at SPEED (measure it!)
    "MIN_MOVE_MS": 120, "MAX_MOVE_MS": 1200,
    "HFOV_DEG": 62,         # horizontal field of view of the camera (for the direction angle)
    "US_MAX_CM": 250,       # ignore ultrasonic readings beyond this
    "MEASURE_SAMPLES": 3,   # ultrasonic samples (median) before every decision
    "AGREE_ABS_CM": 6, "AGREE_PCT": 0.30,   # camera vs ultrasonic agreement window
    "ALLOW_CAMERA_ONLY": True,   # pick objects the ultrasonic cannot see (flat paper) using camera distance
    "PATROL": False,         # drive forward (safely) when nothing is found after a full scan
    "PATROL_MS": 800, "SCAN_STEPS": 14, "CLEAR_CM": 35,
    "AVOID_TURN_MS": 600, "AVOID_MAX": 6, "BACK_MS": 300,
    "APPROACH_MAX": 10, "ALIGN_MAX": 14, "TARGET_MAX_CYCLES": 40,
    "SKIP_COOLDOWN_S": 4.0,
    "SEARCH": True,        # rotate slowly when nothing is seen
    "LOST_LIMIT": 8,       # cycles without target before searching
}
EDITABLE = {k for k in cfg if k not in ("MODEL_PATH", "RANGE_POINTS")}
