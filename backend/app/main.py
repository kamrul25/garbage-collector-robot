import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Optional

import requests
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .camera import CameraReader
from .config import cfg, EDITABLE
from .detector import Detector
from .discovery import Discovery
from .distance import range_map
from .planner import Planner
from .robot import Robot

cam = CameraReader()
det = Detector(cam)
robot = Robot()
planner = Planner(cam, det, robot)
discovery = Discovery(cam, robot, log=planner.log)


@asynccontextmanager
async def lifespan(app: FastAPI):
    cam.start(); det.start(); planner.start(); discovery.start()
    yield


app = FastAPI(title="AI Garbage Collector", lifespan=lifespan)
STATIC = Path(__file__).parent / "static"
app.mount("/static", StaticFiles(directory=STATIC), name="static")


@app.get("/")
def index():
    return FileResponse(STATIC / "index.html")


def mjpeg(get_jpeg):
    while True:
        j = get_jpeg()
        if j:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + j + b"\r\n"
        time.sleep(0.06)


@app.get("/api/video/raw")
def video_raw():
    return StreamingResponse(mjpeg(cam.jpeg), media_type="multipart/x-mixed-replace; boundary=frame")


@app.get("/api/video/annotated")
def video_annotated():
    return StreamingResponse(mjpeg(lambda: det.latest["jpeg"] if det.latest else None),
                             media_type="multipart/x-mixed-replace; boundary=frame")


def _target_summary(d):
    t = det.best_target(d.get("dets", [])) if d else None
    if not t:
        return None
    return {"label": t["label"], "conf": round(t["conf"], 2), "dist_cm": t["dist_cm"],
            "dist_note": t.get("dist_note", ""), "angle_deg": t["angle_deg"],
            "calibrated": range_map.calibrated}


@app.get("/api/status")
def status():
    d = det.latest or {}
    r = robot.status()
    r["ip"] = cfg["ROBOT_IP"]
    return {
        "auto": planner.auto, "state": planner.state, "collected": planner.collected,
        "cam": {"online": cam.online, "fps": round(cam.fps, 1), "mode": cam.mode, "ip": cfg["CAM_IP"]},
        "ai": {"fps": round(det.fps, 1), "error": det.model_error,
               "detections": [{"label": x["label"], "conf": round(x["conf"], 2),
                               "dist_cm": x.get("dist_cm"), "dist_note": x.get("dist_note", ""),
                               "angle_deg": x.get("angle_deg")} for x in d.get("dets", [])]},
        "target": _target_summary(d),
        "robot": r,
        "plan": planner.info,
        "skipped": planner.skipped,
        "logs": list(planner.logs),
    }


# ---------------- devices / discovery ----------------
def _devices():
    return {
        "cam": {"ip": cfg["CAM_IP"], "online": cam.online, "mode": cam.mode},
        "robot": {"ip": cfg["ROBOT_IP"], "online": robot.online},
        "auto_discover": cfg["AUTO_DISCOVER"],
        "cam_mode": cfg["CAM_MODE"],
        "last_scan": discovery.last_scan,
        "found": discovery.found,
    }


@app.get("/api/devices")
def devices():
    return _devices()


@app.post("/api/discover")
def discover():
    discovery.scan_and_apply()
    return _devices()


class DevicesIn(BaseModel):
    cam_ip: Optional[str] = None
    robot_ip: Optional[str] = None
    auto_discover: Optional[bool] = None
    cam_mode: Optional[str] = None

@app.post("/api/devices")
def set_devices(b: DevicesIn):
    if b.cam_ip:
        cfg["CAM_IP"] = b.cam_ip.strip()
    if b.robot_ip:
        cfg["ROBOT_IP"] = b.robot_ip.strip()
    if b.auto_discover is not None:
        cfg["AUTO_DISCOVER"] = b.auto_discover
    if b.cam_mode in ("auto", "stream", "snapshot"):
        cfg["CAM_MODE"] = b.cam_mode
    return _devices()


# ---------------- control ----------------
class AutoIn(BaseModel):
    enabled: bool

@app.post("/api/auto")
def auto(b: AutoIn):
    planner.set_auto(b.enabled)
    return {"auto": planner.auto}


class MoveIn(BaseModel):
    dir: str
    speed: Optional[int] = None
    ms: Optional[int] = 300
    stop: Optional[int] = None      # forward only: stop at this many cm from what is ahead

@app.post("/api/move")
def move(b: MoveIn):
    if planner.auto:
        raise HTTPException(409, "turn AUTO off first")
    return robot.move(b.dir.upper(), b.speed or cfg["SPEED"], b.ms or 300, b.stop)


@app.post("/api/stop")
def stop():
    planner.set_auto(False)
    robot.arm("stop")
    return robot.stop()


class ArmIn(BaseModel):
    action: str                # pick | home | down | up | open | close | set | stop
    lift: Optional[int] = None  # only for action = set (0..180)
    grip: Optional[int] = None

@app.post("/api/arm")
def arm(b: ArmIn):
    if planner.auto and b.action != "stop":
        raise HTTPException(409, "turn AUTO off first")
    return robot.arm(b.action, lift=b.lift, grip=b.grip)


CALIB_KEYS = {"lift_up", "lift_down", "grip_open", "grip_close", "step", "save"}

@app.get("/api/calib")
def get_calib():
    return robot.calib()

@app.post("/api/calib")
def set_calib(b: dict):
    if planner.auto:
        raise HTTPException(409, "turn AUTO off first")
    params = {k: v for k, v in b.items() if k in CALIB_KEYS}
    return robot.calib(params)


class CamIn(BaseModel):
    var: str       # framesize | vflip | hmirror | flash
    val: int

@app.post("/api/cam")
def cam_ctl(b: CamIn):
    try:
        r = requests.get(f"http://{cfg['CAM_IP']}/control", params={"var": b.var, "val": b.val}, timeout=2)
        return {"ok": r.ok}
    except Exception as e:
        raise HTTPException(502, str(e))


@app.get("/api/config")
def get_config():
    return {k: v for k, v in cfg.items() if k in EDITABLE}

@app.post("/api/config")
def set_config(b: dict):
    for k, v in b.items():
        if k in EDITABLE:
            cfg[k] = type(cfg[k])(v) if not isinstance(cfg[k], (bool, list)) else v
    return get_config()


# ---------------- camera range calibration ----------------
class RangeIn(BaseModel):
    cm: float          # real distance (cm) from the ultrasonic/gripper reference to the object

@app.get("/api/range")
def get_range():
    return {"points": range_map.points(), "calibrated": range_map.calibrated,
            "pick_ratio": round(range_map.ratio_for(cfg["PICK_CM"]), 3)}

@app.post("/api/range/record")
def record_range(b: RangeIn):
    """Put ONE plastic/paper object at b.cm in front of the sensor, centered, then call this."""
    ratios = []
    for _ in range(6):
        d = det.latest
        if d:
            t = det.best_target(d["dets"])
            if t:
                ratios.append(t["y2"] / d["h"])
        time.sleep(0.12)
    if len(ratios) < 3:
        raise HTTPException(400, "no plastic/paper target seen - place one in front of the camera")
    ratios.sort()
    ratio = ratios[len(ratios) // 2]
    range_map.record(ratio, b.cm)
    return get_range()

@app.post("/api/range/reset")
def reset_range():
    range_map.reset()
    return get_range()
