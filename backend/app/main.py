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
from .planner import Planner
from .robot import Robot

cam = CameraReader()
det = Detector(cam)
robot = Robot()
planner = Planner(cam, det, robot)


@asynccontextmanager
async def lifespan(app: FastAPI):
    cam.start(); det.start(); planner.start()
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


@app.get("/api/status")
def status():
    d = det.latest or {}
    return {
        "auto": planner.auto, "state": planner.state, "collected": planner.collected,
        "cam": {"online": cam.online, "fps": round(cam.fps, 1)},
        "ai": {"fps": round(det.fps, 1), "error": det.model_error,
               "detections": [{"label": x["label"], "conf": round(x["conf"], 2)} for x in d.get("dets", [])]},
        "robot": robot.status(),
        "logs": list(planner.logs),
    }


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

@app.post("/api/move")
def move(b: MoveIn):
    if planner.auto:
        raise HTTPException(409, "turn AUTO off first")
    return robot.move(b.dir.upper(), b.speed or cfg["SPEED"], b.ms or 300)


@app.post("/api/stop")
def stop():
    planner.set_auto(False)
    robot.arm("stop")
    return robot.stop()


class ArmIn(BaseModel):
    action: str    # pick | home | down | up | open | close

@app.post("/api/arm")
def arm(b: ArmIn):
    if planner.auto:
        raise HTTPException(409, "turn AUTO off first")
    return robot.arm(b.action)


class CamIn(BaseModel):
    var: str       # framesize | quality | vflip | hmirror | flash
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
