"""
Finds the ESP32 boards automatically (their IP changes on a phone hotspot).
Firmware answers the UDP broadcast "DISCOVER_DEVICES" (port 4210) with
"ESP32_MAIN:<ip>" or "ESP32_CAM:<ip>".  The IP is written into cfg live.
"""
import re
import socket
import threading
import time

from .config import cfg

PORT = 4210
MSG = b"DISCOVER_DEVICES"
KEYS = {"ESP32_MAIN": "ROBOT_IP", "ESP32_CAM": "CAM_IP"}
MDNS_NAMES = {"ESP32_MAIN": "gc-main.local", "ESP32_CAM": "gc-cam.local"}   # set in the firmware (ESPmDNS)
IP_RE = re.compile(r"\d{1,3}(\.\d{1,3}){3}")


def local_ips():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ips.add(s.getsockname()[0])
        s.close()
    except Exception:
        pass
    try:
        ips.update(socket.gethostbyname_ex(socket.gethostname())[2])
    except Exception:
        pass
    return [i for i in ips if not i.startswith("127.") and not i.startswith("169.254.")]


def resolve_mdns(name, timeout=1.5):
    """Resolve <name>.local with a hard timeout (the OS resolver itself can hang for seconds)."""
    out = {}

    def work():
        try:
            out["ip"] = socket.gethostbyname(name)
        except Exception:
            pass

    t = threading.Thread(target=work, daemon=True)
    t.start()
    t.join(timeout)
    ip = out.get("ip")
    return ip if ip and IP_RE.fullmatch(ip) and not ip.startswith("127.") else None


class Discovery:
    def __init__(self, cam, robot, log=print):
        self.cam, self.robot, self.log = cam, robot, log
        self.found = {}          # id -> ip (last scan)
        self.last_scan = 0.0
        self._lock = threading.Lock()

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def scan_once(self, wait=1.6):
        found = {}
        for ip in local_ips() or ["0.0.0.0"]:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.settimeout(0.2)
            try:
                sock.bind((ip, 0))      # send from this adapter (Windows: many adapters)
            except OSError:
                sock.close()
                continue
            targets = ["255.255.255.255"]
            if ip != "0.0.0.0":
                targets.append(".".join(ip.split(".")[:3] + ["255"]))
            start = time.time()
            sent_twice = False
            for t in targets:
                try:
                    sock.sendto(MSG, (t, PORT))
                except OSError:
                    pass
            while time.time() - start < wait:
                if not sent_twice and time.time() - start > wait / 2:   # UDP can drop: resend once
                    sent_twice = True
                    for t in targets:
                        try:
                            sock.sendto(MSG, (t, PORT))
                        except OSError:
                            pass
                try:
                    data, _ = sock.recvfrom(128)
                except socket.timeout:
                    continue
                except OSError:
                    break
                txt = data.decode(errors="ignore").strip()
                if ":" in txt:
                    did, dip = txt.split(":", 1)
                    if did in KEYS and IP_RE.fullmatch(dip.strip()):
                        found[did] = dip.strip()
            sock.close()
        return found

    def scan_and_apply(self):
        with self._lock:
            found = self.scan_once()
            for did, host in MDNS_NAMES.items():        # second chance: mDNS (works when UDP broadcast is blocked)
                if did not in found:
                    ip = resolve_mdns(host)
                    if ip:
                        found[did] = ip
            self.last_scan = time.time()
            self.found = found
            for did, ip in found.items():
                key = KEYS[did]
                if cfg[key] != ip:
                    self.log(f"{did} found at {ip} (was {cfg[key]})")
                    cfg[key] = ip
            return found

    def _loop(self):
        while True:
            time.sleep(3)
            if not cfg["AUTO_DISCOVER"]:
                continue
            stale = time.time() - self.last_scan > 60
            if (not self.cam.online) or (not self.robot.online) or stale:
                try:
                    self.scan_and_apply()
                except Exception as e:
                    self.log(f"discovery error: {e}")
