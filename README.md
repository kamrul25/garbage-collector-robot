# AI Garbage Collector (ESP32 + ESP32-CAM + Nano + FastAPI)

## 1. Folder Structure
```text
garbage-collector/
├── README.md
├── firmware/
│   ├── esp32_main/esp32_main.ino      # Main controller: WiFi API + Servo + HC-SR04 + Nano UART
│   ├── esp32_cam/esp32_cam.ino        # Camera stream (MJPEG)
│   └── arduino_nano/arduino_nano.ino  # 4WD motors via L293D shield
└── backend/
    ├── requirements.txt
    ├── models/best.pt                 # <- Place your Kaggle-trained model here
    └── app/
        ├── main.py                    # FastAPI + API endpoints
        ├── config.py                  # IP, threshold, speed (can be changed live)
        ├── camera.py                  # ESP32-CAM stream reader
        ├── detector.py                # PyTorch/YOLO inference + target selection
        ├── planner.py                 # Auto logic: search → align → approach → pick
        ├── robot.py                   # HTTP client for ESP32 main
        └── static/index.html          # Control panel
```

## 2. System Flow
```text
ESP32-CAM --MJPEG/WiFi--> Laptop (FastAPI + PyTorch)
                              │ detect (plastic/paper) → bbox → direction + distance
                              ▼  HTTP (WiFi)
                         ESP32 main ──UART (TX only)──> Nano ──> L293D ──> 4WD
                              └── HC-SR04 (front): ESP32 measures distance and stops the car itself
                              └──PWM──> 4x MG90S (lift x2, grip x2)
ESP32 main /status (chassis_busy, arm_busy) = "done signal" returned to backend
```

## 3. Power Design
Battery: 3x18650 in series = 11.1V (full 12.6V, cutoff 9V).
**You must use a 3S BMS (charge/discharge protection) + 5A fuse + main switch.**

```text
Battery 3S ─ fuse 5A ─ SWITCH ─┬─ Buck1 (6.5V) ──> L293D shield EXT_PWR (motors)
                               ├─ Buck2 (5.1V) ──> 4x MG90S servos (+1000uF 16V)
                               ├─ Buck3 (5.0V) ──> ESP32 DevKit VIN + HC-SR04 VCC
                               ├─ Buck4 (5.0V) ──> ESP32-CAM 5V (separate)
                               └─ Buck5 (5.0V) ──> Nano 5V pin + shield logic 5V
Connect all GNDs together (common ground).
```
**Supply 5V (not 3.5V) to both ESP32 boards:** The onboard 3.3V regulator requires ~4.5V+ at VIN. Supplying 3.5V causes brownouts when WiFi/camera turns on. Do not feed 3.5V directly into the 3.3V pin.

| Load | Typical | Peak |
|---|---|---|
| ESP32 DevKit (WiFi) | 0.15A | 0.5A |
| ESP32-CAM (stream) | 0.25A | 0.5A |
| Nano + shield logic | 0.05A | 0.1A |
| 4x MG90S | 0.1A | 2–2.5A |
| 4x TT Motors (6.5V) | 0.8A | 2.5A |

Average draw from battery ≈ 1–1.3A, peak ≈ 3–3.5A (at 11.1V). Runtime is ≈ 1.5–2 hours on 3000mAh cells.
**Rule for setting Buck converters:** Adjust the output voltage using a multimeter *before* connecting any loads (6.5V / 5.1V / 5.0V / 5.0V / 5.0V). LM2596 supports up to 3A; keep it cool or add heatsinks.

**1000µF/16V Capacitor:** Connect across Buck2 (servo) output (+ to +, − to −; double-check polarity). This prevents voltage drops when the servos activate.

## 4. Wiring
**ESP32 DevKit ↔ Nano (UART, one-way)**
| ESP32 | Nano |
|---|---|
| GPIO17 (TX2) | A0 (SoftSerial RX) |
| GND | GND |

**Leave Nano's TX (A1) disconnected.** ESP32 only sends movement commands; ESP32 itself decides when to stop. (Nano also ends each move on its own timer as a fail-safe, so the car stops even if ESP32 or WiFi hangs.)

**ESP32 ↔ HC-SR04** (Mount sensor at the front, below the camera, level with the ground)
| HC-SR04 | Connection |
|---|---|
| VCC | 5V — Buck3 output (same 5V rail as ESP32 VIN) |
| GND | Common GND with everything else |
| TRIG | ESP32 **GPIO25** (direct) |
| ECHO | **1kΩ** → Node → ESP32 **GPIO34**; from Node **2kΩ** → GND |

**The ECHO pin outputs 5V, while ESP32 only tolerates 3.3V — connecting without a voltage divider can burn out the ESP32.**
Divider math: 5V × 2k/(1k+2k) ≈ 3.3V. (Previously this 1k/2k pair was used for Nano→ESP32 UART; since that is no longer needed, it is reused for ECHO.)
Do not power the sensor's VCC/GND from the motor or servo Buck converters (causes electrical noise). Add a 100µF capacitor across VCC-GND if possible.
Wiring check: Open `http://<ESP32-IP>/dist` in your browser — wave your hand in front of the sensor to see the number change (999 = no echo).

**ESP32 ↔ Servos** (3.3V signal, power from Buck2)
| Servo | GPIO |
|---|---|
| Lift Left | 13 |
| Lift Right (mirrored) | 14 |
| Grip Left | 27 |
| Grip Right (mirrored) | 26 |

All servo red wires = Buck2 +, brown wires = GND (shared with ESP32 GND).

**Nano ↔ L293D Motor Shield (V1, 74HC595 type)** — Shield is Uno form-factor, connect to Nano via jumper wires:
D3, D4, D5, D6, D7, D8, D11, D12 → matching pin names on the shield; Nano 5V → shield 5V; GND → GND.
**Remove the PWR jumper** from the shield, and connect Buck1 (6.5V) to the `EXT_PWR` terminal.
Motors: Left = M1, M2 | Right = M3, M4 (if spinning backward, toggle `LEFT_INVERT`/`RIGHT_INVERT` in the Nano code).

**Warning:** Disconnect the 5V lines from Buck3 and Buck5 when uploading code to the Nano or ESP32 via USB.
ESP32-CAM: 5V/GND = Buck4 | Nano 5V = Buck5 | ESP32 VIN = Buck3 (use an MB programmer module for uploading to ESP32-CAM).

## 5. Setup Steps
1. **Arduino IDE:** Install the `AFMotor` library for Nano, and the `ESP32Servo` library for ESP32 main.
2. Enter your WiFi SSID and password in the `.ino` files and upload them. Check the Serial Monitor (115200 baud) to note the CAM IP and ROBOT IP (setting Static/Reserved IPs in your router is recommended).
3. **Backend:**
```bash
cd backend
pip install -r requirements.txt
export CAM_IP=192.168.0.50 ROBOT_IP=192.168.0.51     # Windows: set CAM_IP=...
uvicorn app.main:app --host 0.0.0.0 --port 8000
```
4. Open `http://localhost:8000` in your browser.
5. Download `best.pt` from Kaggle and place it in `backend/models/best.pt` (YOLOv8/YOLO11, class names `plastic`, `paper`). If using your own custom PyTorch model, only update `infer()` in `detector.py`.

## 6. Calibration (Important)
1. **Lift the wheels off the ground first** and test manual driving from the web panel to verify wheel directions.
2. **Gripper angles:** Test and adjust `LIFT_UP`, `LIFT_DOWN`, `GRIP_OPEN`, and `GRIP_CLOSE` from `esp32_main.ino` using the panel buttons.
3. **`PICK_CM` and camera-range calibration:** See Section 10 & 11 below (the old `PICK_Y` method is removed).
4. Tilt the camera downward at the front of the robot so the floor directly in front of the gripper is visible.
5. Test AUTO mode with a low `SPEED` first, and keep the **EMERGENCY STOP** button within reach.

## 7. How Servos Work (Simple Explanation)
- MG90S servos do not spin continuously; you send an **angle (0–180°)** and they move to and hold that position.
- Left and right servos are mounted facing each other, so the right servo is **mirrored**: `right_angle = 180 − left_angle`. The code handles this automatically.
- **Arm Lift (2 servos):** UP = 0°, DOWN = 120° → 120° total travel.
- **Gripper (2 servos):** OPEN = 30°, CLOSE (grab) = 90°.
- **Pick sequence:** UP+OPEN → DOWN → CLOSE(90°) → UP → OPEN (drop into bin) → Home.
- If the arm moves in the wrong direction (goes up instead of down), swap the `UP` and `DOWN` values.
- If a servo buzzes/hums at 0°, set `UP = 5–10°` and keep `DOWN = UP + 120`.
- Adjust live using the **Servo calibration** sliders in the web panel → test with the buttons → click **Save to ESP32** to store values in ESP32 flash memory (persists across reboots without reflashing).
- New API endpoints: `/arm?action=set&lift=120&grip=90` (direct angle control), `/calib` (read/write calibration).

## 8. IP Auto-Discovery
- Both ESP32 boards listen for `DISCOVER_DEVICES` on UDP port 4210 and reply with `ESP32_MAIN:<IP>` / `ESP32_CAM:<IP>`.
- If a device goes offline, the backend automatically scans the network and updates the IP (works seamlessly even if mobile hotspot IPs change).
- In the panel's **Devices** section, you can view current IPs, click "Scan network", or enter IPs manually.
- The laptop and both ESP32s must be on the same WiFi/hotspot. Allow Python through the Windows Firewall if it blocks UDP packets.

## 9. Camera (RHYX M21-45 / GC2145)
- Runs at RGB565 320x240; JPEG compression happens onboard, resulting in a lower framerate. `CAM_MODE=auto` tries `/stream` first and falls back to `/capture` polling if needed.
- Model specs: YOLO11n, classes `paper`, `plastic` (TACO dataset), `imgsz 640` — matches `TARGET_KEYWORDS`.

## 10. (Optional — Not Currently Installed) Ultrasonic Sensor HC-SR04
> `USE_ULTRASONIC = false` is set in the ESP32 firmware. Set it to `true` if you install the sensor; otherwise, leave it as-is and the system will run using camera-based distance (Section 11).

### Where the Sensor Connects
HC-SR04 connects to the **main ESP32** (Wiring Section 4). The ESP32 measures echoes via interrupts (non-blocking), polls every 50ms, keeps a median of 3 readings, and sends `S` (stop) directly to the Nano if two consecutive readings fall within the stop threshold while driving forward. The backend reads `dist_cm` via `/status`.

### How It Works
1. The camera detects a target and centers it (ALIGN).
2. The car stops and takes the median of 3 ultrasonic readings while also estimating distance from the camera bounding box (**camera range**).
3. Both readings are fused (`fuse`):
   - **agree** (roughly equal) → trusts the ultrasonic reading; ESP32 stops the car at `PICK_CM`.
   - **blocked** (sensor sees something much closer) → obstacle in front of target → backs up, turns away, and **restarts from scratch**.
   - **us_far / camonly** (sensor misses the target, such as flat paper on the floor) → approaches in small steps using camera distance.
4. Once within `PICK_CM ± PICK_TOL_CM`: if confidence ≥ `PICK_CONF`, it executes **PICK**; otherwise **SKIP**.
5. After either PICK or SKIP, the system executes RESET: clears the target, resets counters, and returns to SEARCH. On SKIP, it backs up, turns away, and ignores objects in that spot for `SKIP_COOLDOWN_S` seconds.
6. If nothing is found, it rotates 360° to scan; if `PATROL` is enabled, it drives forward safely (turning if clearance drops below `CLEAR_CM`).
7. While driving forward, the ESP32 enforces a hard stop if anything comes within `SAFE_CM` (15 cm).

### Calibration (In This Order)
1. **`CM_PER_S`:** Run manual Forward for 1000ms in an open area, measure the distance traveled in cm, and enter it into the `Car speed` slider.
2. **`PICK_CM`:** Place a bottle within the gripper's grasp; enter the displayed "Ultrasonic" reading into `Pick distance`.
3. **Camera range:** Center a bottle at 3–4 known distances (e.g., 15, 25, 40, 60 cm), type the ruler-measured distance from the sensor, and click **Record point**.
4. The red line on the video feed now marks the `PICK_CM` position.

### Limitations (Honest Assessment)
- HC-SR04 has a ~15° beam cone; soft, angled, or tiny objects may not return clean echoes, and flat objects below sensor height (like paper on the floor) are invisible to it—hence the camera-range fallback.
- Stopping is handled by ESP32 (not Nano), so if WiFi/ESP32 hangs, ultrasonic stopping won't trigger; the Nano's hardware timer fail-safe (max 1.2s per move) acts as backup.
- The sensor only faces forward; reversing and turning have no obstacle detection, so reverse moves (`BACK_MS`) are kept short.
- Without camera-range calibration, default values are rough estimates (marked "PLACEHOLDER" in the panel).
- After a SKIP, the robot may re-detect and retry the same object later.

## 11. Sensorless Mode: Distance & Direction from Video (Current Setup)
- ESP32-CAM only streams video; **the backend calculates distance and angle** on the laptop.
- **Distance:** Because the camera is fixed on the robot and trash lies on a flat floor, objects farther away appear higher in the frame. The bottom edge of the bounding box (`y2/H`) maps to centimeters via your calibration table (interpolated in `1/distance` space), independent of object size.
- **Direction:** Horizontal offset of the bounding box center from the image center maps to an angle (assumes `HFOV_DEG` = 62°; adjustable in the panel).
- The **Target** card and video overlay display values like `plastic 0.82 28cm R12` (`R`/`L` = degrees right/left). `>70` means farther than your furthest calibration point (lower bound only).
- The robot re-evaluates distance after every step (closed-loop), naturally correcting small movement errors.

### Calibration (One-Time, With Camera Firmly Mounted)
1. Secure the camera tightly with tape or glue so it cannot shift; use V-flip/Mirror in the panel if the image is inverted.
2. Place a ruler on a flat floor. Center a bottle at 10, 15, 20, 30, and 40 cm (measured from the front bumper/gripper reference) and click **Record point** at each distance.
3. Set `Pick distance` to the exact distance where your gripper can grab the bottle (verify manually).
4. Measure `Car speed (cm/s)` by running manual Forward for 1000ms and measuring how far it travels.
5. Keep `PATROL` disabled (driving forward blindly without an obstacle sensor is unsafe).

## 12. WiFi Saving, mDNS, and Auto-Reconnect (No Reflashing Needed)
- **Both ESP32 boards** include `wifi_manager.h` (keep it beside the `.ino` file in the sketch folder when uploading).
- The last 2 WiFi networks are saved in flash alongside the hardcoded default (`oppoA6x`), connecting to the strongest signal on boot.
- If none are found, the boards launch their own access points: **GC-MAIN-SETUP** / **GC-CAM-SETUP** (password: `gc12345678`). Connect via phone/laptop, open `http://192.168.4.1`, enter your SSID and password, and click Save to reboot and connect. If nobody connects within 3 minutes, it reboots to retry saved networks (useful if your hotspot starts late).
- Automatically reconnects if WiFi drops during operation; reboots if disconnected for 90 seconds.
- **mDNS:** Accessible via `http://gc-main.local` and `http://gc-cam.local`. Backend discovery order: UDP scan → mDNS → Manual IP (panel).
- To add WiFi credentials while already connected: visit `http://gc-main.local/wifi?ssid=NAME&pass=PASSWORD`.
- Because phone hotspots sometimes block device-to-device multicast/UDP, all three discovery methods are supported.
- No changes are needed to the Uno/Nano code or wiring.

## 13. Instructor Notes: Features, Limitations, and Demo Tips

### Features
- Wireless AI-driven robot: ESP32-CAM → Laptop (YOLO11n: `plastic`/`paper`) → Commands → ESP32 → Uno/Nano (4WD) + 4-servo gripper.
- Monocular **distance and angle estimation** from video using camera geometry and floor calibration.
- Full autonomous loop: Search → Align → Approach → PICK/SKIP decision → Pick up → Deposit in bin → Reset.
- Smart filtering: Evaluates detection confidence and reachability before attempting a pickup.
- FastAPI Web Control Panel: Live video feed, bounding boxes with distance/angle overlays, manual/auto modes, live servo calibration, parameter tuning, logs, and emergency stop.
- Reliability features: Auto IP discovery, flash-saved WiFi + captive portal, mDNS, watchdog timers, and timed fail-safe motor commands.
- Concurrent architecture: Camera capture, AI inference, chassis movement, and gripper control run in separate threads/state machines.

### Limitations (For Transparent Evaluation)
- **Camera-only ranging:** Requires calibration, assumes a flat floor and rigid camera mount, loses accuracy at longer distances, and is sensitive to lighting changes.
- **No obstacle avoidance:** Without a distance sensor installed, it must operate on open, clear floors (HC-SR04/ToF support is built into the code for future upgrades).
- **No grasp feedback or wheel encoders:** Cannot verify if an object was successfully gripped and relies on short closed-loop steps rather than odometry.
- **Dataset constraints:** Trained on a small subset of TACO (2 classes only), so false positives can occur; camera resolution is 320×240 at a low framerate.
- **Latency & payload:** ~0.3–0.5s WiFi latency requires slow, step-by-step movement; AI runs off-board on a laptop; battery lasts ~1.5–2 hours; L293D/MG90S hardware is suited only for small, lightweight trash.
- **Stateless navigation:** Tracks one target at a time with no spatial mapping or memory.

### Demo Recommendations
1. Use a flat, empty, solid-colored floor with bright, even lighting and no surrounding clutter. Complete calibration beforehand.
2. Show the live video feed and **Target** card on the panel (demonstrating real-time distance and angle updates).
3. Demonstrate manual driving and gripper controls first, then place a single bottle ~30–40 cm away and run **AUTO** mode at low speed.
4. Keep the **Emergency Stop** button ready at all times.