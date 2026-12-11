# AI Garbage Collector Robot

An autonomous, wireless AI-powered garbage collection robot that uses computer vision (YOLO11n) to detect, localize, approach, and pick up waste (`plastic` and `paper`) via a web-based control dashboard.

## 1. System Data Flow

```
[ESP32-CAM] ──(MJPEG Stream by WiFi)──> [Laptop: FastAPI + YOLO11n]
                                              │ Detects plastic/paper -> Calculates angle & distance
                                              ▼ HTTP Commands (WiFi)
                                        [ESP32 Main] ──(UART TX2)──> [Arduino Nano] ──> [L293D] ──> [4WD Motors]
                                              │
                                              └──(PWM)──> [4x MG90S Servos: 2x Lift, 2x Grip]

```

1. **Vision:** The `ESP32-CAM` streams live video over WiFi to the host laptop.

2. **AI & Localization:** The FastAPI backend runs YOLO11n inference to detect target objects (`plastic` or `paper`) and estimates their real-world distance (cm) and angle (degrees) using monocular camera geometry.

3. **Actuation:** Based on the target's position, the backend sends HTTP movement and gripper commands to `ESP32 Main`, which controls the 4-servo robotic arm directly and forwards drive commands (`F`, `B`, `L`, `R`, `S`) via UART to the `Arduino Nano`.

## 2. Software & Computer Requirements

* **Operating System:** Windows 10/11, Linux (Ubuntu 20.04+), or macOS.

* **Python:** Version **3.12**  (64-bit).

* **Processor  and GPU:** Multi-core CPU (Intel Core i5 / AMD Ryzen 5 or higher recommended for smooth real-time YOLO inference), a dedicated NVIDIA GPU is good option.

* **Network:** WiFi adapter connected to the exact same router or mobile hotspot configured in your `main.cpp` firmware files.

* **Browser:** Modern web browser (Google Chrome, Microsoft Edge, or Firefox).

* **Pre-trained Model:** Place your trained YOLOv8/YOLO11 weights file (`best.pt`) inside the `backend/models/` directory.

## 3. Install & Run the Python Backend

1. **Connect to WiFi:** Ensure your laptop/PC is connected to the same WiFi network (SSID) hardcoded in your ESP32 `main.cpp` firmware files, and power on the robot.

2. **Verify Model File:** Confirm that `best.pt` is located at:

   ```
   garbage-collector/backend/models/best.pt
   
   ```

3. **Install Dependencies:** Open a terminal/command prompt, navigate to the `backend` folder, and install the required Python packages:

   ```
   cd garbage-collector/backend
   
   # create virtual enviroment base on your OS and activate it then run the pip command. For windows

   python -m venv venv

   .\venv\Scripts\Activate.ps1  # only work on termianl

   pip install -r requirements.txt
   
   ```

5. **Start the FastAPI Server:** Run the following command to launch the backend server:

   ```
   uvicorn app.main:app --host 0.0.0.0 --port 8000
   
   ```

   *(Note: If a Windows Defender Firewall prompt appears, allow Python access on both Private and Public networks so the backend can communicate with the ESP32 boards.)*

## 4. Open the Web Control Panel

1. Open your web browser and navigate to:

   ```
   http://localhost:8000
   
   ```

2. **Connect Your Devices:**

   * Because your `main.cpp` firmware uses a fixed WiFi connection, both boards will connect directly to your router/hotspot upon boot.

   * Check the **Devices** section at the top of the dashboard:

     * **Automatic Discovery:** The backend listens for UDP broadcasts (`port 4210`) or mDNS (`gc-main.local` / `gc-cam.local`) to automatically populate the IPs.

     * **Manual Entry (Recommended for Mobile Hotspots):** If your hotspot blocks device-to-device broadcasts, click **Scan Network** or check your router/hotspot's **Connected Devices** list, type the assigned IP addresses for `ESP32 Main` and `ESP32-CAM` into the dashboard fields, and click **Connect / Save**.

   * Once connected, the status indicators turn green and the live camera feed appears.

## 5. Calibration & Operating Instructions

Perform these quick calibration steps once before running autonomous collection:

1. **Verify Camera Orientation:**

   * Ensure the `ESP32-CAM` is mounted firmly pointing slightly downward so the floor directly in front of the gripper is visible.

   * If the video feed appears upside down or mirrored, toggle **V-Flip** or **Mirror** on the web dashboard.

2. **Test Manual Drive (Wheels Elevated):**

   * Prop the robot chassis up so the wheels are off the floor.

   * Use the manual directional controls (**Forward**, **Reverse**, **Left**, **Right**) on the dashboard to verify that all four wheels spin in the correct direction.

3. **Calibrate Gripper & Arm Servos:**

   * Use the **Servo Calibration** sliders on the dashboard to test and fine-tune the four angles: `LIFT_UP`, `LIFT_DOWN`, `GRIP_OPEN`, and `GRIP_CLOSE`.

   * Make sure the gripper opens wide enough to clear a bottle/paper and closes firmly without making the servos buzz or strain.

   * Click **Save to ESP32** to store these angles permanently in flash memory.

4. **Calibrate Camera Distance:**

   * Place a ruler flat on the floor extending straight out from the front of the gripper.

   * Place a plastic bottle centered in the camera frame at **10 cm, 15 cm, 20 cm, 30 cm, and 40 cm**.

   * At each distance, enter the exact distance (in cm) into the calibration box on the dashboard and click **Record Point**.

5. **Set Pick Distance & Drive Speed:**

   * **Pick Distance:** Measure the exact distance (in cm) where the lowered gripper can comfortably grasp an object and enter this value in the `Pick distance` setting.

   * **Car Speed (cm/s):** Run a 1000 ms manual forward test on a flat floor, measure how many centimeters the robot traveled, and update `Car speed (cm/s)`.

## 6. Autonomous Mode

1. **Prepare the Environment:** Place the robot on a flat, well-lit, clutter-free floor with a target item (`plastic` bottle/cup or crumpled `paper`) placed roughly **30–60 cm** ahead.

2. **Safety First:** Keep your mouse cursor ready over the red **EMERGENCY STOP** button on the dashboard.

3. **Start Autonomous Collection:** Click **AUTO START**. The robot will execute the following closed-loop cycle:

   * **SEARCH:** Rotates in small steps to scan the area until a `plastic` or `paper` target is detected.

   * **ALIGN:** Turns left or right to center the detected object horizontally in the camera frame.

   * **APPROACH:** Moves forward in short, controlled steps, recalculating distance after every move.

   * **PICK:** Stops at the calibrated `Pick distance`, lowers the arm, closes the gripper, lifts the object, and deposits it into the onboard bin.

   * **RESET:** Returns the arm to the home position and resumes searching.

## 7. Troubleshooting

* **Live video stream does not appear:**

  * Verify that the `ESP32-CAM` IP address is entered correctly in the **Devices** panel and that both the laptop and camera are on the same WiFi network.

  * If your WiFi network restricts continuous MJPEG streaming, the backend will automatically switch to `/capture` frame-polling mode.

* **Devices are not detected automatically:**

  * Smartphone hotspots often enable **AP Isolation** (client isolation), which blocks UDP discovery packets. Check your hotspot's connected device list for the ESP32 IPs and enter them manually in the dashboard.

* **ESP32 disconnects or reboots when moving motors or servos:**

  * This indicates a voltage drop (brownout). Ensure the motor power (Buck 1) and servo power (Buck 2) are isolated from the ESP32 5V supply, and confirm the `1000µF` capacitor is connected across the servo power rails.

* **Robot stops short or overshoots the target object:**

  * Re-check that the camera angle has not shifted, then re-record the 5 distance calibration points (`10, 15, 20, 30, 40 cm`) on a flat surface.