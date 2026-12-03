# AI Garbage Collector (ESP32 + ESP32-CAM + Nano + FastAPI)

## ১. ফোল্ডার স্ট্রাকচার
```
garbage-collector/
├── README.md
├── firmware/
│   ├── esp32_main/esp32_main.ino      # মেইন কন্ট্রোলার: WiFi API + সার্ভো + Nano UART
│   ├── esp32_cam/esp32_cam.ino        # ক্যামেরা স্ট্রিম (MJPEG)
│   └── arduino_nano/arduino_nano.ino  # L293D শিল্ড দিয়ে 4WD মোটর
└── backend/
    ├── requirements.txt
    ├── models/best.pt                 # <- Kaggle-এ ট্রেন করা মডেল এখানে রাখবেন
    └── app/
        ├── main.py      # FastAPI + API endpoints
        ├── config.py    # IP, threshold, speed (লাইভ বদলানো যায়)
        ├── camera.py    # ESP32-CAM stream reader
        ├── detector.py  # PyTorch/YOLO inference + টার্গেট বাছাই
        ├── planner.py   # অটো লজিক: search → align → approach → pick
        ├── robot.py     # ESP32 main-এর HTTP client
        └── static/index.html   # কন্ট্রোল প্যানেল
```

## ২. সিস্টেম ফ্লো
```
ESP32-CAM --MJPEG/WiFi--> Laptop (FastAPI + PyTorch)
                              │ detect (plastic/paper) → bbox → দিক+দূরত্ব
                              ▼  HTTP (WiFi)
                         ESP32 main ──UART──> Nano ──> L293D ──> 4WD
                              └──PWM──> 4x MG90S (lift x2, grip x2)
ESP32 main /status (chassis_busy, arm_busy) = "done signal" ব্যাকএন্ডে ফেরত
```

## ৩. পাওয়ার ডিজাইন
ব্যাটারি: 3x18650 সিরিজ = 11.1V (পূর্ণ 12.6V, কাটঅফ 9V)।
**অবশ্যই 3S BMS (চার্জ/ডিসচার্জ প্রটেকশন) + 5A ফিউজ + মেইন সুইচ ব্যবহার করুন।**

```
Battery 3S ─ fuse 5A ─ SWITCH ─┬─ Buck1 (6.5V) ──> L293D shield EXT_PWR (মোটর)
                               ├─ Buck2 (5.1V) ──> 4x MG90S সার্ভো  (+1000uF 16V)
                               ├─ Buck3 (5.0V) ──> ESP32 DevKit VIN  +  Nano 5V pin
                               └─ Buck4 (5.0V) ──> ESP32-CAM 5V (আলাদা, brownout এড়াতে)
সব GND একসাথে (common ground)।
```
| লোড | টিপিক্যাল | পিক |
|---|---|---|
| ESP32 DevKit (WiFi) | 0.15A | 0.5A |
| ESP32-CAM (stream) | 0.25A | 0.5A |
| Nano + shield logic | 0.05A | 0.1A |
| 4x MG90S | 0.1A | 2–2.5A |
| 4x TT মোটর (6.5V) | 0.8A | 2.5A |
ব্যাটারি থেকে গড় ≈ 1–1.3A, পিক ≈ 3–3.5A (11.1V)। 3000mAh সেলে ≈ ১.৫–২ ঘণ্টা।
**Buck সেট করার নিয়ম:** লোড লাগানোর আগে মাল্টিমিটারে আউটপুট ভোল্টেজ সেট করুন (6.5 / 5.1 / 5.0 / 5.0)।
LM2596 3A পর্যন্ত, হিটসিংক/ঠান্ডা রাখুন।

**১০০০µF/16V ক্যাপাসিটর:** Buck2 (সার্ভো) আউটপুটে + কে +, − কে − (পোলারিটি ঠিক রাখুন)।
সার্ভো চালু হলে ভোল্টেজ ড্রপ থামায়।

## ৪. ওয়্যারিং
**ESP32 DevKit ↔ Nano (UART, লেভেল শিফট রেজিস্টর দিয়ে)**
| ESP32 | Nano |
|---|---|
| GPIO17 (TX2) | A0 (SoftSerial RX) |
| GPIO16 (RX2) | A1 (TX) → **1kΩ** → নোড → **2kΩ** → GND (নোড থেকে GPIO16) |
| GND | GND |
(Nano 5V আউটপুট 1k+2k ডিভাইডারে ≈ 3.3V হয়ে ESP32-এ ঢোকে।)

**ESP32 ↔ সার্ভো** (সিগন্যাল 3.3V, পাওয়ার Buck2 থেকে)
| সার্ভো | GPIO |
|---|---|
| Lift বাম | 13 |
| Lift ডান (mirror) | 14 |
| Grip বাম | 27 |
| Grip ডান (mirror) | 26 |
সব সার্ভোর লাল = Buck2 +, বাদামী = GND (ESP32 GND-এর সাথে কমন)।

**Nano ↔ L293D Motor Shield (V1, 74HC595 টাইপ)** — শিল্ড Uno ফর্ম, Nano-তে জাম্পার দিয়ে:
D3, D4, D5, D6, D7, D8, D11, D12 → শিল্ডের একই নামের পিন; Nano 5V → শিল্ড 5V; GND → GND।
শিল্ডের **PWR জাম্পার খুলে ফেলুন**, Buck1 (6.5V) যাবে EXT_PWR টার্মিনালে।
মোটর: বাম = M1, M2 | ডান = M3, M4 (উল্টো ঘুরলে Nano কোডে LEFT_INVERT/RIGHT_INVERT বদলান)।

**সতর্কতা:** Nano/ESP32-এ USB দিয়ে কোড আপলোডের সময় Buck3 থেকে 5V খুলে রাখুন।
ESP32-CAM: 5V/GND = Buck4 (আপলোডের জন্য MB মডিউল)।

## ৫. সেটআপ ধাপ
1. Arduino IDE: NFirst  install all the necessary libriary from IDE libriary section for each micro-controller after opening each file
2. তিনটি .ino-তে 2.4GHz WiFi নাম/পাসওয়ার্ড দিন, আপলোড করুন। Upload the each  .ino code into each specific micro-controller . After successfully uploading the code then  Serial Monitor (115200) থেকে CAM (ESP32-CAM) IP ও ROBOT (Main ESP32) IP দেখুন (রাউটারে Static/Reserved IP দিলে ভালো)।
3. Backend: 
```
cd backend

Open the config.py file and set CAM IP and ESP32 IP

Must have to create a python virtual environment and active it based on your OS(windows/Linux). Then do the below task.

pip install -r requirements.txt

uvicorn app.main:app --host 0.0.0.0 --port 8000
```
4. ব্রাউজারে `http://localhost:8000`।
5. Kaggle থেকে `best.pt` নামিয়ে `backend/models/best.pt`-এ রাখুন (YOLOv8, ক্লাস নাম `plastic`, `paper`)।
   নিজের কাস্টম PyTorch মডেল হলে শুধু `detector.py`-র `infer()` বদলান।

## ৬. ক্যালিব্রেশন (গুরুত্বপূর্ণ)
1. **প্রথমে চাকা তুলে রেখে** প্যানেল থেকে ম্যানুয়ালি চালিয়ে দিক ঠিক করুন।
2. গ্রিপারের কোণ: `esp32_main.ino`-র `LIFT_UP/LIFT_DOWN/GRIP_OPEN/GRIP_CLOSE` প্যানেলের বাটন দিয়ে টেস্ট করে ঠিক করুন।
3. `PICK_Y` (লাল লাইন): অবজেক্ট গ্রিপারের নিচে এলে তার bbox-এর নিচের প্রান্ত যেখানে থাকে সেখানে সেট করুন।
4. ক্যামেরা রোবটের সামনে নিচের দিকে ঝুঁকিয়ে লাগান যাতে গ্রিপারের সামনের মেঝে দেখা যায়।
5. প্রথমে AUTO-তে কম SPEED দিয়ে টেস্ট করুন, EMERGENCY STOP হাতের কাছে রাখুন।
