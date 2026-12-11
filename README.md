# Wearable Fall Detection System (VIP Embedded Systems — Fall 2026)

A prototype wrist-worn fall detection system designed for older adults (65+) to detect potential falls, trigger a local vibration alert, and stream accelerometer data and fall alerts over Bluetooth Low Energy (BLE). Built by a 4-person team (Saranika Chakraborty, Julie Hum, Clarice Kuang, Katelyn Louie) for Fall 2026 VIP Embedded Systems using an **Arduino Nano 33 BLE Rev2** (with its onboard BMI270 IMU), a PWM-driven vibration motor, and a Python BLE data logger. Currently, the vibration motor is attached to the Arduino Nano through a breadboard, making it unsuitable to be wrist-worn because of its size. Future work on this project involves creating a PCB for a more compact size (wrist-fitting).

Advisor: Professor Stella Banou

---

## Repository Contents

* **`fall_detection_ble.ino`** — Runs on the Arduino Nano 33 BLE Rev2 to read 3-axis accelerometer data, evaluate a finite state machine (FSM) fall-detection algorithm, drive a vibration alert pattern, and expose BLE characteristics
* **`sensor_receiver.py`** — Runs on a host computer using `bleak` to scan for the `MySensor` BLE peripheral, subscribe to acceleration and fall notifications, log samples to `sensor_data.csv`, and print fall alerts

---

## How the Code Works

### 1. Arduino Firmware (`fall_detection_ble.ino`)

* **BLE GATT Server Setup**
  * Advertises as `"MySensor"` under service UUID `19B10000-E8F2-537E-4F6C-D104768A1214`.
  * **`dataChar` (`19B10001-...`)**: Read + Notify characteristic sending a packed 16-byte `Sample` struct (`uint32_t t_ms` + three `float` values `ax`, `ay`, `az`) roughly every `20 ms` (`SEND_INTERVAL_MS` / ~50 Hz) while connected
  * **`fallChar` (`19B10002-...`)**: Read + Notify byte characteristic initialized to `0` and set to `1` when a fall is confirmed.

* **Fall Detection State Machine (`updateFallDetection`)**
  * Tracks three states: `IDLE`, `CHECKING`, and `FALL_DETECTED`.
  * **`IDLE`**: Monitors optional low-g freefall (`< FREEFALL_G`, `0.5 g`), updates a low-pass gravity reference vector (`gRef`) when acceleration magnitude is near `1.0 g`, and transitions to `CHECKING` when acceleration magnitude exceeds `IMPACT_G` (`2.5 g`) with a valid reference
  * **`CHECKING`**: Waits through a settling window (`SETTLE_MS = 1000 ms`) to let post-impact bounce subside, then observes motion over `STILL_MS` (`2000 ms`), counting samples where `|mag - 1.0| > MOTION_BAND_G` (`0.35 g`). If the moving fraction is at or below `MAX_MOTION_FRAC` (`0.15`), it transitions to `FALL_DETECTED`
  * **`FALL_DETECTED`**: Latches the fall state (without an automatic timed reset), stops streaming new acceleration samples, writes `1` to `fallChar`, and starts the vibration alert

* **Non-Blocking Vibration Alert (`startMotorAlert` / `updateMotorAlert`)**
  * Uses `millis()` timing and PWM (`analogWrite`) on `motorPin` (pin `9`) to pulse the vibration motor (`MOTOR_PULSES = 4`, `MOTOR_ON_MS = 800 ms`, `MOTOR_OFF_MS = 300 ms`) without blocking `BLE.poll()`

---

### 2. Python BLE Receiver (`sensor_receiver.py`)

* **Async BLE Connection (`asyncio` + `BleakScanner` / `BleakClient`)**
  * Scans for a BLE device named `"MySensor"` with a `30.0`-second timeout and connects as a BLE central client
  * Subscribes to notifications on both `DATA_UUID` and `FALL_UUID` and keeps the event loop running until interrupted (`Ctrl+C`)

* **Notification Callbacks & CSV Logging**
  * **`on_data`**: Validates that incoming payloads are 16 bytes, unpacks `<Ifff` (`t`, `ax`, `ay`, `az`), appends `[pc_time, arduino_ms, ax, ay, az]` to `sensor_data.csv`, and prints a live readout to stdout
  * **`on_fall`**: Prints an alert (`!!! FALL FLAG = ...`) whenever a fall notification byte is received
  * Cleans up by closing `sensor_data.csv` in a `finally` block

---

## Quick Setup & Usage

1. **Arduino**
   * Install the `Arduino_BMI270_BMM150` and `ArduinoBLE` libraries in the Arduino IDE
   * Flash the sketch to the Arduino Nano 33 BLE Rev2 (with the vibration circuit wired to pin `9` if testing alerts)
2. **Python**
   * Install `bleak`:
     ```bash
     pip install bleak
     ```
   * Run the receiver while the Arduino is advertising:
     ```bash
     python sensor_receiver.py
     ```
   * Recorded samples are saved to `sensor_data.csv` in the working directory

---

## Limitations & Next Steps

* **Threshold & False-Positive Tuning**: Thresholds (`IMPACT_G`, `MOTION_BAND_G`, `MAX_MOTION_FRAC`, timing windows) are heuristic and need further testing against varied simulated falls and everyday movements (sitting down fast, dropping objects, etc.)
* **Orientation & Additional Sensors**: Gyroscope/orientation filtering (e.g., complementary or Madgwick/Kalman filtering), impact-location estimation, a manual reset/false-alarm button, and heart-rate sensing (`MAX30102`)were explored in project planning/notes rather than finalized in these two files.
* **Wearability**: The current 3D-printed enclosure is designed for the protection of electronic components. Further development includes minimizing the space taken up by the cables with a PCB design, and designing the enclosure for wearability.

