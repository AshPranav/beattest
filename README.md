# beattest — ESP32-C3 Beat Saber Motion Controller

A custom wireless motion controller system for Beat Saber built on the **ESP32-C3**, using 3 IMU sensors (2× BMI160 via SPI + 1× MPU6050 via I2C) with Madgwick sensor fusion and ESP-NOW wireless streaming.

---

## Table of Contents

1. [How It Works](#1-how-it-works)
2. [Project Structure](#2-project-structure)
3. [Hardware](#3-hardware)
4. [One-Time Windows Host Setup](#4-one-time-windows-host-setup)
5. [One-Time WSL Setup](#5-one-time-wsl-setup)
6. [Clone & Build](#6-clone--build)
7. [Flash & Monitor](#7-flash--monitor)
8. [Daily Development Loop](#8-daily-development-loop)
9. [Managing Two Boards at Once](#9-managing-two-boards-at-once)
10. [Architecture & Code Layout](#10-architecture--code-layout)
11. [Configuration Reference](#11-configuration-reference)
12. [Troubleshooting](#12-troubleshooting)

---

## 1. How It Works

```
[ BMI160 #1 (SPI) ]──┐
[ BMI160 #2 (SPI) ]──┤─► imu.c ──► fusion.c (Madgwick) ──► radio.c (ESP-NOW) ──► Receiver ESP32-C3 ──► PC / Beat Saber
[ MPU6050  (I2C)  ]──┘
                                     ▲
                              [ Button GPIO ]
```

1. **`imu.c`** reads raw accelerometer + gyroscope data from all 3 sensors at ~50 Hz.
2. **`fusion.c`** runs a Madgwick filter per sensor to produce a quaternion orientation `(q0, q1, q2, q3)` and removes gravity to give linear acceleration in `m/s²`.
3. **`radio.c`** packs all 3 sensors' quaternions + linear accel + a button state + a sequence number into a 92-byte `multi_sensor_packet_t` and fires it over **ESP-NOW** to a paired receiver board.
4. The receiver board (another ESP32-C3) forwards data to the PC via USB serial, where a Python script feeds it into Blender or the Beat Saber driver.

> **No magnetometer:** This is a 6-axis system (accel + gyro only). Yaw will slowly drift over long sessions — this is a known limitation addressed by recalibration or future mag sensor addition.

---

## 2. Project Structure

```
beattest/
├── CMakeLists.txt          # ESP-IDF project root (don't edit this)
├── sdkconfig               # Board-generated config (committed after first setup)
├── sdkconfig.old           # Backup of previous sdkconfig (auto-generated)
├── .gitignore              # Excludes build/ and other generated files
├── blender/
│   └── test.blend          # Blender file for visualising quaternion output
└── main/
    ├── CMakeLists.txt      # Component registration — add new .c files here
    ├── config.h            # All GPIO pin assignments and tuning constants
    ├── imu.h / imu.c       # Sensor init + raw read (SPI: BMI160, I2C: MPU6050)
    ├── fusion.h / fusion.c # Madgwick sensor fusion + linear accel extraction
    ├── radio.h / radio.c   # ESP-NOW init, packet struct, TX with semaphore
    └── main.c              # App entry: calibration loop, 50 Hz main loop
```

> **Note:** `build/` is git-ignored. Never commit it. Always run `idf.py` from `beattest/` (the folder containing the root `CMakeLists.txt`), not from inside `main/`.

---

## 3. Hardware

| Part | Count | Interface |
| :--- | :---: | :--- |
| ESP32-C3 dev board (sender) | 1 | — |
| ESP32-C3 dev board (receiver) | 1 | — |
| BMI160 IMU module | 2 | SPI (shared bus, separate CS pins) |
| MPU6050 IMU module | 1 | I2C |
| Tactile push button | 1 | GPIO with internal pull-up |

**Default pin assignments** (change in `main/config.h`):

| Signal | GPIO |
| :--- | :--- |
| BMI SPI MOSI | 6 |
| BMI SPI MISO | 5 |
| BMI SPI SCLK | 4 |
| BMI160 #1 CS | 10 |
| BMI160 #2 CS | 3 |
| MPU6050 SDA | 8 |
| MPU6050 SCL | 9 |
| Button | 7 |

**Receiver MAC address:** Set `receiver_mac[]` in `main/config.h` to match your receiver board's Wi-Fi MAC.

---

## 4. One-Time Windows Host Setup

> **Terminal:** Windows PowerShell — Run as Administrator

### 4.1 Install / Fix `winget`

If PowerShell says `winget: The term 'winget' is not recognized`:

```powershell
Invoke-WebRequest -Uri "https://github.com/microsoft/winget-cli/releases/latest/download/Microsoft.DesktopAppInstaller_8wekyb3d8bbwe.msixbundle" -OutFile "$env:TEMP\winget.msixbundle"
Add-AppxPackage -Path "$env:TEMP\winget.msixbundle"
$env:PATH += ";$env:LOCALAPPDATA\Microsoft\WindowsApps"
```

> Ignore dependency errors mentioning `YourPhone` or `WindowsAppRuntime` higher versions.

### 4.2 Install `usbipd-win`

```powershell
winget install --interactive --exact dorssel.usbipd-win
```

If `usbipd` is still not found after install, reload environment variables without closing the window:

```powershell
$env:PATH = [System.Environment]::GetEnvironmentVariable("Path","Machine") + ";" + [System.Environment]::GetEnvironmentVariable("Path","User")
```

---

## 5. One-Time WSL Setup

> **Terminal:** Ubuntu (WSL)

### 5.1 Install Linux Dependencies & `eim-cli`

```bash
sudo apt update
sudo apt install -y git wget flex bison gperf python3 python3-pip python3-venv \
  python3-setuptools cmake ninja-build ccache libffi-dev libssl-dev dfu-util
echo "deb [trusted=yes] https://dl.espressif.com/dl/eim/apt/ stable main" | sudo tee /etc/apt/sources.list.d/espressif.list
sudo apt update
sudo apt install -y eim-cli
```

### 5.2 Install ESP-IDF

```bash
eim install
```

This installs ESP-IDF and all toolchains into `~/.espressif`.

### 5.3 Grant USB Serial Permissions

```bash
sudo usermod -a -G dialout $USER
```

Then apply the group change by shutting down WSL from **PowerShell (Admin)**:

```powershell
wsl --shutdown
```

Reopen your Ubuntu terminal and confirm with `groups` — `dialout` must appear.

---

## 6. Clone & Build

> **Terminal:** Ubuntu (WSL)

### 6.1 Activate ESP-IDF Environment

Run this once per terminal session before using `idf.py`:

```bash
source ~/.espressif/tools/activate_idf_*.sh
```

Exit the environment anytime with `deactivate` or by closing the tab.

### 6.2 Clone the Repo

```bash
mkdir -p ~/projects && cd ~/projects
git clone https://github.com/AshPranav/beattest.git
cd beattest/beattest      # cd into the folder containing CMakeLists.txt
```

### 6.3 Set Target & Configure

```bash
idf.py set-target esp32c3
idf.py menuconfig         # Optional: change Wi-Fi channel, logging level, etc.
                          # Press S to save, Q to quit
```

### 6.4 Build

```bash
idf.py build
```

A successful build ends with:

```
Project build complete. To flash, run:
  idf.py -p /dev/ttyACM0 flash
```

---

## 7. Flash & Monitor

> **Terminal:** PowerShell (Admin) for USB step, then Ubuntu (WSL) for flash

### 7.1 Attach the ESP32-C3 to WSL

```powershell
usbipd list                              # Find your board's BUSID
usbipd bind --busid <BUSID>
usbipd attach --wsl --busid <BUSID> --auto-attach
```

> `--auto-attach` is required for ESP32-C3 because the USB interface briefly resets when entering bootloader mode. Without it, WSL loses the device mid-flash.

### 7.2 Verify Device in WSL & Flash

```bash
ls -l /dev/ttyACM*                       # Should show /dev/ttyACM0
idf.py -p /dev/ttyACM0 flash monitor
```

**Expected startup output:**

```
ESP-NOW ready
BMI160 1 CHIP_ID=0xD1
BMI160 2 CHIP_ID=0xD1
MPU6050 WHO_AM_I=0x68
Keep ALL THREE sensors still for 3 seconds...
Sensor 0 offsets 0.012 -0.003 0.007
Sensor 1 offsets ...
Sensor 2 offsets ...
Tracking 2x BMI160 + MPU6050 at approximately 50 Hz
S0,Q,1.000000,0.000000,0.000000,0.000000,A,0.000,0.000,0.000 | S1,...
```

Exit the serial monitor with **Ctrl + ]**.

---

## 8. Daily Development Loop

Every time you restart your PC, reboot WSL, or replug the ESP32-C3:

**PowerShell (Admin):**

```powershell
usbipd attach --wsl --busid <BUSID> --auto-attach
```

**Ubuntu (WSL):**

```bash
source ~/.espressif/tools/activate_idf_*.sh
cd ~/projects/beattest/beattest
idf.py -p /dev/ttyACM0 flash monitor
```

---

## 9. Managing Two Boards at Once

You need **two ESP32-C3 boards** — one sender (this firmware) and one receiver (separate firmware project).

**PowerShell (Admin) — attach both:**

```powershell
usbipd attach --wsl --busid <SENDER-BUSID> --auto-attach
usbipd attach --wsl --busid <RECEIVER-BUSID> --auto-attach
```

**Ubuntu (WSL) — open two tabs:**

```bash
# Tab 1 — Sender (this repo)
cd ~/projects/beattest/beattest
idf.py -p /dev/ttyACM0 flash monitor

# Tab 2 — Receiver
cd ~/projects/receiver
idf.py -p /dev/ttyACM1 flash monitor
```

---

## 10. Architecture & Code Layout

### `main/config.h` — Single source of truth
All GPIO numbers, sensor I²C addresses, Wi-Fi channel, Madgwick beta, and the receiver MAC address live here. Change a pin or tune the filter from one place.

### `main/imu.c` — Hardware abstraction
- Initialises the SPI bus for BMI160 × 2 and I2C bus for MPU6050.
- `imu_read(index, &sample)` returns a normalised `imu_sample_t {ax, ay, az, gx, gy, gz}`.
- If you add a new sensor, only this file changes.

### `main/fusion.c` — Pure math (no ESP-IDF calls)
- Madgwick filter: gyro integration + accel gradient descent correction.
- Gravity subtraction via quaternion rotation to get `linear_accel_{x,y,z}` in `m/s²`.
- **This file compiles with plain `gcc -lm`** — use this for host-side unit testing without hardware.

### `main/radio.c` — Wireless transport
- Initialises Wi-Fi + ESP-NOW with `WIFI_PS_NONE` (no power saving = minimum latency).
- `send_sem` semaphore makes TX non-blocking: if the previous packet hasn't been ACKed, the new frame is silently dropped rather than blocking the sensor loop.
- Tracks TX success/failure counts and prints on change via `radio_stats()`.

### `main/main.c` — Entry point & main loop
- Calls `calibrate_all()` on startup (hold still for 3 s while all 3 gyros are averaged to establish bias offsets).
- Runs a `while(1)` loop at ~50 Hz: read → fuse → send → print.

---

## 11. Configuration Reference

| Constant | File | Default | Purpose |
| :--- | :--- | :--- | :--- |
| `MADGWICK_BETA` | `config.h` | `0.16` | Filter aggressiveness. Higher = faster correction, more accel noise. |
| `ESPNOW_WIFI_CHANNEL` | `config.h` | `1` | Must match the receiver's Wi-Fi channel. |
| `receiver_mac[]` | `config.h` | `{0x34,...}` | MAC address of the receiver ESP32-C3. |
| `BUTTON_GPIO` | `config.h` | `7` | Active-low button (uses internal pull-up). |
| Loop rate | `main.c:60` | 20 ms (~50 Hz) | Change `vTaskDelay(pdMS_TO_TICKS(20))` for higher rate. |
| Gyro range | `imu.c` | 2000 dps for tracking | Calibration uses 125 dps on the BMI160s and 250 dps on the MPU. |
| Accel range | `imu.c` | ±16 g for tracking | Startup calibration uses ±2 g. |

> **Known Limitation (yaw drift):** With no magnetometer, the Madgwick filter cannot correct yaw. For short Beat Saber sessions this is acceptable; for longer use, adding a magnetometer or periodic yaw reset is recommended.

---

## 12. Troubleshooting

| Symptom | Likely Cause | Fix |
| :--- | :--- | :--- |
| `CMakeLists.txt not found` | Running `idf.py` from wrong folder | `cd` into `beattest/beattest` (the folder with `CMakeLists.txt`) |
| `Port is busy or doesn't exist` | USB detached from WSL | Re-run `usbipd attach --wsl --busid <BUSID> --auto-attach` in PowerShell |
| Board not in `usbipd list` | Charge-only USB cable | Use a data-capable cable directly into a PC port |
| `BMI160 CHIP_ID=0x00` or `0xFF` | SPI wiring, CS pin wrong, or BMI160 not in SPI mode | Check wiring; the first dummy read in `imu.c` switches BMI160 from I2C to SPI mode |
| `MPU6050 WHO_AM_I=0x00` | I2C pull-ups missing or wrong `MPU_ADDR` | Add 4.7kΩ pull-ups to SDA/SCL; check `AD0` pin (0x68 vs 0x69) |
| Calibration fails (`< 250 samples`) | Sensor not responding during calibration | Check wiring; a timeout means `imu_read()` returned false for that sensor |
| Saber axes are flipped/swapped | Coordinate frame mismatch | Adjust axis sign or swap in `fusion.c` or in the Blender receiver script |
| High TX failure rate | Boards on different Wi-Fi channels | Ensure sender and receiver have the same `ESPNOW_WIFI_CHANNEL` |
| `winget` not recognized | Windows App Installer not installed | Follow Section 4.1 |
| `dialout` permission denied | Group not applied yet | Run `wsl --shutdown` from PowerShell, reopen WSL |

```

**Expected startup output:**

```
ESP-NOW ready
BMI160 1 CHIP_ID=0xD1
BMI160 2 CHIP_ID=0xD1
MPU6050 WHO_AM_I=0x68
Keep ALL THREE sensors still for 3 seconds...
Sensor 0 offsets 0.012 -0.003 0.007
Sensor 1 offsets ...
Sensor 2 offsets ...
Tracking 2x BMI160 + MPU6050 at approximately 50 Hz
S0,Q,1.000000,0.000000,0.000000,0.000000,A,0.000,0.000,0.000 | S1,...
```

Exit the serial monitor with **Ctrl + ]**.

---

## 8. Daily Development Loop

Every time you restart your PC, reboot WSL, or replug the ESP32-C3:

**PowerShell (Admin):**

```powershell
usbipd attach --wsl --busid <BUSID> --auto-attach
```

**Ubuntu (WSL):**

```bash
source ~/.espressif/tools/activate_idf_*.sh
cd ~/projects/beattest/beattest
idf.py -p /dev/ttyACM0 flash monitor
```

---

## 9. Managing Two Boards at Once

You need **two ESP32-C3 boards** — one sender (this firmware) and one receiver (separate firmware project).

**PowerShell (Admin) — attach both:**

```powershell
usbipd attach --wsl --busid <SENDER-BUSID> --auto-attach
usbipd attach --wsl --busid <RECEIVER-BUSID> --auto-attach
```

**Ubuntu (WSL) — open two tabs:**

```bash
# Tab 1 — Sender (this repo)
cd ~/projects/beattest/beattest
idf.py -p /dev/ttyACM0 flash monitor

# Tab 2 — Receiver
cd ~/projects/receiver
idf.py -p /dev/ttyACM1 flash monitor
```

---

## 10. Architecture & Code Layout

### `main/config.h` — Single source of truth
All GPIO numbers, sensor I²C addresses, Wi-Fi channel, Madgwick beta, and the receiver MAC address live here. Change a pin or tune the filter from one place.

### `main/imu.c` — Hardware abstraction
- Initialises the SPI bus for BMI160 × 2 and I2C bus for MPU6050.
- `imu_read(index, &sample)` returns a normalised `imu_sample_t {ax, ay, az, gx, gy, gz}`.
- If you add a new sensor, only this file changes.

### `main/fusion.c` — Pure math (no ESP-IDF calls)
- Madgwick filter: gyro integration + accel gradient descent correction.
- Gravity subtraction via quaternion rotation to get `linear_accel_{x,y,z}` in `m/s²`.
- **This file compiles with plain `gcc -lm`** — use this for host-side unit testing without hardware.

### `main/radio.c` — Wireless transport
- Initialises Wi-Fi + ESP-NOW with `WIFI_PS_NONE` (no power saving = minimum latency).
- `send_sem` semaphore makes TX non-blocking: if the previous packet hasn't been ACKed, the new frame is silently dropped rather than blocking the sensor loop.
- Tracks TX success/failure counts and prints on change via `radio_stats()`.

### `main/main.c` — Entry point & main loop
- Calls `calibrate_all()` on startup (hold still for 3 s while all 3 gyros are averaged to establish bias offsets).
- Runs a `while(1)` loop at ~50 Hz: read → fuse → send → print.

---

## 11. Configuration Reference

| Constant | File | Default | Purpose |
| :--- | :--- | :--- | :--- |
| `MADGWICK_BETA` | `config.h` | `0.16` | Filter aggressiveness. Higher = faster correction, more accel noise. |
| `ESPNOW_WIFI_CHANNEL` | `config.h` | `1` | Must match the receiver's Wi-Fi channel. |
| `receiver_mac[]` | `config.h` | `{0x34,...}` | MAC address of the receiver ESP32-C3. |
| `BUTTON_GPIO` | `config.h` | `7` | Active-low button (uses internal pull-up). |
| Loop rate | `main.c:60` | 20 ms (~50 Hz) | Change `vTaskDelay(pdMS_TO_TICKS(20))` for higher rate. |
| Gyro range | `imu.c` | 2000 dps for tracking | Calibration uses 125 dps on the BMI160s and 250 dps on the MPU. |
| Accel range | `imu.c` | ±16 g for tracking | Startup calibration uses ±2 g. |

> **Known Limitation (yaw drift):** With no magnetometer, the Madgwick filter cannot correct yaw. For short Beat Saber sessions this is acceptable; for longer use, adding a magnetometer or periodic yaw reset is recommended.

---

## 12. Troubleshooting

| Symptom | Likely Cause | Fix |
| :--- | :--- | :--- |
| `CMakeLists.txt not found` | Running `idf.py` from wrong folder | `cd` into `beattest/beattest` (the folder with `CMakeLists.txt`) |
| `Port is busy or doesn't exist` | USB detached from WSL | Re-run `usbipd attach --wsl --busid <BUSID> --auto-attach` in PowerShell |
| Board not in `usbipd list` | Charge-only USB cable | Use a data-capable cable directly into a PC port |
| `BMI160 CHIP_ID=0x00` or `0xFF` | SPI wiring, CS pin wrong, or BMI160 not in SPI mode | Check wiring; the first dummy read in `imu.c` switches BMI160 from I2C to SPI mode |
| `MPU6050 WHO_AM_I=0x00` | I2C pull-ups missing or wrong `MPU_ADDR` | Add 4.7kΩ pull-ups to SDA/SCL; check `AD0` pin (0x68 vs 0x69) |
| Calibration fails (`< 250 samples`) | Sensor not responding during calibration | Check wiring; a timeout means `imu_read()` returned false for that sensor |
| Saber axes are flipped/swapped | Coordinate frame mismatch | Adjust axis sign or swap in `fusion.c` or in the Blender receiver script |
| High TX failure rate | Boards on different Wi-Fi channels | Ensure sender and receiver have the same `ESPNOW_WIFI_CHANNEL` |
| `winget` not recognized | Windows App Installer not installed | Follow Section 4.1 |
| `dialout` permission denied | Group not applied yet | Run `wsl --shutdown` from PowerShell, reopen WSL |

## Recording receiver data for driver tests

The receiver sends fixed-size binary USB frames. `record_receiver.py` saves those frames unchanged (100 bytes per frame); the `.txt` extension is only a filename convention, so these files are not human-readable text.

Connect the receiver to the PC, then record each pose separately. Pass the receiver's serial port (`COM5` on Windows or `/dev/ttyACM0` on Linux/WSL) and hold each pose steady until you press Ctrl+C:

```bash
python tools/record_receiver.py --port COM5 --pose straight_down
python tools/record_receiver.py --port COM5 --pose straight_forward
python tools/record_receiver.py --port COM5 --pose straight_sideways
```

By default, recordings are written to `test_data/<pose>.txt`. Install `pyserial` if needed (`pip install pyserial`). Existing files are not overwritten unless `--overwrite` is supplied.

To record simulated motion through the receiver, flash the sender firmware and receiver firmware as usual. Hold the controller's GPIO 7 button while resetting the controller, then release it when its serial log says `Simulation mode selected`. In this mode the sender skips IMU initialization and sends synthetic, already-fused sensor values over ESP-NOW; the receiver still outputs the same binary USB frames. This does not perform the physical 3-second gyro calibration because no IMUs are read.

```bash
python tools/record_receiver.py --port /dev/ttyACM1 --pose simulated
```

The simulated receiver capture is saved as `test_data/simulated_received.txt`. This is distinct from `fake_imu.py --record`, which creates a local binary sample without sending it through the ESP-NOW receiver. All these files contain concatenated 100-byte frames; replay at about 50 Hz if the PC driver expects live timing.

Replay the three pose captures as calibration input and visualize the simulated capture:

```bash
python -m unittest discover -s tools -p "test_replay_raw.py"
python tools/replay_raw.py
```

The replay tool averages each static pose's quaternions, checks that the three poses can form a body calibration, then loops the simulation frames through the arm visualizer at 50 Hz. It reports frame counts and the selected controller side before opening the window. Use `--side 0` or `--side 1` if both controllers are present and you want to choose explicitly; use `--once` to stop after one pass.
