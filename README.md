
<div align="center">

# 🎯 Drone Tracker
### Autonomous Multi-Class Target Detection, Locking, and Follow System

*Inspired by Skydio X10 and Anduril Bolt — built from scratch.*

![Python](https://img.shields.io/badge/Python-3.12-blue?logo=python)
![YOLO](https://img.shields.io/badge/YOLO-v11n-darkgreen)
![ArduPilot](https://img.shields.io/badge/ArduPilot-4.x-red)
![Platform](https://img.shields.io/badge/Platform-Jetson%20%7C%20RPi5%20%7C%20PC-lightgrey)
![License](https://img.shields.io/badge/License-MIT-yellow)

</div>

<img width="1920" height="1080" alt="Screenshot from 2026-10-21 14-18-33" src="https://github.com/user-attachments/assets/f56c82c6-3027-4b5c-b79b-07e242baef0a" />


https://github.com/user-attachments/assets/f46b534b-2e52-4799-8fc5-a2ddc32986d9


---

## What This Is

A complete autonomous drone follow-me system that detects, locks on to, and follows
any designated target — persons, cars, motorcycles, buses, or trucks — with high
precision and occlusion resilience. Built to run on a companion computer aboard an
FPV drone, commanding an ArduPilot flight controller over MAVLink
(PX4, iNav and Betaflight backends are planned, not implemented).

This is a full perception-to-control pipeline designed for real deployment.
**Status (Dec 2026):** flying on hardware. A 13" quad (DAKEFPV H743, ArduCopter 4.8.0-dev) carries a
Raspberry Pi 5 + AI HAT+ (Hailo-8) and an IMX519 ribbon camera. The tracker runs at 30 fps with ~22 ms
detection, starts by itself on boot, takes lock/release/filter from the pilot's radio and reports to
the ground control station (GCS). Watch-only flights (6-7 Dec) and the **first GUIDED walker follow (8 Dec)** have been
flown; the walker stage is not yet signed off (see *Where the project stands*). Earlier validation:
unit tests, an offline closed-loop model and Gazebo + ArduPilot SITL runs. Earlier iterations of the
code live in `legacy/`.

---

## Where the project stands

| Stage | State |
|---|---|
| Simulation (Gazebo + SITL: walker, runner, car, highway) | Done |
| Pi 5 + Hailo-8 + IMX519 on the bench, HITL | Done |
| Airframe: 13" H743 flying, parameters loaded | Done; AutoTune and the current sensor still open |
| Watch-only flights (tracker on, `NO_FLY=1`) | Done 6–7 Dec: lock, re-ID, TRK messages, recordings |
| GUIDED walker follow | First flight 8 Dec: follows, steering centred 97 %, pilot takeover instant; distance hold and class filter to repeat |
| Jogger, vehicle stages | Not started |

The day-by-day test cards, results and current hardware facts live in the project's Test Cards doc.

---

## Key Features

- **Multi-class detection** — persons, cars, motorcycles, buses, trucks simultaneously
- **Persistent track locking** — ByteTrack assigns stable IDs across frames
- **3-axis PID control** — yaw, forward/back, and altitude all respond to target position
- **Occlusion handling** — Kalman prediction, dropout coasting and appearance re-ID (colour, position, size)
- **Three target assignment methods** — RC switch (CH7), GCS browser tap-to-lock, OpenCV window click
- **CH9 class filter** — 3-position RC switch: Any / Person / Vehicle
- **Status on the ground control station** — `TRK READY / LOCKED / LOST / REACQUIRED / RELEASED / VIDEO LOST` messages, also saved in the FC log
- **Field auto-start** — systemd service starts the tracker on boot, records 60 s video segments and a per-frame CSV
- **FC abstraction layer** — ArduPilot today; PX4, iNav and Betaflight planned
- **Watchdog failsafe** — zero-velocity hover triggered automatically if tracker stream dies
- **Browser GCS** — live annotated video (pull viewer, ~0.16 s delay over Wi-Fi) + tap-to-lock
- **Mission profiles** — pedestrian, jogger, runner, vehicle, motorcycle, highway; switchable in flight
- **Re-ID and dropout coasting** — the lock survives short detection gaps and tracker ID changes

---

## System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                     COMPANION COMPUTER                           │
│                                                                  │
│  Camera Feed                                                     │
│      │                                                           │
│      ▼                                                           │
│  YOLO11n Detector ──────────────────────────────────────┐       │
│  (TensorRT / HailoRT / PyTorch)                         │       │
│      │                                                  │       │
│      ▼                                                  ▼       │
│  ByteTrack Multi-Object Tracker       GCS Browser (waitress)    │
│      │                                  Live feed + tap-to-lock │
│      ▼                                                  │       │
│  Target Selector ◄──────────────────────────────────────┘       │
│  (RC CH7 switch │ GCS tap │ Mouse click)                        │
│      │                                                           │
│      ▼                                                           │
│  3-Axis PID Controller                                           │
│  (Yaw + Forward/Back + Altitude)                                 │
│      │                                                           │
│      ▼                                                           │
│  FC Abstraction Layer                                            │
│  (ArduPilot; PX4 / iNav / Betaflight planned)                   │
│      │                                                           │
└──────┼──────────────────────────────────────────────────────────┘
       │ MAVLink (UART or UDP)
       ▼
  Flight Controller → Motors
```

---

## Hardware Targets

| Platform | Inference | FPS | Latency |
|----------|-----------|-----|---------|
| Dev PC (SITL) | PyTorch CPU/CUDA | 19 FPS measured in Gazebo | ~0.3 s end to end |
| Jetson Orin Nano | TensorRT FP16 | 80-120 FPS | 8-12ms |
| Jetson Orin NX | TensorRT FP16 | 120-180 FPS | 5-8ms |
| RPi 5 + AI HAT+ 26 TOPS (Hailo-8) | HailoRT INT8 | 30 FPS (camera-limited), measured on the drone | ~22 ms detection |

Jetson rows are vendor-class estimates, not measured on this project. The flying setup is the Pi 5.
The AI HAT+ 26 TOPS carries a **Hailo-8** (the 13 TOPS version the Hailo-8L); HEF files are compiled per chip.

---

## Repository Structure

```
Tracker/
├── tracker.py             # Main tracker (run this)
├── config.yaml            # ALL tunable parameters (PID, safety, classes, FC, GCS)
├── pid_controller2.py     # 3-axis PID (config-driven, anti-windup, range-based distance)
├── safety.py              # Failsafe supervisor (video/link loss, pilot override, battery)
├── fc_interface5.py       # FC layer (ArduPilot; PX4 not implemented)
├── tracker_state.py       # Shared thread-safe state
├── gcs_server.py          # Browser view + tap-to-lock (token-protected)
├── mouse_lock.py          # OpenCV click-to-lock
├── gz_camera.py           # Gazebo camera source (--source gz:/drone/camera)
├── csi_camera.py          # Pi ribbon camera source (--source csi:0), focus locked, short shutter
├── model_select.py        # Hailo HEF vs .pt selection, camera presets (--camera)
├── run_logger.py          # Per-frame CSV run log
├── reid.py                # Re-ID: pick the target back up under a new track id
├── class_vote.py          # Steady class per lock (stops car/van/truck flips)
├── profiles.py            # Mission profiles (pedestrian, jogger, runner, vehicle, ...)
├── status_announcer.py    # TRK ... status messages to the ground control station
├── pi_health.py           # Pi temperature / throttling in the run log
├── analyze_run.py         # PASS/FAIL scoring of a run log
├── model_download.py      # Fetches the VisDrone YOLO11n weights (visdrone_yolo11n.pt)
├── tracker_logger.py      # Logging helpers
├── inference_backend.py   # Hardware auto-detection (Jetson/RPi5/PC)
├── tests/                 # 430 tests: python3 -m pytest tests -q
├── sim/                   # launch_sim.sh, move_target.py, add_camera_to_iris.py, worlds/, params/
├── scripts/               # setup_pi.sh, field_autostart.sh, run_field.sh, hailo_selftest.py, focus_sweep.py, ...
├── deployment/            # TensorRT / Hailo export, tracker-field.service, field.env.example
├── params/                # ArduCopter parameter files for the 13" quad (H743, spare F405)
├── trackers/              # ByteTrack settings tuned for the drone
├── docs/                  # setup, simulation, Pi/Hailo, 13" airframe, field and test guides
├── legacy/                # Earlier iterations kept for reference
└── requirements*.txt
```

---

## Quick Start

Full step-by-step for a fresh Ubuntu 24.04 machine: **[docs/SETUP_UBUNTU_24_04.md](docs/SETUP_UBUNTU_24_04.md)**.

```bash
git clone https://github.com/MadakiElisha/Tracker.git && cd Tracker
bash scripts/setup_python_env.sh && source venv/bin/activate   # venv, deps, model, tests
python3 tracker.py --no-fly --source /path/to/video.mp4         # no simulator needed
```

Full simulation (after installing Gazebo Harmonic, ArduPilot SITL and ardupilot_gazebo):

```bash
python3 sim/add_camera_to_iris.py ~/ardupilot_gazebo      # once
cd sim && ./launch_sim.sh ardupilot                       # terminal 1
python3 sim/move_target.py                                # terminal 2
python3 tracker.py --connect 127.0.0.1:14550 --source gz:/drone/camera   # terminal 3
```

| Key / action | Result |
|---|---|
| Click a box / `L` | Lock target |
| `R` | Release lock |
| `T` | Arm and take off |
| `H` | Return to launch |
| `K` | Land |
| `+` / `-` | Follow distance |
| `Q` | Quit (RTL if airborne) |
| `rc 7 2000` / `rc 7 1000` in MAVProxy | RC lock / release |
| `rc 9 1000/1500/2000` | Filter Any / Person / Vehicle |
| Tap video at http://localhost:8080 | Browser lock (set `gcs.token`) |

Validation: `docs/SIM_VALIDATION.md`. Tests: `python3 -m pytest tests -q`.

---

## Flight Controller Compatibility

| FC Firmware | Protocol | Connection | Status |
|-------------|----------|------------|--------|
| ArduPilot | MAVLink 2.0 | UART / UDP | ✅ Full support |
| PX4 | MAVLink 2.0 | UART / UDP | ❌ Not implemented |
| iNav | MSP | UART | ⏳ Planned |
| Betaflight | MSP | UART | ⏳ Planned |

---

## RC Channel Mapping

As set up on the 13" quad (Jumper T15, ELRS). The tracker reads CH7 and CH9; the rest belong to ArduPilot.

| Channel | Switch | Function |
|---------|--------|----------|
| CH5 | 2-position | Arm |
| CH6 | 3-position | AltHold / Loiter / Guided — any mode other than Guided gives the pilot control at once |
| CH7 | 3-position | Top = lock the largest visible target allowed by CH9; moving it down from top = release |
| CH8 | — | Spare (unassigned) |
| CH9 | 3-position | Class filter: Any / Person / Vehicle |
| CH10 | 2-position | RTL |
| CH11 | 2-position | AutoTune |

`RC7_OPTION`, `RC8_OPTION` and `RC9_OPTION` must be 0 so ArduPilot leaves those channels to the tracker.
With CH9 on **Any**, CH7 locks whatever box is largest, which can be a parked car (seen 8 Dec): put CH9
on **Person** before locking a person.

In SITL, simulate with MAVProxy: `rc 7 2000`, `rc 7 1000`, `rc 9 1500`

---

## Hardware Deployment

See full deployment guides in `/docs`:

- **[Jetson Orin Nano/NX →](docs/PHASE_6A_JETSON.md)** JetPack setup, TensorRT export,
  CSI camera, UART FC, autostart
- **[RPi 5 + AI HAT+ 26 TOPS →](docs/PHASE_6B_RPI5_HAILO.md)** setup script, VisDrone → Hailo-8 export,
  ribbon camera, UART FC
- **[13" airframe (ArduCopter) →](docs/ARDUPILOT_SETUP_13IN.md)** H743 ports, parameter files, first flights, AutoTune
- **[Pi on board →](docs/PI_ONBOARD.md)** wiring, bench steps, first flights with the tracker watching
- **[Field auto-start →](docs/FIELD_AUTOSTART.md)** tracker service, `field.env`, hotspot, recordings
- **[HITL →](docs/HITL.md)** Pi + Hailo in the loop with SITL

### Field setup (13" quad)

| Item | Setting |
|---|---|
| Pi | user `trackerpi`, hostname `tracker-pi`; powered from its own buck converter |
| Camera | IMX519 (`--camera imx519_78`) on Pi CAM/DISP 1, tilted ~20° down, focus 1800, auto exposure (short profile) |
| Pi ↔ FC | Pi GPIO UART (`/dev/ttyAMA0`, 921600) ↔ H743 UART6 |
| Ground control station | Connected over the MicoAir radio (H743 UART2, 57600): telemetry + `TRK` messages |
| Video check on the ground | Pi hotspot `TrackerPi` (5 GHz, channel 149) → `http://10.43.0.1:8080` |
| Settings | `field.env` (camera, model, profile, `NO_FLY`): `NO_FLY=1` watches only, `0` lets the tracker fly in Guided |

### Model and camera selection

`tracker.py` loads the Hailo export (`visdrone_yolo11n_hailo_model/`) automatically when `/dev/hailo0`
exists, else the `.pt` file (`config.yaml` `model.backend`, or `--model`). `--source csi:0` opens a Pi
ribbon camera; `--camera imx296_m12_96 | imx519_78 | imx477_12mm` sets the lens field of view.

### Legacy hardware detection helper

```python
from inference_backend import detect_platform, open_camera
model_path, platform = detect_platform()
# Automatically returns:
# yolo11n.engine on Jetson  (TensorRT)
# yolo11n.hef    on RPi5    (HailoRT)
# yolo11n.pt     on dev PC  (PyTorch)
```

### Export model for deployment

```bash
# On Jetson (TensorRT):
python3 deployment/export_tensorrt.py

# VisDrone -> Hailo-8 HEF, on the dev PC (Hailo DFC; see docs/PHASE_6B_RPI5_HAILO.md):
bash scripts/setup_hailo_dfc.sh ~/Downloads/hailo_dataflow_compiler-*.whl
source venv-hailo/bin/activate && python3 deployment/export_hailo.py

# On the Pi: setup, then measure speed on the Hailo chip with the ribbon camera
bash scripts/setup_pi.sh
python3 scripts/hailo_selftest.py --source csi:0 --camera imx519_78
```

---

## Architecture Details

### Detection
- **Model:** YOLO11n fine-tuned on VisDrone (`dronefreak/visdrone-yolov11n`, AGPL-3.0)
- **Classes (VisDrone IDs):** pedestrian 0, people 1, car 3, van 4, truck 5, bus 8, motor 9
- **Confidence threshold / resolution:** see `config.yaml` (default 0.35, 640x480)

### Tracking
- **Tracker:** ByteTrack via Ultralytics with drone settings (`trackers/bytetrack_drone.yaml`, 1.5 s track memory)
- **Re-ID:** when the locked track disappears, new tracks are scored on colour, predicted position and size for up to 6 s before the lock is released

### Control
- All gains and limits live in `config.yaml` (`pid:`, `flight:`, `safety:`)
- Distance uses relative range error with per-class setpoints; forward motion is gated near frame edges
- Safety supervisor: video loss, link loss, pilot mode change, battery -> hover / RTL / release

### FC Interface
- Pure pymavlink (no DroneKit dependency)
- Queue-based command architecture — latest command always wins
- Single telemetry thread handles HEARTBEAT, GPS, battery, and RC channels
- Correct autopilot component targeting (waits for component=1 specifically)

---

## Known Limitations

- **Rolling-shutter jello** on the IMX519 from 50–60 Hz motor vibration. Measured 6–8 Dec, it did not
  cause the tracking losses; mechanical fixes (prop balance, centring the weight, soft-mounting the Pi
  and camera together) reduce it. The IMX296 on hand is the monochrome version (IMX296LL), so it is not
  used: the colour re-ID needs colour.
- **Small targets:** a person 15–20 m away is ~20×70 px; single-frame detector misses then give new
  track IDs that re-ID has to pick up. Re-ID is colour/position/size only, not a learned appearance model.
- **CH9 on Any** lets CH7 lock vehicles as well as people (see RC mapping).
- **Current sensor** on the 13" reads ~70 A at rest, so the mAh-based battery failsafes are off; the voltage
  failsafes are active.
- iNav, Betaflight and PX4 backends are not implemented (ArduPilot only)
- GCS runs on waitress; set a token and keep it off untrusted networks
- TensorRT engines are hardware-specific — rebuild on each target device

---

## Roadmap

- Simulation environment (Gazebo + ArduPilot SITL)
- Perception pipeline (YOLO11n + ByteTrack)
- FC abstraction layer (ArduPilot; PX4 planned)
- 3-axis PID controller
- Target assignment (RC switch + GCS tap + mouse click)
- Hardware deployment guides (Jetson + RPi5 + Hailo)
- iNav / Betaflight MSP RC injection
- ✅ Appearance re-ID (colour, position, size) and dropout coasting
- ✅ Pi 5 + Hailo-8 on the drone, field auto-start, status messages to the ground control station
- ✅ First GUIDED walker follow on hardware (8 Dec 2026)
- Walker stage sign-off, then jogger and vehicle stages
- Learned re-ID features (stronger than colour histograms)
- OSD text injection to FPV goggles
- HDZero bounding box overlay on FPV feed

---

## Dependencies

See `requirements.txt` (PC), `requirements_jetson.txt`, `requirements_rpi5.txt`. Python 3.12 on Ubuntu 24.04.
System packages: `python3-venv libgl1 netcat-openbsd`, and for the simulator `gz-harmonic`,
`python3-gz-transport13`, `python3-gz-msgs10`, ArduPilot SITL, ardupilot_gazebo.

---

## Licence

MIT for this code. NOTE: the VisDrone model weights are AGPL-3.0; review the combined licence before distributing.

---

## Acknowledgements

Built with ArduPilot SITL, Gazebo Harmonic, Ultralytics YOLO,
ByteTrack, and pymavlink. Inspired by the capabilities of
Skydio X10 and Anduril Bolt.


## Exhibition demo
`python3 demo/run_demo.py` runs a scripted 4-5 minute show with recording and a results page. See [docs/DEMO.md](docs/DEMO.md).
