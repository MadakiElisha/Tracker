# Pi on board: bench setup → first flights (13" H743 quad)

Do the steps in order; each ends with a check. Everything up to step 11 is on the bench with
**props off**. Related docs: `ARDUPILOT_SETUP_13IN.md` (the airframe), `FIELD_AUTOSTART.md`
(the auto-start service), `PHASE_6B_RPI5_HAILO.md` (Pi + AI HAT + camera from scratch).

What this stage tests: the Pi flies without power or compass problems, Pi and FC talk over
UART6, the tracker detects and locks on a person from the air **without commanding the drone**
(`NO_FLY=1`), and `TRK ...` messages reach Mission Planner. The analog FPV camera stays on the
FC's CAM1; nothing goes on CAM2 yet (tracker video in the goggles is a later step).

## Wiring

| Item | Connects to |
|---|---|
| IMX519 tracking camera | Pi **CAM/DISP 1** port: the default port for `dtoverlay=imx519` on the Pi 5; `csi:0` means "the first camera found", not the port |
| Pi pin 8 (GPIO14, TX) | FC **R6** |
| Pi pin 10 (GPIO15, RX) | FC **T6** |
| Pi pin 6 (GND) | FC GND |
| Pi power | own buck converter from the battery (below), **not** the FC 5 V pad |
| Analog FPV camera / VTX | FC CAM1 / VTX pads (unchanged) |

Buck converter: input rated ≥ 30 V (6S full = 25.2 V), output **5.1-5.2 V measured before
connecting**, ≥ 5 A continuous, short thick wires to the Pi's USB-C or pins 2/4 (5 V) + 6 (GND),
away from the GPS mast.

Camera: front of the frame, **on the centreline**, pointing forward and **20° down** (the
`imx519_78` preset's `pitch_deg`; measure it with a phone inclinometer and tell Claude if it differs),
soft-mounted but rigid, no prop in view, ribbon short and away from the VTX antenna and battery leads.
Mount the Pi **left of centre** if possible (the right motors carry ~37 % more thrust).

| # | Step | Check |
|---|---|---|
| 1 | **Update the code.** PC: `cd ~/Tracker && git checkout main && git pull`. Pi: the same (`git status` first; if it lists local changes you want to keep, `git stash`, pull, `git stash pop`). | `git log --oneline -1` shows the newest merge on both |
| 2 | **FC parameters.** Load `params/mvp_13in_dakeh743.param` (Config > Full Parameter List > Load from file > Write > reboot). Then, until the current sensor reads correctly, set `BATT_LOW_MAH 0`, `BATT_CRT_MAH 0`, `MOT_BAT_CURR_MAX 0`. Keep `GPS_AUTO_CONFIG 0` (the file does not touch it). | `SERIAL6_PROTOCOL 2`, `SERIAL6_BAUD 921`, `INS_HNTCH_FREQ 40`, `FENCE_ENABLE 1`; mode switch shows AltHold / Loiter / Guided. **Load the file twice** (load, write, reboot, load again, write, reboot): the Pi's stream-rate set `MAV3_*` only exists once SERIAL6 is MAVLink |
| 3 | **UART on the Pi** (once): `cd ~/Tracker && source venv/bin/activate && bash scripts/setup_pi.sh --uart && sudo reboot` | `ls -l /dev/ttyAMA0` exists |
| 4 | **Tell the Pi it has a 5 A supply:** `sudo rpi-eeprom-config --edit`, add `PSU_MAX_CURRENT=5000`, save; `echo "usb_max_current_enable=1" \| sudo tee -a /boot/firmware/config.txt`; `sudo reboot` | Pi boots on the buck converter |
| 5 | **Power under load:** `python3 scripts/hailo_selftest.py --source csi:0 --camera imx519_78`, then `vcgencmd get_throttled` | `throttled=0x0` (anything else: voltage sags; raise the output slightly / thicker wires) |
| 6 | **Models present:** `ls ~/Tracker` | `visdrone_yolo11n_hailo_model/` and the COCO `*_hailo_model/` folder |
| 7 | **Camera view:** `python3 scripts/hailo_selftest.py --source csi:0 --camera imx519_78 --save view.jpg`, copy `view.jpg` to the PC and look | upright, sharp, no prop in the frame. Upside down: flip the camera or set `rotate: 180` in the `imx519_78` preset |
| 8 | **GCS password:** in `config.yaml` under `gcs:` set `token: "<something>"` | tracker no longer warns "GCS has no token" |
| 9 | **Link test with the FC** (FC powered, Mission Planner on the MicoAir): `python3 tracker.py --source csi:0 --camera imx519_78 --connect /dev/ttyAMA0 --no-fly --no-display --status-text`. Stand in view, flip CH7 up (lock), then down (release). Ctrl+C to stop. | terminal: `Connected: system=1 component=1`; Mission Planner Messages: `TRK READY`, `TRK LOCKED #.. pedestrian`, `TRK RELEASED`, `TRK STOPPED` |
| 10 | **Auto-start:** `bash scripts/field_autostart.sh install`, `nano field.env` (keep `NO_FLY=1`, `CAMERA=imx519_78`, choose `MODEL`), `bash scripts/field_autostart.sh start`, `bash scripts/field_autostart.sh status` | `active (running)`; `TRK READY` in Mission Planner |
| 11 | **Real boot test:** unplug the battery, plug it back in, touch nothing | `TRK READY` in Mission Planner within ~1 min |
| 12 | **Hotspot (last; the Pi stops joining your normal Wi-Fi while it is on):** `sudo raspi-config` > Localisation > WLAN Country > NG; `bash scripts/field_autostart.sh hotspot-on <password>` | phone/laptop joins `TrackerPi`; `http://10.43.0.1:8080` shows the live view with boxes |

To `git pull` later: `bash scripts/field_autostart.sh hotspot-off` (or use Ethernet).
For bench / HITL work by hand: `bash scripts/field_autostart.sh stop` first.

## First flights with the Pi

| # | Flight | Check / send to Claude |
|---|---|---|
| F1 | **Hover check, Pi powered.** Loiter at 5 m, 3 min, gentle stick inputs. | FC `.bin` log, `vcgencmd get_throttled` after landing, measured camera angle. Claude checks: compass change motors-on vs off still < ~30 %, thrust balance, vibration, Pi power |
| F2 | **AutoTune** (weight is now final). Calm wind, full battery, 10-15 m, Loiter, CH11 high; land and disarm with CH11 still high to save. Short battery: `AUTOTUNE_AXES 3` then `4`. | FC log of the tune and of a normal flight after it |
| F3 | **Watch-only tracker hover** (`NO_FLY=1`). Loiter at 6 m; subject walks 10 / 15 / 20 m in front; CH7 up to lock, down to release. Repeat with the other model (edit `MODEL` in `field.env`, `restart`). | `TRK` messages in Mission Planner; send `logs/runs/*.csv`, `logs/field/` videos and the FC log |

Only after F3 (and the current sensor fixed) does the tracker fly the drone: `NO_FLY=0`, Guided,
walking subject (Test Cards stage 5).
