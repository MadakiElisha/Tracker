# ArduCopter setup: 13" MVP quad (DAKEFPV H743 or F405, Bluejay, ELRS, Pi 5 tracker)

Goal: an airframe that flies well **on its own** (pilot, Loiter) before the tracker ever commands it.
Do the steps in order; each ends with a check. Props **off** until step 9.

One parameter file per board: same flight and safety settings, different ports.

| Board | Firmware target | Parameter file | ELRS receiver | Raspberry Pi | MicoAir radio (GCS) | Reference |
|---|---|---|---|---|---|---|
| **DAKEFPV H743** (on the 13") | `DAKEFPVH743` | `params/mvp_13in_dakeh743.param` | UART5 (R5/T5) = SERIAL5 | UART6 (R6/T6) = SERIAL6 | UART2 (R2/T2) = SERIAL2, 57600 | [board page](https://ardupilot.org/copter/docs/common-dakefpvh743pro.html) |
| DAKEFPV F405 (spare) | `DAKEFPVF405` | `params/mvp_13in_dakef405.param` | UART2 (R2/T2) = SERIAL2 | UART3 (R3/T3) = SERIAL3 | not set | [board page](https://ardupilot.org/copter/docs/common-dakefpvf405.html) |

Battery: 6S LiPo, **8000 mAh**, 25C (`BATT_CAPACITY 8000`; RTL at 30 % left, land at 20 %).
**Current sensor (13", Dec 2026):** it reads ~70 A with the motors stopped, so the mAh count is wrong.
Until it is fixed keep `BATT_LOW_MAH`, `BATT_CRT_MAH` and `MOT_BAT_CURR_MAX` at 0 after loading the file;
the voltage failsafes (`BATT_LOW_VOLT 21.0` → RTL, `BATT_CRT_VOLT 20.4` → land) still protect the pack.

The F405 has 1 MB of flash, so ArduPilot leaves some optional features out of its firmware. Everything the
MVP uses (fence, AutoTune, RPM notch, failsafes) is included; if Mission Planner reports a parameter it
doesn't know when loading the file, send the message to Claude. Wire the receiver and the Pi to the
UARTs in the table: they are not the same pads on the two boards.

| # | Step | Check |
|---|---|---|
| 1 | **Firmware.** The 13" flies ArduCopter **4.8.0-dev (5b556d3f)**, the build its tune and tests are on: don't change firmware between tuning and field tests, and re-check this list after any update. Target from the table above (`DAKEFPVH743` for the 13"). First flash by DFU (hold the boot button while plugging USB, flash `*_with_bl.hex`); later updates via Mission Planner. | Mission Planner connects; HUD moves with the board |
| 2 | **ESC firmware.** Flash Bluejay (esc-configurator.com, through the FC's passthrough) if the ESC still runs BLHeli_S. Bluejay is what makes bidirectional DShot (RPM) work. | All 4 ESCs show Bluejay |
| 3 | **Mandatory setup:** frame Quad X, accelerometer calibration (6 positions), compass calibration (GPS mast fitted, away from battery and ESC leads), radio calibration. | No PreArm "compass" or "accel" messages |
| 4 | **Radio (Jumper T15, ELRS 4.0).** Receiver on the UART in the table (H743: R5/T5). Map switches: CH5 arm (2-pos), CH6 flight mode (3-pos), CH7 lock/release (3-pos: top = lock, moving down from top = release), CH8 spare (leave unassigned), CH9 class filter (3-pos), CH10 RTL, CH11 AutoTune (2-pos). In the ELRS Lua keep Switch Mode at the default (Hybrid): CH5 is then the 2-position arm channel and CH6-CH12 carry 3/6-position switches. | Radio calibration page: every switch moves its channel 1000 / 1500 / 2000 |
| 5 | **Motor order and direction.** Motor Test (props OFF), 5 %. ArduPilot X order: 1 front-right CCW, 2 rear-left CCW, 3 front-left CW, 4 rear-right CW. If the stack follows Betaflight order, set `FRAME_TYPE 12` rather than re-soldering. Reverse direction in Bluejay if needed. | Each test letter spins the right motor the right way |
| 6 | **Initial tune parameters.** Mission Planner > Setup > Mandatory Hardware > *Initial Tune Parameters*: 13 in props, 6 cells, 4.2 / 3.3 V. Write them. (Gyro filter, rate filters, accel limits and thrust expo for this prop size.) | Parameters written |
| 7 | **Load the MVP file.** Config > Full Parameter List > *Load from file* the board's file from the table > Write > reboot. | Compare shows the values; reboot clean |
| 8 | **Bench checks (props off, battery in).** (a) Arm at `MOT_SPIN_ARM`: all 4 spin evenly; adjust `MOT_SPIN_ARM` / `MIN`. (b) ESC RPM appears in the status tab and in the log (ESC.RPM) (`esc1_rpm`...) once armed and spinning: bidirectional DShot works. It travels on the motor signal wires, so no ESC telemetry wire is needed; if it stays 0, see *ESC RPM reads 0* below. (c) Battery voltage matches a multimeter within 0.1 V (`BATT_VOLT_MULT`), and **current reads about 0-1 A with the motors stopped** (a steady 60+ A means the current-sensor wire or `BATT_CURR_PIN` is wrong: the mAh count and the mAh failsafes are then meaningless). (d) Radio off → failsafe message, motors stop (on the bench, disarmed in failsafe is fine). (e) Flight-mode switch shows AltHold / Loiter / Guided. (f) Fence enabled, GPS 3D fix with 10+ satellites outdoors. | All six pass |
| 9 | **First hover (props on, open field).** Take off in AltHold, then Loiter, 3-5 m, 1-2 minutes, gentle. Land. | Holds position; no oscillation; motors not hot |
| 10 | **Read the first log** (send it to Claude): hover throttle (`MOT_THST_HOVER` learned), vibration (`VIBE` < 30 m/s², clipping 0), **compass interference** (MAG field strength with motors running within ~30 % of motors-off; the 2 Dec flights 2-3 showed +60 %), current draw vs. capacity used, ESC RPM → notch frequency; FFT of the batch-sampled gyro. Then set `INS_LOG_BAT_MASK 0`. | Notch centred on the motor noise; vibration OK |
| 11 | **AutoTune** in AltHold or Loiter (set `AUTOTUNE_AXES 7` by hand: it is not in the parameter file; aggressiveness default), in calm wind, one axis at a time if the battery is short; save by landing and disarming in AutoTune. | Crisp in Loiter; no wobble on fast stops |
| 12 | **Battery calibration.** After a flight, compare mAh used (log) with the charger's mAh put back; correct `BATT_AMP_PERVLT`. Then `MOT_BAT_CURR_MAX` can be set from the ESC's real rating. | Within 5 % |

Next: **`docs/PI_ONBOARD.md`** (Pi on board, step by step). Only after step 12 does the tracker command the drone: first watch-only (hover, tracker in `--no-fly`
with the camera, check detections and lock), then GUIDED with a walking person.

## How control passes between pilot and tracker

1. Arm (CH5), take off in **Loiter** (CH6 middle), climb to 6 m.
2. Flip CH6 to **Guided**: the tracker now holds position (no target) and commands nothing else.
3. Flip **CH7 up** to lock; the drone follows. Flip **CH7 down** to release (drone holds).
4. **Any** other mode on CH6 (Loiter/AltHold) takes control back immediately. **CH10** = RTL.
5. Radio lost → RTL. Battery low → RTL; critical → land. Fence (200 m / 40 m) → RTL.
   The tracker's own leash stops it flying more than 150 m from where the flight began.

## Things this file deliberately does not do
- It does not skip any arming check: fix the cause of a PreArm message instead.
- It does not set PID gains: AutoTune does, on this airframe.
- `MOT_BAT_CURR_MAX 180`: total-current limit for the 60 A-per-motor ESC (45 A average per motor; the MVP hovers at about 16 A total). Lower it if the battery's C rating x 8 Ah is below ~200 A. It only works with a correct current reading: keep it at 0 while the sensor reads ~70 A at rest.

## ESC RPM reads 0 (esc1_rpm ... esc4_rpm)
RPM comes from **bidirectional DShot** over the four motor signal wires; the separate ESC telemetry
wire is only for BLHeli_32/AM32 serial telemetry and does nothing with Bluejay. Check in order:
1. Motors **armed and spinning** (RPM is 0 when disarmed).
2. The MVP file is loaded and the FC **rebooted**: `MOT_PWM_TYPE 5` (DShot300), `SERVO_BLH_BDMASK 15`, `SERVO_BLH_POLES 14`.
3. The ESC runs **Bluejay** (esc-configurator.com shows it). Stock BLHeli_S cannot send RPM.
4. Still 0: check the DShot rate (`MOT_PWM_TYPE 5` = DShot300, what the first flights used with RPM working), reboot, re-test; then send the Messages tab to Claude.

## What the first flights showed (2–8 Dec 2026, H743, 4.8.0-dev)

| Finding | Evidence | What to do |
|---|---|---|
| Weight sits right of centre | Hover RPM: motors 1 and 4 (right) ~3,620, motors 2 and 3 (left) ~3,100–3,200, i.e. ~30 % more thrust on the right; the hot motors were on that side | Move the battery or Pi box left until the four `RCOU` outputs are within ~30 µs in hover |
| Motor noise at ~52 and ~60 Hz | ESC RPM; notch runs in RPM mode from 40 Hz | Keep `INS_HNTCH_FREQ 40`, `BW 20`; balance the props |
| Flight controller vibration fine | `VIBE` 2–4 m/s², no clipping (soft-mounted FC) | — |
| Camera jello | The camera and Pi box are rigid, so the camera sees the vibration the FC does not | Balance props, centre the weight, soft-mount the Pi and camera together (not the camera alone) |
| Hover throttle much lower than set | `MOT_THST_HOVER` 0.125 in the file, actual ~0.08 | After a flight with `MOT_HOVER_LEARN 2`, check it reads ~0.08 after reboot |
| Compass field changed between days | 213 vs 330 mG at the same spot, motors off (4→5 Dec) | Recalibrate the compass outdoors before tuning |
| Default PIDs hold a gentle hover | Attitude error ~0.2° average, 0.6° worst, in hover | Before GUIDED: snap roll/pitch in AltHold, hard stop and fast descent in Loiter; any wobble → AutoTune first |
