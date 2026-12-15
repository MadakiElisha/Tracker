# Field operation: the tracker starts by itself

In the field nobody types commands into the Pi. The Pi starts the tracker on boot; in the air
everything is done with the T15 switches, which reach the Pi through the flight controller
(UART6). The laptop only watches.

```
battery in ──► Pi boots (~40 s) ──► tracker starts (field.env settings) ──► "TRK READY 29fps hailo"
                                                                                 │
   pilot: Loiter ─► Guided (CH6) ─► CH7 up = lock ─► follows ─► CH7 down = release / any other mode = pilot
                                                                                 │
   Mission Planner (MicoAir) shows:  TRK LOCKED #7 pedestrian · TRK LOST #7 searching ·
                                     TRK REACQUIRED #7 · TRK RELEASED · TRK VIDEO LOST
```

## One-time setup on the Pi

```bash
cd ~/Tracker
git pull
bash scripts/field_autostart.sh install       # creates field.env from the example, installs the service
nano field.env                                # camera, model, profile, NO_FLY (1 = watch only)
bash scripts/field_autostart.sh start
bash scripts/field_autostart.sh status        # "active (running)"; the last lines show the tracker log
```

Optional Wi-Fi hotspot for checks on the ground (5 GHz, so it stays clear of the 2.4 GHz MicoAir):

```bash
bash scripts/field_autostart.sh hotspot-on YOUR_PASSWORD     # then join "TrackerPi": http://10.43.0.1:8080
bash scripts/field_autostart.sh hotspot-off                  # back to your normal Wi-Fi
```
While the hotspot is on the Pi does not join other Wi-Fi; the Ethernet cable still works.

## field.env

| Setting | Meaning |
|---|---|
| `CAMERA` | camera preset (`imx519_78`) |
| `MODEL` | model folder on the Pi (`visdrone_yolo11n_hailo_model` or the COCO one) |
| `PROFILE` | `pedestrian`, `jogger`, ... |
| `NO_FLY` | **1 = watch only** (detects, tracks, locks with CH7, sends messages, never commands). 0 = flies in Guided |
| `RECORD_SEGMENT_S` | record the annotated video in pieces of this many seconds to `logs/field/flight_NNNN_SSS.mp4` (0 = off) |
| `EXTRA_ARGS` | any other `tracker.py` option |

After changing it: `bash scripts/field_autostart.sh restart`.

## What happens when something goes wrong

| Event | Result |
|---|---|
| Tracker crashes | restarted after 3 s (it re-adopts the flight; it commands nothing unless in Guided) |
| FC not answering at start | tracker exits and is restarted every 3 s until the FC answers |
| Pi stops talking to the FC in Guided | the FC stops after 1 s (`GUID_TIMEOUT`); pilot flips CH6 |
| Battery unplugged | at most the last video piece (60 s) is lost; the run log loses < 1 s |

## Bench and HITL work

The service holds the camera and the UART. Before running `tracker.py` by hand:

```bash
bash scripts/field_autostart.sh stop      # until the next boot
mv field.env field.env.off                # or: no auto-start at all until you rename it back
bash scripts/field_autostart.sh remove    # or: uninstall completely
```

Without `field.env`, or after `remove`, the Pi behaves exactly as before this feature.

## After a flight

Each flight's files share its number: the videos are `logs/field/flight_0061_000.mp4`, `_001` ...
and the run CSV is `logs/runs/flight_0061.csv`. (The Pi has no clock battery, so its date is
wrong in the field; numbers don't depend on it. The CSV's `utc` column has the real time from
the GPS once it has a fix.) For flight 61:

```bash
# on the PC (Pi on the hotspot or Ethernet)
scp 'trackerpi@<pi>:Tracker/logs/field/flight_0061_*.mp4' 'trackerpi@<pi>:Tracker/logs/runs/flight_0061*.csv' .
```
Send the CSV, the `.mp4` pieces and the FC's `.bin` log to Claude. Runs from before this
change are still named `run_<Pi clock>.csv`.
