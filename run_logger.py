#!/usr/bin/env python3
"""
Drone Tracker — per-frame CSV run log.

One row per vision-loop iteration. analyze_run.py scores a run from this file,
so every sim/flight leaves evidence you can review afterwards.
"""
import csv
import time
from pathlib import Path
from typing import Optional

MIN_GPS_EPOCH_S = 1.6e9          # 2020-09: anything earlier is "no GPS time yet"


def utc_text(utc_s) -> str:
    """GPS time from the FC as '2026-12-14T13:05:07Z'; '' when there is none yet."""
    if not utc_s or utc_s < MIN_GPS_EPOCH_S:
        return ""
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(utc_s))


def log_path(directory, name: Optional[str] = None, now=time.localtime) -> Path:
    """logs/runs/<name>.csv (field runs: the flight number, like the videos), else the Pi-clock
    name run_YYYYMMDD_HHMMSS.csv. An existing file is never overwritten: _2, _3 ... is added."""
    base = name if name else time.strftime("run_%Y%m%d_%H%M%S", now())
    p = Path(directory) / f"{base}.csv"
    n = 2
    while p.exists():
        p = Path(directory) / f"{base}_{n}.csv"
        n += 1
    return p

FIELDS = [
    "t", "frame", "fps", "airborne", "mode", "alt", "battery",
    "tracks", "locked_id", "target_visible", "lost_frames",
    "err_x", "err_y", "area", "setpoint",
    "cmd_vx", "cmd_vz", "cmd_yaw",
    "safety_action", "safety_reason", "errors",
    "gs", "v_fwd", "tilt_deg", "det_ms", "reid",
    "t_read", "tilt_now_deg", "seg",
    "cpu_temp_c", "throttled", "dist_home",
    "target_no", "utc",       # target number (kept through re-ID); GPS time from the FC, UTC ('' before a fix)   # Pi health (pi_health.py) and leash distance (m)    # frame-read time (s) and the UNSYNCED latest lean: input of scripts/calibrate_sync.py      # ground speed, forward speed, lean, detector ms, re-ID state
]


class RunLogger:
    def __init__(self, directory: str, enabled: bool = True,
                 clock=time.time, flush_every: int = 10, name: Optional[str] = None):
        self.enabled = enabled
        self._clock = clock
        self._n = 0
        self._flush_every = flush_every
        self.path: Optional[Path] = None
        self._fh = None
        self._w = None
        self._t0 = None
        if enabled:
            Path(directory).mkdir(parents=True, exist_ok=True)
            self.path = log_path(directory, name)
            self._fh = open(self.path, "w", newline="")
            self._w = csv.DictWriter(self._fh, fieldnames=FIELDS)
            self._w.writeheader()

    def row(self, **kw):
        if not self.enabled:
            return
        now = self._clock()
        self._t0 = self._t0 if self._t0 is not None else now
        rec = {k: "" for k in FIELDS}
        rec.update({k: v for k, v in kw.items() if k in FIELDS})
        rec["t"] = round(now - self._t0, 3)
        self._w.writerow(rec)
        self._n += 1
        if self._n % self._flush_every == 0:
            self._fh.flush()

    def close(self):
        if self._fh:
            self._fh.flush()
            self._fh.close()
            self._fh = None
