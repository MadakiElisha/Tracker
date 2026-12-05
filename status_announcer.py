"""Short tracker status messages for the pilot and the ground station.

The tracker decides on board; without this, nobody beyond Wi-Fi range can tell whether it is
locked. StatusAnnouncer turns the per-frame lock state into a few short text messages, sent
only when something changes:

    TRK READY 29fps hailo          once, after start-up
    TRK LOCKED #7 person           new lock (RC CH7, tap, keyboard)
    TRK LOST #7 searching          locked target out of sight for lost_after_s
    TRK REACQUIRED #7              seen again after a LOST message
    TRK REID #7->#12               re-ID moved the lock to a new track id
    TRK RELEASED                   lock released (CH8, timeout, pilot)
    TRK VIDEO LOST / TRK VIDEO OK  camera frames stopped / resumed

tracker.py sends them to the flight controller as MAVLink STATUSTEXT (fc.send_status), which
forwards them to every other link: Mission Planner over the telemetry radio, MAVProxy in HITL.

Rate limit: at most one message per min_interval_s. A change that arrives sooner waits; for
each kind (lock / video) only the newest waiting state is sent, most severe first, and a LOST
that recovers before it could be sent is dropped rather than sent late. Off unless --status-text / fc.status_text is set.
"""
from __future__ import annotations

import time

INFO, NOTICE, WARNING = 6, 5, 4          # MAV_SEVERITY
MAX_LEN = 50                             # STATUSTEXT text field


class StatusAnnouncer:
    def __init__(self, send, min_interval_s: float = 1.0, lost_after_s: float = 0.5,
                 video_lost_after_s: float = 1.0, clock=time.monotonic):
        self._send = send
        self.min_interval_s = float(min_interval_s)
        self.lost_after_s = float(lost_after_s)
        self.video_lost_after_s = float(video_lost_after_s)
        self._clock = clock
        self._last_sent_t = None
        self._pending = {}                # key -> (text, severity) waiting for the rate limit
        self._ready_sent = False
        self._locked = None               # id we last reported as locked
        self._lost_reported = False
        self._unseen_since = None
        self._video_lost_reported = False
        self._no_video_since = None
        self.sent = []                    # every message actually sent (tests, run log)

    # -- public -------------------------------------------------------------------
    def ready(self, fps: float, backend: str):
        if not self._ready_sent:
            self._ready_sent = True
            self._emit(f"TRK READY {fps:.0f}fps {backend}", INFO, 'ready')

    def update(self, locked_id, visible: bool, cls_name: str = "", video_ok: bool = True):
        now = self._clock()
        self._video(video_ok, now)
        if not video_ok and locked_id is not None and locked_id == self._locked:
            self._flush(now)              # no frames: VIDEO LOST says it; don't also call the target lost
            return
        if locked_id is None:
            if self._locked is not None:
                self._locked, self._lost_reported, self._unseen_since = None, False, None
                self._emit("TRK RELEASED", NOTICE, 'lock')
        elif self._locked is None:
            self._locked, self._lost_reported = locked_id, False
            self._unseen_since = None if visible else now
            self._emit(f"TRK LOCKED #{locked_id} {cls_name}".strip(), NOTICE, 'lock')
        else:
            if locked_id != self._locked:
                old, self._locked = self._locked, locked_id
                if self._lost_reported:
                    self._lost_reported = False
                    self._emit(f"TRK REACQUIRED #{locked_id} (was #{old})", NOTICE, 'lock')
                else:
                    self._emit(f"TRK REID #{old}->#{locked_id}", NOTICE, 'lock')
            if visible:
                self._unseen_since = None
                if self._lost_reported:
                    self._lost_reported = False
                    if self._pending.get('lock', ('',))[0].startswith(f"TRK LOST #{locked_id} "):
                        del self._pending['lock']     # recovered before LOST went out: say nothing
                    else:
                        self._emit(f"TRK REACQUIRED #{locked_id}", NOTICE, 'lock')
            else:
                if self._unseen_since is None:
                    self._unseen_since = now
                if not self._lost_reported and now - self._unseen_since >= self.lost_after_s:
                    self._lost_reported = True
                    if self._pending.get('lock', ('',))[0] == f"TRK REACQUIRED #{locked_id}":
                        del self._pending['lock']     # back before REACQUIRED went out: still lost, say nothing
                    else:
                        self._emit(f"TRK LOST #{locked_id} searching", WARNING, 'lock')
        self._flush(now)

    # -- internals ----------------------------------------------------------------
    def _video(self, ok: bool, now: float):
        if ok:
            self._no_video_since = None
            if self._video_lost_reported:
                self._video_lost_reported = False
                self._emit("TRK VIDEO OK", NOTICE, 'video')
        else:
            if self._no_video_since is None:
                self._no_video_since = now
            if not self._video_lost_reported and now - self._no_video_since >= self.video_lost_after_s:
                self._video_lost_reported = True
                self._emit("TRK VIDEO LOST", WARNING, 'video')

    def _emit(self, text: str, severity: int, key: str):
        self._pending.pop(key, None)                  # newest state of each kind wins ...
        self._pending[key] = (text[:MAX_LEN], severity)   # ... and goes to the back of the queue
        self._flush(self._clock())

    def _flush(self, now: float):
        if not self._pending:
            return
        if self._last_sent_t is not None and now - self._last_sent_t < self.min_interval_s:
            return
        key = min(self._pending, key=lambda k: self._pending[k][1])   # most severe first; ties: oldest
        text, sev = self._pending.pop(key)
        self._really_send(text, sev, now)

    def _really_send(self, text: str, severity: int, now: float):
        self._last_sent_t = now
        self.sent.append(text)
        try:
            self._send(text, severity)
        except Exception:                 # a status line must never stop the tracker
            pass
