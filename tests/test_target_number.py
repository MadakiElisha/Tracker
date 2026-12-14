"""One number per target (kept through re-ID), run CSVs named by flight, GPS time in the log.

Display and logging only: none of this changes what the tracker locks or how it flies."""
import csv
import os
import sys
import time
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from status_announcer import StatusAnnouncer          # noqa: E402
from tracker_state import TrackerState                 # noqa: E402
import run_logger                                       # noqa: E402


class Clock:
    def __init__(self): self.t = 100.0
    def __call__(self): return self.t


def make():
    clk, out = Clock(), []
    return StatusAnnouncer(lambda text, sev: out.append(text), clock=clk), clk, out


def step(a, clk, *args, dt=1.1, **kw):
    a.update(*args, **kw); clk.t += dt


# ---- tracker state -------------------------------------------------------------------------------
def test_target_number_survives_reid_and_clears_on_release():
    s = TrackerState()
    assert s.lock_label() == "NONE" and s.target_no is None
    s.lock_target(45, "pedestrian", "RC_LOCK")
    assert (s.locked_id, s.target_no, s.lock_label()) == (45, 45, "T45")
    s.relock(839)                                     # re-ID: same target, new track id
    assert (s.locked_id, s.target_no, s.lock_label()) == (839, 45, "T45 (839)")
    assert s.lost_frames[839] == 0
    s.release_lock("RC_RELEASE")
    assert s.locked_id is None and s.target_no is None and s.lock_label() == "NONE"
    s.lock_target(1305, "pedestrian", "RC_LOCK")      # a new lock starts a new number
    assert s.target_no == 1305


# ---- TRK messages ------------------------------------------------------------------------------
def test_reid_move_keeps_the_target_number_and_says_nothing():
    a, clk, out = make()
    step(a, clk, 45, True, "pedestrian", target_no=45)
    step(a, clk, 839, True, "pedestrian", target_no=45)     # silent re-ID move
    step(a, clk, 1923, True, "pedestrian", target_no=45)
    step(a, clk, None, False)
    assert out == ["TRK LOCKED #45 pedestrian", "TRK RELEASED"]


def test_lost_then_found_under_a_new_track_is_reacquired_with_the_same_number():
    a, clk, out = make()
    step(a, clk, 45, True, "pedestrian", target_no=45)
    step(a, clk, 45, False, target_no=45)                   # out of sight > lost_after_s
    step(a, clk, 45, False, target_no=45)
    step(a, clk, 839, True, target_no=45)                   # re-ID found the target again
    assert out == ["TRK LOCKED #45 pedestrian", "TRK LOST #45 searching", "TRK REACQUIRED #45"]


def test_locking_a_different_target_is_a_new_lock():
    a, clk, out = make()
    step(a, clk, 45, True, "pedestrian", target_no=45)
    step(a, clk, 70, True, "pedestrian", target_no=70)      # e.g. a GCS tap on someone else
    assert out == ["TRK LOCKED #45 pedestrian", "TRK LOCKED #70 pedestrian"]


def test_without_target_number_messages_are_as_before():
    a, clk, out = make()
    step(a, clk, 7, True, "person")
    step(a, clk, 12, True)
    assert out == ["TRK LOCKED #7 person", "TRK REID #7->#12"]


# ---- run CSV name and GPS time -----------------------------------------------------------------
def test_run_csv_named_by_flight_and_never_overwritten(tmp_path):
    a = run_logger.RunLogger(str(tmp_path), name="flight_0060")
    a.close()
    b = run_logger.RunLogger(str(tmp_path), name="flight_0060")
    b.close()
    assert a.path.name == "flight_0060.csv" and b.path.name == "flight_0060_2.csv"


def test_run_csv_default_name_unchanged(tmp_path):
    r = run_logger.RunLogger(str(tmp_path))
    r.close()
    assert r.path.name.startswith("run_") and r.path.suffix == ".csv"


def test_csv_has_target_number_and_utc_and_keeps_old_columns(tmp_path):
    old = ["t", "frame", "locked_id", "target_visible", "err_x", "err_y", "area", "setpoint",
           "cmd_vx", "reid", "seg", "dist_home"]
    r = run_logger.RunLogger(str(tmp_path), name="f")
    r.row(frame=1, locked_id=839, target_no=45, utc=run_logger.utc_text(1797253507.0))
    r.close()
    rows = list(csv.DictReader(open(r.path)))
    assert all(c in rows[0] for c in old)
    assert rows[0]["target_no"] == "45" and rows[0]["utc"] == "2026-12-14T13:05:07Z"


def test_utc_text_is_blank_without_gps_time():
    assert run_logger.utc_text(None) == "" and run_logger.utc_text(0) == ""
    assert run_logger.utc_text(12.5) == ""            # seconds since boot, not a date


def test_fc_reads_gps_time_from_system_time():
    import fc_interface5 as fci
    b = fci.ArduPilotBackend('udp:127.0.0.1:14550')
    b._telem = {"utc_s": None}
    b._telem_lock = mock.MagicMock()
    b.target_component = 1
    from pymavlink import mavutil
    b._mavutil = mavutil
    b._last_rx = time.monotonic()
    msgs = [mock.Mock(**{"get_type.return_value": "SYSTEM_TIME", "time_unix_usec": 0}),
            mock.Mock(**{"get_type.return_value": "SYSTEM_TIME", "time_unix_usec": 1797253507_000000})]

    def recv(**kw):
        if msgs:
            return msgs.pop(0)
        b.running = False
        return None
    b.master = mock.Mock(recv_match=recv)
    b.running = True
    b._stream_telemetry()
    assert b._telem["utc_s"] == 1797253507.0


def test_run_field_names_the_csv_after_the_flight(tmp_path):
    from test_field import run_field, parse
    assert parse(run_field(tmp_path)).run_log_name == "flight_0001"
    assert parse(run_field(tmp_path)).run_log_name == "flight_0002"


def test_hud_and_box_label_show_the_target_number():
    import numpy as np
    import yaml
    import tracker
    from pid_controller2 import TrackerPID
    cfg = yaml.safe_load(open(os.path.join(ROOT, "config.yaml")))
    texts = []
    with mock.patch.object(tracker.cv2, "putText", lambda img, text, *a, **k: texts.append(text)):
        st = TrackerState()
        st.lock_target(45, "pedestrian", "RC_LOCK")
        st.relock(839)
        frame = np.zeros((480, 640, 3), np.uint8)
        track = [300, 200, 320, 260, 839, 0.8, 0]
        frame, box = tracker.draw_tracks(frame, [track], st.locked_id, {}, {0: "pedestrian"},
                                         target_no=st.target_no)
        tracker.draw_hud(frame, st, [track], box, 30.0, TrackerPID(cfg), "person", False, cfg)
    assert "[LOCK T45] ID:839 pedestrian 0.80" in texts
    assert "Lock   : T45 (839)" in texts
