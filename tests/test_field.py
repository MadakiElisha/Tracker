"""Field auto-start: status messages, crash-safe recording, the run script and the service."""
import os
import subprocess
import sys
from unittest import mock

import pytest
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from status_announcer import StatusAnnouncer, WARNING   # noqa: E402


class Clock:
    def __init__(self): self.t = 100.0
    def __call__(self): return self.t


def make(**kw):
    clk, out = Clock(), []
    a = StatusAnnouncer(lambda text, sev: out.append((text, sev)), clock=clk, **kw)
    return a, clk, out


# ---- status messages ---------------------------------------------------------------------------
def test_lock_lost_reacquired_released():
    a, clk, out = make()
    a.update(None, False)
    assert out == []                                          # nothing to say while idle
    a.update(7, True, "pedestrian")
    assert out[-1][0] == "TRK LOCKED #7 pedestrian"
    clk.t += 1.1; a.update(7, False)
    clk.t += 0.3; a.update(7, False)
    assert len(out) == 1                                      # a short dropout is not news
    clk.t += 0.3; a.update(7, False)
    assert out[-1] == ("TRK LOST #7 searching", WARNING)
    clk.t += 1.1; a.update(7, True)
    assert out[-1][0] == "TRK REACQUIRED #7"
    clk.t += 1.1; a.update(None, False)
    assert out[-1][0] == "TRK RELEASED"
    assert len(out) == 4


def test_messages_are_only_sent_on_change():
    a, clk, out = make()
    for _ in range(200):
        clk.t += 0.033
        a.update(7, True, "pedestrian")
    assert len(out) == 1


def test_rate_limit_holds_then_sends_newest():
    a, clk, out = make(min_interval_s=1.0)
    a.update(7, True)
    clk.t += 0.1; a.update(None, False)                       # released 0.1 s later: held
    assert [m for m, _ in out] == ["TRK LOCKED #7"]
    clk.t += 1.0; a.update(None, False)
    assert out[-1][0] == "TRK RELEASED"


def test_lost_that_recovers_before_it_is_sent_is_dropped():
    a, clk, out = make(min_interval_s=1.0, lost_after_s=0.5)
    a.update(7, True)                                         # LOCKED at t=100
    clk.t += 0.6; a.update(7, False)                          # unseen since 100.6
    clk.t += 0.2; a.update(7, False)                          # still unseen, not 0.5 s yet
    a.update(7, False)
    clk.t += 0.15; a.update(7, False)                         # 0.55 s unseen: LOST, but rate-limited (0.95 s)
    clk.t += 0.02; a.update(7, True)                          # back before LOST went out
    clk.t += 2.0; a.update(7, True)
    assert [m for m, _ in out] == ["TRK LOCKED #7"]


def test_reid_and_lost_then_new_id():
    a, clk, out = make()
    a.update(7, True)
    clk.t += 1.1; a.update(12, True)
    assert out[-1][0] == "TRK REID #7->#12"
    clk.t += 1.1; a.update(12, False); clk.t += 0.6; a.update(12, False)
    assert out[-1][0].startswith("TRK LOST #12")
    clk.t += 1.1; a.update(15, True)
    assert out[-1][0] == "TRK REACQUIRED #15 (was #12)"


def test_video_loss_is_reported_once_and_not_as_target_lost():
    a, clk, out = make()
    a.update(7, True)
    for _ in range(40):
        clk.t += 0.05; a.update(7, False, video_ok=False)
    assert [m for m, _ in out] == ["TRK LOCKED #7", "TRK VIDEO LOST"]
    clk.t += 1.1; a.update(7, True)
    assert out[-1][0] == "TRK VIDEO OK"


def test_ready_once_and_text_fits_statustext():
    a, clk, out = make()
    a.ready(29.4, "hailo"); clk.t += 2; a.ready(30, "hailo")
    assert [m for m, _ in out] == ["TRK READY 29fps hailo"]
    clk.t += 2; a.update(123456789, True, "x" * 80)
    assert all(len(m) <= 50 for m, _ in out)


def test_send_failure_never_raises():
    a = StatusAnnouncer(mock.Mock(side_effect=OSError("link down")))
    a.update(7, True)                                         # must not raise


# ---- FC side -----------------------------------------------------------------------------------
def test_ardupilot_send_status_uses_statustext():
    import threading
    import fc_interface5 as fci
    b = fci.ArduPilotBackend.__new__(fci.ArduPilotBackend)
    b.master, b._tx_lock = mock.Mock(), threading.Lock()
    b.fc_cfg, b.target_system = {}, 1
    b.master.mav.srcSystem, b.master.mav.srcComponent = 255, 0
    seen = []
    b.master.mav.statustext_send.side_effect = lambda *a: seen.append(
        (b.master.mav.srcSystem, b.master.mav.srcComponent))
    b.send_status("TRK LOCKED #7 pedestrian " + "y" * 60, 5)
    sev, data = b.master.mav.statustext_send.call_args[0]
    assert sev == 5 and isinstance(data, bytes) and len(data) == 50
    assert seen == [(1, 191)]                                  # sent as the drone's onboard computer
    assert (b.master.mav.srcSystem, b.master.mav.srcComponent) == (255, 0)   # everything else unchanged
    assert callable(getattr(fci.FCInterface, 'send_status', None))


# ---- recording -----------------------------------------------------------------------------------
def test_recorder_default_is_one_file(tmp_path):
    import numpy as np
    from demo_control import VideoRecorder
    r = VideoRecorder(str(tmp_path / "run.mp4"), 20.0, (64, 48))
    for _ in range(5):
        r.write(np.zeros((48, 64, 3), np.uint8))
    r.close()
    assert r.paths == [str(tmp_path / "run.mp4")] and os.path.getsize(tmp_path / "run.mp4") > 0


def test_recorder_segments(tmp_path):
    import numpy as np
    from demo_control import VideoRecorder
    clk = Clock()
    r = VideoRecorder(str(tmp_path / "flight_0001.mp4"), 20.0, (64, 48), segment_s=60, clock=clk)
    for i in range(30):
        clk.t += 5                                            # 150 s of frames
        r.write(np.zeros((48, 64, 3), np.uint8))
    r.close()
    names = [os.path.basename(p) for p in r.paths]
    assert names == ["flight_0001_000.mp4", "flight_0001_001.mp4", "flight_0001_002.mp4"]
    assert all(os.path.getsize(p) > 0 for p in r.paths)


# ---- run script + service ------------------------------------------------------------------------
def run_field(tmp_path, **env_lines):
    lines = {"CAMERA": "imx519_78", "MODEL": "", "PROFILE": "pedestrian", "CONNECT": "/dev/null",
             "NO_FLY": "1", "RECORD_SEGMENT_S": "60", "EXTRA_ARGS": ""}
    lines.update(env_lines)
    envf = tmp_path / "field.env"
    envf.write_text("".join(f'{k}="{v}"\n' for k, v in lines.items()))
    env = dict(os.environ, TRACKER_PY="echo", FIELD_ENV=str(envf), FIELD_LOG_DIR=str(tmp_path / "logs"),
               FIELD_WAIT_S="0")
    p = subprocess.run(["bash", os.path.join(ROOT, "scripts", "run_field.sh")], env=env,
                       capture_output=True, text=True, check=True)
    return p.stdout.strip().splitlines()[-1].split()


def parse(argv):
    import tracker
    cfg = yaml.safe_load(open(os.path.join(ROOT, "config.yaml")))
    assert argv[0] == "tracker.py"
    return tracker.build_parser(cfg).parse_args(argv[1:])


def test_run_field_args_are_valid_tracker_args(tmp_path):
    args = parse(run_field(tmp_path))
    assert args.no_fly and args.no_display and args.status_text
    assert args.source == "csi:0" and args.camera == "imx519_78" and args.profile == "pedestrian"
    assert args.record.endswith("flight_0001.mp4") and args.record_segment_s == 60
    assert parse(run_field(tmp_path)).record.endswith("flight_0002.mp4")     # numbered, never overwritten


def test_run_field_flying_model_and_no_recording(tmp_path):
    args = parse(run_field(tmp_path, NO_FLY="0", MODEL="yolo11n_hailo_model", RECORD_SEGMENT_S="0",
                           EXTRA_ARGS="--det-conf 0.1"))
    assert not args.no_fly and args.model == "yolo11n_hailo_model" and args.record is None
    assert args.det_conf == 0.1


def test_run_field_without_env_does_nothing(tmp_path):
    env = dict(os.environ, TRACKER_PY="false", FIELD_ENV=str(tmp_path / "missing.env"))
    p = subprocess.run(["bash", os.path.join(ROOT, "scripts", "run_field.sh")], env=env,
                       capture_output=True, text=True)
    assert p.returncode == 0 and "auto-start is off" in p.stdout


def test_tracker_defaults_unchanged():
    import tracker
    cfg = yaml.safe_load(open(os.path.join(ROOT, "config.yaml")))
    a = tracker.build_parser(cfg).parse_args([])
    assert a.status_text is False and a.record is None and a.record_segment_s == 0
    assert a.no_fly is False and a.connect == "127.0.0.1:14550"


def test_service_and_example_env():
    unit = open(os.path.join(ROOT, "deployment", "tracker-field.service")).read()
    for s in ("ConditionPathExists=@REPO@/field.env", "Restart=on-failure", "KillSignal=SIGINT",
              "User=@USER@", "run_field.sh"):
        assert s in unit, s
    cfg = yaml.safe_load(open(os.path.join(ROOT, "config.yaml")))
    ex = {}
    for line in open(os.path.join(ROOT, "deployment", "field.env.example")):
        line = line.split("#", 1)[0].strip()
        if line:
            k, v = line.split("=", 1)
            ex[k] = v.strip('"')
    assert ex["CAMERA"] in cfg["camera"]["sensors"] and ex["PROFILE"] in cfg["profiles"]
    assert ex["NO_FLY"] == "1"                                # first field runs are watch-only
    assert "*.env" in open(os.path.join(ROOT, ".gitignore")).read()   # field.env stays local


def test_hotspot_default_channel_is_the_one_that_works_on_the_pi():
    """Channel 36 would not start on the Pi 5 (4 Dec, Nigeria); 149 did."""
    s = open(os.path.join(ROOT, "scripts", "field_autostart.sh")).read()
    assert 'CH="${3:-149}"' in s and "802-11-wireless.band a" in s


def test_hud_badge_in_watch_only(monkeypatch):
    """Watch-only flights showed 'GROUNDED' while airborne; now WATCHING / LOCKED. Normal mode unchanged."""
    import numpy as np
    import tracker
    from tracker_state import TrackerState
    from pid_controller2 import TrackerPID
    cfg = yaml.safe_load(open(os.path.join(ROOT, "config.yaml")))
    texts = []
    monkeypatch.setattr(tracker.cv2, "putText", lambda img, text, *a, **k: texts.append(text))

    def badge(no_fly, locked, airborne):
        texts.clear()
        st = TrackerState()
        st.locked_id, st.is_airborne = locked, airborne
        tracker.draw_hud(np.zeros((480, 640, 3), np.uint8), st, [], None, 30.0, TrackerPID(cfg),
                         "any", no_fly, cfg)
        return [t for t in texts if t in ("GROUNDED", "TRACKING", "SCANNING", "WATCHING", "LOCKED")]

    assert badge(True, None, False) == ["WATCHING"]
    assert badge(True, 7, False) == ["LOCKED"]
    assert badge(False, None, False) == ["GROUNDED"]
    assert badge(False, 7, True) == ["TRACKING"] and badge(False, None, True) == ["SCANNING"]


def test_lost_reacquired_blip_lost_again_sends_one_lost():
    """5 Dec: 'LOST #136' went out twice: a one-frame sighting queued REACQUIRED, then LOST again."""
    a, clk, out = make(min_interval_s=1.0, lost_after_s=0.5)
    a.update(136, True)                                   # LOCKED
    clk.t += 1.2; a.update(136, False); clk.t += 0.6; a.update(136, False)   # LOST sent
    clk.t += 0.1; a.update(136, True)                     # blip: REACQUIRED queued (rate limit)
    clk.t += 0.1; a.update(136, False); clk.t += 0.6; a.update(136, False)  # lost again
    clk.t += 2.0; a.update(136, False)
    assert [m for m, _ in out] == ["TRK LOCKED #136", "TRK LOST #136 searching"]
