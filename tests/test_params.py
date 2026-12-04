"""The MVP ArduPilot parameter files (H743 and F405) must agree with the tracker's own config."""
import os
import re

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
import pytest

FILES = {'h743': 'mvp_13in_dakeh743.param', 'f405': 'mvp_13in_dakef405.param'}
# per board: (ELRS serial port, companion-computer serial port)
PORTS = {'h743': (5, 6), 'f405': (2, 3)}
# per board: serial port of the ground-station telemetry radio (MicoAir), if fitted
GCS_PORT = {'h743': 2, 'f405': None}


def load_params(name):
    out = {}
    for n, line in enumerate(open(os.path.join(ROOT, 'params', FILES[name])), 1):
        line = line.split('#', 1)[0].strip()
        if not line:
            continue
        m = re.fullmatch(r'([A-Z][A-Z0-9_]*),\s*(-?[0-9.]+)', line)
        assert m, f"line {n}: not NAME,VALUE: {line!r}"
        assert m.group(1) not in out, f"line {n}: {m.group(1)} set twice"
        out[m.group(1)] = float(m.group(2))
    return out


ALL = {b: load_params(b) for b in FILES}


def mav_instance(P, serial):
    """ArduPilot numbers MAVLink stream-rate sets (MAVn_) by MAVLink PORT ORDER, not serial number:
    MAV1 = SERIAL0 (USB), then each serial port set to MAVLink in turn."""
    mav_ports = [0] + sorted(int(k[6]) for k, v in P.items()
                             if re.fullmatch(r'SERIAL[1-9]_PROTOCOL', k) and v in (1, 2))
    return mav_ports.index(serial) + 1


@pytest.mark.parametrize('board', sorted(FILES))
def test_no_pre_4_7_stream_rate_names(board):
    """SRn_ was renamed MAVn_ in ArduPilot 4.7; the FC (4.8-dev) ignores SRn_ lines."""
    assert not [k for k in ALL[board] if re.match(r'SR\d_', k)]
CFG = yaml.safe_load(open(os.path.join(ROOT, 'config.yaml')))


@pytest.mark.parametrize('board', sorted(FILES))
def test_file_parses_and_names_fit_ardupilot_limit(board):
    P = ALL[board]
    assert len(P) > 50
    assert all(len(k) <= 16 for k in P), [k for k in P if len(k) > 16]


@pytest.mark.parametrize('board', sorted(FILES))
def test_tracker_rc_channels_are_ignored_by_ardupilot(board):
    P = ALL[board]
    rc = CFG['rc']
    for key in ('lock_channel', 'release_channel', 'filter_channel'):
        ch = rc[key]
        assert P.get(f'RC{ch}_OPTION') == 0, f"RC{ch}_OPTION must be 0: the tracker reads CH{ch}"
        assert P['FLTMODE_CH'] != ch


@pytest.mark.parametrize('board', sorted(FILES))
def test_guided_is_on_the_mode_switch_and_guided_id_matches(board):
    P = ALL[board]
    assert CFG['safety']['guided_mode_id'] == 4
    assert 4 in {P[f'FLTMODE{i}'] for i in range(1, 7)}


@pytest.mark.parametrize('board', sorted(FILES))
def test_fence_is_outside_the_tracker_leash(board):
    P = ALL[board]
    s = CFG['safety']
    assert P['FENCE_ENABLE'] == 1
    # leash settings arrive with the safety PR; 150 m + 30 m are its defaults
    assert P['FENCE_RADIUS'] >= s.get('leash_m', 150.0) + s.get('leash_rtl_margin_m', 30.0)
    assert P['FENCE_ALT_MAX'] > CFG['flight']['max_altitude']


@pytest.mark.parametrize('board', sorted(FILES))
def test_guided_timeout_and_accel_match_validation(board):
    P = ALL[board]
    assert P['GUID_TIMEOUT'] <= 1.0
    assert P['WP_ACC'] == 4                             # the offline model's max_accel (4 m/s^2)


@pytest.mark.parametrize('board', sorted(FILES))
def test_companion_link_matches_tracker_expectations(board):
    P = ALL[board]
    rc, link = PORTS[board]
    assert P[f'SERIAL{link}_PROTOCOL'] == 2
    assert P[f'SERIAL{link}_BAUD'] * 1000 >= CFG['fc']['baud'] * 0.99      # 921 -> 921600
    m = mav_instance(P, link)
    assert P[f'MAV{m}_POSITION'] >= 10 and P[f'MAV{m}_EXTRA1'] >= 20 and P[f'MAV{m}_RC_CHAN'] >= 5
    assert P[f'SERIAL{rc}_PROTOCOL'] == 23                                  # ELRS / CRSF
    allowed = {f'SERIAL{link}_PROTOCOL'}
    if GCS_PORT[board] is not None:
        allowed.add(f'SERIAL{GCS_PORT[board]}_PROTOCOL')
    other_mavlink = [k for k, v in P.items() if re.fullmatch(r'SERIAL\d_PROTOCOL', k) and v == 2
                     and k not in allowed]
    assert not other_mavlink, other_mavlink
    ports = [p for p in (rc, link, GCS_PORT[board]) if p is not None]
    assert len(set(ports)) == len(ports), ports                              # no UART used twice


@pytest.mark.parametrize('board', sorted(FILES))
def test_failsafes_present_and_no_arming_checks_skipped(board):
    P = ALL[board]
    for k in ('FS_THR_ENABLE', 'BATT_FS_LOW_ACT', 'BATT_FS_CRT_ACT', 'FS_EKF_ACTION', 'FS_CRASH_CHECK'):
        assert P[k] > 0, k
    assert 'ARMING_CHECK' not in P and 'ARMING_SKIPCHK' not in P


@pytest.mark.parametrize('board', sorted(FILES))
def test_battery_thresholds_ordered(board):
    P = ALL[board]
    assert P['MOT_BAT_VOLT_MIN'] < P['BATT_CRT_VOLT'] < P['BATT_LOW_VOLT'] < P['MOT_BAT_VOLT_MAX']
    assert P['BATT_CRT_MAH'] < P['BATT_LOW_MAH'] < P['BATT_CAPACITY']


@pytest.mark.parametrize('board', sorted(FILES))
def test_battery_is_the_8000mah_pack(board):
    P = ALL[board]
    assert P['BATT_CAPACITY'] == 8000
    assert P['BATT_LOW_MAH'] == 0.30 * 8000 and P['BATT_CRT_MAH'] == 0.20 * 8000   # RTL at 30 %, land at 20 %


def test_h743_ground_station_radio():
    P = ALL['h743']
    assert P['SERIAL2_PROTOCOL'] == 2 and P['SERIAL2_BAUD'] == 57       # MicoAir, not the Pi's 921600
    assert mav_instance(P, 6) == 3 and mav_instance(P, 2) == 2
    assert P['MAV3_POSITION'] > P['MAV2_POSITION']                      # the tracker gets the fast stream


def test_f405_differs_only_where_the_board_does():
    """Same safety/flight settings on both boards; only ports and the notch mode may differ."""
    a, b = ALL['h743'], ALL['f405']
    allowed = {'INS_HNTCH_OPTS'} | {k for k in set(a) | set(b) if re.match(r'(SERIAL|SR|MAV)\d', k)}
    diff = sorted(k for k in set(a) | set(b) if k not in allowed and a.get(k) != b.get(k))
    assert not diff, diff


@pytest.mark.parametrize('board', sorted(FILES))
def test_current_limit_protects_the_60a_esc(board):
    """4-in-1 ESC rated 60 A per motor; motors can pull 67 A at full throttle (13x9x3, 6S)."""
    P = ALL[board]
    assert P['MOT_BAT_CURR_MAX'] / 4 <= 60 * 0.8          # average per motor leaves >= 20 % margin
    assert P['MOT_BAT_CURR_MAX'] >= 4 * 16                # far above hover (~4 A per motor) and following


@pytest.mark.parametrize('board', sorted(FILES))
def test_values_measured_in_the_first_h743_flights(board):
    """2 Dec logs: spin values that flew, hover at ArduPilot's floor, the notch that flew, DShot300."""
    P = ALL[board]
    assert P['MOT_SPIN_ARM'] == 0.06 and P['MOT_SPIN_MIN'] == 0.10 and P['MOT_THST_HOVER'] == 0.125
    assert (P['INS_HNTCH_FREQ'], P['INS_HNTCH_BW'], P['INS_HNTCH_OPTS']) == (40, 20, 0)   # flight 4; 40/40 oscillated
    assert P['INS_LOG_BAT_MASK'] == 1 and P['MOT_PWM_TYPE'] == 5         # FFT data to set it properly
    assert P['RC11_OPTION'] == 17 and 11 not in (CFG['rc']['lock_channel'], CFG['rc']['release_channel'],
                                                  CFG['rc']['filter_channel'])


# Seen on the H743 (ArduCopter 4.8.0-dev, 4 Dec): these old names do not exist any more, so the
# file loaded without them and the FC kept its defaults (e.g. ATC_ANGLE_MAX 30, RTL_ALT_M 15).
PRE_4_7_NAMES = {'WPNAV_SPEED', 'WPNAV_ACCEL', 'LOIT_SPEED', 'ANGLE_MAX', 'RTL_ALT', 'RTL_SPEED', 'LAND_SPEED'}


@pytest.mark.parametrize('board', sorted(FILES))
def test_parameter_names_exist_on_ardupilot_4_8(board):
    P = ALL[board]
    assert not PRE_4_7_NAMES & set(P)
    assert P['ATC_ANGLE_MAX'] == 35 and P['RTL_ALT_M'] == 20 and P['WP_SPD'] == 10
    assert P['LOIT_SPEED_MS'] == 8 and P['RTL_SPEED_MS'] == 5 and P['LAND_SPD_MS'] == 0.5


def test_crsf_passthrough_telemetry_kept():
    assert ALL['h743']['RC_OPTIONS'] == 32      # as configured on the FC: T15 telemetry screen
