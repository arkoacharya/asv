"""Unit tests of the ROS-free core (no rclpy, no pymavlink)."""

import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pixhawk_tools.core import ids, override, params, streams  # noqa: E402
from pixhawk_tools.core.link import (LINK_CONFIGURING, LINK_DISCONNECTED, LINK_STALE, LINK_STREAMING,  # noqa: E402
                                     RateMeter, RebootDetector, RttStats, SeqLoss, link_state)
from pixhawk_tools.core.monitor import MonitorCore  # noqa: E402
from pixhawk_tools.core.report import FAIL, INFO, PASS, WARN, worst  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
BASELINE = os.path.join(REPO, 'src', 'asv_bringup', 'config', 'boat', 'ardupilot_link.yaml')


def base():
    if os.path.exists(BASELINE):
        return params.load_baseline(BASELINE)
    pytest.skip('asv_bringup sources not next to pixhawk_tools')


def linked_values(b, version=(4, 7)):
    v = {params.name_for(s.name, version): s.value for s in b.settings}
    v.update({'RC_OPTIONS': 32, 'FS_THR_ENABLE': 1, params.name_for('MAV_OPTIONS', version): 0})
    return v


# ------------------------------------------------------------------------------ ids
def test_version_decoding_matches_sitl():
    # Rover 4.7.2 SITL reported flight_sw_version 67568383 (sandbox, 2026-11-30)
    assert ids.decode_version(67568383) == (4, 7, 2, 255)
    assert ids.version_string(67568383) == '4.7.2'
    assert ids.version_string((4 << 24) | (8 << 16) | (0 << 8) | 0) == '4.8.0-dev'
    assert 'Pixhawk6X' in ids.board_name(53 << 16) and 'V6X-v2' in ids.board_name(7001 << 16)
    assert ids.rover_mode_name(0) == 'MANUAL' and ids.rover_mode_name(99) == 'MODE_99'


# ------------------------------------------------------------------------------ params
def test_names_by_firmware_generation():
    assert params.name_for('MAV_GCS_SYSID', (4, 6)) == 'SYSID_MYGCS'
    assert params.name_for('MAV_GCS_SYSID', (4, 7)) == 'MAV_GCS_SYSID'
    assert params.name_for('MAV_GCS_SYSID', None) == 'MAV_GCS_SYSID'
    assert params.name_for('NET_P1_PORT', (4, 5)) == 'NET_P1_PORT'
    assert params.candidates('MAV_SYSID') == ['MAV_SYSID', 'SYSID_THISMAV']


def test_baseline_expands_network_settings():
    b = base()
    names = {s.name: s for s in b.settings}
    ip = [int(names['NET_P1_IP%d' % i].value) for i in range(4)]
    assert '.'.join(map(str, ip)) == b.jetson_ip
    assert names['NET_P1_TYPE'].value == 1 and names['NET_P2_TYPE'].value == 2
    assert names['NET_P1_PORT'].value == b.mavros_port and names['NET_P2_PORT'].value == b.tools_port
    assert names['MAV_GCS_SYSID'].value == ids.JETSON_SYSID
    assert names['NET_IPADDR3'].board_only and not names['NET_P1_PORT'].board_only
    assert all(s.transport == 'serial' for s in b.settings if s.name.startswith('SERIAL2'))
    assert not any(s.name.startswith('SERIAL2') for s in b.for_transport('eth'))


def test_baseline_rejects_two_subnets():
    with pytest.raises(ValueError):
        params.baseline_from_dict({'network': {'pixhawk_ip': '192.168.144.14', 'jetson_ip': '192.168.1.10',
                                               'netmask_bits': 24, 'mavros_port': 14550, 'tools_port': 14560}})


def test_compare_linked_passes_and_factory_lists_writes():
    b = base()
    checks, to_write = params.compare(b, linked_values(b), 'eth', (4, 7))
    assert worst(checks) == PASS and to_write == []
    factory = {'NET_ENABLE': 0, 'MAV_SYSID': 1, 'MAV_GCS_SYSID': 255, 'RC_OVERRIDE_TIME': 3.0}
    checks, to_write = params.compare(b, factory, 'eth', (4, 7))
    w = {s.name for s in to_write}
    assert w == {'NET_ENABLE', 'MAV_GCS_SYSID', 'RC_OVERRIDE_TIME'}       # only what exists can be written
    net_p1 = [c for c in checks if c.name == 'param NET_P1_PORT'][0]
    assert net_p1.level == WARN and 'appears after' in net_p1.value     # hidden tree: not a fault


def test_compare_reboot_pending_and_old_names():
    b = base()
    v = {'NET_ENABLE': 1, 'NET_P1_TYPE': 1}
    checks, _ = params.compare(b, v, 'eth', (4, 7))
    c = [c for c in checks if c.name == 'param NET_P1_PORT'][0]
    assert 'reboot pending' in c.value
    v46 = linked_values(b, (4, 6))
    assert 'SYSID_MYGCS' in v46 and 'MAV_GCS_SYSID' not in v46
    checks, to_write = params.compare(b, v46, 'eth', (4, 6))
    assert worst(checks) == PASS and not to_write


def test_compare_sitl_board_only():
    b = base()
    v = {k: x for k, x in linked_values(b).items() if not k.startswith(('NET_IPADDR', 'NET_NETMASK', 'NET_DHCP'))}
    checks, _ = params.compare(b, v, 'eth', (4, 7), sitl=True)
    assert worst(checks) == PASS and any(c.level == INFO for c in checks)
    checks, _ = params.compare(b, v, 'eth', (4, 7), sitl=False)
    assert worst(checks) == WARN      # a board without them: reboot pending / hidden, never silently PASS


def test_hazards():
    b = base()
    good = dict(linked_values(b), RC3_TRIM=1500, PILOT_STEER_TYPE=3)   # 3: set by the vehicle mapping (T-414)
    assert worst(params.check_hazards(b, good, (4, 7))) == PASS
    for bad, lvl in [({'RC_OVERRIDE_TIME': 0}, FAIL), ({'RC_OVERRIDE_TIME': -1}, FAIL), ({'RC_OVERRIDE_TIME': 3}, FAIL),
                     ({'RC_OPTIONS': 2}, FAIL), ({'RC_OPTIONS': 1}, FAIL), ({'RC_OPTIONS': 32 | 4}, PASS),
                     ({'FS_THR_ENABLE': 0}, WARN), ({'RC3_TRIM': 1064}, FAIL), ({'MAV_OPTIONS': 1}, WARN),
                     ({'PILOT_STEER_TYPE': 0}, FAIL)]:
        v = dict(good, **bad)
        assert worst(params.check_hazards(b, v, (4, 7))) == lvl, bad
    assert 'DISABLED' in params.override_time_meaning(0) and 'NEVER' in params.override_time_meaning(-1)


# ------------------------------------------------------------------------------ override
def rc_params(**kw):
    v = {'RCMAP_ROLL': 1, 'RCMAP_PITCH': 2, 'RCMAP_THROTTLE': 3, 'RCMAP_YAW': 4, 'MODE_CH': 8,
         'RC_OPTIONS': 32, 'RC_OVERRIDE_TIME': 0.5, 'MAV_GCS_SYSID': 245}
    v.update({'RC%d_OPTION' % c: 0 for c in range(1, 17)})
    v.update({'SERVO%d_FUNCTION' % n: 0 for n in range(1, 17)})
    v.update({'SERVO1_FUNCTION': 33, 'SERVO2_FUNCTION': 34, 'SERVO3_FUNCTION': 35, 'SERVO4_FUNCTION': 36})
    v.update(kw)
    return v


def test_choose_channel_avoids_everything_that_drives_something():
    assert override.choose_channel(rc_params()).channel == 16
    v = rc_params(RC16_OPTION=46, RC15_OPTION=0, SERVO9_FUNCTION=ids.SERVO_FUNCTION_RCIN1 + 14)  # RCIN15 -> servo 9
    c = override.choose_channel(v)
    assert c.channel == 14
    assert 'OPTION = 46' in c.reasons[16] and 'SERVO9' in c.reasons[15]
    v = rc_params(**{'RC%d_OPTION' % ch: 153 for ch in range(9, 17)})
    assert override.choose_channel(v).channel is None
    assert override.choose_channel(rc_params(MODE_CH=16)).channel == 15
    assert override.override_switch_channel(rc_params(RC10_OPTION=46)) == 10


def test_override_packets():
    p = override.packet(16, 1234)
    assert len(p) == 18 and p[15] == 1234
    assert p[:8] == [ids.OVR_IGNORE] * 8 and all(x == 0 for i, x in enumerate(p[8:], 9) if i != 16)
    r = override.release_packet(16)
    assert r[15] == ids.OVR_RELEASE_HIGH
    assert override.release_packet(3)[2] == 0


def test_switch_position_thresholds():
    # RC_Channel::read_3pos_switch: < 1200 LOW, > 1800 HIGH, outside 800..2200 invalid
    assert [override.switch_position(x) for x in (None, 700, 1000, 1199, 1200, 1500, 1800, 1801, 2000, 2300)] == \
        ['UNKNOWN', 'UNKNOWN', 'LOW', 'LOW', 'MIDDLE', 'MIDDLE', 'MIDDLE', 'HIGH', 'HIGH', 'UNKNOWN']


def test_explain_refusal():
    r = override.explain_refusal(rc_params(MAV_GCS_SYSID=255), 245, None, (4, 7))
    assert 'MAV_GCS_SYSID = 255' in r[0]
    r = override.explain_refusal(rc_params(SYSID_MYGCS=255, MAV_GCS_SYSID=None), 245, None, (4, 6))
    assert 'SYSID_MYGCS = 255' in r[0]
    assert any('disables' in x for x in override.explain_refusal(rc_params(RC_OVERRIDE_TIME=0), 245, None, (4, 7)))
    assert any('bit 1' in x for x in override.explain_refusal(rc_params(RC_OPTIONS=2), 245, None, (4, 7)))
    r = override.explain_refusal(rc_params(RC12_OPTION=46), 245, 1000, (4, 7))
    assert any('LOW' in x and 'RC12' in x for x in r)
    assert override.explain_refusal(rc_params(MAV_GCS_SYSID=240, MAV_GCS_SYSID_HI=250), 245, None, (4, 7))[0].startswith('no parameter')


# ------------------------------------------------------------------------------ streams
def test_plan_and_load():
    names = [s.name for s in streams.PLAN]
    assert len(names) == len(set(names)) and {'RC_CHANNELS', 'SERVO_OUTPUT_RAW', 'SYS_STATUS'} <= set(names)
    assert streams.by_name()['RC_CHANNELS'].rate_hz >= 20     # takeover detection
    load = streams.load_bytes_per_s()
    assert 4000 < load < 12000
    assert load < 0.1 * streams.serial_capacity_bytes_per_s(921600)
    assert load > 0.4 * streams.serial_capacity_bytes_per_s(115200)


def test_request_policy_backoff():
    pol = streams.RequestPolicy(low_fraction=0.6, min_interval_s=5, backoff_max_s=60)
    s = streams.by_name()['ATTITUDE']
    assert pol.due(s, None, 0.0)
    pol.sent(s, 0.0, True)
    assert not pol.due(s, 2.0, 1.0)            # low but too soon
    assert pol.due(s, 2.0, 5.1)                # re-request
    pol.sent(s, 5.1, True)
    assert not pol.due(s, 2.0, 12.0) and pol.due(s, 2.0, 15.2)   # backoff 10 s
    assert not pol.due(s, 10.0, 16.0)          # healthy: never due
    pol.reset()
    assert pol.due(s, 10.0, 16.0, force=True) and pol.due(s, None, 16.0)


# ------------------------------------------------------------------------------ link meters
def test_rate_meter():
    m = RateMeter(5.0)
    for i in range(51):
        m.add('A', i * 0.1)
    assert abs(m.rate('A', 5.0) - 10.0) < 0.3
    assert abs(m.window_max_gap('A', 5.0) - 0.1) < 1e-6
    assert m.rate('A', 9.0) <= 2.0                # stopped: decays instead of holding 10 Hz
    assert m.window_max_gap('A', 9.0) >= 4.0
    assert m.rate('A', 10.5) == 0.0               # and is gone once out of the window
    assert m.rate('B', 1.0) == 0.0 and m.silence('B', 1.0) is None


def test_seq_loss():
    s = SeqLoss()
    for q in [250, 251, 252, 255, 0, 1, 1, 2]:      # 253, 254 lost; wrap; one duplicate
        s.add(1, 1, q)
    assert s.lost[(1, 1)] == 2 and s.restarts[(1, 1)] == 0
    s.add(1, 1, 100)                                 # jump forward by 98: counted as loss
    s.add(1, 1, 10)                                  # backwards: restart
    assert s.restarts[(1, 1)] == 1
    assert 0 < s.loss_fraction(1, 1) < 1


def test_reboot_detector_and_rtt():
    r = RebootDetector()
    assert not r.update(10000) and not r.update(11000) and r.update(500) and r.reboots == 1
    assert not r.update(400 + 1500)                  # small jitter is not a reboot
    t = RttStats()
    for x in [1, 2, 3, 4, 100]:
        t.add(x)
    assert t.percentile(50) == 3 and t.percentile(100) == 100


def test_link_state_ladder():
    assert link_state(False, None, False) == LINK_DISCONNECTED
    assert link_state(True, 0.5, False) == LINK_CONFIGURING
    assert link_state(True, 0.5, True) == LINK_STREAMING
    assert link_state(True, 5.0, True) == LINK_STALE
    assert link_state(False, 5.0, True) == LINK_DISCONNECTED


# ------------------------------------------------------------------------------ monitor core
def feed(core, t0, t1, rates, connected=True):
    t = t0
    step = 0.01
    nxt = {k: t0 for k in rates}
    while t < t1:
        for topic, hz in rates.items():
            if hz and t >= nxt[topic]:
                core.on_stream(topic, t)
                if topic == '/mavros/rc/in':
                    core.on_rc_in(t, [1500] * 16)
                nxt[topic] += 1.0 / hz
        if connected and abs(t - round(t)) < step / 2:
            core.on_state(t, True, False, 'MANUAL', 3)
        t += step


def full_rates():
    return {s.topic: s.rate_hz for s in streams.PLAN if s.topic}


def test_monitor_requests_then_streams():
    c = MonitorCore()
    c.on_state(0.0, True, False, 'MANUAL', 3)
    snap, req = c.tick(0.5)
    assert len(req) == len(c.plan)                  # nothing measured yet: request all
    for s in req:
        c.requested(s, 0.5, True)
    feed(c, 0.5, 8.0, full_rates())
    snap, req = c.tick(8.0)
    assert req == [] and snap.link == LINK_STREAMING and snap.level == 0, snap.message
    assert snap.interval_requests == len(c.plan) and snap.rc_receiver_present


def test_monitor_fcu_reboot_rerequests_after_reconnect():
    c = MonitorCore()
    c.on_state(0.0, True, False, 'MANUAL', 3)
    for s in c.tick(0.1)[1]:
        c.requested(s, 0.1, True)
    feed(c, 0.1, 8.0, full_rates())
    c.on_state(8.5, False, False, 'MANUAL', 3)      # FCU rebooting: MAVROS times out
    snap, req = c.tick(12.0)
    assert snap.link in (LINK_STALE, LINK_DISCONNECTED) and snap.level == 2 and req == []
    c.on_state(13.0, True, False, 'MANUAL', 3)      # back: defaults ~1 Hz
    slow = {k: 1.0 for k in full_rates()}
    feed(c, 13.0, 14.0, slow)
    snap, req = c.tick(14.0)
    assert snap.reconnects == 1 and {s.name for s in req} >= {'RC_CHANNELS', 'ATTITUDE'}


def test_monitor_warnings():
    c = MonitorCore(override_switch_channel=12)
    c.on_state(0.0, True, True, 'MANUAL', 4)
    for s in c.tick(0.1)[1]:
        c.requested(s, 0.1, True)
    r = full_rates()
    r['/mavros/rc/in'] = 10.0                       # half rate: WARN (above low_fraction? no: 0.5 < 0.6 -> FAIL)
    feed(c, 0.1, 8.0, r)
    c.on_router(1.0, 1000, 0)
    c.on_router(8.0, 1900, 100)
    c.on_timesync(50.0)                          # above rtt_warn_ms (35)
    c.on_rc_in(8.0, [1500] * 11 + [1000] + [1500] * 4)
    snap, req = c.tick(8.0)
    assert snap.level == 2 and 'RC_CHANNELS' in snap.message
    assert any('loss' in p for p in snap.problems) and any('round trip' in p for p in snap.problems)
    assert snap.override_switch == 0 and any('LOW' in p for p in snap.problems)
    assert [s.name for s in req] == ['RC_CHANNELS']
    assert abs(snap.loss_percent - 10.0) < 0.01


def test_monitor_no_receiver_is_a_warning():
    c = MonitorCore()
    c.on_state(0.0, True, False, 'MANUAL', 3)
    for s in c.tick(0.1)[1]:
        c.requested(s, 0.1, True)
    feed(c, 0.1, 8.0, full_rates())
    c.on_rc_in(8.0, [])                             # RC_CHANNELS chancount 0
    snap, _ = c.tick(8.0)
    assert snap.level == 1 and not snap.rc_receiver_present and any('receiver' in p for p in snap.problems)


def test_the_simulators_mixer_is_the_firmwares():
    """PLAN.md conflict 1: 3 of 4 motors differed from AP_MotorsUGV's OmniX table. The simulator now
    mixes with asv_common.vehicle.predict_outputs (Rover's MANUAL pipeline, SITL-checked, T-414)."""
    from types import SimpleNamespace
    from pixhawk_tools.sim import MODE_MANUAL, PixhawkSim, factory_params
    motors = {'SERVO%d_FUNCTION' % n: f for n, f in ((1, 0), (2, 0), (3, 33), (4, 34), (5, 35), (6, 36))}

    def out(steer, thr, lat, **p):
        rc = [1500] * 18
        rc[0], rc[2], rc[3] = 1500 + steer, 1500 + thr, 1500 + lat
        s = SimpleNamespace(radio_in=rc, params=dict(factory_params(), **motors, **p), mtest=None, armed=True,
                            mode=MODE_MANUAL)
        return [0 if abs(v - 1500) <= 5 else (1 if v > 1500 else -1) for v in PixhawkSim.outputs(s)[2:6]]
    # motors 1..4 = front right, rear right, rear left, front left; ArduPilot: right is +
    assert out(0, 200, 0) == [1, 1, 1, 1]
    assert out(200, 0, 0) == [-1, -1, 1, 1]
    assert out(0, 0, 200) == [-1, 1, -1, 1]
    assert out(200, -200, 0) == [0, 0, -1, -1]                       # the default reverses the steering
    assert out(200, -200, 0, PILOT_STEER_TYPE=3) == [-1, -1, 0, 0]
