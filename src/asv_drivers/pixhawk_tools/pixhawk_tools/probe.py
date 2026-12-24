"""pixhawk_probe: bench test of the Pixhawk <-> Jetson MAVLink link, without ROS.

    pixhawk_probe                          # Ethernet, tools port (works while MAVROS runs)
    pixhawk_probe --transport usb          # USB cable (first setup; finds /dev/serial/by-id/*)
    pixhawk_probe --transport usb --apply-link-params --reboot   # write the link baseline
    pixhawk_probe --url udpin:0.0.0.0:14550   # the MAVROS port itself (MAVROS stopped)
    pixhawk_probe --scan                   # list USB autopilots and the Ethernet ports

Checks, in order: heartbeat (who answers, mode, armed) -> firmware and board -> link
parameters against asv_bringup/config/boat/ardupilot_link.yaml and the hazard checks ->
message rates as the Jetson plans them, loss, gaps -> TIMESYNC round trip -> override
handshake on an unused RC channel (moves nothing; skipped when armed) -> RESULT.

Exit code 0 on PASS or WARN, 1 on FAIL, 2 when nothing answered.
"""

import argparse
import glob
import json
import os
import sys
import time

from . import devices
from .core import ids, override, params, streams
from .core.report import FAIL, INFO, PASS, WARN, Check, render, worst

DEFAULT_BASELINE_REL = ('asv_bringup', 'config/boat/ardupilot_link.yaml')


def default_baseline():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory(DEFAULT_BASELINE_REL[0]), DEFAULT_BASELINE_REL[1])
    except Exception:
        here = os.path.dirname(os.path.abspath(__file__))
        for up in range(2, 6):
            cand = os.path.join(here, *(['..'] * up), 'asv_bringup', DEFAULT_BASELINE_REL[1])
            if os.path.exists(cand):
                return os.path.normpath(cand)
        return None


def usb_candidates():
    pats = ['/dev/asv/pixhawk', '/dev/serial/by-id/*ArduPilot*if00', '/dev/serial/by-id/*CUAV*if00', '/dev/serial/by-id/*FMU*if00',
            '/dev/serial/by-id/*Pixhawk*if00', '/dev/serial/by-id/*ArduPilot*', '/dev/ttyACM*']
    out = []
    for p in pats:
        for d in sorted(glob.glob(p)):
            if d not in out:
                out.append(d)
    return out


def mavros_url(base):
    return 'udpout:127.0.0.1:%d' % base.mavros_tools_port


def device_for(transport, a, base):
    if transport == 'usb':
        if os.path.exists(base.usb_device):
            return base.usb_device
        c = usb_candidates()
        return c[0] if c else None
    return a.device or base.serial_device


def choose_transport(a, base):
    """-> (transport, url, baud, note). `auto` follows the boat's link (ardupilot_link.yaml):
    Ethernet -> the Pixhawk's tools port; USB/serial -> the device itself if nobody holds it,
    MAVROS's tools endpoint if MAVROS holds it, refuse if anything else does (devices.py)."""
    if a.url:
        return a.transport if a.transport != 'auto' else 'url', a.url, a.baud or 115200, ''
    t = a.transport
    if t == 'auto':
        t = 'eth' if a.link == 'eth' else ('usb' if a.link == 'usb' else 'serial')
    if t == 'eth':
        return 'eth', 'udpout:%s:%d' % (base.pixhawk_ip, base.tools_port), 115200, ''
    if t == 'mavros':
        return 'mavros', mavros_url(base), 115200, ''
    dev = device_for(t, a, base)
    if dev is None:
        return t, None, a.baud, 'No USB autopilot found (/dev/asv/pixhawk, /dev/serial/by-id, /dev/ttyACM*). Data-capable cable?'
    held = devices.holders(dev)
    if held:
        if all(h.is_mavros for h in held) and a.transport == 'auto':
            return 'mavros', mavros_url(base), 115200, '%s is held by MAVROS: going through its tools endpoint' % dev
        return t, None, a.baud, ('%s is open in %s.\n  One tty, one reader: two readers split the bytes and both see '
                                 'garbage. Stop it first, or use --transport mavros if it is MAVROS.'
                                 % (dev, ', '.join(str(h) for h in held)))
    baud = 115200 if t == 'usb' else (a.baud or base.serial_baud)
    return t, dev, baud, ''


# ------------------------------------------------------------------------- steps

def step_identify(io, facts, checks):
    hb = io.last_hb
    mode = ids.rover_mode_name(hb.custom_mode)
    armed = bool(hb.base_mode & ids.MAV_MODE_FLAG_SAFETY_ARMED)
    facts.update(sysid=hb.get_srcSystem(), compid=hb.get_srcComponent(), mav_type=int(hb.type), mode=mode,
                 armed=armed, system_status=ids.MAV_STATE.get(int(hb.system_status), str(hb.system_status)))
    typ = {ids.MAV_TYPE_SURFACE_BOAT: 'SURFACE_BOAT', ids.MAV_TYPE_GROUND_ROVER: 'GROUND_ROVER'}.get(int(hb.type), str(hb.type))
    checks.append(Check('heartbeat', PASS, 'system %d comp %d, %s, %s, %s, %s' % (
        facts['sysid'], facts['compid'], typ, mode, 'ARMED' if armed else 'disarmed', facts['system_status'])))
    if int(hb.autopilot) != ids.MAV_AUTOPILOT_ARDUPILOTMEGA:
        checks.append(Check('autopilot', FAIL, 'autopilot type %d' % hb.autopilot, 'expected ArduPilot (3)'))
    if int(hb.type) not in (ids.MAV_TYPE_SURFACE_BOAT, ids.MAV_TYPE_GROUND_ROVER):
        name = {12: 'SUBMARINE (ArduSub)', 1: 'FIXED_WING (Plane)', 2: 'QUADROTOR (Copter)'}.get(int(hb.type), typ)
        checks.append(Check('vehicle type', FAIL, name, 'this is not ArduPilot Rover: same version number, other '
                            'channels, and MAVROS still shows MANUAL. Flash Rover for Pixhawk6X'))
    elif int(hb.type) != ids.MAV_TYPE_SURFACE_BOAT:
        checks.append(Check('vehicle type', WARN, typ, 'FRAME_CLASS 2 (boat) not set yet (T-201)'))
    others = ['%d/%d type %d' % (s, c, t) for (s, c), (t, _) in sorted(io.others.items())]
    if others:
        checks.append(Check('other senders', INFO, ', '.join(others), 'forwarded by ArduPilot from its other ports'))
        clash = [k for k in io.others if k == (io.sysid, io.compid)]
        if clash:
            checks.append(Check('id clash', FAIL, 'another sender uses %d/%d' % clash[0],
                                'two tools with one (sysid, compid): use --compid'))


def step_version(io, facts, checks, transport):
    av = io.request_message(148)
    if av is None:
        checks.append(Check('firmware', WARN, 'no AUTOPILOT_VERSION', 'parameter names guessed from replies'))
        return None
    major, minor, patch, _ = ids.decode_version(av.flight_sw_version)
    git = bytes(av.flight_custom_version).rstrip(b'\x00').decode(errors='replace')
    facts.update(firmware=ids.version_string(av.flight_sw_version), git=git, board=ids.board_name(av.board_version),
                 board_version=int(av.board_version))
    lvl = PASS
    detail = ''
    if (major, minor) < params.NET_MIN_VERSION and transport == 'eth':
        lvl, detail = FAIL, 'Ethernet needs ArduPilot >= 4.5: update the firmware'
    elif (major, minor) < (4, 6):
        lvl, detail = WARN, 'old firmware: current stable is 4.7'
    checks.append(Check('firmware', lvl, 'ArduPilot %s (%s), %s' % (facts['firmware'], git, facts['board']), detail))
    return (major, minor)


def step_params(io, base, transport, version, facts, checks, sitl):
    """Appends its checks to `checks` and returns (values, to_write, version, own_checks)."""
    start = len(checks)
    want = params.params_to_read(base, transport, override.params_needed(), version)
    if version is None:   # unknown firmware: ask for both spellings
        want += [params.RENAMED_47[n] for n in params.RENAMED_47]
    want += ['MAV_GCS_SYSID_HI', 'FRAME_CLASS', 'FRAME_TYPE', 'FS_ACTION', 'FS_TIMEOUT', 'FS_GCS_ENABLE']
    values, refused = io.get_params(want)
    if version is None:
        version = (4, 6) if 'SYSID_MYGCS' in values and 'MAV_GCS_SYSID' not in values else (4, 7)
    facts['params'] = values
    c, to_write = params.compare(base, values, transport, version, sitl=sitl)
    checks += c
    checks += params.check_hazards(base, values, version)
    t = values.get('RC_OVERRIDE_TIME')
    if t is not None:
        checks.append(Check('override timeout', INFO, params.override_time_meaning(t)))
    sw = override.override_switch_channel(values)
    checks.append(Check('override switch', PASS if sw else WARN,
                        'RC%d (RC%d_OPTION 46)' % (sw, sw) if sw else 'none',
                        'C-002: a transmitter switch must be able to cut the Jetson off (T-201)'))
    facts['override_switch_channel'] = sw
    return values, to_write, version, checks[start:]


def step_apply(io, base, transport, to_write, version, a, checks):
    if io.last_hb and io.last_hb.base_mode & ids.MAV_MODE_FLAG_SAFETY_ARMED:
        checks.append(Check('apply', FAIL, 'refused: vehicle is ARMED', 'disarm first'))
        return False
    need_reboot = False
    for s in to_write:
        name = params.name_for(s.name, version)
        got = io.set_param(name, s.value)
        ok = got is not None and abs(got - s.value) <= max(s.tolerance, 1e-4)
        checks.append(Check('set ' + name, PASS if ok else FAIL, '%g -> %s' % (s.value, 'ok' if ok else 'NOT CONFIRMED (%s)' % got)))
        need_reboot |= ok and s.reboot
    return need_reboot


def reboot_and_reconnect(io_factory, io, wait_s=40.0):
    res = io.command(ids.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, [1, 0, 0, 0, 0, 0, 0], timeout=1.5, retries=2)
    print('  reboot requested: %s' % ids.MAV_RESULT.get(res, res))
    io.close()
    time.sleep(3.0)
    end = time.monotonic() + wait_s
    while time.monotonic() < end:
        try:
            nio = io_factory()
            if nio.wait_heartbeat(5.0):
                return nio
            nio.close()
        except Exception:
            time.sleep(1.0)
    return None


def step_rates(io, seconds, checks, facts, transport, baud):
    acks = {}
    for s in streams.PLAN:
        acks[s.name] = io.set_interval(s.msg_id, s.rate_hz)
    bad = [n for n, r in acks.items() if r != 0]
    checks.append(Check('message intervals', PASS if not bad else WARN,
                        '%d/%d accepted' % (len(acks) - len(bad), len(acks)),
                        'refused: ' + ', '.join('%s %s' % (n, ids.MAV_RESULT.get(acks[n], acks[n])) for n in bad) if bad else ''))
    io.rates.reset_gaps()
    lost0 = dict(io.seq.lost)
    recv0 = dict(io.seq.received)
    next_ts = [0.0]

    def every(now):
        if now >= next_ts[0]:
            io.send_timesync()
            next_ts[0] = now + 0.1
    io.pump(2.0, every=every)               # let the new intervals settle
    io.rates.reset_gaps()
    t1 = io.clock()
    io.pump(seconds, every=every)
    now = io.clock()
    k = (io.target_sys, io.target_comp)
    rec = io.seq.received.get(k, 0) - recv0.get(k, 0)
    lost = io.seq.lost.get(k, 0) - lost0.get(k, 0)
    facts['rates'] = {}
    for s in streams.PLAN:
        r = io.rates.rate(s.name, now)
        gap = io.rates.max_gap.get(s.name)
        facts['rates'][s.name] = {'want': s.rate_hz, 'got': round(r, 2), 'max_gap_s': gap}
        if r == 0.0:
            lvl = FAIL if s.required else INFO
            checks.append(Check('rate ' + s.name, lvl, 'not received', s.why if s.required else
                                'optional: ' + s.why))
            continue
        lvl = PASS if r >= 0.85 * s.rate_hz else WARN if r >= 0.6 * s.rate_hz else FAIL
        g = '' if gap is None else ', max gap %.0f ms' % (gap * 1000)
        checks.append(Check('rate ' + s.name, lvl, '%.1f Hz (plan %.0f)%s' % (r, s.rate_hz, g), s.why))
    hb_r = io.rates.rate('HEARTBEAT', now)
    checks.append(Check('rate HEARTBEAT', PASS if hb_r >= 0.8 else FAIL, '%.2f Hz' % hb_r))
    frac = lost / max(1, rec + lost)
    lvl = PASS if frac < 0.001 else WARN if frac < 0.01 else FAIL
    detail = 'wired links should lose nothing: cable, connector, or a busy port'
    if transport == 'mavros':
        # MAVROS forwards a packet addressed to itself (acks, timesync replies) only to itself,
        # so the probe sees gaps in the Pixhawk's sequence that are not loss on the wire.
        lvl = INFO
        detail = 'through MAVROS gaps include packets addressed to MAVROS; real loss: /pixhawk/status loss_percent'
    checks.append(Check('packet loss', lvl, '%d lost of %d (%.2f %%) over %.0f s' % (lost, rec + lost, 100 * frac, now - t1),
                        detail))
    facts['loss'] = {'lost': lost, 'received': rec}
    p50, p95, pmax = io.rtt.percentile(50), io.rtt.percentile(95), io.rtt.percentile(100)
    if p50 is None:
        checks.append(Check('round trip', WARN, 'no TIMESYNC replies', 'MAVROS timesync will not work either'))
    else:
        lvl = PASS if p95 < 35 else WARN if p95 < 80 else FAIL   # board: ~20 ms (one Rover 50 Hz loop), MEASURED
        checks.append(Check('round trip', lvl, 'TIMESYNC p50 %.1f / p95 %.1f / max %.1f ms (%d)' % (p50, p95, pmax, len(io.rtt.samples)),
                            'override latency adds half of this'))
        facts['rtt_ms'] = {'p50': p50, 'p95': p95, 'max': pmax}
    if transport == 'serial':
        load = streams.load_bytes_per_s()
        cap = streams.serial_capacity_bytes_per_s(baud)
        lvl = PASS if load < 0.5 * cap else WARN
        checks.append(Check('serial load', lvl, '%.0f of %.0f bytes/s (%.0f %%)' % (load, cap, 100 * load / cap),
                            'use 921600 baud (SERIAL2_BAUD 921)'))
    if io.reboots_seen:
        checks.append(Check('FCU reboot', WARN, '%d during the test' % io.reboots_seen, 'rates were re-requested?'))


def step_vehicle(io, values, checks, facts):
    """Read only: does the Pixhawk carry the boat's vehicle mapping (thruster outputs, RC
    channels, frame)? The probe never writes it: only the console's Vehicle view does (T-414)."""
    try:
        from asv_common import vehicle as V
    except ImportError:
        checks.append(Check('vehicle mapping', INFO, 'not checked: asv_common not found'))
        return
    cfg, src, problems = V.load_active()
    want = [n for n in V.params_to_read() if n not in values]
    got, _ = io.get_params(want) if want else ({}, [])
    allv = dict(values, **got)
    more, _ = io.get_params([n for n in V.params_to_read(cfg, allv) if n not in allv])
    allv.update(more)
    plan = V.plan(cfg, allv)
    facts['vehicle'] = {'source': src, 'fingerprint': V.fingerprint(cfg), 'differs': plan.changed(), 'missing': plan.missing,
                        'problems': problems}
    where = 'the active mapping' if not problems else 'the design default (nothing applied from the console yet)'
    if plan.matches:
        checks.append(Check('vehicle mapping', PASS, 'Pixhawk = %s %s' % (where, V.fingerprint(cfg))))
    else:
        checks.append(Check('vehicle mapping', WARN, 'Pixhawk differs from %s: %s' % (
            where, ', '.join(plan.changed()[:6] + plan.missing[:3]) + (' ...' if len(plan.changed()) > 6 else '')),
            'fix it in the console\'s Vehicle view (Read, then Apply, or Take the Pixhawk\'s): the probe never writes the mapping'))


def _rc_value(io, ch):
    rc = io.latest.get('RC_CHANNELS')
    if rc is None:
        return None, 0
    return int(getattr(rc, 'chan%d_raw' % ch)), int(rc.chancount)


def step_override(io, values, version, checks, facts):
    if io.last_hb is not None and io.last_hb.base_mode & ids.MAV_MODE_FLAG_SAFETY_ARMED:
        checks.append(Check('override handshake', WARN, 'skipped: vehicle ARMED', 'run it disarmed'))
        return
    choice = override.choose_channel(values)
    if choice.channel is None:
        checks.append(Check('override handshake', WARN, 'no unused channel 9-16',
                            '; '.join('RC%d %s' % kv for kv in sorted(choice.reasons.items()))))
        return
    ch = choice.channel
    before, chancount = _rc_value(io, ch)
    if before is None:
        checks.append(Check('override handshake', FAIL, 'no RC_CHANNELS from the Pixhawk', 'needed to see the result'))
        return
    receiver = chancount > 0
    facts['override'] = {'channel': ch, 'before': before, 'receiver_channels': chancount}
    pwm_a, pwm_b = override.TEST_PWM
    t_start = io.clock()
    seen = []

    def send_a(now, state={'next': 0.0}):
        if now >= state['next']:
            io.override(override.packet(ch, pwm_a))
            state['next'] = now + 0.05

    def got(pwm):
        def f():
            v, _ = _rc_value(io, ch)
            if override.matches(v, pwm):
                seen.append(io.clock())
                return True
            return False
        return f
    accepted = io.pump(1.5, every=send_a, until=got(pwm_a))
    if not accepted:
        sw = override.override_switch_channel(values)
        sw_pwm = _rc_value(io, sw)[0] if sw else None
        reasons = override.explain_refusal(values, io.sysid, sw_pwm, version)
        checks.append(Check('override handshake', FAIL, 'RC%d stayed at %s: override REFUSED' % (ch, _rc_value(io, ch)[0]),
                            ' | '.join(reasons)))
        facts['override']['accepted'] = False
        return
    latency_ms = (seen[0] - t_start) * 1000.0

    def send_b(now, state={'next': 0.0}):
        if now >= state['next']:
            io.override(override.packet(ch, pwm_b))
            state['next'] = now + 0.05
    follows = io.pump(1.0, every=send_b, until=got(pwm_b))
    t_last = io.clock()
    io.override(override.packet(ch, pwm_b))
    timeout_s = None
    if receiver:
        # Go silent and time how long ArduPilot keeps our value: that is RC_OVERRIDE_TIME as
        # it really behaves (a dead Jetson -> pilot back in control).
        def back():
            v, _ = _rc_value(io, ch)
            return v is not None and not override.matches(v, pwm_b)
        t_want = values.get('RC_OVERRIDE_TIME', 3.0)
        if io.pump(max(1.0, t_want + 1.5), until=back):
            timeout_s = io.clock() - t_last
    io.override(override.release_packet(ch))
    io.pump(0.3)
    after, _ = _rc_value(io, ch)
    facts['override'].update(accepted=True, latency_ms=round(latency_ms, 1), follows=follows,
                             measured_timeout_s=timeout_s, after=after)
    checks.append(Check('override handshake', PASS if follows else WARN,
                        'RC%d %d -> %d -> %d accepted, first seen after %.0f ms' % (ch, before, pwm_a, pwm_b, latency_ms),
                        '' if follows else 'second value not followed'))
    want_t = values.get('RC_OVERRIDE_TIME')
    if timeout_s is not None:
        ok = want_t is not None and want_t > 0 and abs(timeout_s - want_t) < 0.25
        checks.append(Check('override timeout', PASS if ok else WARN, 'measured %.2f s (RC_OVERRIDE_TIME %s)' % (timeout_s, want_t),
                            'silence -> receiver back after the timeout'))
    elif receiver:
        checks.append(Check('override timeout', FAIL, 'value held > %.1f s after we went silent' % (want_t or 3.0),
                            params.override_time_meaning(want_t)))
    else:
        checks.append(Check('override timeout', WARN, 'not measurable: no RC receiver (RC_CHANNELS chancount 0)',
                            'without a receiver ArduPilot keeps the last override value after the timeout: '
                            'never run the thrusters without a bound receiver + throttle failsafe'))
    if not receiver and after is not None and override.matches(after, pwm_b):
        checks.append(Check('override release', INFO, 'RC%d still reads %d (no receiver to fall back to)' % (ch, after)))


# ------------------------------------------------------------------------- main

def parse_args(argv=None):
    ap = argparse.ArgumentParser(description='Bench test of the Pixhawk MAVLink link (T-105).')
    ap.add_argument('--transport', choices=['auto', 'eth', 'usb', 'serial', 'mavros'], default='auto',
                    help='how the PROBE connects. auto (default): the boat link from ardupilot_link.yaml; '
                         'on USB/serial straight to the device, or through MAVROS if MAVROS holds it. '
                         'eth: the Pixhawk tools port; mavros: MAVROS tools endpoint on 127.0.0.1')
    ap.add_argument('--link', choices=['usb', 'eth', 'serial'], default=None,
                    help='the link the BOAT uses (which baseline settings to check/apply); default link.type of the baseline')
    ap.add_argument('--url', help='pymavlink URL (udpout:IP:PORT, udpin:0.0.0.0:PORT, /dev/tty...,BAUD); overrides --transport')
    ap.add_argument('--device', default=None, help='serial device for --transport serial (default link.serial_device)')
    ap.add_argument('--baud', type=int, default=None)
    ap.add_argument('--baseline', default=None, help='ardupilot_link.yaml (default: from asv_bringup)')
    ap.add_argument('--seconds', type=float, default=10.0, help='rate measurement time')
    ap.add_argument('--sysid', type=int, default=ids.JETSON_SYSID)
    ap.add_argument('--compid', type=int, default=ids.PROBE_COMPID)
    ap.add_argument('--no-override', action='store_true', help='skip the override handshake')
    ap.add_argument('--apply-link-params', action='store_true', help='write the link baseline (disarmed only)')
    ap.add_argument('--reboot', action='store_true', help='with --apply-link-params: reboot and repeat until all set')
    ap.add_argument('--sitl', action='store_true', help='target is ArduPilot SITL (no NET_IPADDR etc.)')
    ap.add_argument('--json', help='write facts and checks to this file')
    ap.add_argument('--scan', action='store_true', help='list candidate connections and exit')
    ap.add_argument('--timeout', type=float, default=6.0, help='seconds to wait for the first heartbeat')
    return ap.parse_args(argv)


def hints(transport, url):
    common = '  - is the Pixhawk powered (USB or power module)?'
    if transport == 'eth':
        return '\n'.join([
            'No heartbeat on %s. Check, in order:' % url,
            common,
            '  - Ethernet set up on the Pixhawk? First time: pixhawk_probe --transport usb --apply-link-params --reboot',
            '  - Jetson address: `ip -br addr` shows 192.168.144.10/24 on the wired port (scripts/setup_pixhawk_net.sh)',
            '  - link light / `ethtool <iface>`: "Link detected: yes", 100 Mb/s full duplex',
            '  - `ping 192.168.144.14` from the Jetson',
            '  - MAVROS port instead: --url udpin:0.0.0.0:14550 (stop MAVROS first)'])
    if transport == 'mavros':
        return '\n'.join(['No heartbeat through MAVROS (%s).' % url,
                          '  - MAVROS running? `ros2 launch asv_bringup mavros.launch.py`',
                          '  - launched with gcs_url:=...? That replaces the tools endpoint',
                          '  - MAVROS connected? `ros2 topic echo /pixhawk/status --once`'])
    if transport == 'usb':
        return '\n'.join(['No heartbeat over USB (%s).' % url, common,
                          '  - `ls -l /dev/serial/by-id/`; user in group dialout (`groups`)',
                          '  - ModemManager can grab /dev/ttyACM*: `systemctl status ModemManager`'])
    return '\n'.join(['No heartbeat on %s.' % url, common, '  - TX/RX crossed, GND common, SERIAL2_PROTOCOL 2, SERIAL2_BAUD 921'])


def main(argv=None):
    a = parse_args(argv)
    base_path = a.baseline or default_baseline()
    base = params.load_baseline(base_path) if base_path and os.path.exists(base_path) else None
    if a.scan:
        print('USB autopilots:')
        cands = ([base.usb_device] if base and os.path.exists(base.usb_device) else []) + usb_candidates()
        for d in list(dict.fromkeys(cands)) or ['(none)']:
            held = devices.holders(d) if d.startswith('/dev/') else []
            print('  %s%s%s' % (d, ' -> ' + (devices.resolve(d) or '?') if os.path.islink(d) else '',
                                ('  held by ' + ', '.join(str(h) for h in held)) if held else ''))
        if base:
            print('Ethernet: tools port udpout:%s:%d, MAVROS port udpin:0.0.0.0:%d (Jetson %s)'
                  % (base.pixhawk_ip, base.tools_port, base.mavros_port, base.jetson_ip))
        return 0
    if base is None:
        print('Baseline not found (%s): pass --baseline' % base_path)
        return 2
    from .mavio import MavIO
    a.link = a.link or base.link_type
    transport, url, baud, note = choose_transport(a, base)
    if url is None:
        print(note)
        return 2
    if note:
        print('  ' + note)
    print('pixhawk_probe: %s (probe over %s, boat link %s), as system %d component %d\n  baseline %s'
          % (url, transport, a.link, a.sysid, a.compid, base_path))

    def factory():
        return MavIO(url, baud, a.sysid, a.compid)
    io = factory()
    checks, facts = [], {'url': url, 'transport': transport, 'link': a.link}
    try:
        if not io.wait_heartbeat(a.timeout):
            print(hints(transport, url))
            print('\nRESULT: FAIL  (no heartbeat)')
            return 2
        step_identify(io, facts, checks)
        version = step_version(io, facts, checks, a.link)
        sitl = a.sitl or facts.get('board_version', -1) == 0
        values, to_write, version, pchecks = step_params(io, base, a.link, version, facts, checks, sitl)
        if a.apply_link_params:
            for rnd in range(4):
                if not to_write and rnd > 0:
                    break
                wrote = bool(to_write)
                need_reboot = step_apply(io, base, a.link, to_write, version, a, checks) if to_write else False
                if not need_reboot:
                    if wrote:     # values take effect at once: re-read so the result judges the new values
                        checks = [c for c in checks if c not in pchecks]
                        values, to_write, version, pchecks = step_params(io, base, a.link, version, facts, checks, sitl)
                    break
                if not a.reboot:
                    checks.append(Check('reboot', WARN, 'needed for NET_/SERIAL changes',
                                        'power-cycle the Pixhawk (or rerun with --reboot), then run the probe again'))
                    break
                nio = reboot_and_reconnect(factory, io)
                if nio is None:
                    checks.append(Check('reboot', FAIL, 'no heartbeat after reboot',
                                        'over Ethernet the address may have changed: reconnect over USB'))
                    io = None
                    break
                io = nio
                checks = [c for c in checks if c not in pchecks]     # replaced by the fresh read
                values, to_write, version, pchecks = step_params(io, base, a.link, version, facts, checks, sitl)
            if io is None:
                raise SystemExit(_finish(checks, facts, a))
        step_vehicle(io, values, checks, facts)
        step_rates(io, a.seconds, checks, facts, transport, baud)
        if not a.no_override:
            step_override(io, values, version, checks, facts)
        st = [t for t in io.statustext if t[1] <= 4]
        if st:
            checks.append(Check('STATUSTEXT', INFO, ' | '.join(s for _, _, s in st[-5:])))
    finally:
        if io is not None:
            io.close()
    return _finish(checks, facts, a)


def _finish(checks, facts, a):
    print()
    print(render('Checks', checks))
    if a.json:
        with open(a.json, 'w') as f:
            json.dump({'facts': facts, 'checks': [c.__dict__ for c in checks]}, f, indent=2, default=str)
    result = worst(checks)
    fails = [c for c in checks if c.level == FAIL]
    print('\nRESULT: %s%s' % (result, '' if not fails else '  (' + '; '.join('%s: %s' % (c.name, c.value) for c in fails) + ')'))
    return 0 if result in (PASS, WARN) else 1


if __name__ == '__main__':
    sys.exit(main())
