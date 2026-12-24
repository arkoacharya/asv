"""pixhawk_sim: a small ArduPilot Rover stand-in speaking real MAVLink2 (pymavlink), for tests,
CI and `mavros.launch.py sim:=true`. Not a vehicle simulator: it models the LINK.

What it models, each checked against ArduPilot Rover 4.7.2 SITL with the same probe
(docs/sensors/pixhawk.md, "Simulator vs SITL"):

  - ports: a "USB" port (TCP server, always on) and the two network ports, which exist only
    after NET_ENABLE + NET_Pn_TYPE are set AND the board rebooted, at the configured
    addresses (NET_P1 UDP client -> NET_P1_IP:PORT, NET_P2 UDP server on NET_P2_PORT);
    packets from one port are forwarded to the others, like ArduPilot's routing
  - parameters: NET_ trees hidden until their parent is set and the board rebooted; 4.7 names
    (MAV_SYSID, MAV_GCS_SYSID) or 4.6 names (SYSID_THISMAV, SYSID_MYGCS) with --firmware;
    PARAM_ERROR for unknown names on 4.7, silence on 4.6; values persist across reboots
    (--state file)
  - message intervals per port, volatile (lost at reboot); defaults ~1 Hz per message
  - RC overrides exactly as RC_Channel.cpp: only from the GCS system id (MAV_GCS_SYSID and
    _HI), RC_OVERRIDE_TIME (0 = refused, -1 = never time out), RC_OPTIONS bit 1, the RC
    Override Enable switch (LOW disables and clears), the switch's own channel never
    overridden; and with NO receiver ever seen, a channel keeps its last override value
  - reboot (MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN), TIMESYNC, AUTOPILOT_VERSION, SYSTEM_TIME
  - faults: --drop (packet loss), --silence-after, --reboot-after

    pixhawk_sim --usb 5770 --loopback                       # factory Pixhawk, USB only
    pixhawk_sim --usb 5770 --loopback --preset linked       # link baseline already applied
"""

import argparse
import json
import math
import os
import random
import sys
import time

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil  # noqa: E402

from .core import ids  # noqa: E402

M = mavutil.mavlink

MODE_MANUAL = 0
FW = {'4.7.2': (4, 7, 2), '4.6.3': (4, 6, 3), '4.5.7': (4, 5, 7), '4.4.4': (4, 4, 4)}


def factory_params(new_names=True):
    p = {
        'FORMAT_VERSION': 16, 'FRAME_CLASS': 2, 'FRAME_TYPE': 2, 'PILOT_STEER_TYPE': 0, 'RC_OVERRIDE_TIME': 3.0, 'RC_OPTIONS': 32,
        'FS_THR_ENABLE': 1, 'FS_ACTION': 2, 'FS_TIMEOUT': 1.5, 'FS_GCS_ENABLE': 0, 'MODE_CH': 8,
        'RCMAP_ROLL': 1, 'RCMAP_PITCH': 2, 'RCMAP_THROTTLE': 3, 'RCMAP_YAW': 4,
        'NET_ENABLE': 0, 'SERIAL0_PROTOCOL': 2, 'SERIAL2_PROTOCOL': 2, 'SERIAL2_BAUD': 57,
    }
    if new_names:
        p.update({'MAV_SYSID': 1, 'MAV_GCS_SYSID': 255, 'MAV_GCS_SYSID_HI': 0, 'MAV_OPTIONS': 0})
    else:
        p.update({'SYSID_THISMAV': 1, 'SYSID_MYGCS': 255, 'SYSID_ENFORCE': 0})
    for ch in range(1, 17):
        p['RC%d_OPTION' % ch] = 0
        p['RC%d_MIN' % ch], p['RC%d_MAX' % ch], p['RC%d_TRIM' % ch] = 1100, 1900, 1500
    for n in range(1, 17):
        p['SERVO%d_FUNCTION' % n] = 0
    p.update({'SERVO1_FUNCTION': 33, 'SERVO2_FUNCTION': 34, 'SERVO3_FUNCTION': 35, 'SERVO4_FUNCTION': 36})
    return p


NET_TREE = {
    'NET_ENABLE': {'NET_DHCP': 1, 'NET_IPADDR0': 192, 'NET_IPADDR1': 168, 'NET_IPADDR2': 144, 'NET_IPADDR3': 14,
                   'NET_NETMASK': 24, 'NET_P1_TYPE': 0, 'NET_P2_TYPE': 0, 'NET_P3_TYPE': 0, 'NET_P4_TYPE': 0},
}
for _n in (1, 2, 3, 4):
    NET_TREE['NET_P%d_TYPE' % _n] = {'NET_P%d_PROTOCOL' % _n: 0, 'NET_P%d_PORT' % _n: 0,
                                     'NET_P%d_IP0' % _n: 0, 'NET_P%d_IP1' % _n: 0, 'NET_P%d_IP2' % _n: 0,
                                     'NET_P%d_IP3' % _n: 0}


def apply_preset_linked(p, jetson_ip='192.168.144.10', new_names=True):
    """The state after `pixhawk_probe --apply-link-params --reboot` (and two reboots)."""
    p['NET_ENABLE'] = 1
    p.update(NET_TREE['NET_ENABLE'])
    p.update({'NET_DHCP': 0, 'NET_P1_TYPE': 1, 'NET_P2_TYPE': 2})
    p.update(NET_TREE['NET_P1_TYPE'])
    p.update(NET_TREE['NET_P2_TYPE'])
    o = [int(x) for x in jetson_ip.split('.')]
    p.update({'NET_P1_PROTOCOL': 2, 'NET_P1_PORT': 14550, 'NET_P1_IP0': o[0], 'NET_P1_IP1': o[1],
              'NET_P1_IP2': o[2], 'NET_P1_IP3': o[3], 'NET_P2_PROTOCOL': 2, 'NET_P2_PORT': 14560})
    p['MAV_GCS_SYSID' if new_names else 'SYSID_MYGCS'] = 245
    p['RC_OVERRIDE_TIME'] = 0.5
    p['PILOT_STEER_TYPE'] = 3


class PtyConn:
    """A pseudo-terminal standing in for the Pixhawk's USB CDC port: `link` (e.g.
    /tmp/fake_pixhawk) points at the slave side, which MAVROS or the probe opens like
    /dev/ttyACM0. close() removes the link and hangs the line up, like pulling the cable;
    a new PtyConn on the same link gets a new /dev/pts/N, like the board re-enumerating."""

    def __init__(self, link, sysid):
        import pty
        import tty
        from pymavlink.dialects.v20 import ardupilotmega as dialect
        self.link = link
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        self.path = os.ttyname(self.slave)
        try:
            os.unlink(link)
        except FileNotFoundError:
            pass
        os.symlink(self.path, link)
        # Like a real CDC device, nobody on the host side holds the port until a reader opens
        # it (the probe looks for other holders, devices.py). The master keeps the pty alive.
        os.close(self.slave)
        self.slave = None
        self.mav = dialect.MAVLink(self, srcSystem=sysid, srcComponent=1)
        self.mav.robust_parsing = True
        self._queue = []

    def write(self, buf):
        try:
            os.write(self.master, bytes(buf))
        except (BlockingIOError, OSError):
            pass

    def recv_match(self, blocking=False):
        if not self._queue:
            try:
                data = os.read(self.master, 4096)
            except (BlockingIOError, OSError):
                data = b''
            if data:
                self._queue.extend(m for m in (self.mav.parse_buffer(data) or []) if m is not None)
        return self._queue.pop(0) if self._queue else None

    def close(self):
        try:
            if os.path.islink(self.link) and os.readlink(self.link) == self.path:
                os.unlink(self.link)
        except OSError:
            pass
        for fd in (self.master, self.slave):
            if fd is None:
                continue
            try:
                os.close(fd)
            except OSError:
                pass


class Port:
    """One MAVLink channel of the simulated autopilot."""

    def __init__(self, name, conn, sim):
        self.name, self.conn, self.sim = name, conn, sim
        self.intervals = {}         # msg id -> interval s
        self.next_due = {}
        self.peer_seen = False
        for mid in (1, 2, 24, 30, 33, 36, 65, 147, 193):   # ~1 Hz defaults, like a fresh MAVn_ group
            self.intervals[mid] = 1.0
        self.mav = conn.mav
        self.mav.srcSystem, self.mav.srcComponent = sim.sysid, ids.VEHICLE_COMPID

    def send(self, msg):
        if self.sim.drop and random.random() < self.sim.drop:
            # Losing a packet still uses up its sequence number, as on a real link.
            self.mav.seq = (self.mav.seq + 1) % 256
            return
        try:
            self.conn.mav.send(msg)
        except (OSError, AttributeError):
            pass

    def write_raw(self, buf):
        try:
            self.conn.write(buf)
        except (OSError, AttributeError):
            pass


class PixhawkSim:
    def __init__(self, a):
        self.a = a
        self.fw = FW[a.firmware]
        self.new_names = self.fw[:2] >= (4, 7)
        self.sysid = 1
        self.drop = a.drop
        self.params = self._load()
        self.armed = False
        self.mode = MODE_MANUAL
        self.ports = []
        self.boot_t = time.monotonic()
        self.rx_ever = a.rc != 'none'
        self.radio_in = [0] * 18
        self.ovr = [0] * 18
        self.ovr_t = [0.0] * 18
        self.gcs_overrides_enabled = True
        self.switch_pwm = {'high': 1900, 'low': 1000, 'mid': 1500}[a.switch]
        self.silent = False
        self.rebooting_until = 0.0
        self.reboots = 0
        self.t0 = time.monotonic()
        self.unplugged = False
        self.unplug_until = 0.0
        self._open_ports()

    # ---------------------------------------------------------------- params
    def _load(self):
        if self.a.state and os.path.exists(self.a.state):
            with open(self.a.state) as f:
                d = json.load(f)
            return d['params']
        p = factory_params(self.new_names)
        if self.a.preset == 'linked':
            apply_preset_linked(p, self.a.jetson_ip, self.new_names)
        for kv in self.a.param or []:
            k, v = kv.split('=')
            p[k] = float(v)
        return p

    def _save(self):
        if self.a.state:
            with open(self.a.state, 'w') as f:
                json.dump({'params': self.params}, f)

    def _gcs_name(self):
        return 'MAV_GCS_SYSID' if self.new_names else 'SYSID_MYGCS'

    def is_gcs(self, sysid):
        g = int(self.params.get(self._gcs_name(), 255))
        hi = int(self.params.get('MAV_GCS_SYSID_HI', 0)) if self.new_names else 0
        return sysid == g or (hi >= g and g <= sysid <= hi)

    def _boot_visibility(self):
        """At boot, a parent set to non-zero makes its children appear (with defaults)."""
        for parent, children in NET_TREE.items():
            if self.params.get(parent, 0):
                for k, v in children.items():
                    self.params.setdefault(k, v)

    # ---------------------------------------------------------------- ports
    def _open_ports(self):
        self._boot_visibility()
        if self.a.usb:
            self.ports.append(Port('usb', mavutil.mavlink_connection('tcpin:0.0.0.0:%d' % self.a.usb,
                                                                     source_system=self.sysid, source_component=1), self))
        if self.a.pty and not self.unplugged:
            self.ports.append(Port('usb-pty', PtyConn(self.a.pty, self.sysid), self))
            self.log('USB (pty) %s -> %s' % (self.a.pty, self.ports[-1].conn.path))
        net = self.params.get('NET_ENABLE', 0) and self.fw[:2] >= (4, 5)
        for n in (1, 2):
            typ = int(self.params.get('NET_P%d_TYPE' % n, 0)) if net else 0
            if typ == 0 or int(self.params.get('NET_P%d_PROTOCOL' % n, 0)) != 2:
                continue
            port = int(self.params.get('NET_P%d_PORT' % n, 0))
            ip = '.'.join(str(int(self.params.get('NET_P%d_IP%d' % (n, i), 0))) for i in range(4))
            host = '127.0.0.1' if self.a.loopback else ip
            if typ == 1:
                url = 'udpout:%s:%d' % (host, port)
            elif typ == 2:
                url = 'udpin:%s:%d' % ('127.0.0.1' if self.a.loopback else '0.0.0.0', port)
            else:
                continue
            try:
                conn = mavutil.mavlink_connection(url, source_system=self.sysid, source_component=1)
                self.ports.append(Port('net%d' % n, conn, self))
                self.log('NET_P%d %s' % (n, url))
            except OSError as e:
                self.log('NET_P%d %s failed: %s' % (n, url, e))

    def _close_ports(self):
        for p in self.ports:
            try:
                p.conn.close()
            except Exception:
                pass
        self.ports = []

    def unplug(self):
        """USB cable pulled: the pty disappears; the board itself keeps running (own power)."""
        for p in [p for p in self.ports if p.name == 'usb-pty']:
            p.conn.close()
            self.ports.remove(p)
        self.unplugged = True
        self.unplug_until = time.monotonic() + self.a.replug_after
        self.log('USB unplugged for %.1f s' % self.a.replug_after)

    def replug(self):
        self.unplugged = False
        if self.a.pty:
            self.ports.append(Port('usb-pty', PtyConn(self.a.pty, self.sysid), self))
            self.log('USB replugged: %s -> %s' % (self.a.pty, self.ports[-1].conn.path))

    def reboot(self):
        self.reboots += 1
        self._save()
        self._close_ports()
        self.rebooting_until = time.monotonic() + 2.0
        self.log('rebooting')

    def _finish_reboot(self):
        self.boot_t = time.monotonic()
        self.armed = False
        self.ovr = [0] * 18
        self.gcs_overrides_enabled = True
        self._open_ports()
        self.rebooting_until = 0.0
        self.statustext('ArduRover V%d.%d.%d (sim)' % self.fw)

    def log(self, s):
        if not self.a.quiet:
            print('[pixhawk_sim] %s' % s, flush=True)

    # ---------------------------------------------------------------- RC model
    def receiver_values(self):
        if self.a.rc != 'ok':
            return None
        v = [1500] * 16 + [0, 0]
        v[int(self.params.get('MODE_CH', 8)) - 1] = 1100       # mode switch position 1 (MANUAL)
        v[int(self.params.get('RCMAP_THROTTLE', 3)) - 1] = 1500
        for ch in range(1, 17):
            if int(self.params.get('RC%d_OPTION' % ch, 0)) == ids.RC_OPTION_RC_OVERRIDE_ENABLE:
                v[ch - 1] = self.switch_pwm
        return v

    def override_timeout(self):
        t = float(self.params.get('RC_OVERRIDE_TIME', 3.0))
        return t

    def has_override(self, i, now):
        if self.ovr[i] == 0:
            return False
        t = self.override_timeout()
        if t < 0:
            return True
        if t == 0:
            return False
        return now - self.ovr_t[i] < t

    def update_rc(self, now):
        rx = self.receiver_values()
        sw_ch = next((ch for ch in range(1, 17)
                      if int(self.params.get('RC%d_OPTION' % ch, 0)) == ids.RC_OPTION_RC_OVERRIDE_ENABLE), None)
        if rx is not None and sw_ch is not None:
            pos = self.switch_pwm
            if pos > 1800:
                self.gcs_overrides_enabled = True
            elif pos < 1200:
                if self.gcs_overrides_enabled:
                    self.ovr = [0] * 18
                self.gcs_overrides_enabled = False
        ignore = int(self.params.get('RC_OPTIONS', 0)) & ids.RC_OPTIONS_IGNORE_OVERRIDES
        for i in range(16):
            if self.has_override(i, now) and not ignore:
                self.radio_in[i] = self.ovr[i]
            elif rx is not None:
                self.radio_in[i] = rx[i]
            # else: no receiver ever seen -> radio_in keeps its last value (RC_Channel::update)

    def handle_override(self, msg, now):
        if not self.is_gcs(msg.get_srcSystem()):
            return
        vals = [getattr(msg, 'chan%d_raw' % (i + 1), 0) for i in range(18)]
        for i in range(16):
            v = vals[i]
            if i < 8:
                if v == ids.OVR_IGNORE:
                    continue
            else:
                if v in (0, ids.OVR_IGNORE):
                    continue
                if v == ids.OVR_RELEASE_HIGH:
                    v = 0
            if not self.gcs_overrides_enabled:
                continue
            if int(self.params.get('RC%d_OPTION' % (i + 1), 0)) == ids.RC_OPTION_RC_OVERRIDE_ENABLE:
                continue
            self.ovr[i] = v
            self.ovr_t[i] = now

    # ---------------------------------------------------------------- outputs
    def boot_ms(self, now):
        return int((now - self.boot_t) * 1000)

    def statustext(self, text, sev=6):
        for p in self.ports:
            p.send(p.mav.statustext_encode(sev, text.encode()[:50]))

    def build(self, mid, port, now):
        mv = port.mav
        tb = self.boot_ms(now)
        if mid == 1:
            return mv.sys_status_encode(0x3FFFFFFF, 0x3FFFFFFF, 0x3FFFFFFF, 300, 16000, 1200, 80, 0, 0, 0, 0, 0, 0)
        if mid == 2:
            return mv.system_time_encode(int(time.time() * 1e6), tb)
        if mid == 24:
            fix = 3 if self.a.gps else 0
            return mv.gps_raw_int_encode(tb * 1000, fix, -353632610 if fix else 0, 1491652300 if fix else 0,
                                         584000, 120, 200, 0, 0, 14 if fix else 0)
        if mid == 30:
            w = 2 * math.pi * 0.3 * (now - self.t0)
            return mv.attitude_encode(tb, 0.03 * math.sin(w), 0.02 * math.cos(w), 0.5, 0.0, 0.0, 0.0)
        if mid == 33:
            return mv.global_position_int_encode(tb, -353632610, 1491652300, 584000, 0, 0, 0, 0, 2865)
        if mid == 36:
            out = [1500] * 16 if not self.armed else self.mix()
            return mv.servo_output_raw_encode(tb * 1000, 0, *out[:8], *out[8:16])
        if mid == 65:
            cc = 16 if self.a.rc == 'ok' else 0
            return mv.rc_channels_encode(tb, cc, *self.radio_in[:18], 255)
        if mid == 147:
            return mv.battery_status_encode(0, 0, 0, 3000, [4000, 4000, 4000, 4000, 65535, 65535, 65535, 65535, 65535, 65535],
                                            1200, -1, -1, 80)
        if mid == 193:
            return mv.ekf_status_report_encode(0x1FF if self.a.gps else 0x07, 0.1, 0.1, 0.1, 0.1, 0.0)
        return None

    def mix(self):
        """Rough OmniX mix of steering (ch1), throttle (ch3), lateral (ch4) for SERVO_OUTPUT_RAW."""
        def n(ch):
            return max(-1.0, min(1.0, (self.radio_in[ch - 1] - 1500) / 400.0)) if self.radio_in[ch - 1] else 0.0
        s, t, lat = n(int(self.params['RCMAP_ROLL'])), n(int(self.params['RCMAP_THROTTLE'])), n(int(self.params['RCMAP_YAW']))
        # motors 1..4 = front right, rear right, rear left, front left (asv_control/core/omnix.py)
        if t < 0 and int(self.params['PILOT_STEER_TYPE']) != 3:
            s = -s                                    # Rover's default turns the steering round in reverse
        motors = [t - s - lat, t - s + lat, t + s - lat, t + s + lat]
        out = [int(1500 + 400 * max(-1, min(1, m))) for m in motors] + [0] * 12
        return out

    def heartbeat(self, port):
        base = ids.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (ids.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
        typ = ids.MAV_TYPE_SURFACE_BOAT if int(self.params.get('FRAME_CLASS', 1)) == 2 else ids.MAV_TYPE_GROUND_ROVER
        port.send(port.mav.heartbeat_encode(typ, ids.MAV_AUTOPILOT_ARDUPILOTMEGA, base, self.mode, 4 if self.armed else 3))

    def param_value(self, port, name):
        names = sorted(self.params)
        v = self.params[name]
        port.send(port.mav.param_value_encode(name.encode(), float(v), 9, len(names), names.index(name)))

    def handle(self, port, msg, now):
        t = msg.get_type()
        if t == 'BAD_DATA':
            return
        port.peer_seen = True
        # routing: forward everything not addressed to us to the other ports
        target = getattr(msg, 'target_system', 0)
        if target not in (0, self.sysid) or t in ('HEARTBEAT',):
            buf = msg.get_msgbuf()
            for p in self.ports:
                if p is not port and p.peer_seen:
                    p.write_raw(buf)
            if target not in (0, self.sysid):
                return
        if t == 'PARAM_REQUEST_READ':
            name = msg.param_id.rstrip('\x00') if isinstance(msg.param_id, str) else msg.param_id
            if msg.param_index >= 0:
                names = sorted(self.params)
                if msg.param_index < len(names):
                    self.param_value(port, names[msg.param_index])
            elif name in self.params:
                self.param_value(port, name)
            elif self.new_names:
                port.send(port.mav.param_error_encode(msg.get_srcSystem(), msg.get_srcComponent(), name.encode(), -1, 1))
        elif t == 'PARAM_REQUEST_LIST':
            for n in sorted(self.params):
                self.param_value(port, n)
        elif t == 'PARAM_SET':
            name = msg.param_id.rstrip('\x00')
            if name in self.params:
                self.params[name] = float(msg.param_value)
                self._save()
                self.param_value(port, name)
            elif self.new_names:
                port.send(port.mav.param_error_encode(msg.get_srcSystem(), msg.get_srcComponent(), name.encode(), -1, 1))
        elif t == 'COMMAND_LONG':
            self.command(port, msg)
        elif t == 'TIMESYNC':
            if msg.tc1 == 0:
                port.send(port.mav.timesync_encode(int((now - self.boot_t) * 1e9), msg.ts1))
        elif t == 'RC_CHANNELS_OVERRIDE':
            self.handle_override(msg, now)
        elif t == 'SET_MODE':
            self.mode = int(msg.custom_mode)

    def command(self, port, msg):
        c = int(msg.command)
        res = M.MAV_RESULT_ACCEPTED
        after = None
        if c == ids.MAV_CMD_SET_MESSAGE_INTERVAL:
            mid, us = int(msg.param1), msg.param2
            if us < 0:
                port.intervals.pop(mid, None)
            elif us == 0:
                port.intervals[mid] = 1.0
            else:
                port.intervals[mid] = us / 1e6
            port.next_due.pop(mid, None)
        elif c in (ids.MAV_CMD_REQUEST_MESSAGE, 520):      # 520: REQUEST_AUTOPILOT_CAPABILITIES (MAVROS)
            if c == 520 or int(msg.param1) == 148:
                after = 'version'
            else:
                m = self.build(int(msg.param1), port, time.monotonic())
                if m is None:
                    res = M.MAV_RESULT_UNSUPPORTED
                else:
                    after = m
        elif c == ids.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
            if self.armed:
                res = M.MAV_RESULT_DENIED
            elif int(msg.param1) == 1:
                after = 'reboot'
        elif c == 400:   # COMPONENT_ARM_DISARM
            self.armed = msg.param1 > 0.5
        elif c == 176:   # DO_SET_MODE
            self.mode = int(msg.param2)
        else:
            res = M.MAV_RESULT_UNSUPPORTED
        port.send(port.mav.command_ack_encode(c, res, 0, 0, msg.get_srcSystem(), msg.get_srcComponent()))
        if after == 'version':
            v = (self.fw[0] << 24) | (self.fw[1] << 16) | (self.fw[2] << 8) | 255
            port.send(port.mav.autopilot_version_encode(0xF1EF, v, 0, 0, 53 << 16, b'5131a1b2', bytes(8), bytes(8),
                                                        0x1209, 0x5740, 0, bytes(18)))
        elif after == 'reboot':
            self.reboot()
        elif after is not None:
            port.send(after)

    # ---------------------------------------------------------------- loop
    def run(self):
        last_hb = 0.0
        self.statustext('ArduRover V%d.%d.%d (sim)' % self.fw)
        self.log('up: firmware %d.%d.%d, ports %s' % (self.fw + (', '.join(p.name for p in self.ports),)))
        while True:
            now = time.monotonic()
            if self.rebooting_until:
                if now >= self.rebooting_until:
                    self._finish_reboot()
                time.sleep(0.01)
                continue
            if self.a.unplug_at and not self.unplugged and self.unplug_until == 0.0 and now - self.t0 > self.a.unplug_at:
                self.unplug()
            if self.unplugged and now >= self.unplug_until:
                self.replug()
            if self.a.reboot_after and now - self.t0 > self.a.reboot_after and self.reboots == 0:
                self.reboot()
                continue
            self.silent = bool(self.a.silence_after) and now - self.t0 > self.a.silence_after
            for p in self.ports:
                while True:
                    try:
                        msg = p.conn.recv_match(blocking=False)
                    except (OSError, ConnectionError):
                        msg = None
                    if msg is None:
                        break
                    if self.drop and random.random() < self.drop:
                        continue
                    self.handle(p, msg, now)
            self.update_rc(now)
            if self.silent:
                time.sleep(0.005)
                continue
            if now - last_hb >= 1.0:
                for p in self.ports:
                    self.heartbeat(p)
                last_hb = now
            for p in self.ports:
                if p.name == 'net2' and not p.peer_seen:
                    continue    # a UDP server has nobody to send to until a client spoke
                for mid, iv in list(p.intervals.items()):
                    due = p.next_due.get(mid, now)
                    if now >= due:
                        m = self.build(mid, p, now)
                        if m is not None:
                            p.send(m)
                        p.next_due[mid] = max(due + iv, now - iv)
            time.sleep(0.002)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description='Simulated ArduPilot Rover link (T-105).')
    ap.add_argument('--usb', type=int, default=0, help='TCP port standing in for the USB port (0 = none)')
    ap.add_argument('--pty', default='', help='serve the USB port on a pseudo-terminal linked here '
                    '(e.g. /tmp/fake_pixhawk): MAVROS and the probe open it like /dev/ttyACM0')
    ap.add_argument('--unplug-at', type=float, default=0.0, help='pull the (pty) USB cable after this many seconds')
    ap.add_argument('--replug-after', type=float, default=3.0, help='... and plug it back in after this long')
    ap.add_argument('--firmware', choices=sorted(FW), default='4.7.2')
    ap.add_argument('--preset', choices=['factory', 'linked'], default='factory')
    ap.add_argument('--jetson-ip', default='192.168.144.10')
    ap.add_argument('--loopback', action='store_true', help='network ports use 127.0.0.1 instead of the configured IPs')
    ap.add_argument('--state', help='JSON file holding the parameters across restarts/reboots')
    ap.add_argument('--param', action='append', help='NAME=VALUE at start (repeatable)')
    ap.add_argument('--rc', choices=['ok', 'none'], default='ok', help='RC receiver present or never seen')
    ap.add_argument('--switch', choices=['high', 'low', 'mid'], default='high', help='RC override switch position')
    ap.add_argument('--gps', action='store_true', help='report a 3D fix')
    ap.add_argument('--drop', type=float, default=0.0, help='probability of dropping each packet (both directions)')
    ap.add_argument('--silence-after', type=float, default=0.0, help='stop sending after this many seconds')
    ap.add_argument('--reboot-after', type=float, default=0.0, help='reboot once after this many seconds')
    ap.add_argument('--quiet', action='store_true')
    return ap.parse_args(argv)


def main(argv=None):
    a = parse_args(argv)
    sim = PixhawkSim(a)
    try:
        sim.run()
    except KeyboardInterrupt:
        pass
    finally:
        sim._save()
        sim._close_ports()
    return 0


if __name__ == '__main__':
    sys.exit(main())
