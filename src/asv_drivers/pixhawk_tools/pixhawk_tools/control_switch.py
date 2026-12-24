#!/usr/bin/env python3
"""control_switch: install the control switch script on the Pixhawk and choose its mode.

    ros2 run pixhawk_tools control_switch competition   transmitter off -> the boat is locked
    ros2 run pixhawk_tools control_switch practice      transmitter off -> the Jetson may drive
    ros2 run pixhawk_tools control_switch status        change nothing, just look

control_switch.lua (same folder) decides on the Pixhawk who may drive: channel 6 low = only the
sticks, high = only the Jetson. Both modes install it. The script refuses the Jetson unless
PILOT_STEER_TYPE is 3, which the vehicle mapping sets (console Vehicle view, Apply; T-414): this
tool only checks it. Talks to the Pixhawk over USB (/dev/asv/pixhawk) as system 245: stop MAVROS first. Handbook 5.3: remote
controller off must mean 0 % thrust, so `competition` at the event.
"""
import argparse
import contextlib
import io
import os
import struct
import sys
import time
import zlib

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil  # noqa: E402

NAME = 'control_switch.lua'
OLD = 'practice_no_tx.lua'      # the first version: must not run beside the new one
STATES = ['locked: nobody drives', 'PILOT side, waiting for a centred throttle stick', 'PILOT side: only the sticks drive',
          'JETSON side, Jetson silent: motors stopped, sticks are off', 'JETSON side: the Jetson is driving', 'JETSON side, but refused: PILOT_STEER_TYPE must be 3']
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), NAME), encoding='utf-8') as _f:
    LUA = _f.read()
OPS = dict(terminate=1, create=6, write=7, remove=8, mkdir=9, crc=14, reset=2)
ACK, NAK = 128, 129


def die(text):
    print('FAIL  ' + text)
    sys.exit(1)


class Pixhawk:
    def __init__(self, url):
        self.url, self.seq, self.m, self.texts, self.last = url, 0, None, [], {}

    def open(self, timeout):
        end, why = time.time() + timeout, 'no answer'
        while time.time() < end:
            try:
                if self.url.startswith('/dev/') and not os.path.exists(self.url):
                    raise OSError('%s does not exist (USB cable, power?)' % self.url)
                self.m = mavutil.mavlink_connection(self.url, baud=115200, source_system=245,
                                                    source_component=194)
                self.last = {}
                with contextlib.redirect_stdout(io.StringIO()):     # pymavlink prints while a port dies
                    alive = self.wait(lambda: 'HEARTBEAT' in self.last, 6)
                if alive:
                    return
                why = 'port opens, but no heartbeat'
                self.close()
            except Exception as e:                       # port gone, busy, refused
                why = str(e)
            time.sleep(0.5)
        if 'busy' in why.lower() or 'exclusive' in why.lower():
            why += '\n      Another program holds the port: stop MAVROS (Ctrl+C in its terminal), then retry.'
        die('cannot talk to the Pixhawk: ' + why)

    def close(self):
        try:
            self.m.close()
        except Exception:
            pass

    def wait(self, until, timeout):
        end, hb = time.time() + timeout, 0
        while time.time() < end:
            if time.time() > hb:
                hb = time.time() + 1
                self.m.mav.heartbeat_send(18, 8, 0, 0, 4)
            x = self.m.recv_match(blocking=True, timeout=0.05)
            if x is not None and x.get_srcSystem() == 1 and x.get_srcComponent() == 1:
                self.last[x.get_type()] = x
                if x.get_type() == 'STATUSTEXT':
                    self.texts.append(x.text)
            if until():
                return True
        return False

    def get(self, name):
        for _ in range(6):
            self.last.pop('PARAM_VALUE', None)
            self.m.mav.param_request_read_send(1, 1, name.encode(), -1)
            if self.wait(lambda: 'PARAM_VALUE' in self.last and self.last['PARAM_VALUE'].param_id == name, 1):
                return self.last['PARAM_VALUE'].param_value
        return None

    def set(self, name, value):
        for _ in range(4):
            self.m.mav.param_set_send(1, 1, name.encode(), value, 2)
            self.wait(lambda: False, 0.3)
            if self.get(name) == value:
                return
        die('%s did not take the value %g' % (name, value))

    def ftp(self, op, path_or_data=b'', offset=0, session=0):
        """One MAVLink FTP request; returns (acked, reply data)."""
        d = path_or_data
        self.seq = (self.seq + 1) & 0xFFFF
        want = (self.seq + 1) & 0xFFFF
        body = struct.pack('<HBBBBBBI', self.seq, session, OPS[op], len(d), 0, 0, 0, offset) + d
        for _ in range(6):
            self.last.pop('FILE_TRANSFER_PROTOCOL', None)
            self.m.mav.file_transfer_protocol_send(0, 1, 1, list(body.ljust(251, b'\0')))
            got = {}

            def reply():
                r = self.last.pop('FILE_TRANSFER_PROTOCOL', None)
                if r is None:
                    return False
                b = bytes(r.payload)
                s, _, o, n, ro = struct.unpack('<HBBBB', b[:6])
                if s == want and ro == OPS[op] and o in (ACK, NAK):
                    got['r'] = (o == ACK, b[12:12 + n])
                    return True
                return False
            if self.wait(reply, 1.5):
                return got['r']
        die('the Pixhawk did not answer a file request (%s)' % op)

    def file_crc(self, path):
        ok, d = self.ftp('crc', path.encode())
        return struct.unpack('<I', d[:4])[0] if ok and len(d) >= 4 else None

    def put(self, data, path):
        self.ftp('reset')
        self.ftp('mkdir', os.path.dirname(path).encode())   # refused if it is there already: fine
        if not self.ftp('create', path.encode())[0]:
            die('cannot create %s: is the SD card in the Pixhawk?' % path)
        for i in range(0, len(data), 200):
            if not self.ftp('write', data[i:i + 200], i)[0]:
                die('writing %s stopped at byte %d (card full or read-only?)' % (path, i))
        self.ftp('terminate')

    def armed(self):
        return bool(self.last['HEARTBEAT'].base_mode & 128)

    def reboot(self):
        print('....  rebooting the Pixhawk')
        self.m.mav.command_long_send(1, 1, 246, 0, 1, 0, 0, 0, 0, 0, 0)
        time.sleep(0.3)
        self.close()              # the port goes away with the reboot: do not read from it
        time.sleep(5)
        self.texts = []
        self.open(60)


def crc(data):                    # ArduPilot's CRC32: start value 0, no final inversion
    return zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF


def report(px, path, want=None):
    """What the Pixhawk really does now."""
    enable, user = px.get('SCR_ENABLE'), px.get('SCR_USER1')
    same = px.file_crc(path) == crc(LUA.encode())
    old = px.file_crc(os.path.dirname(path) + '/' + OLD) is not None
    print('INFO  SCR_ENABLE %s, SCR_USER1 %s, script on the SD card: %s' % (
        *('not set' if x is None else '%g' % x for x in (enable, user)), 'yes, correct' if same else 'missing or different'))
    if old:
        die('the old %s is still on the card: run this with `competition` or `practice`' % OLD)
    if enable != 1 or not same:
        die('the control switch is not installed: run this with `competition` or `practice`')
    said = lambda t: any(t in x for x in px.texts)
    px.last.pop('NAMED_VALUE_FLOAT', None)
    alive = lambda: 'NAMED_VALUE_FLOAT' in px.last and px.last['NAMED_VALUE_FLOAT'].name == 'SWITCH'
    px.wait(lambda: alive() or said('script error') or said('Lua:'), 30)
    if not alive() or said('script error') or said('Lua:'):
        die('the script is not running. Messages: %s' % px.texts[-5:])
    if want is not None:                       # after a reboot: past the 5 s wait for the receiver
        px.wait(lambda: False, 6)
    v = int(px.last['NAMED_VALUE_FLOAT'].value)
    if v % 10 == 5:
        die('PILOT_STEER_TYPE is not 3, so the script refuses the Jetson: Apply the mapping in the console '
            'Vehicle view (it sets 3), then run `status` again')
    practice, state = v >= 10, v % 10
    print('PASS  mode: ' + ('PRACTICE (transmitter off -> the Jetson may drive)' if practice
                            else 'COMPETITION (transmitter off -> the boat is locked)'))
    print('PASS  now:  ' + STATES[state])
    if want is not None and practice != want:
        die('the mode did not change: run this again')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('action', choices=['practice', 'competition', 'status'])
    ap.add_argument('--device', default='/dev/asv/pixhawk')
    ap.add_argument('--dir', default='/APM/scripts', help=argparse.SUPPRESS)
    a = ap.parse_args()
    path = a.dir + '/' + NAME
    px = Pixhawk(a.device)
    px.open(10)
    print('PASS  connected to the Pixhawk on ' + a.device)
    if a.action != 'status':
        if px.armed():
            die('the boat is ARMED: disarm it first')
        data = LUA.encode()
        px.put(data, path)
        if px.file_crc(path) != crc(data):
            die('the script on the SD card does not match what was sent: run this again')
        print('PASS  script written and checked (%d bytes)' % len(data))
        old = a.dir + '/' + OLD
        px.ftp('remove', old.encode())                       # refused if it is not there: fine
        if px.file_crc(old) is not None:
            die('cannot remove the old %s from the SD card' % OLD)
        if px.get('PILOT_STEER_TYPE') != 3:                     # the vehicle mapping owns it (T-414)
            print('WARN  PILOT_STEER_TYPE is %s, not 3: the script will refuse the Jetson until the mapping is '
                  'applied in the console Vehicle view' % px.get('PILOT_STEER_TYPE'))
        px.set('SCR_ENABLE', 1)
        if px.get('SCR_USER1') is None:                          # appears after a boot with scripting on
            px.reboot()
        want = a.action == 'practice'
        px.set('SCR_USER1', 1 if want else 0)
        print('PASS  %s mode set' % ('practice' if want else 'competition'))
        px.reboot()
        report(px, path, want)
    else:
        report(px, path)


if __name__ == '__main__':
    main()
