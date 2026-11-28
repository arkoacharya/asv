#!/usr/bin/env python3
"""Fake VectorNav VN-200 on a pseudo-terminal, for testing the driver without hardware.

It speaks the real serial protocol: ASCII register commands with checksums, the three
binary output registers (75-77) with any fixed-size field, baud changes (and baud
*mismatch*: talk to it at the wrong rate and you get garbage, like the real thing),
write-settings / reset / factory-reset, and the default ASCII $VNYMR output that a fresh
unit streams at power-up.

The boat it simulates rolls and pitches in waves, turns slowly and drifts, so the data is
physically consistent: angular rates are the true derivatives of the attitude and the
accelerometer reports specific force in the body frame. That makes it a real end-to-end
check of the driver's frame conversions, not just of its parser.

    vn200_sim.py --link /tmp/vn200_sim                 # then point the driver at that path
    vn200_sim.py --corrupt 1e-4 --skew-ppm 30          # bit errors and a fast crystal
    vn200_sim.py --truth truth.csv                     # log ground-truth attitude

Standard library only; runs on any Linux with Python 3.8+.
"""

import argparse
import math
import os
import random
import select
import struct
import sys
import termios
import time
import tty

# Field sizes [group][bit], identical to VectorNav's table (0 = unsupported here).
FIELD_SIZES = [
    [8, 8, 8, 12, 16, 12, 24, 12, 12, 24, 20, 28, 2, 4, 8, 0],   # Common
    [8, 8, 8, 2, 8, 8, 8, 4, 4, 1, 0, 0, 0, 0, 0, 0],            # Time
    [2, 12, 12, 12, 4, 4, 16, 12, 12, 12, 12, 2, 0, 0, 0, 0],    # IMU
    [8, 8, 2, 1, 1, 24, 24, 12, 12, 12, 4, 4, 2, 28, 0, 0],      # GNSS
    [2, 12, 16, 36, 12, 12, 12, 12, 12, 0, 0, 0, 12, 0, 0, 0],   # Attitude
    [2, 24, 24, 12, 12, 12, 12, 12, 12, 4, 4, 0, 0, 0, 0, 0],    # INS
    [8, 8, 2, 1, 1, 24, 24, 12, 12, 12, 4, 4, 2, 28, 0, 0],      # GNSS2
]

BAUDS = {
    9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
    57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
    460800: termios.B460800, 921600: termios.B921600,
}
SPEED_TO_BAUD = {v: k for k, v in BAUDS.items()}

GPS_EPOCH_UNIX = 315964800
LEAP_SECONDS = 18
G = 9.80665
EARTH_R = 6378137.0
IMU_RATE = 800
EARTH_FIELD_NED = (0.4, 0.0, 0.3)     # gauss: 50 uT, 37 deg dip, no declination
HARD_IRON_FRD = (0.02, -0.01, 0.015)  # gauss, only in the uncompensated field

FACTORY = {
    1: "VN-200T-CR",
    2: "4",
    3: "0100123456",
    4: "2.1.0.0",
    5: "115200",
    6: "14",            # $VNYMR ASCII output, like a fresh unit
    7: "40",
    55: "0,0,5,0,1",
    57: "+0.000,+0.000,+0.000",
    67: "1,1,0,0",
    75: "0,0,0",
    76: "0,0,0",
    77: "0,0,0",
}
READ_ONLY = {1, 2, 3, 4}


def crc16(data, crc=0):
    for b in data:
        crc = ((crc >> 8) | (crc << 8)) & 0xFFFF
        crc ^= b
        crc ^= (crc & 0xFF) >> 4
        crc ^= (crc << 12) & 0xFFFF
        crc ^= ((crc & 0xFF) << 5) & 0xFFFF
    return crc


def checksum8(text):
    cs = 0
    for b in text:
        cs ^= b
    return cs


def ascii_msg(body):
    b = body.encode()
    return b"$" + b + b"*%02X\r\n" % checksum8(b)


class Motion:
    """Ground truth for a ~1 m boat in chop. VectorNav conventions: FRD body, NED world."""

    def __init__(self, lat0=23.7808, lon0=90.4205, yaw0=30.0, yaw_rate=2.0):
        self.lat0, self.lon0 = lat0, lon0
        self.yaw0, self.yaw_rate = yaw0, yaw_rate          # deg, deg/s
        self.roll_amp, self.roll_w = 8.0, 2 * math.pi / 3.1
        self.pitch_amp, self.pitch_w, self.pitch_ph = 4.0, 2 * math.pi / 2.3, 0.7
        self.surge = 0.4                                    # m/s mean drift, along heading
        self.wave_amp, self.wave_w = 0.8, 2 * math.pi / 3.1   # horizontal wave accel, m/s^2
        self.heave_amp, self.heave_w = 0.5, 2 * math.pi / 2.3  # vertical wave accel, m/s^2

    def state(self, t):
        d = math.radians
        yaw = self.yaw0 + self.yaw_rate * t
        roll = self.roll_amp * math.sin(self.roll_w * t)
        pitch = self.pitch_amp * math.sin(self.pitch_w * t + self.pitch_ph)
        dyaw = d(self.yaw_rate)
        droll = d(self.roll_amp) * self.roll_w * math.cos(self.roll_w * t)
        dpitch = d(self.pitch_amp) * self.pitch_w * math.cos(self.pitch_w * t + self.pitch_ph)
        phi, th = d(roll), d(pitch)
        # Euler-angle rates -> body rates (3-2-1 sequence).
        p = droll - dyaw * math.sin(th)
        q = dpitch * math.cos(phi) + dyaw * math.sin(phi) * math.cos(th)
        r = -dpitch * math.sin(phi) + dyaw * math.cos(phi) * math.cos(th)

        # Kinematic acceleration in NED: turning drift + wave orbital motion + heave.
        psi = d(yaw)
        w = self.wave_w
        a_n = -self.surge * dyaw * math.sin(psi) + self.wave_amp * math.sin(w * t)
        a_e = self.surge * dyaw * math.cos(psi) + 0.6 * self.wave_amp * math.cos(w * t)
        a_d = self.heave_amp * math.sin(self.heave_w * t)
        v_n = self.surge * math.cos(psi) - self.wave_amp / w * math.cos(w * t)
        v_e = self.surge * math.sin(psi) + 0.6 * self.wave_amp / w * math.sin(w * t)
        v_d = -self.heave_amp / self.heave_w * math.cos(self.heave_w * t)
        # Specific force: f = a - g, with g = (0, 0, +G) in NED.
        f_ned = (a_n, a_e, a_d - G)
        f_frd = ned_to_frd(f_ned, psi, th, phi)

        # Position: integral of the mean drift only (waves average out).
        if abs(dyaw) > 1e-9:
            n = self.surge / dyaw * (math.sin(psi) - math.sin(d(self.yaw0)))
            e = -self.surge / dyaw * (math.cos(psi) - math.cos(d(self.yaw0)))
        else:
            n = self.surge * t * math.cos(psi)
            e = self.surge * t * math.sin(psi)
        lat = self.lat0 + math.degrees(n / EARTH_R)
        lon = self.lon0 + math.degrees(e / (EARTH_R * math.cos(math.radians(self.lat0))))
        return {
            "ypr": ((yaw + 180.0) % 360.0 - 180.0, pitch, roll),
            "rate": (p, q, r),
            "accel": f_frd,
            "vel_ned": (v_n, v_e, v_d),
            "lla": (lat, lon, 4.0),
            "mag": ned_to_frd(EARTH_FIELD_NED, psi, th, phi),
        }


def ned_to_frd(v, yaw, pitch, roll):
    """v_frd = R(yaw, pitch, roll)^T v_ned with R = Rz Ry Rx."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    # Rows of R^T (columns of R).
    r00, r01, r02 = cy * cp, sy * cp, -sp
    r10, r11, r12 = cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr
    r20, r21, r22 = cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr
    x, y, z = v
    return (r00 * x + r01 * y + r02 * z, r10 * x + r11 * y + r12 * z, r20 * x + r21 * y + r22 * z)


class FakeVn200:
    def __init__(self, args):
        self.args = args
        self.rng = random.Random(args.seed)
        self.nv = dict(FACTORY)
        self.nv[5] = str(args.boot_baud)
        self.regs = dict(self.nv)
        self.other_baud = self.nv_other_baud = args.other_port_baud
        self.motion = Motion()
        self.truth = open(args.truth, "w") if args.truth else None
        if self.truth:
            self.truth.write("time_startup_ns,yaw_deg,pitch_deg,roll_deg\n")
        self.stats = {"packets": 0, "dropped": 0, "commands": 0, "mismatch_bytes": 0}
        self.out = bytearray()
        self.rx = bytearray()
        self.boot()

    # ---- lifecycle ---------------------------------------------------------------
    def boot(self, delay=0.0):
        self.boot_wall = time.monotonic() + delay
        self.rebooting_until = self.boot_wall
        self.next_tick = 0
        self.ymr_next = 0.0
        self.gps_at_boot = time.time() - GPS_EPOCH_UNIX + LEAP_SECONDS + delay
        self.out.clear()

    @property
    def baud(self):
        return int(self.regs[5])

    def device_time(self, now):
        return (now - self.boot_wall) * (1.0 + self.args.skew_ppm * 1e-6)

    # ---- commands ----------------------------------------------------------------
    def handle_line(self, line):
        self.stats["commands"] += 1
        if not line.startswith(b"$") or b"*" not in line:
            return
        body, _, check = line[1:].rpartition(b"*")
        check = check.strip()
        if check != b"XX":
            try:
                if int(check, 16) != checksum8(body):
                    self.send(ascii_msg("VNERR,03"))
                    return
            except ValueError:
                self.send(ascii_msg("VNERR,03"))
                return
        parts = body.decode(errors="replace").split(",")
        cmd = parts[0]
        if cmd == "VNRRG" and len(parts) >= 2:
            reg = int(parts[1]) if parts[1].isdigit() else -1
            if reg not in self.regs:
                self.send(ascii_msg("VNERR,08"))
                return
            self.send(ascii_msg("VNRRG,%02d,%s" % (reg, self.regs[reg])))
        elif cmd == "VNWRG" and len(parts) >= 3:
            reg = int(parts[1]) if parts[1].isdigit() else -1
            args = parts[2:]
            if reg in READ_ONLY:
                self.send(ascii_msg("VNERR,09"))
                return
            if reg not in self.regs:
                self.send(ascii_msg("VNERR,08"))
                return
            err = self.validate(reg, args)
            if err:
                self.send(ascii_msg("VNERR,%02X" % err))
                return
            self.send(ascii_msg("VNWRG,%02d,%s" % (reg, ",".join(args))))
            if reg == 5 and len(args) == 2 and int(args[1]) != self.args.port_number:
                self.other_baud = int(args[0])  # the other port: nothing changes on this link
                return
            if reg == 5:
                self.flush_now()  # acknowledgement leaves at the old rate
            self.regs[reg] = args[0] if reg == 5 else ",".join(args)
        elif cmd == "VNWNV":
            self.nv = dict(self.regs)
            self.nv_other_baud = self.other_baud
            self.send(ascii_msg("VNWNV"))
        elif cmd == "VNRST":
            self.send(ascii_msg("VNRST"))
            self.flush_now()
            self.regs = dict(self.nv)
            self.other_baud = self.nv_other_baud
            self.boot(delay=1.0)
            log("reset: rebooting with saved settings (%s baud)" % self.regs[5])
        elif cmd == "VNRFS":
            self.send(ascii_msg("VNRFS"))
            self.flush_now()
            self.nv = dict(FACTORY)
            self.regs = dict(self.nv)
            self.other_baud = self.nv_other_baud = 115200
            self.boot(delay=1.0)
            log("factory reset")
        else:
            self.send(ascii_msg("VNERR,04"))

    def validate(self, reg, args):
        try:
            if reg == 5:
                if not (len(args) in (1, 2) and int(args[0]) in BAUDS):
                    return 7
                if len(args) == 2 and int(args[1]) not in (1, 2):
                    return 7
                return 0
            if reg in (6, 7):
                return 0 if len(args) in (1, 2) else 5
            if reg == 57:
                [float(a) for a in args]
                return 0 if len(args) == 3 else 5
            if reg == 67:
                return 0 if len(args) == 4 and int(args[0]) in (0, 1, 2) else 7
            if reg in (75, 76, 77):
                mode, div, groups = int(args[0]), int(args[1]), int(args[2], 16)
                fields = [int(a, 16) for a in args[3:]]
                if mode not in (0, 1, 2, 3) or len(fields) != bin(groups).count("1"):
                    return 7
                gi = [g for g in range(7) if groups & (1 << g)]
                for g, f in zip(gi, fields):
                    if f == 0 or any(f & (1 << b) and FIELD_SIZES[g][b] == 0 for b in range(16)):
                        return 7
                if mode and div == 0:
                    return 7
                # Like the real unit (E-013): refuse outputs that the baud of any serial port
                # they go to cannot carry. A baud change applies only to the port it came in on,
                # so the other port is still at its own (factory 115200) rate.
                for port in (1, 2):
                    need = 0.0
                    for r in (75, 76, 77):
                        f = args if r == reg else self.regs[r].split(",")
                        need += self.output_bytes_per_s(f, port)
                    if need > self.port_baud(port) / 10.0:
                        return 12
                return 0
            return 0
        except (ValueError, IndexError):
            return 7

    def port_baud(self, port):
        return self.baud if port == self.args.port_number else self.other_baud

    @staticmethod
    def output_bytes_per_s(f, port):
        """Bytes per second a register 75-77 setting sends to serial port `port` (1 or 2)."""
        try:
            mode, div = int(f[0]), int(f[1])
            groups = int(f[2], 16) if len(f) > 2 else 0
            fields = [int(x, 16) for x in f[3:]]
        except (ValueError, IndexError):
            return 0.0
        if not (mode & port) or div == 0 or groups == 0:
            return 0.0
        gi = [g for g in range(7) if groups & (1 << g)]
        payload = sum(FIELD_SIZES[g][b] for g, fl in zip(gi, fields) for b in range(16) if fl & (1 << b))
        size = 1 + 1 + 2 * len(gi) + payload + 2
        return size * IMU_RATE / div

    # ---- binary output -----------------------------------------------------------
    def output_config(self, reg):
        f = self.regs[reg].split(",")
        try:
            mode, div = int(f[0]), int(f[1])
            groups = int(f[2], 16) if len(f) > 2 else 0
            fields = [int(x, 16) for x in f[3:]]
        except ValueError:
            return None
        if mode == 0 or div == 0 or groups == 0:
            return None
        if not mode & self.args.port_number:
            return None  # configured for the other serial port
        return div, groups, fields

    def gnss_state(self, t_dev):
        has_fix = not self.args.no_gnss and t_dev >= self.args.fix_after
        return has_fix

    def encode(self, group, bit, st, k):
        t_dev_ns = k * 1_250_000
        t_dev = t_dev_ns * 1e-9
        has_fix = self.gnss_state(t_dev)
        gps_s = self.gps_at_boot + t_dev
        aligning = t_dev < self.args.fix_after + self.args.align_time
        mode = 0 if not has_fix else (1 if aligning else 2)
        # Bit 6 (GNSS error) is set by the real unit whenever its receiver has no fix / PPS
        # (our VN-200 indoors, 2026-11-29).
        ins_status = mode | (0x04 if has_fix else 0x40)
        time_status = 0x07 if has_fix else 0x00
        fix_epoch = math.floor(gps_s / 0.2) * 0.2
        size = FIELD_SIZES[group][bit]
        f3 = lambda v: struct.pack("<3f", *v)
        if group == 0:  # Common
            vals = {
                0: struct.pack("<Q", t_dev_ns),
                1: struct.pack("<Q", int(gps_s * 1e9) if has_fix else 0),
                3: f3(st["ypr"]),
                4: struct.pack("<4f", 0, 0, 0, 1),
                5: f3(st["rate"]),
                6: struct.pack("<3d", *st["lla"]),
                7: f3(st["vel_ned"]),
                8: f3(st["accel"]),
                9: f3(st["accel"]) + f3(st["rate"]),
                10: f3(st["mag"]) + struct.pack("<2f", 31.0, 101.2),
                12: struct.pack("<H", ins_status),
            }
        elif group == 1:  # Time
            vals = {
                0: struct.pack("<Q", t_dev_ns),
                1: struct.pack("<Q", int(gps_s * 1e9) if has_fix else 0),
                2: struct.pack("<Q", int((gps_s % 604800) * 1e9) if has_fix else 0),
                3: struct.pack("<H", int(gps_s // 604800) if has_fix else 0),
                9: struct.pack("<B", time_status),
            }
        elif group == 2:  # IMU
            # Uncompensated field = compensated + a fixed hard-iron offset (body frame), as
            # a real unit's factory/user calibration would remove.
            uncomp = tuple(m + h for m, h in zip(st["mag"], HARD_IRON_FRD))
            vals = {
                1: f3(uncomp),
                2: f3(st["accel"]), 3: f3(st["rate"]), 4: struct.pack("<f", 31.0),
                5: struct.pack("<f", 101.2), 8: f3(st["mag"]), 9: f3(st["accel"]),
                10: f3(st["rate"]),
            }
        elif group in (3, 6):  # GNSS: report the last 5 Hz fix epoch
            fst = self.motion.state(t_dev - (gps_s - fix_epoch))
            vals = {
                1: struct.pack("<Q", int(round((fix_epoch % 604800) * 1e9)) if has_fix else 0),
                2: struct.pack("<H", int(fix_epoch // 604800) if has_fix else 0),
                3: struct.pack("<B", 11 if has_fix else 0),
                4: struct.pack("<B", 3 if has_fix else 0),
                5: struct.pack("<3d", *fst["lla"]) if has_fix else struct.pack("<3d", 0, 0, 0),
                7: f3(fst["vel_ned"]),
                9: f3((1.2, 1.4, 2.6)),
                10: struct.pack("<f", 0.06),
                12: struct.pack("<Bb", time_status, LEAP_SECONDS),
            }
        elif group == 4:  # Attitude
            vals = {
                1: f3(st["ypr"]),
                8: f3((2.5 if aligning else 0.6, 0.05, 0.05)),
            }
        else:  # INS
            vals = {
                0: struct.pack("<H", ins_status),
                1: struct.pack("<3d", *st["lla"]),
                4: f3(st["vel_ned"]),
                9: struct.pack("<f", 1.5),
                10: struct.pack("<f", 0.05),
            }
        b = vals.get(bit, bytes(size))
        assert len(b) == size, (group, bit, len(b), size)
        return b

    def packet(self, groups, fields, k, st):
        head = bytearray([0xFA, groups])
        payload = bytearray()
        gi = [g for g in range(7) if groups & (1 << g)]
        for g, f in zip(gi, fields):
            head += struct.pack("<H", f)
        for g, f in zip(gi, fields):
            for bit in range(16):
                if f & (1 << bit):
                    payload += self.encode(g, bit, st, k)
        pkt = head + payload
        crc = crc16(pkt[1:])
        return bytes(pkt + struct.pack(">H", crc))

    def generate(self, now):
        if now < self.rebooting_until:
            return
        k_now = int(self.device_time(now) * IMU_RATE)
        if k_now - self.next_tick > IMU_RATE:  # fell far behind (debugger, suspend)
            self.next_tick = k_now
        outputs = [c for c in (self.output_config(r) for r in (75, 76, 77)) if c]
        while self.next_tick <= k_now:
            k = self.next_tick
            self.next_tick += 1
            due = [c for c in outputs if k % c[0] == 0]
            if not due:
                continue
            st = self.motion.state(k / IMU_RATE)
            for div, groups, fields in due:
                if self.rng.random() < self.args.drop:
                    self.stats["dropped"] += 1
                    continue
                self.send(self.packet(groups, fields, k, st))
                self.stats["packets"] += 1
            if self.truth and any(c[0] == min(o[0] for o in outputs) for c in due):
                self.truth.write("%d,%.6f,%.6f,%.6f\n" % (k * 1_250_000, *st["ypr"]))
        ador = int(self.regs[6].split(",")[0] or 0)
        rate = float(self.regs[7].split(",")[0] or 0)
        t = self.device_time(now)
        if ador == 14 and rate > 0 and t >= self.ymr_next:
            self.ymr_next = t + 1.0 / rate
            st = self.motion.state(t)
            vals = list(st["ypr"]) + list(st["mag"]) + list(st["accel"]) + list(st["rate"])
            self.send(ascii_msg("VNYMR," + ",".join("%+.3f" % v for v in vals)))

    # ---- byte transport ----------------------------------------------------------
    def send(self, data):
        if self.args.corrupt > 0:
            data = bytearray(data)
            for i in range(len(data)):
                if self.rng.random() < self.args.corrupt:
                    data[i] ^= 1 << self.rng.randrange(8)
        self.out += data
        limit = self.baud // 10  # never queue more than one second of output
        if len(self.out) > limit:
            del self.out[: len(self.out) - limit]

    def flush_now(self):
        if self.out:
            self.write_master(bytes(self.out))
            self.out.clear()

    def host_baud(self):
        try:
            return SPEED_TO_BAUD.get(termios.tcgetattr(self.master)[5], 0)
        except termios.error:
            return 0

    def write_master(self, data):
        if self.host_baud() != self.baud:
            # Wrong rate on the host side: what arrives is framing-error garbage.
            self.stats["mismatch_bytes"] += len(data)
            data = bytes(self.rng.randrange(256) for _ in range(len(data)))
        try:
            os.write(self.master, data)
        except BlockingIOError:
            pass

    def run(self, master):
        self.master = master
        last = time.monotonic()
        report = last + 5.0
        while True:
            now = time.monotonic()
            r, _, _ = select.select([master], [], [], 0.0005)
            if r:
                try:
                    data = os.read(master, 4096)
                except OSError:
                    data = b""
                if now >= self.rebooting_until and self.host_baud() == self.baud:
                    self.rx += data
                    while b"\n" in self.rx:
                        line, _, rest = self.rx.partition(b"\n")
                        self.rx = bytearray(rest)
                        self.handle_line(bytes(line).rstrip(b"\r"))
                else:
                    self.rx.clear()
            self.generate(now)
            budget = int((now - last) * self.baud / 10)
            if self.out and budget > 0:
                chunk = bytes(self.out[:budget])
                del self.out[:budget]
                self.write_master(chunk)
                if self.args.jitter_ms > 0 and self.rng.random() < 0.05:
                    time.sleep(self.rng.random() * self.args.jitter_ms * 1e-3)
            last = now
            if now >= report and not self.args.quiet:
                log("baud %s, %d packets sent, %d dropped, %d commands" % (
                    self.regs[5], self.stats["packets"], self.stats["dropped"],
                    self.stats["commands"]))
                report = now + 5.0
            if self.truth:
                self.truth.flush()


def log(text):
    sys.stderr.write("[vn200_sim] %s\n" % text)
    sys.stderr.flush()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--link", default="/tmp/vn200_sim", help="symlink to create for the fake port")
    p.add_argument("--boot-baud", type=int, default=115200, choices=sorted(BAUDS))
    p.add_argument("--port-number", type=int, default=1, choices=(1, 2),
                   help="which VN-200 serial port this pty represents")
    p.add_argument("--other-port-baud", type=int, default=115200, choices=sorted(BAUDS),
                   help="baud of the VN-200 serial port that is NOT this pty (outputs sent to "
                        "both ports must fit it too)")
    p.add_argument("--no-gnss", action="store_true", help="no GNSS fix (AHRS only)")
    p.add_argument("--fix-after", type=float, default=2.0, help="seconds until GNSS fix")
    p.add_argument("--align-time", type=float, default=3.0, help="INS aligning period after fix")
    p.add_argument("--skew-ppm", type=float, default=20.0, help="device crystal error")
    p.add_argument("--corrupt", type=float, default=0.0, help="per-byte bit-flip probability")
    p.add_argument("--drop", type=float, default=0.0, help="per-packet drop probability")
    p.add_argument("--jitter-ms", type=float, default=2.0, help="random output stalls")
    p.add_argument("--truth", default="", help="CSV file for ground-truth attitude")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--quiet", action="store_true")
    args = p.parse_args()

    master, slave = os.openpty()
    tty.setraw(slave)
    attrs = termios.tcgetattr(slave)
    attrs[4] = attrs[5] = BAUDS[args.boot_baud]
    termios.tcsetattr(slave, termios.TCSANOW, attrs)
    os.set_blocking(master, False)
    name = os.ttyname(slave)
    if args.link:
        try:
            os.unlink(args.link)
        except FileNotFoundError:
            pass
        os.symlink(name, args.link)
    log("fake VN-200 on %s (%s), booted at %d baud" % (args.link or name, name, args.boot_baud))
    sim = FakeVn200(args)
    try:
        sim.run(master)
    except KeyboardInterrupt:
        pass
    finally:
        if args.link and os.path.islink(args.link):
            os.unlink(args.link)


if __name__ == "__main__":
    main()
