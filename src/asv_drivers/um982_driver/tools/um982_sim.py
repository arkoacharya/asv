#!/usr/bin/env python3
"""Fake Unicore UM982 on a pseudo-terminal, for testing the driver without hardware.

It speaks the receiver's real protocol on the port it represents (COM1 by default):
ASCII commands (case-insensitive) answered with "$command,...,response: OK*hh", the CONFIG
dump, MODE, UNILOGLIST, VERSIONA, UNLOG, SAVECONFIG, FRESET, baud changes per port (talk at
the wrong rate and you get garbage), factory NMEA output at power-up, and the binary logs
BESTNAVB, UNIHEADINGB and RECTIMEB with the real header, layouts and CRC32.

It also models what the receiver REFUSES or does not show (E-013 lesson):
  * output rates above its authorization (--max-rate) are refused;
  * unknown messages are refused with the receiver's "PARSING FAILD NO MATCHING FUNC";
  * settings listed in --hidden-config are accepted but missing from the CONFIG dump;
  * one-shot logs sent to another port never reach this link (port detection).

The boat it simulates circles slowly with yaw and pitch oscillating in waves; both antennas
ride on the hull, so heading, pitch, velocity and position are mutually consistent.
Position, velocity and heading are sent exactly (the sigmas are reported, not applied), so the
integration test can compare the driver's output with the truth to float precision.

    um982_sim.py --link /tmp/um982_sim                # then point the driver at that path
    um982_sim.py --baseline 1.0 --truth truth.csv
    um982_sim.py --port-name COM2 --max-rate 10 --corrupt 1e-4

Standard library only; runs on any Linux with Python 3.8+.
"""

import argparse
import json
import math
import os
import random
import select
import struct
import sys
import termios
import time
import tty

BAUDS = {
    9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
    57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
    460800: termios.B460800, 921600: termios.B921600,
}
SPEED_TO_BAUD = {v: k for k, v in BAUDS.items()}
PORTS = ("COM1", "COM2", "COM3")
GPS_EPOCH_UNIX = 315964800
LEAP = 18
EARTH_R = 6378137.0
FIRMWARE = "R4.10Build11833"
AUTH = "HRPT00-S10C-P"
PSN = "2310415000012-SIM"

IDS = {"BESTNAVB": 2118, "UNIHEADINGB": 972, "RECTIMEB": 102}
NMEA = ("GPGGA", "GPRMC", "GNGGA", "GNRMC")
ASCII_LOGS = ("AGRICA", "UNIHEADINGA")   # what ArduPilot's Unicore driver reads (Pixhawk port)
FACTORY_LOGS = [("GPGGA", 1.0), ("GPRMC", 1.0)]   # what a fresh unit streams (assumption)
# What our unit (ELT0213, firmware R4.10Build25623) printed for CONFIG on 2026-11-29.
FACTORY_CONFIG = {
    "ANTENNA": "CONFIG ANTENNA POWERON",
    "NMEAVERSION": "CONFIG NMEAVERSION V410",
    "VELSTDTHD": "CONFIG VELSTDTHD DISABLE 0 0",
    "RTK TIMEOUT": "CONFIG RTK TIMEOUT 600",
    "RTK RELIABILITY": "CONFIG RTK RELIABILITY 3 1",
    "PPP": "CONFIG PPP TIMEOUT 120",
    "HEADING RELIABILITY": "CONFIG HEADING RELIABILITY 3",
    "HEADING": "CONFIG HEADING FIXLENGTH",
    "DGPS": "CONFIG DGPS TIMEOUT 600",
    "RTCMB1CB2A": "CONFIG RTCMB1CB2A ENABLE",
    "ANTENNADELTAHEN": "CONFIG ANTENNADELTAHEN 0.0000 0.0000 0.0000",
    "PPS": "CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0",
    "SIGNALGROUP": "CONFIG SIGNALGROUP 4 5",
    "ANTIJAM": "CONFIG ANTIJAM AUTO",
    "AGNSS": "CONFIG AGNSS DISABLE",
    "LOGSEQ": "CONFIG LOGSEQ 1",
    "CMDFORMAT": "CONFIG CMDFORMAT 0",
}


# ---------------------------------------------------------------- checksums --------------
def _crc_table():
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (0xEDB88320 ^ (c >> 1)) if c & 1 else c >> 1
        t.append(c)
    return t


CRC_TABLE = _crc_table()


def crc32(data, crc=0):
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return crc


def xor8(text):
    c = 0
    for ch in text.encode():
        c ^= ch
    return c


def dollar(body):
    """NMEA sentence: XOR of the characters between '$' and '*'."""
    return ("$%s*%02X\r\n" % (body, xor8(body))).encode()


def reply_line(sync, body):
    """Unicore reply ($command, $CONFIG, #MODE): firmware R4.10Build25623 XORs the sync too."""
    return ("%s%s*%02X\r\n" % (sync, body, xor8(sync + body))).encode()


def hashlog(body):
    return ("#%s*%08x\r\n" % (body, crc32(body.encode()))).encode()


# ---------------------------------------------------------------- the boat -----------------
class Boat:
    """Slow circle with wave yaw/pitch/heave. ENU metres from (lat0, lon0)."""

    def __init__(self, lat0=23.7808, lon0=90.4205, radius=25.0, speed=0.6):
        self.lat0, self.lon0 = lat0, lon0
        self.r, self.w = radius, speed / radius

    def state(self, t):
        w, r = self.w, self.r
        e, n = r * math.sin(w * t), r * (1.0 - math.cos(w * t))
        ve, vn = r * w * math.cos(w * t), r * w * math.sin(w * t)
        heave, vu = 0.15 * math.sin(2 * math.pi * t / 3.0), 0.15 * 2 * math.pi / 3.0 * math.cos(2 * math.pi * t / 3.0)
        course = math.degrees(math.atan2(ve, vn))
        heading = (course + 3.0 * math.sin(2 * math.pi * t / 4.0)) % 360.0
        pitch = 2.0 * math.sin(2 * math.pi * t / 3.3)
        lat = self.lat0 + math.degrees(n / EARTH_R)
        lon = self.lon0 + math.degrees(e / (EARTH_R * math.cos(math.radians(self.lat0))))
        return dict(lat=lat, lon=lon, msl=12.0 + heave, ve=ve, vn=vn, vu=vu, heading=heading, pitch=pitch)


# ---------------------------------------------------------------- the receiver -------------
class FakeUm982:
    def __init__(self, args):
        self.args = args
        self.rng = random.Random(args.seed)
        self.boat = Boat()
        self.me = args.port_name
        self.rx = bytearray()
        self.out = bytearray()
        self.stats = {"frames": 0, "dropped": 0, "commands": 0, "saves": 0, "refused": 0}
        self.truth = open(args.truth, "w") if args.truth else None
        if self.truth:
            self.truth.write("epoch_ns,lat,lon,alt_ellipsoid,ve,vn,vu,heading_deg,pitch_deg,baseline_m,type\n")
        self.undulation = -55.0
        self.factory()
        self.load_state()
        self.bauds[self.me] = args.boot_baud if args.boot_baud else self.bauds[self.me]
        self.boot_time = time.monotonic()
        self.rebooting_until = 0.0
        self.next_tick = None
        self.start_gnss = self.gnss_now()

    # -- persistent state -------------------------------------------------------------
    def factory(self):
        self.bauds = {p: 115200 for p in PORTS}
        self.config = dict(FACTORY_CONFIG)
        self.mode = "MODE ROVER UAV"
        self.logs = {p: [] for p in PORTS}
        for name, period in FACTORY_LOGS:
            self.logs[self.me].append([name, period])

    def snapshot(self):
        return {"bauds": self.bauds, "config": self.config, "mode": self.mode, "logs": self.logs}

    def load_state(self):
        if self.args.state and os.path.exists(self.args.state):
            s = json.load(open(self.args.state))
            self.bauds, self.config, self.mode, self.logs = s["bauds"], s["config"], s["mode"], s["logs"]

    def save_state(self):
        self.stats["saves"] += 1
        log("SAVECONFIG (%d)" % self.stats["saves"])
        if self.args.state:
            json.dump(self.snapshot(), open(self.args.state, "w"))

    def reboot(self, seconds=1.0):
        self.load_state() if self.args.state else None
        self.rebooting_until = time.monotonic() + seconds
        self.boot_time = time.monotonic() + seconds
        self.out.clear()

    # -- time -----------------------------------------------------------------------------
    def gnss_now(self):
        """GNSS time (UTC seconds) = host time minus the simulated host clock error."""
        return time.time() - self.args.host_offset_ms * 1e-3

    def since_boot(self):
        return time.monotonic() - self.boot_time

    def have_fix(self):
        return not self.args.no_fix and self.since_boot() >= self.args.fix_after

    # -- output helpers ---------------------------------------------------------------
    def to_port(self, port, data):
        if port == self.me:
            self.send(data)

    def reply(self, echo, response="OK"):
        if response != "OK":
            self.stats["refused"] += 1
        self.send(reply_line("$", "command,%s,response: %s" % (echo, response)))

    def ascii_header(self, name, epoch_ms):
        if self.have_fix():
            week, ms = divmod(int(epoch_ms) + LEAP * 1000 - GPS_EPOCH_UNIX * 1000, 604800 * 1000)
            status = "FINE"
        else:   # our unit before its first fix: "UNKNOWN,1,462000" (week 1, counting from boot)
            week, ms, status = 1, int(self.since_boot() * 1000), "UNKNOWN"
        return "%s,80,GPS,%s,%d,%d,25623,0,%d,15" % (name, status, week, ms, LEAP)

    def binary(self, msg_id, payload, epoch_ms, delay_ms):
        if self.have_fix():
            week, ms = divmod(int(epoch_ms) + LEAP * 1000 - GPS_EPOCH_UNIX * 1000, 604800 * 1000)
            tstat = 160
        else:
            week, ms, tstat = 1, int(self.since_boot() * 1000), self.args.nofix_time_status
        hdr = struct.pack("<3BBHHBBHIIBBH", 0xAA, 0x44, 0xB5, 80, msg_id, len(payload), 0, tstat,
                          week, ms, 0, 0, LEAP, delay_ms)
        frame = hdr + payload
        return frame + struct.pack("<I", crc32(frame))

    # -- commands ---------------------------------------------------------------------
    def handle_line(self, raw):
        line = raw.decode(errors="replace").strip()
        if not line:
            return
        self.stats["commands"] += 1
        words = line.split()
        cmd = words[0].upper()
        args = [w.upper() for w in words[1:]]
        echo = " ".join(words)
        epoch_ms = round(self.gnss_now() * 1000)

        if cmd in ("VERSIONA", "VERSION"):
            port = args[0] if args and args[0] in PORTS else self.me
            self.reply(echo)
            body = '%s;"UM982","%s","%s","%s","ffff48ffff0fffff","2024/05/23"' % (
                self.ascii_header("VERSIONA", epoch_ms), FIRMWARE, AUTH, PSN)
            self.to_port(port, hashlog(body))
        elif cmd == "CONFIG" and not args:
            self.reply(echo)
            for item, command in self.config.items():
                key = command.split()[1] if len(command.split()) > 1 else item
                if any(command.upper().startswith(h.upper()) for h in self.args.hidden_config):
                    continue
                self.send(reply_line("$", "CONFIG,%s,%s" % (key, command)))
            for p in PORTS:
                self.send(reply_line("$", "CONFIG,%s,CONFIG %s %d" % (p, p, self.bauds[p])))
        elif cmd == "CONFIG":
            self.config_command(echo, args)
        elif cmd == "MODE" and not args:
            self.reply(echo)
            self.send(reply_line("#", "%s;%s," % (self.ascii_header("MODE", epoch_ms), self.mode)))
        elif cmd == "MODE":
            if args[0] in ("ROVER", "BASE", "HEADING2"):
                self.mode = "MODE " + " ".join(args)
                self.reply(echo)
            else:
                self.reply(echo, "PARSING FAILD NO MATCHING FUNC  " + args[0])
        elif cmd == "UNILOGLIST":
            # Real format (R4.10Build25623): no checksum; '<' lines; an empty line ends it. The
            # entry layout with logs present is not captured yet (manual's "MESSAGE PORT PERIOD").
            self.reply(echo)
            if self.args.loglist_delay_ms:
                time.sleep(self.args.loglist_delay_ms * 1e-3)
            entries = [(p, n, per) for p in PORTS for n, per in self.logs[p]]
            body = "#" + self.ascii_header("UNILOGLIST", epoch_ms) + ";\r\n<       %d\r\n" % len(entries)
            for p, n, per in entries:
                body += "<       %s %s %g\r\n" % (n, p, per)
            self.send((body + "\r\n").encode())
        elif cmd == "UNLOG":
            port = next((a for a in args if a in PORTS), self.me)
            names = [a for a in args if a not in PORTS]
            if names:
                self.logs[port] = [l for l in self.logs[port] if l[0] != names[0]]
            else:
                self.logs[port] = []
            self.reply(echo)
        elif cmd == "SAVECONFIG":
            self.reply(echo)
            self.save_state()
        elif cmd == "FRESET":
            self.reply(echo)
            self.flush_now()
            if self.args.state and os.path.exists(self.args.state):
                os.unlink(self.args.state)
            self.factory()
            self.reboot()
            log("FRESET: factory settings, 115200 baud")
        elif cmd == "RESET":
            self.reply(echo)
            self.flush_now()
            self.reboot()
        elif cmd in IDS or cmd in NMEA or cmd in ASCII_LOGS or cmd == "RECTIMEA":
            self.log_command(echo, cmd, args, epoch_ms)
        else:
            self.reply(echo, "PARSING FAILD NO MATCHING FUNC  " + cmd)

    def config_command(self, echo, args):
        item = args[0]
        if item in PORTS:
            try:
                baud = int(args[1])
            except (IndexError, ValueError):
                return self.reply(echo, "PARSING FAILD INVALID PARAMETER")
            if baud not in BAUDS:
                return self.reply(echo, "PARSING FAILD INVALID BAUD RATE")
            self.reply(echo)          # at the old rate
            self.flush_now()
            self.bauds[item] = baud
            return None
        if item == "PPS" and len(args) >= 2 and args[1] in ("ENABLE", "ENABLE2", "ENABLE3", "DISABLE"):
            self.config["PPS"] = "CONFIG " + " ".join(args)
        elif item == "HEADING" and len(args) >= 2:
            if args[1] == "LENGTH":
                if len(args) < 3:
                    return self.reply(echo, "PARSING FAILD INVALID PARAMETER")
                self.config["HEADING LENGTH"] = "CONFIG " + " ".join(args)
            elif args[1] in ("FIXLENGTH", "VARIABLELENGTH", "STATIC", "LOWDYNAMIC", "TRACTOR"):
                self.config["HEADING"] = "CONFIG " + " ".join(args)
            else:
                self.config["HEADING " + args[1]] = "CONFIG " + " ".join(args)
        elif item in ("UNDULATION", "RTK", "DGPS", "SBAS", "SMOOTH", "EVENT", "ANTIJAM", "AGNSS"):
            self.config[item] = "CONFIG " + " ".join(args)
        elif item == "SIGNALGROUP":
            self.config[item] = "CONFIG " + " ".join(args)
            self.reply(echo)
            self.flush_now()
            self.reboot()   # the real module resets after a signal-group change
            return None
        else:
            return self.reply(echo, "PARSING FAILD NO MATCHING FUNC  " + item)
        return self.reply(echo)

    def log_command(self, echo, name, args, epoch_ms):
        port = self.me
        period = None
        for a in args:
            if a in PORTS:
                port = a
            elif a == "ONCHANGED":
                period = 0.0
            else:
                try:
                    period = float(a)
                except ValueError:
                    return self.reply(echo, "PARSING FAILD INVALID PARAMETER")
        if period is not None and period > 0:
            if period < 1.0 / self.args.max_rate - 1e-9:
                return self.reply(echo, "PARSING FAILD OUTPUT RATE NOT AUTHORIZED")
            if abs(period * 20 - round(period * 20)) > 1e-6:
                return self.reply(echo, "PARSING FAILD INVALID PERIOD")
        self.reply(echo)
        if period:
            self.logs[port] = [l for l in self.logs[port] if l[0] != name] + [[name, period]]
        else:
            self.emit(port, name, epoch_ms)   # once

    # -- generation -------------------------------------------------------------------
    def emit(self, port, name, epoch_ms, delay_ms=15):
        t = (epoch_ms / 1000.0) - self.start_gnss
        st = self.boat.state(t)
        fix = self.have_fix()
        if name == "BESTNAVB":
            if fix:
                p = struct.pack("<IIdddfIfff4sffBBBBBBBBIIffdddff",
                                0, 16, st["lat"], st["lon"], st["msl"], self.undulation, 61,
                                0.9, 0.7, 1.6, b"0\0\0\0", 0.0, 0.0, 40, 32, 32, 0, 0, 0x02, 0x37, 0xFF,
                                0, 8, 0.0, 0.0, math.hypot(st["ve"], st["vn"]),
                                math.degrees(math.atan2(st["ve"], st["vn"])) % 360.0, st["vu"], 0.05, 0.03)
            else:
                p = struct.pack("<IIdddfIfff4sffBBBBBBBBIIffdddff",
                                1, 0, 0, 0, 0, 0, 61, 0, 0, 0, b"\0\0\0\0", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                1, 0, 0, 0, 0, 0, 0, 0, 0)
            self.to_port(port, self.binary(IDS[name], p, epoch_ms, delay_ms))
        elif name == "UNIHEADINGB":
            htype, length = self.heading_state()
            sol = 0 if htype else 1
            p = struct.pack("<IIffffff4sBBBBBBBB", sol, htype, length if htype else 0.0,
                            st["heading"] if htype else 0.0, st["pitch"] if htype else 0.0, 0.0,
                            0.11 if htype else 0.0, 0.2 if htype else 0.0, b"0\0\0\0",
                            30, 24 if htype else 0, 30, 28, 0, 0, 0x37, 0xFF)
            self.to_port(port, self.binary(IDS[name], p, epoch_ms, delay_ms))
        elif name == "RECTIMEB":
            g = time.gmtime(int(epoch_ms // 1000))
            p = struct.pack("<IdddIBBBBII", 0 if fix else 3, 1e-4, 1e-8, -float(LEAP), g.tm_year, g.tm_mon,
                            g.tm_mday, g.tm_hour, g.tm_min, int(g.tm_sec * 1000 + epoch_ms % 1000),
                            1 if fix else 0)
            self.to_port(port, self.binary(IDS[name], p, epoch_ms, delay_ms))
        elif name == "RECTIMEA":
            self.to_port(port, hashlog(self.ascii_header("RECTIMEA", epoch_ms) + ";VALID,0,0,-18,2026,1,1,0,0,0,VALID"))
        elif name in ASCII_LOGS:
            self.to_port(port, hashlog(self.ascii_header(name, epoch_ms) + ";SIMULATED"))
        elif name in NMEA:
            self.to_port(port, dollar("GN%s,%s,2346.848,N,09025.230,E,1,32,0.6,12.0,M,-55.0,M,," % (
                name[2:], time.strftime("%H%M%S.00", time.gmtime(epoch_ms / 1000.0)))))
        if self.truth and port == self.me and name == "BESTNAVB" and fix:
            htype, length = self.heading_state()
            self.truth.write("%d,%.12f,%.12f,%.6f,%.9f,%.9f,%.9f,%.6f,%.6f,%.4f,%d\n" % (
                int(epoch_ms) * 1000000, st["lat"], st["lon"], st["msl"] + self.undulation, st["ve"], st["vn"],
                st["vu"], st["heading"], st["pitch"], length, htype))

    def heading_state(self):
        """(position type, reported baseline length)."""
        a = self.args
        if a.no_heading or not self.have_fix():
            return 0, 0.0
        t = self.since_boot() - a.fix_after
        if a.heading_type is not None:
            htype = a.heading_type
        elif t < a.heading_after:
            htype = 0
        elif t < a.heading_after + 1.0:
            htype = 34          # NARROW_FLOAT while the ambiguities resolve
        else:
            htype = 50          # NARROW_INT
        return htype, a.baseline + a.baseline_error

    def generate(self, now_mono):
        if now_mono < self.rebooting_until:
            return
        g = self.gnss_now()
        if self.next_tick is None:
            self.next_tick = math.ceil(g * 20.0) / 20.0
        while g >= self.next_tick + 0.015:   # 15 ms output delay, like the header says
            epoch_ms = round(self.next_tick * 1000)
            for name, period in list(self.logs[self.me]):
                if period > 0 and (epoch_ms % round(period * 1000)) == 0:
                    if self.rng.random() < self.args.drop:
                        self.stats["dropped"] += 1
                        continue
                    self.emit(self.me, name, epoch_ms)
                    self.stats["frames"] += 1
            self.next_tick += 0.05

    # -- byte transport -----------------------------------------------------------------
    def send(self, data):
        if self.args.corrupt > 0:
            data = bytearray(data)
            for i in range(len(data)):
                if self.rng.random() < self.args.corrupt:
                    data[i] ^= 1 << self.rng.randrange(8)
        self.out += data
        limit = self.bauds[self.me] // 10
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
        if self.host_baud() != self.bauds[self.me]:
            data = bytes(self.rng.randrange(256) for _ in range(len(data)))   # framing garbage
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
            r, _, _ = select.select([master], [], [], 0.001)
            if r:
                try:
                    data = os.read(master, 4096)
                except OSError:
                    data = b""
                if now >= self.rebooting_until and self.host_baud() == self.bauds[self.me]:
                    self.rx += data
                    while b"\n" in self.rx or b"\r" in self.rx:
                        cut = min(i for i in (self.rx.find(b"\n"), self.rx.find(b"\r")) if i >= 0)
                        line = bytes(self.rx[:cut])
                        del self.rx[: cut + 1]
                        self.handle_line(line)
                else:
                    self.rx.clear()
            self.generate(now)
            budget = int((now - last) * self.bauds[self.me] / 10)
            if self.out and budget > 0:
                chunk = bytes(self.out[:budget])
                del self.out[:budget]
                self.write_master(chunk)
            last = now
            if now >= report and not self.args.quiet:
                log("%s at %d baud: %d frames, %d commands, %d refused, %d saves" % (
                    self.me, self.bauds[self.me], self.stats["frames"], self.stats["commands"],
                    self.stats["refused"], self.stats["saves"]))
                report = now + 5.0
            if self.truth:
                self.truth.flush()


def log(text):
    sys.stderr.write("[um982_sim] %s\n" % text)
    sys.stderr.flush()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--link", default="/tmp/um982_sim", help="symlink to create for the fake port")
    p.add_argument("--port-name", default="COM1", choices=PORTS, help="receiver port this pty is")
    p.add_argument("--boot-baud", type=int, default=0, help="baud of this port at power-up (default: saved or 115200)")
    p.add_argument("--baseline", type=float, default=1.0, help="true ANT1-ANT2 distance, m")
    p.add_argument("--baseline-error", type=float, default=0.0, help="added to the reported length (wrong extrinsics)")
    p.add_argument("--fix-after", type=float, default=1.0, help="seconds after boot until a position fix")
    p.add_argument("--heading-after", type=float, default=1.0, help="seconds after the fix until heading appears")
    p.add_argument("--heading-type", type=int, default=None, help="force a heading type (e.g. 34 NARROW_FLOAT)")
    p.add_argument("--no-heading", action="store_true")
    p.add_argument("--no-fix", action="store_true", help="indoors: no fix, time UNKNOWN")
    p.add_argument("--nofix-time-status", type=int, default=20,
                   help="binary header time status before the fix (our unit: an unlisted value, E-016)")
    p.add_argument("--loglist-delay-ms", type=int, default=0,
                   help="delay between the UNILOGLIST OK and the list itself")
    p.add_argument("--max-rate", type=float, default=20.0, help="highest output rate the authorization allows")
    p.add_argument("--hidden-config", nargs="*", default=[], help="CONFIG commands accepted but not printed")
    p.add_argument("--host-offset-ms", type=float, default=0.0, help="host clock minus GNSS (undisciplined host)")
    p.add_argument("--state", default="", help="JSON file standing in for the receiver's flash")
    p.add_argument("--corrupt", type=float, default=0.0, help="per-byte bit-flip probability")
    p.add_argument("--drop", type=float, default=0.0, help="per-frame drop probability")
    p.add_argument("--truth", default="", help="CSV file for the ground truth")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--quiet", action="store_true")
    args = p.parse_args()

    master, slave = os.openpty()
    tty.setraw(slave)
    sim = FakeUm982(args)
    attrs = termios.tcgetattr(slave)
    attrs[4] = attrs[5] = BAUDS[sim.bauds[sim.me]]
    termios.tcsetattr(slave, termios.TCSANOW, attrs)
    os.set_blocking(master, False)
    name = os.ttyname(slave)
    if args.link:
        try:
            os.unlink(args.link)
        except FileNotFoundError:
            pass
        os.symlink(name, args.link)
    log("fake UM982 on %s (%s) as %s at %d baud" % (args.link or name, name, sim.me, sim.bauds[sim.me]))
    try:
        sim.run(master)
    except KeyboardInterrupt:
        pass
    finally:
        if args.link and os.path.islink(args.link):
            os.unlink(args.link)


if __name__ == "__main__":
    main()
