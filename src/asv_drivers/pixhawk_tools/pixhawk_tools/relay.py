"""pixhawk_relay: owns the Pixhawk's USB (or UART) port and hands MAVLink to MAVROS over UDP
on localhost; reopens the port within a fraction of a second when it comes back (C-020).

Why it exists (E-030): when the USB device disappears (cable, Pixhawk reboot, brown-out) MAVROS
logs "receive: End of file" and retries the serial port only every 30 s, so a two-second
re-enumeration costs up to half a minute of link. MAVROS's UDP endpoint never "disappears",
so with this relay MAVROS keeps one stable endpoint and the outage is the re-enumeration
itself. The relay is also the one reader of the tty (it opens it exclusively, TIOCEXCL), so
no other tool can split the bytes (devices.py).

    tty (/dev/asv/pixhawk) <-> pixhawk_relay 127.0.0.1:RELAY <-> MAVROS 127.0.0.1:MAVROS_LOCAL

Fixed addresses on both sides: the relay only talks to MAVROS's port and drops datagrams from
anyone else (a UDP endpoint that follows the last sender is pitfall 25).

No ROS, no pymavlink. Logs one line on every state change and a counter line every 30 s.
"""

import argparse
import errno
import fcntl
import os
import select
import signal
import socket
import sys
import termios
import time
import tty

from .core.framing import Framer

TIOCEXCL = getattr(termios, 'TIOCEXCL', 0x540C)
TIOCNXCL = getattr(termios, 'TIOCNXCL', 0x540D)
BAUDS = {9600: termios.B9600, 57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
         460800: getattr(termios, 'B460800', 0o10004), 921600: getattr(termios, 'B921600', 0o10007)}


def log(msg):
    print('[pixhawk_relay] %s' % msg, flush=True)


class Tty:
    def __init__(self, path, baud):
        self.path, self.baud = path, baud
        self.fd = None
        self.real = None

    def open(self):
        real = os.path.realpath(self.path)
        fd = os.open(real, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(fd, TIOCEXCL)            # one reader: a second open gets EBUSY (root excepted)
            tty.setraw(fd)
            attrs = termios.tcgetattr(fd)
            speed = BAUDS.get(self.baud, termios.B115200)
            attrs[4] = attrs[5] = speed          # ignored by USB CDC, used by a UART
            attrs[2] &= ~getattr(termios, 'CRTSCTS', 0)   # no hardware flow control
            attrs[2] |= termios.CLOCAL | termios.CREAD
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        self.fd, self.real = fd, real

    def close(self):
        if self.fd is None:
            return
        try:
            fcntl.ioctl(self.fd, TIOCNXCL)       # E-012: exclusivity belongs to the tty, not the fd
        except OSError:
            pass
        try:
            os.close(self.fd)
        except OSError:
            pass
        self.fd = None


class Relay:
    def __init__(self, a):
        self.a = a
        self.tty = Tty(a.device, a.baud)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', a.relay_port))
        self.sock.setblocking(False)
        self.peer = ('127.0.0.1', a.mavros_port)
        self.framer = Framer()
        self.pending_out = bytearray()          # UDP -> tty, if the tty is momentarily full
        self.up = False
        self.down_since = time.monotonic()
        self.next_try = 0.0
        self.stats = dict(to_mavros=0, to_pixhawk=0, dropped_foreign=0, dropped_while_down=0, reopens=0,
                          skipped_bytes=0, tty_overflow=0)
        self.last_report = time.monotonic()
        self.last_reason = ''

    # ------------------------------------------------------------------ tty state
    def try_open(self, now):
        if now < self.next_try:
            return
        self.next_try = now + self.a.retry_s
        if not os.path.exists(self.a.device):
            self._reason('waiting for %s' % self.a.device)
            return
        try:
            self.tty.open()
        except OSError as e:
            why = {errno.EBUSY: 'busy: another process holds it (exclusive)',
                   errno.EACCES: 'permission denied (group dialout?)'}.get(e.errno, e.strerror)
            self._reason('cannot open %s: %s' % (self.a.device, why))
            return
        self.framer.reset()
        self.pending_out.clear()
        outage = now - self.down_since if self.down_since is not None else 0.0
        self.up = True
        self.stats['reopens'] += 1
        log('UP: %s -> %s (%s, after %.1f s)' % (self.a.device, self.tty.real,
                                                 'first open' if self.stats['reopens'] == 1 else 'reopened', outage))
        self.down_since = None
        self.last_reason = ''

    def mark_down(self, why, now):
        if self.up:
            log('DOWN: %s (%s)' % (self.a.device, why))
        self.tty.close()
        self.up = False
        self.down_since = now if self.down_since is None else self.down_since
        self.next_try = now + self.a.retry_s

    def _reason(self, r):
        if r != self.last_reason:
            log(r)
            self.last_reason = r

    # ------------------------------------------------------------------ pumping
    def from_tty(self, now):
        try:
            data = os.read(self.tty.fd, 8192)
        except BlockingIOError:
            return
        except OSError as e:
            self.mark_down('%s' % (e.strerror or e), now)
            return
        if not data:
            self.mark_down('end of file (unplugged or rebooting)', now)
            return
        frames = self.framer.feed(data)
        self.stats['skipped_bytes'] = self.framer.skipped
        for f in frames:
            try:
                self.sock.sendto(f, self.peer)
                self.stats['to_mavros'] += 1
            except OSError:
                pass        # MAVROS not listening yet: telemetry is latest-wins, drop

    def from_udp(self, now):
        while True:
            try:
                data, addr = self.sock.recvfrom(65535)
            except BlockingIOError:
                return
            except OSError:
                return
            if addr != self.peer:
                self.stats['dropped_foreign'] += 1
                continue
            if not self.up:
                self.stats['dropped_while_down'] += 1
                continue
            if len(self.pending_out) > 8192:      # tty stalled: never queue stale commands
                self.pending_out.clear()
                self.stats['tty_overflow'] += 1
            self.pending_out += data
            self.stats['to_pixhawk'] += 1

    def flush_out(self, now):
        if not self.up or not self.pending_out:
            return
        try:
            n = os.write(self.tty.fd, self.pending_out)
            del self.pending_out[:n]
        except BlockingIOError:
            pass
        except OSError as e:
            self.mark_down('%s' % (e.strerror or e), now)

    def report(self, now):
        if now - self.last_report >= self.a.report_s:
            self.last_report = now
            s = self.stats
            log('%s  to MAVROS %d, to Pixhawk %d, reopens %d, skipped bytes %d, foreign %d, dropped while down %d'
                % ('up' if self.up else 'DOWN', s['to_mavros'], s['to_pixhawk'], s['reopens'], s['skipped_bytes'],
                   s['dropped_foreign'], s['dropped_while_down']))

    def run(self, stop):
        log('%s <-> udp 127.0.0.1:%d <-> MAVROS 127.0.0.1:%d' % (self.a.device, self.a.relay_port, self.a.mavros_port))
        while not stop():
            now = time.monotonic()
            if not self.up:
                self.try_open(now)
            rl = [self.sock] + ([self.tty.fd] if self.up else [])
            wl = [self.tty.fd] if self.up and self.pending_out else []
            try:
                r, w, _ = select.select(rl, wl, [], 0.05 if self.up else self.a.retry_s / 2)
            except InterruptedError:
                continue
            now = time.monotonic()
            if self.sock in r:
                self.from_udp(now)
            if self.up and self.tty.fd in r:
                self.from_tty(now)
            if self.up and self.pending_out:
                self.flush_out(now)
            if self.up and not os.path.exists(self.a.device):
                self.mark_down('device node gone', now)
            self.report(now)
        self.tty.close()


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description='USB/UART <-> UDP relay for MAVROS (C-020).')
    ap.add_argument('--device', default='/dev/asv/pixhawk')
    ap.add_argument('--baud', type=int, default=115200, help='ignored by USB; the UART speed on serial links')
    ap.add_argument('--relay-port', type=int, default=14555, help='this relay on 127.0.0.1')
    ap.add_argument('--mavros-port', type=int, default=14556, help="MAVROS's local UDP port on 127.0.0.1")
    ap.add_argument('--retry-s', type=float, default=0.2, help='how often to look for the device while it is gone')
    ap.add_argument('--report-s', type=float, default=30.0)
    return ap.parse_args(argv)


def main(argv=None):
    a = parse_args(argv)
    flag = {'stop': False}

    def handler(*_):
        flag['stop'] = True
    signal.signal(signal.SIGTERM, handler)
    signal.signal(signal.SIGINT, handler)
    try:
        Relay(a).run(lambda: flag['stop'])
    except OSError as e:
        log('cannot start: %s' % e)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
