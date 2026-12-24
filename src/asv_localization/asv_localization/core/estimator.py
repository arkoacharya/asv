"""The one navigation solution: planar position, velocity and heading of base_link. ROS-free.

IMU rate (200 Hz): the gyro turns the heading, the levelled accelerometer moves the velocity.
The active sources then correct it at their own rate (C-008: fused navigation, never raw
coordinates). Two rules keep every correction smooth, whatever the sensors do:

- **A new source never moves the boat.** The first sample after a change of source defines an
  offset that makes it agree with where we already are; the offset then shrinks at
  `position_slew_mps` / `heading_slew_dps`, so the solution walks to the new source.
- **A jump inside one source** (GNSS re-solving, the VN-200's INS aligning) is treated the same way.

Between corrections, and for a few seconds after the last usable source is gone, it coasts on
the IMU; after that it is lost and starts afresh from the next sample.

Time is float seconds of one clock, the measurement stamps' clock. x east, y north [m] from the
datum; yaw ENU [rad]; velocity ENU [m/s].
"""
import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

from asv_common.angles import wrap_pi


@dataclass
class EstimatorConfig:
    heading_tau_s: float = 0.5            # how fast the gyro heading follows the source
    accel_psd: float = 0.05               # (m/s^2)^2 s: tilt error, lever arm, vibration (GUESS)
    accel_psd_blind: float = 1.0          # the same without an accelerometer: waves unseen
    position_psd: float = 0.02            # m^2/s: a Doppler speed that is slightly off all the time. Without
    #                                       it a 3 cm/s bias becomes a lasting offset of half a metre
    min_velocity_stddev: float = 0.05     # receivers are optimistic about themselves
    default_velocity_stddev: float = 0.2
    position_slew_mps: float = 0.2
    heading_slew_dps: float = 1.0
    position_jump_m: float = 3.0
    heading_jump_deg: float = 5.0
    max_correction_m: float = 0.05        # per measurement; the rest follows with the next ones (10 a second)
    max_correction_deg: float = 0.5
    position_coast_s: float = 2.0         # after the last correction, with an IMU
    heading_coast_s: float = 10.0         # the gyro alone drifts well under a degree in this time
    blind_coast_s: float = 1.0            # without the IMU: this long after a source counts as lost
    blind_rate_tau_s: float = 0.3         # without the gyro an old turn rate is soon worth nothing
    source_timeout_s: float = 1.0         # when a source counts as lost (Limits.timeout_s): coasting must
    #                                       outlast it, or the next source starts with a jump
    imu_timeout_s: float = 0.1
    history_s: float = 1.5                # measurements this old can still be applied at their epoch


@dataclass(frozen=True)
class Solution:
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    yaw_rate: float
    position_stddev: float
    velocity_stddev: float
    position_age_s: float                 # since the last correction: large = coasting
    heading_age_s: float


class Estimator:

    def __init__(self, cfg: EstimatorConfig = EstimatorConfig()):
        self.cfg = cfg
        self.t: Optional[float] = None
        self.yaw = self.yaw_rate = 0.0
        self.x = self.y = self.vx = self.vy = 0.0
        self.pp, self.pv, self.vv = 1.0, 0.0, 1.0
        self.t_pos: Optional[float] = None         # stamp of the last correction, None = no solution
        self.t_yaw: Optional[float] = None
        self.t_imu: Optional[float] = None
        self.off_x = self.off_y = self.off_yaw = 0.0
        self.pos_src = self.yaw_src = ''
        self.turned = 0.0                          # gyro angle since the start, never corrected
        self.jumps = 0
        self._hist: Deque[Tuple[float, ...]] = deque()       # past states minus the corrections made by then
        self._corr = [0.0] * 5                               # all corrections so far: x, y, vx, vy, yaw
        self._last_yaw_z: Optional[Tuple[float, float]] = None

    # ------------------------------------------------------------------ prediction
    def imu(self, t: float, yaw_rate: float, ax: float, ay: float) -> None:
        """Yaw rate about the vertical and levelled acceleration in the heading frame (forward, left)."""
        self.t_imu = t
        self.yaw_rate = yaw_rate
        self._advance(t, ax, ay, self.cfg.accel_psd)

    def tick(self, t: float) -> None:
        """Bring the solution to `t`: call before `solution(t)` and before a correction. With the IMU
        silent it goes on at the last velocity and the turn rate the heading source shows."""
        blind = self.t_imu is None or t - self.t_imu > self.cfg.imu_timeout_s
        if blind and self.t is not None and t > self.t:
            if self.t_yaw is None or t - self.t_yaw > 0.3:
                self.yaw_rate *= math.exp(-(t - self.t) / self.cfg.blind_rate_tau_s)
            self._advance(t, 0.0, 0.0, self.cfg.accel_psd_blind)
        if self.t_pos is not None and t - self.t_pos > self._coast(self.cfg.position_coast_s, blind):
            self.t_pos, self.off_x, self.off_y = None, 0.0, 0.0
            self.vx = self.vy = self.pv = 0.0
            self.vv = 1.0
        if self.t_yaw is not None and t - self.t_yaw > self._coast(self.cfg.heading_coast_s, blind):
            self.t_yaw, self.off_yaw = None, 0.0

    def _coast(self, s: float, blind: bool) -> float:
        s = max(s, self.cfg.source_timeout_s + 0.5)
        return min(s, self.cfg.source_timeout_s + self.cfg.blind_coast_s) if blind else s

    def _advance(self, t: float, ax: float, ay: float, psd: float) -> None:
        if self.t is None or not -0.5 < t - self.t < 0.5:       # first call, a gap or a clock step
            if self.t is not None:
                self.t_pos = self.t_yaw = None
                self.off_x = self.off_y = self.off_yaw = 0.0
                self._hist.clear()
                self._last_yaw_z = None
            self.t = t
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        self.t = t
        dyaw = self.yaw_rate * dt
        mid = self.yaw + 0.5 * dyaw
        self.yaw = wrap_pi(self.yaw + dyaw)
        self.turned += dyaw
        if self.t_yaw is None:                                   # which way is ax? unknown
            wx = wy = 0.0
            psd = self.cfg.accel_psd_blind
        else:
            c, s = math.cos(mid), math.sin(mid)
            wx, wy = c * ax - s * ay, s * ax + c * ay
        self.x += (self.vx + 0.5 * wx * dt) * dt
        self.y += (self.vy + 0.5 * wy * dt) * dt
        self.vx += wx * dt
        self.vy += wy * dt
        self.pp += (2.0 * self.pv + self.vv * dt + psd * dt * dt / 3.0 + self.cfg.position_psd) * dt
        self.pv += (self.vv + 0.5 * psd * dt) * dt
        self.vv += psd * dt
        shrink = self.cfg.position_slew_mps * dt
        n = math.hypot(self.off_x, self.off_y)
        k = 0.0 if n <= shrink else 1.0 - shrink / n
        self.off_x, self.off_y = self.off_x * k, self.off_y * k
        step = math.radians(self.cfg.heading_slew_dps) * dt
        self.off_yaw = 0.0 if abs(self.off_yaw) <= step else self.off_yaw - math.copysign(step, self.off_yaw)
        c = self._corr
        self._hist.append((t, self.x - c[0], self.y - c[1], self.vx - c[2], self.vy - c[3], self.yaw - c[4], self.turned))
        while self._hist and self._hist[0][0] < t - self.cfg.history_s:
            self._hist.popleft()

    def at(self, t: float) -> Tuple[float, ...]:
        """(t, x, y, vx, vy, yaw, turned) as the filter had them at `t` (nearest kept sample)."""
        now = (self.t if self.t is not None else t, self.x, self.y, self.vx, self.vy, self.yaw, self.turned)
        if not self._hist or now[0] - t <= 0.003:
            return now
        h = next((h for h in reversed(self._hist) if h[0] <= t + 0.003), self._hist[0])
        c = self._corr       # corrections made since then hold for the past too, so none is made twice
        return (h[0], h[1] + c[0], h[2] + c[1], h[3] + c[2], h[4] + c[3], wrap_pi(h[5] + c[4]), h[6])

    # ------------------------------------------------------------------ corrections
    def heading(self, t: float, yaw: float, source: str) -> bool:
        """A heading of base_link measured at `t`. True if it had to be absorbed as a jump."""
        self.tick(max(t, self.t or t))
        if self.t is None:
            self.t = t
        if self.t_yaw is None:
            self.yaw = wrap_pi(yaw + self.turned - self.at(t)[6])
            self.off_yaw, self.yaw_src, self.t_yaw = 0.0, source, t
            self._hist.clear()
            self._last_yaw_z = (t, yaw)
            return False
        if t <= self.t_yaw and source == self.yaw_src:
            return False
        e = wrap_pi(yaw + self.off_yaw - self.at(t)[5])
        jumped = False
        if source != self.yaw_src:
            self.off_yaw, e = wrap_pi(self.off_yaw - e), 0.0
        elif abs(e) > math.radians(self.cfg.heading_jump_deg):
            self.off_yaw, e, jumped = wrap_pi(self.off_yaw - e), 0.0, True
        dt = max(0.0, t - self.t_yaw)
        blind = self.t_imu is None or self.t - self.t_imu > self.cfg.imu_timeout_s
        if blind and self._last_yaw_z is not None and source == self.yaw_src and dt > 0:
            self.yaw_rate += 0.5 * (wrap_pi(yaw - self._last_yaw_z[1]) / dt - self.yaw_rate)
        self._shift(0, 0, 0, 0, (1.0 - math.exp(-dt / self.cfg.heading_tau_s)) * e)
        self.yaw_src, self.t_yaw, self._last_yaw_z = source, t, (t, yaw)
        self.jumps += jumped
        return jumped

    def position(self, t: float, x: float, y: float, stddev: float, source: str) -> bool:
        """A position of base_link measured at `t`. True if it had to be absorbed as a jump."""
        self.tick(max(t, self.t or t))
        if self.t is None:
            self.t = t
        if self.t_pos is None:
            lag = self.t - t
            self.x, self.y = x + self.vx * lag, y + self.vy * lag
            self.pp, self.pv = stddev * stddev, 0.0
            self.off_x = self.off_y = 0.0
            self.pos_src, self.t_pos = source, t
            self._hist.clear()
            return False
        if t <= self.t_pos and source == self.pos_src:
            return False
        h = self.at(t)
        ex, ey = x + self.off_x - h[1], y + self.off_y - h[2]
        jumped = source == self.pos_src and math.hypot(ex, ey) > self.cfg.position_jump_m
        if source != self.pos_src or jumped:
            self.off_x, self.off_y, ex, ey = self.off_x - ex, self.off_y - ey, 0.0, 0.0
        s = self.pp + stddev * stddev
        kp, kv = self.pp / s, self.pv / s
        self._shift(kp * ex, kp * ey, kv * ex, kv * ey, 0.0)
        self.vv -= kv * self.pv
        self.pv -= kp * self.pv
        self.pp -= kp * self.pp
        self.pos_src, self.t_pos = source, t
        self.jumps += jumped
        return jumped

    def velocity(self, t: float, vx: float, vy: float, stddev: float) -> None:
        """A velocity of base_link (Doppler) measured at `t`, from the active position source."""
        self.tick(max(t, self.t or t))
        if self.t is None:
            return
        sd = stddev if math.isfinite(stddev) and stddev > 0 else self.cfg.default_velocity_stddev
        sd = max(sd, self.cfg.min_velocity_stddev)
        h = self.at(t)
        s = self.vv + sd * sd
        kv, kp = self.vv / s, self.pv / s
        ex, ey = vx - h[3], vy - h[4]
        self._shift(kp * ex, kp * ey, kv * ex, kv * ey, 0.0)
        self.pp -= kp * self.pv
        self.pv -= kv * self.pv
        self.vv -= kv * self.vv

    def _shift(self, dx: float, dy: float, dvx: float, dvy: float, dyaw: float) -> None:
        n = math.hypot(dx, dy)
        if n > self.cfg.max_correction_m:
            dx, dy = dx * self.cfg.max_correction_m / n, dy * self.cfg.max_correction_m / n
        self.x, self.y, self.vx, self.vy = self.x + dx, self.y + dy, self.vx + dvx, self.vy + dvy
        lim = math.radians(self.cfg.max_correction_deg)
        dyaw = max(-lim, min(lim, dyaw))
        self.yaw = wrap_pi(self.yaw + dyaw)
        for i, d in enumerate((dx, dy, dvx, dvy, dyaw)):
            self._corr[i] += d

    # ------------------------------------------------------------------ output
    @property
    def has_position(self) -> bool:
        return self.t_pos is not None

    @property
    def has_heading(self) -> bool:
        return self.t_yaw is not None

    def solution(self) -> Optional[Solution]:
        """Position and heading, or None while either is lost. Call tick(t) first."""
        if self.t is None or not (self.has_position and self.has_heading):
            return None
        return Solution(self.x, self.y, self.yaw, self.vx, self.vy, self.yaw_rate, math.sqrt(max(self.pp, 0.0)),
                        math.sqrt(max(self.vv, 0.0)), self.t - self.t_pos, self.t - self.t_yaw)


class GyroCheck:
    """Does a heading source turn the way the gyro says? Largest difference over the window [deg]."""

    def __init__(self, window_s: float = 2.0):
        self.window_s = window_s
        self._d: Deque[Tuple[float, float]] = deque()

    def add(self, t: float, yaw: float, turned: float) -> float:
        d = yaw - turned
        if self._d:
            if t < self._d[-1][0] or t - self._d[-1][0] > self.window_s:
                self._d.clear()
            else:
                d = self._d[-1][1] + wrap_pi(d - self._d[-1][1])       # unwrapped along the window
        self._d.append((t, d))
        while self._d[0][0] < t - self.window_s:
            self._d.popleft()
        v = [x for _, x in self._d]
        return math.degrees(max(v) - min(v))
