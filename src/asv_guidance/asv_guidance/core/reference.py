"""Reference generator core (T-407) with automatic heading lock (F-41). ROS-free.

    gen = ReferenceGenerator(GuidanceConfig())
    gen.hold(x, y, psi)                       # or gen.follow(waypoints, start=(x, y), speed=0.8)
    ref, status = gen.step(nav, t)            # every control period; nav = current odom state

Holding: the reference is the hold pose. Following: the reference slides along the path with
**monotone windowed progress** (a push never makes it run backwards), along-track speed slowed
by cross-track error, near the goal and before corners; the controller's capped pull-back
brings the boat back to the line. On an OmniX boat the cross-track error is corrected by sway,
so the heading reference on a leg is the leg's bearing.

Heading lock (F-41), what it does and when:
  LOCK when the heading is going to stay the same for at least `lock_min_s` (10 s):
    - following: the rest of the current leg takes >= lock_min_s at the planned speed (decided
      from the plan, so the lock starts at the beginning of the leg, not 10 s into it), and the
      boat has settled on the bearing (|error| < settle_err, |yaw rate| < settle_rate for settle_s);
    - holding (or any constant reference): after the reference has been constant for lock_min_s
      with the boat inside the history band (|error| < history_err, |yaw rate| < history_rate)
      and settled at the end (history: there is no plan to look ahead in). The wider history band
      is hysteresis: a wave spike past the settle band must not restart 10 s of history.
  While LOCKED the reference heading is frozen and marked HEADING_LOCKED: no slewing, no yaw-rate
  feed-forward. The controller's lock profile is the normal one today (lock_*_scale 1.0, lock_ki
  0: the study found no gain from more), so the lock's value is the frozen reference itself.
  Cross-track corrections stay in sway.
  UNLOCK (-> TURNING or UNLOCKED):
    - before a corner: when the time to the corner is shorter than the time the turn needs
      (turn angle / turn rate) plus `unlock_margin_s`; the heading then slews at `turn_rate`
      to the next leg's bearing, centred on the corner, and the next leg may lock again;
    - pushed: heading error above `break_err` for `break_s` (the lock would fight a push with
      an integral that winds up); re-locks after settling again;
    - goal ends, is replaced, or heading lock is disabled for the goal.
"""
from __future__ import annotations

import dataclasses
import math
from typing import List, Optional, Sequence, Tuple

HEADING_HOLD, HEADING_ALONG_PATH, HEADING_AT_POINT, HEADING_FREE, HEADING_LOCKED = range(5)
POSITION_HOLD, POSITION_TRACK, POSITION_FREE = 0, 1, 2
FILTER_SMOOTH, FILTER_STIFF = 0, 1
UNLOCKED, LOCKED, TURNING = 0, 1, 2
LOCK_NAMES = ('UNLOCKED', 'LOCKED', 'TURNING')


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclasses.dataclass
class GuidanceConfig:
    speed: float = 0.8                # default along-track speed [m/s]
    a_dec: float = 0.25               # braking used for the speed profile [m/s^2]
    xt_slow: float = 2.0              # cross-track error at which along-track speed reaches 0 [m]
    window: float = 2.0               # progress may advance at most this far per step [m]
    goal_tol: float = 0.3             # FOLLOW succeeds within this distance of the last waypoint [m]
    turn_rate: float = math.radians(25)   # heading slew in turns [rad/s]
    corner_speed_min: float = 0.25    # along-track speed at a 180 deg corner [m/s]
    # heading lock (F-41)
    lock_enabled: bool = True
    lock_min_s: float = 10.0          # lock only if the heading will stay for at least this long
    settle_err: float = math.radians(5)
    settle_rate: float = math.radians(4)
    # hold margin (T-412): the radius the boat should stay inside while holding position
    hold_margin: float = 1.0          # m, default when a goal gives none (TEAM choice, not a boat number)
    margin_hysteresis: float = 0.2    # m: back inside only below margin - this (no flicker at the edge)
    margin_tau: float = 1.0           # s, low-pass of the distance: a wave's orbit is not a push
    overpowered_s: float = 10.0       # outside and not closing in by overpowered_gain for this long ...
    overpowered_gain: float = 0.2     # ... m -> 'hold.overpowered': the push is stronger than our thrust
    hold_return_speed: float = 0.8    # m/s, speed limit of a hold's way back (the observer still cancels
                                      # the push in full: this limits the return, not the fight)
    hold_return_limit: float = 10.0   # m: farther than this, hold where the boat is now and report
                                      # 'hold.reanchored' instead of driving back blind (0 = always return)
    reanchor_settle_s: float = 1.0    # s the farthest distance must stop growing first (the push is over)
    reanchor_brake_s: float = 4.0     # s: re-anchoring first brakes the boat where it is (the hold point
                                      # follows it, zero velocity), then fixes the point. 4 s lets the
                                      # velocity loop settle (0.55 s time constant) and the disturbance
                                      # observer forget most of the ended push (wc 0.8 rad/s: 83 %)
    history_err: float = math.radians(8)      # hold history survives excursions inside this band ...
    history_rate: float = math.radians(8)     # ... and restarts only outside it (hysteresis)
    settle_s: float = 1.0
    settle_tau: float = 1.0           # s, low-pass of heading error and yaw rate for settle/break
    unlock_margin_s: float = 1.0      # unlock this much earlier than the turn needs
    lock_tolerance: float = math.radians(3)   # a leg within this angle of the lock keeps it ...
    lock_lateral: float = 1.0         # ... or one the boat can reach by side-stepping at most this [m]
    lock_max_angle: float = math.radians(30)  # never keep a lock across a bigger change
    break_err: float = math.radians(12)
    break_s: float = 1.0


@dataclasses.dataclass
class Nav:
    x: float
    y: float
    psi: float
    r: float = 0.0


@dataclasses.dataclass
class Reference:
    x: float
    y: float
    psi: float
    vx: float = 0.0                   # in the reference pose's frame
    vy: float = 0.0
    r: float = 0.0
    heading_mode: int = HEADING_HOLD
    wave_filter: int = FILTER_SMOOTH
    max_speed: float = 0.0
    position_mode: int = POSITION_HOLD


@dataclasses.dataclass
class Status:
    mode: str = 'IDLE'
    lock: int = UNLOCKED
    lock_heading: float = 0.0
    lock_reason: str = ''
    segment: int = 0
    progress: float = 0.0
    remaining: float = 0.0
    cross_track: float = 0.0
    speed_ref: float = 0.0
    position_error: float = 0.0
    heading_error: float = 0.0
    margin: float = 0.0               # HOLD with position: the radius [m]
    inside_margin: bool = True
    overpowered: bool = False         # outside the margin and not getting back
    max_excursion: float = 0.0        # m, largest low-passed distance since the hold began
    time_outside: float = 0.0         # s, total since the hold began
    excursions: int = 0               # times the boat left the margin
    target: Optional[Tuple[float, float, float]] = None   # HOLD: the hold point (x, y, psi), moved by a re-anchor
    hold_position: bool = False       # HOLD: which axes are held (PLAN.md feature 4)
    hold_heading: bool = False
    done: bool = False
    events: List[Tuple[str, str]] = dataclasses.field(default_factory=list)   # (kind, message) this step


class ReferenceGenerator:

    def __init__(self, cfg: Optional[GuidanceConfig] = None):
        self.c = cfg or GuidanceConfig()
        self.mode = 'IDLE'
        self.events_pending: List[Tuple[str, str]] = []
        self._reset_lock()

    # ------------------------------------------------------------------ goals
    def _reset_lock(self) -> None:
        self.lock = UNLOCKED
        self.lock_heading = 0.0
        self.lock_reason = ''
        self.settled_since: Optional[float] = None
        self.break_since: Optional[float] = None
        self.const_since: Optional[float] = None
        self.last_ref_psi: Optional[float] = None
        self.allow_lock = self.c.lock_enabled
        self.turn_seg = -1
        self.e_f: Optional[float] = None
        self.r_f: Optional[float] = None

    def hold(self, x: float, y: float, psi: float, wave_filter: int = FILTER_SMOOTH,
             heading_lock: bool = True, hold_position: bool = True, hold_heading: bool = True,
             margin: float = 0.0) -> None:
        """Hold position and/or heading (PLAN.md feature 4: the two are independent). Heading alone
        lets the boat drift; position alone lets the bow swing. The lock needs hold_heading."""
        if not (hold_position or hold_heading):
            raise ValueError('hold needs hold_position or hold_heading')
        self._reset_lock()
        self.allow_lock = self.c.lock_enabled and heading_lock and hold_heading
        self.mode = 'HOLD'
        self.hold_pose = (x, y, psi)
        self.hold_axes = (hold_position, hold_heading)
        self.wave_filter = wave_filter
        self.margin = margin if margin > 0 else self.c.hold_margin
        self.m_dist: Optional[float] = None     # low-passed distance to the hold point
        self.m_inside = True
        self.m_out_since: Optional[float] = None
        self.m_ref_dist = 0.0                   # distance when the current overpowered window began
        self.m_ref_t = 0.0
        self.m_overpowered = False
        self.m_max = 0.0
        self.m_outside_total = 0.0
        self.m_excursions = 0
        self.m_peak = 0.0                       # largest distance of the current excursion
        self.m_peak_t = 0.0
        self.m_reanchor = False
        self.m_stopping_until = -1.0           # re-anchoring: the hold point follows the boat until then

    def follow(self, waypoints: Sequence[Tuple[float, float]], start: Tuple[float, float], speed: float = 0.0,
               heading_lock: bool = True, final_heading: Optional[float] = None, hold_at_end: bool = False,
               wave_filter: int = FILTER_SMOOTH, keep_lock: bool = False) -> str:
        """'' or why the path is refused. keep_lock: this path re-plans the running one; a LOCKED
        heading survives if the new first leg is within lock_tolerance of it (planners re-plan at
        several Hz; the heading must not twitch with every small change of the path)."""
        pts = [tuple(map(float, start))] + [tuple(map(float, w)) for w in waypoints]
        pts = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i - 1]) > 1e-3]
        if len(pts) < 2:
            return 'path has no length (all waypoints at the boat)'
        kept, settled, prev_ref, filt = None, None, None, (None, None)
        if keep_lock and self.mode == 'FOLLOW':
            # a re-plan never steps the heading reference: it slews from where it was
            b0 = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
            prev_ref = self.psi_ref
            if self.lock == LOCKED and self._fits_lock(*pts[0], *pts[1]):
                kept = self.lock_heading
            elif self.lock == LOCKED:
                self.events_pending.append(('heading_lock.unlocked', 'UNLOCKED: re-planned path leaves the '
                                            'locked heading'))
            elif self.psi_ref is not None and abs(wrap(b0 - self.psi_ref)) <= self.c.lock_tolerance:
                settled = self.settled_since                            # still settling: keep counting
            filt = (self.e_f, self.r_f)
        self._reset_lock()
        self.allow_lock = self.c.lock_enabled and heading_lock
        self.mode = 'FOLLOW'
        self.pts = pts
        self.seg_len = [math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
        self.bearing = [math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]) for i in range(len(pts) - 1)]
        self.cum = [0.0]
        for L in self.seg_len:
            self.cum.append(self.cum[-1] + L)
        self.total = self.cum[-1]
        self.s = 0.0
        self.speed = speed if speed > 0 else self.c.speed
        self.final_heading = final_heading
        self.hold_at_end = hold_at_end
        self.wave_filter = wave_filter
        self.psi_ref: Optional[float] = None
        self.e_f, self.r_f = filt
        if kept is not None:
            self.lock, self.lock_heading, self.lock_reason, self.psi_ref = LOCKED, kept, 'kept through a re-plan', kept
        elif prev_ref is not None:
            self.settled_since, self.psi_ref = settled, prev_ref
        return ''

    def stop(self) -> None:
        self.mode = 'IDLE'
        self._reset_lock()

    # ------------------------------------------------------------------ lock bookkeeping
    def _set_lock(self, state: int, reason: str, st: Status, heading: Optional[float] = None) -> None:
        if state == self.lock:
            return
        self.lock = state
        self.lock_reason = reason
        if heading is not None:
            self.lock_heading = heading
        st.events.append(('heading_lock.' + LOCK_NAMES[state].lower(),
                          f'{LOCK_NAMES[state]}: {reason}' +
                          (f' at {math.degrees(self.lock_heading):.1f} deg' if state == LOCKED else '')))
        self.settled_since = None
        self.break_since = None

    def _fits_lock(self, x0: float, y0: float, x1: float, y1: float) -> bool:
        """Can the leg (x0, y0) -> (x1, y1) be followed with the locked heading? An OmniX boat
        corrects small offsets with sway, so a re-planned leg keeps the lock if it is within
        lock_tolerance of the lock heading, or its end is at most lock_lateral to the side of the
        line along the lock heading."""
        b = math.atan2(y1 - y0, x1 - x0)
        ang = abs(wrap(b - self.lock_heading))
        if ang <= self.c.lock_tolerance:
            return True
        lat = abs(-(x1 - x0) * math.sin(self.lock_heading) + (y1 - y0) * math.cos(self.lock_heading))
        return ang <= self.c.lock_max_angle and lat <= self.c.lock_lateral

    def _filter(self, nav: Nav, psi_ref: float, dt: float) -> None:
        """1-s low-pass of the heading error and yaw rate: settling and break decisions look at
        where the boat points on average, not at every wave (yaw-rate RMS from waves alone is
        ~5 deg/s in the model, above any useful instantaneous threshold)."""
        k = min(1.0, dt / self.c.settle_tau)
        e = wrap(psi_ref - nav.psi)
        self.e_f = e if self.e_f is None else self.e_f + k * wrap(e - self.e_f)
        self.r_f = nav.r if self.r_f is None else self.r_f + k * (nav.r - self.r_f)

    def _settled(self, nav: Nav, psi_ref: float, t: float) -> bool:
        ok = (self.e_f is not None and abs(self.e_f) < self.c.settle_err and abs(self.r_f) < self.c.settle_rate)
        if not ok:
            self.settled_since = None
            return False
        if self.settled_since is None:
            self.settled_since = t
        return t - self.settled_since >= self.c.settle_s

    def _broken(self, nav: Nav, t: float) -> bool:
        if self.e_f is None or abs(self.e_f) <= self.c.break_err:
            self.break_since = None
            return False
        if self.break_since is None:
            self.break_since = t
        return t - self.break_since >= self.c.break_s

    # ------------------------------------------------------------------ step
    def step(self, nav: Nav, t: float, dt: float) -> Tuple[Optional[Reference], Status]:
        self.dt = dt
        st = Status(mode=self.mode)
        st.events.extend(self.events_pending)
        self.events_pending.clear()
        if self.mode == 'HOLD':
            ref = self._step_hold(nav, t, st)
        elif self.mode == 'FOLLOW':
            ref = self._step_follow(nav, t, dt, st)
        elif self.mode == 'DONE':
            st.done = True
            ref = None
        else:
            ref = None
        st.lock, st.lock_heading, st.lock_reason = self.lock, self.lock_heading, self.lock_reason
        if ref is not None:
            st.heading_error = wrap(ref.psi - nav.psi)
        return ref, st

    def _step_hold(self, nav: Nav, t: float, st: Status) -> Reference:
        x, y, psi = self.hold_pose
        hold_pos, hold_hdg = self.hold_axes
        st.hold_position, st.hold_heading = hold_pos, hold_hdg
        if hold_pos:
            st.position_error = math.hypot(x - nav.x, y - nav.y)
            self._margin(st.position_error, t, st)
            if self.m_reanchor:                   # the push is over and the way back is too long
                self.m_reanchor = False
                self.m_stopping_until = t + self.c.reanchor_brake_s
                self.m_inside, self.m_overpowered, self.m_out_since = True, False, None
            if t < self.m_stopping_until:         # brake where it is: the hold point follows the boat
                self.hold_pose = (nav.x, nav.y, psi)
                x, y = nav.x, nav.y
                st.position_error, self.m_dist = 0.0, None
                if t + self.dt >= self.m_stopping_until:
                    self.m_stopping_until = -1.0
                    st.events.append(('hold.reanchored', f'pushed {self.m_peak:.1f} m away (return limit '
                                      f'{self.c.hold_return_limit:.0f} m): holding here instead of driving back '
                                      f'blind; the mission must bring it back'))
                self._margin_out(st)
        else:
            x, y = nav.x, nav.y
        st.target = (x, y, psi)
        if not hold_hdg:
            return Reference(x, y, nav.psi, heading_mode=HEADING_FREE, wave_filter=self.wave_filter,
                             max_speed=self.c.hold_return_speed)
        self._filter(nav, self.lock_heading if self.lock == LOCKED else psi, self.dt)
        if self.lock == LOCKED:
            if self._broken(nav, t):
                self._set_lock(UNLOCKED, f'pushed: heading error {math.degrees(abs(wrap(psi - nav.psi))):.0f} deg', st)
        elif self.allow_lock:
            if self.const_since is None:
                self.const_since = t
            if self._settled(nav, psi, t) and t - self.const_since >= self.c.lock_min_s:
                self._set_lock(LOCKED, f'hold settled for {self.c.lock_min_s:.0f} s', st, heading=psi)
            if abs(self.e_f) >= self.c.history_err or abs(self.r_f) >= self.c.history_rate:
                self.const_since = t            # history restarts when the boat is clearly off its heading
        return Reference(x, y, psi, heading_mode=HEADING_LOCKED if self.lock == LOCKED else HEADING_HOLD,
                         wave_filter=self.wave_filter, max_speed=self.c.hold_return_speed,
                         position_mode=POSITION_HOLD if hold_pos else POSITION_FREE)

    def _margin(self, d: float, t: float, st: Status) -> None:
        """Margin bookkeeping for a position hold (T-412). Decisions use a low-passed distance,
        so the hull riding a wave's orbit does not count as being pushed out."""
        c = self.c
        k = min(1.0, self.dt / c.margin_tau)
        self.m_dist = d if self.m_dist is None else self.m_dist + k * (d - self.m_dist)
        df = self.m_dist
        self.m_max = max(self.m_max, df)
        if self.m_inside and df > self.margin:
            self.m_inside, self.m_out_since = False, t
            self.m_ref_dist, self.m_ref_t, self.m_peak, self.m_peak_t = df, t, df, t
            self.m_excursions += 1
            st.events.append(('hold.left_margin', f'outside the {self.margin:.1f} m margin: {df:.2f} m '
                              f'from the hold point, recovering'))
        elif not self.m_inside:
            self.m_outside_total += self.dt
            if df < self.margin - c.margin_hysteresis:
                st.events.append(('hold.recovered', f'back inside the margin after {t - self.m_out_since:.1f} s, '
                                  f'farthest {self.m_peak:.2f} m'))
                self.m_inside, self.m_overpowered, self.m_out_since = True, False, None
                return self._margin_out(st)
            if df > self.m_ref_dist:                              # still being pushed away
                self.m_ref_dist = df
            if df > self.m_peak:
                self.m_peak, self.m_peak_t = df, t
            elif 0 < c.hold_return_limit < self.m_peak and t - self.m_peak_t >= c.reanchor_settle_s:
                self.m_reanchor = True                            # the push is over and the way back is
                return self._margin_out(st)                       # too long: anchor near the farthest point
            if df < self.m_ref_dist - c.overpowered_gain:         # closing in: restart the window
                self.m_ref_dist, self.m_ref_t = df, t
                if self.m_overpowered:
                    self.m_overpowered = False
                    st.events.append(('hold.regaining', f'closing in again: {df:.2f} m out'))
            elif t - self.m_ref_t >= c.overpowered_s and not self.m_overpowered:
                self.m_overpowered = True
                st.events.append(('hold.overpowered', f'cannot hold: {df:.2f} m out, not closing in for '
                                  f'{c.overpowered_s:.0f} s (push stronger than the thrust?)'))
        self._margin_out(st)

    def _margin_out(self, st: Status) -> None:
        st.margin, st.inside_margin, st.overpowered = self.margin, self.m_inside, self.m_overpowered
        st.max_excursion, st.time_outside, st.excursions = self.m_max, self.m_outside_total, self.m_excursions

    def _project(self, nav: Nav) -> Tuple[int, float, float]:
        """(segment, along-path s, signed cross-track) with monotone windowed progress."""
        best = None
        lo, hi = self.s, min(self.total, self.s + self.c.window)
        for i in range(len(self.seg_len)):
            a0, a1 = self.cum[i], self.cum[i + 1]
            if a1 < lo or a0 > hi:
                continue
            (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
            L = self.seg_len[i]
            tx, ty = (x1 - x0) / L, (y1 - y0) / L
            along = (nav.x - x0) * tx + (nav.y - y0) * ty
            s = min(max(a0 + along, lo, a0), hi, a1)
            px, py = x0 + (s - a0) * tx, y0 + (s - a0) * ty
            d = math.hypot(nav.x - px, nav.y - py)
            # ties go to the later segment: at a corner both legs are equally close, and keeping
            # the earlier one points the velocity feed-forward past the corner (progress stalls)
            if best is None or d <= best[0] + 1e-9:
                xt = -(nav.x - px) * ty + (nav.y - py) * tx
                best = (d, i, s, xt)
        _, i, s, xt = best
        self.s = s
        return i, s, xt

    def _step_follow(self, nav: Nav, t: float, dt: float, st: Status) -> Reference:
        c = self.c
        i, s, xt = self._project(nav)
        last = len(self.seg_len) - 1
        togo = self.total - s
        brg = self.bearing[i]
        nxt = self.bearing[i + 1] if i < last else (self.final_heading if self.final_heading is not None else brg)
        turn = abs(wrap(nxt - brg))
        to_corner = self.cum[i + 1] - s
        # speed: cruise, slowed near the goal, before a sharp corner, and by cross-track error
        u = min(self.speed, math.sqrt(2 * c.a_dec * max(togo, 0.0)))
        if i < last and turn > 1e-3:
            v_corner = max(c.corner_speed_min, self.speed * (1.0 - turn / math.pi))
            u = min(u, math.sqrt(v_corner ** 2 + 2 * c.a_dec * to_corner))
        u *= max(0.0, 1.0 - abs(xt) / c.xt_slow)
        st.segment, st.progress, st.remaining, st.cross_track, st.speed_ref = i, s, togo, xt, u
        # heading: the leg's bearing; slews to the next one around the corner
        t_turn = turn / c.turn_rate
        t_to_corner = to_corner / max(u, 0.05)
        if self.psi_ref is None:
            self.psi_ref = brg
        target = brg
        if turn > 1e-3 and t_to_corner < t_turn / 2 + (c.unlock_margin_s if self.lock in (LOCKED, TURNING) else 0.0):
            target = nxt
        # rate-limited heading reference (no step at corners)
        dpsi = wrap(target - self.psi_ref)
        step = c.turn_rate * dt
        r_ff = 0.0
        if abs(dpsi) > step:
            self.psi_ref = wrap(self.psi_ref + math.copysign(step, dpsi))
            r_ff = math.copysign(c.turn_rate, dpsi)
        else:
            self.psi_ref = target
        self._filter(nav, self.lock_heading if self.lock == LOCKED else self.psi_ref, dt)
        # ---- heading lock state machine
        on_leg = r_ff == 0.0 and abs(wrap(self.psi_ref - brg)) < 1e-6      # steady on this leg's bearing
        if self.lock == LOCKED:
            corner = turn > 1e-3 and abs(wrap(target - nxt)) < 1e-9 and abs(wrap(nxt - brg)) > c.lock_tolerance
            if corner or not self._fits_lock(nav.x, nav.y, *self.pts[i + 1]):
                if corner:
                    self._set_lock(TURNING, f'corner in {t_to_corner:.1f} s, turning '
                                   f'{math.degrees(wrap(target - self.lock_heading)):+.0f} deg', st)
                    self.turn_seg = i
                else:
                    self._set_lock(UNLOCKED, 'the leg no longer fits the locked heading', st)
            elif self._broken(nav, t):
                self._set_lock(UNLOCKED, f'pushed: heading error '
                               f'{math.degrees(abs(wrap(self.lock_heading - nav.psi))):.0f} deg', st)
        elif self.lock == TURNING and on_leg and i > self.turn_seg:
            self._set_lock(UNLOCKED, f'turn done, on leg {i + 1}', st)
        if self.lock == UNLOCKED and self.allow_lock and on_leg:
            # decided from the plan: will this heading stay for lock_min_s at the planned speed?
            lead = (t_turn / 2 + c.unlock_margin_s) if (i < last and turn > 1e-3) else 0.0
            time_left = max(0.0, to_corner) / max(self.speed, 0.05) - lead
            if time_left >= c.lock_min_s and self._settled(nav, brg, t):
                self._set_lock(LOCKED, f'straight leg {i + 1}, {time_left:.0f} s left at {self.speed:.1f} m/s',
                               st, heading=brg)
        if self.lock == LOCKED:
            self.psi_ref = self.lock_heading     # frozen: no slewing and no yaw-rate feed-forward
            r_ff = 0.0
        # ---- reference pose on the path, velocity in the reference frame
        x0, y0 = self.pts[i]
        L = self.seg_len[i]
        a = (s - self.cum[i]) / L
        px = x0 + a * (self.pts[i + 1][0] - x0)
        py = y0 + a * (self.pts[i + 1][1] - y0)
        vw = (u * math.cos(brg), u * math.sin(brg))
        cp, sp = math.cos(self.psi_ref), math.sin(self.psi_ref)
        vx, vy = cp * vw[0] + sp * vw[1], -sp * vw[0] + cp * vw[1]
        # ---- end of the path
        gx, gy = self.pts[-1]
        if math.hypot(gx - nav.x, gy - nav.y) < c.goal_tol and togo < c.goal_tol:
            fin = self.final_heading if self.final_heading is not None else self.bearing[-1]
            if self.hold_at_end:
                keep = self.lock == LOCKED and abs(wrap(fin - self.lock_heading)) < math.radians(1)
                self.hold(gx, gy, fin, self.wave_filter, heading_lock=self.allow_lock)
                if keep:                         # same heading: the lock carries into the hold
                    self.lock, self.lock_heading, self.lock_reason = LOCKED, fin, 'carried into the hold'
                st.events.append(('guidance.arrived', 'end of path: holding'))
                return self._step_hold(nav, t, st)
            st.done = True
            st.events.append(('guidance.arrived', 'end of path'))
            if self.lock != UNLOCKED:
                self._set_lock(UNLOCKED, 'path finished', st)
            self.mode = 'DONE'
            return None
        mode = HEADING_LOCKED if self.lock == LOCKED else HEADING_HOLD
        return Reference(px, py, self.psi_ref, vx, vy, r_ff, mode, self.wave_filter, position_mode=POSITION_TRACK)
