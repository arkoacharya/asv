"""Auto-hold (T-412): station keeping whenever the boat should be still and no task moves it.

Why: between tasks, while a task waits (a light, a report, the start signal) or looks around
without moving, a boat with nothing commanding its thrusters drifts with wind, current and wave
drift. Apon (24 December): "selected autonomously whenever this feature can help, specifically
during station keeping ... so that it stays within the margin and recovers position if pushed".

Rule (one place, testable without ROS): when auto-hold is enabled, autonomy is engaged (the boat
may move), odometry is fresh, and no other holder has a motion feature (hold_fast, guidance) for
`idle_s`, take the station_keep features under holder `auto_hold` and hold where the boat is.
The moment any other holder takes a motion feature, step aside: cancel our goal, release our
lease (the task's goal replaces ours in the reference generator anyway). Resume when it ends.

It never fights a task and never moves a boat that is not engaged: on the boat 'engaged' comes
from the actuator gate (T-203), so a takeover on the transmitter stops it as it stops any task.

    policy = AutoHoldPolicy(AutoHoldConfig())
    d = policy.step(Inputs(t, enabled, engaged, others, odom_ok, have_lease, goal_active))
    d.action in (NONE, ACQUIRE, SEND_GOAL, RELEASE); d.state, d.reason
    policy.refused(t, why)     # after an ACQUIRE the manager refused
"""
from __future__ import annotations

import dataclasses
from typing import List, Optional, Sequence

NONE, ACQUIRE, SEND_GOAL, RELEASE = 'none', 'acquire', 'send_goal', 'release'
OFF, NOT_ENGAGED, YIELDED, BLOCKED, WAITING, HOLDING = 'off', 'not_engaged', 'yielded', 'blocked', 'waiting', 'holding'

HOLDER = 'auto_hold'


@dataclasses.dataclass
class AutoHoldConfig:
    enabled: bool = True              # switched at run time by the ~/enable service (manual control)
    idle_s: float = 1.0               # no other motion holder for this long before holding
    retry_s: float = 5.0              # wait after a refused lease or a goal that would not start
    margin: float = 0.0               # hold margin [m], 0 = the reference generator's default (1.0 m)
    heading_lock: bool = True         # let the hold lock its heading once settled (F-41)


@dataclasses.dataclass
class Inputs:
    t: float
    enabled: bool
    engaged: bool                     # the boat may move (sim: always; boat: actuator gate engaged)
    others: Sequence[str]             # holders of motion features other than auto-hold
    odom_ok: bool
    have_lease: bool
    goal_active: bool                 # our hold goal is running in the reference generator
    foreign_goal: bool = False        # the reference generator runs a goal that is not ours (sent
                                      # without a lease, e.g. by hand): never fight it


@dataclasses.dataclass
class Decision:
    action: str
    state: str
    reason: str
    changed: bool = False             # state differs from the last step (worth an event)


def others_moving(holders_by_feature: dict, motion_features: Sequence[str]) -> List[str]:
    """Holders of any motion feature that are not auto-hold itself (lease ids look like
    'auto_hold#4'; a dependant shows as 'dependency of auto_hold'; 'boot' never moves)."""
    out = []
    for f in motion_features:
        for h in holders_by_feature.get(f, ()):
            if h == 'boot' or h.startswith(HOLDER + '#') or h == f'dependency of {HOLDER}':
                continue
            if h not in out:
                out.append(h)
    return out


class AutoHoldPolicy:

    def __init__(self, cfg: Optional[AutoHoldConfig] = None):
        self.c = cfg or AutoHoldConfig()
        self.state = OFF
        self.idle_since: Optional[float] = None
        self.retry_at = 0.0
        self.why_blocked = ''

    def refused(self, t: float, why: str) -> None:
        """The feature manager refused our lease, or our goal was rejected: try again later."""
        self.retry_at = t + self.c.retry_s
        self.why_blocked = why

    def step(self, i: Inputs) -> Decision:
        prev = self.state
        d = self._decide(i)
        self.state = d.state
        d.changed = d.state != prev
        return d

    def _decide(self, i: Inputs) -> Decision:
        if not i.enabled:
            self.idle_since = None
            return Decision(RELEASE if i.have_lease else NONE, OFF, 'auto-hold disabled')
        if not i.engaged:
            self.idle_since = None
            return Decision(RELEASE if i.have_lease else NONE, NOT_ENGAGED,
                            'autonomy not engaged (takeover or gate released): the boat is not ours to move')
        if i.others:
            self.idle_since = None
            return Decision(RELEASE if i.have_lease else NONE, YIELDED, 'a task is moving the boat: ' + ', '.join(i.others))
        if i.foreign_goal and not i.goal_active:
            self.idle_since = None
            return Decision(RELEASE if i.have_lease else NONE, YIELDED,
                            'guidance is running a goal that is not ours (sent without a lease)')
        if not i.odom_ok:
            self.idle_since = None
            return Decision(RELEASE if i.have_lease else NONE, BLOCKED, 'no odometry: cannot hold')
        if self.idle_since is None:
            self.idle_since = i.t
        if i.have_lease and i.goal_active:
            self.why_blocked = ''
            return Decision(NONE, HOLDING, 'holding station: nothing else is moving the boat')
        if i.t < self.retry_at:
            return Decision(NONE, BLOCKED, self.why_blocked or 'retrying')
        if i.have_lease:
            return Decision(SEND_GOAL, WAITING, 'lease held, starting the hold')
        if i.t - self.idle_since >= self.c.idle_s:
            return Decision(ACQUIRE, WAITING, f'idle for {self.c.idle_s:.0f} s: taking the station_keep features')
        return Decision(NONE, WAITING, 'boat idle: holding in a moment')
