"""Auto-hold policy (T-412): when to take station keeping, when to step aside."""
from asv_guidance.core.auto_hold import (ACQUIRE, BLOCKED, HOLDING, NONE, NOT_ENGAGED, OFF, RELEASE, SEND_GOAL,
                                         WAITING, YIELDED, AutoHoldConfig, AutoHoldPolicy, Inputs, others_moving)


def inp(t, **kw):
    d = dict(enabled=True, engaged=True, others=[], odom_ok=True, have_lease=False, goal_active=False)
    d.update(kw)
    return Inputs(t=t, **d)


def test_idle_boat_is_held_after_the_idle_time():
    p = AutoHoldPolicy(AutoHoldConfig(idle_s=1.0))
    assert p.step(inp(0.0)).action == NONE
    assert p.step(inp(0.5)).action == NONE
    d = p.step(inp(1.0))
    assert d.action == ACQUIRE and d.state == WAITING
    d = p.step(inp(1.2, have_lease=True, goal_active=True))
    assert d.action == NONE and d.state == HOLDING and d.changed


def test_a_task_moving_the_boat_makes_it_step_aside_and_it_resumes_after():
    p = AutoHoldPolicy(AutoHoldConfig(idle_s=1.0))
    p.step(inp(0.0))
    p.step(inp(1.0))
    p.step(inp(1.1, have_lease=True, goal_active=True))
    d = p.step(inp(5.0, have_lease=True, goal_active=True, others=['transit#7']))
    assert d.action == RELEASE and d.state == YIELDED and 'transit#7' in d.reason
    assert p.step(inp(5.2, others=['transit#7'])).action == NONE   # stays aside while the task runs
    # task ends: the idle time counts again from here, then it holds where the boat now is
    assert p.step(inp(20.0)).action == NONE
    assert p.step(inp(20.9)).action == NONE
    assert p.step(inp(21.0)).action == ACQUIRE


def test_a_goal_sent_without_a_lease_is_never_fought():
    p = AutoHoldPolicy()
    p.step(inp(0.0))
    p.step(inp(1.0))
    p.step(inp(1.1, have_lease=True, goal_active=True))
    # someone sent a goal by hand: ours was replaced (no longer active), theirs runs
    d = p.step(inp(3.0, have_lease=True, goal_active=False, foreign_goal=True))
    assert d.action == RELEASE and d.state == YIELDED
    assert p.step(inp(4.0, foreign_goal=True)).action == NONE
    # theirs ended: back after the idle time
    p.step(inp(10.0))
    assert p.step(inp(11.0)).action == ACQUIRE


def test_our_own_goal_ending_is_restarted():
    """E.g. the reference generator restarted: lease still held, goal gone, nothing else running."""
    p = AutoHoldPolicy()
    p.step(inp(0.0))
    p.step(inp(1.0))
    p.step(inp(1.1, have_lease=True, goal_active=True))
    d = p.step(inp(2.0, have_lease=True, goal_active=False))
    assert d.action == SEND_GOAL


def test_never_moves_a_boat_that_is_not_engaged():
    p = AutoHoldPolicy()
    for t in (0.0, 1.0, 5.0):
        d = p.step(inp(t, engaged=False))
        assert d.action == NONE and d.state == NOT_ENGAGED
    # engaged while holding, then the pilot takes over: release at once
    p.step(inp(6.0))
    p.step(inp(7.0))
    p.step(inp(7.1, have_lease=True, goal_active=True))
    d = p.step(inp(8.0, have_lease=True, goal_active=True, engaged=False))
    assert d.action == RELEASE and d.state == NOT_ENGAGED


def test_disabled_releases_and_stays_off():
    p = AutoHoldPolicy()
    p.step(inp(0.0))
    p.step(inp(1.0))
    d = p.step(inp(2.0, have_lease=True, goal_active=True, enabled=False))
    assert d.action == RELEASE and d.state == OFF
    assert p.step(inp(10.0, enabled=False)).action == NONE


def test_no_odometry_blocks_and_releases():
    p = AutoHoldPolicy()
    d = p.step(inp(0.0, odom_ok=False, have_lease=True, goal_active=True))
    assert d.action == RELEASE and d.state == BLOCKED


def test_a_refused_lease_is_retried_after_the_retry_time():
    p = AutoHoldPolicy(AutoHoldConfig(idle_s=1.0, retry_s=5.0))
    p.step(inp(0.0))
    assert p.step(inp(1.0)).action == ACQUIRE
    p.refused(1.0, 'station_keep refused: hold_fast status sim-verified below profile boat')
    d = p.step(inp(2.0))
    assert d.action == NONE and d.state == BLOCKED and 'profile boat' in d.reason
    assert p.step(inp(5.9)).action == NONE
    assert p.step(inp(6.0)).action == ACQUIRE


def test_others_moving_ignores_auto_hold_itself_and_boot():
    holders = {'hold_fast': ['dependency of auto_hold', 'dependency of station_keep'],
               'guidance': ['auto_hold#3', 'station_keep#9'], 'imu': ['boot', 'dependency of x']}
    assert others_moving(holders, ['hold_fast', 'guidance']) == ['dependency of station_keep', 'station_keep#9']
    assert others_moving({'hold_fast': ['dependency of auto_hold'], 'guidance': ['auto_hold#3']},
                         ['hold_fast', 'guidance']) == []
