import math

import pytest

from oak_tools.stats import StreamStats, Watchdog, nearest_offsets_ms, percentile


def feed(st, t0, t1, hz, latency=0.04):
    t = t0
    while t < t1:
        st.add(t + latency, t)
        t += 1.0 / hz
    return t


def test_percentile():
    assert percentile([3, 1, 2], 50) == 2
    assert percentile([0, 10], 95) == pytest.approx(9.5)
    assert math.isnan(percentile([], 50))


def test_rate_gap_age():
    st = StreamStats(window_s=10.0)
    feed(st, 0.0, 20.0, 30.0)
    now = 20.015  # 8 ms after the last arrival, before the next frame is due
    assert st.rate_hz(now) == pytest.approx(30.0, rel=0.02)
    assert st.max_gap_s(now) == pytest.approx(1 / 30.0, rel=0.05)
    ages = st.ages_ms()
    assert percentile(ages, 50) == pytest.approx(40.0)
    assert st.stamp_regressions == 0


def test_silence_counts_as_gap_and_lowers_rate():
    st = StreamStats(window_s=10.0)
    feed(st, 0.0, 10.0, 30.0)
    assert st.seconds_since_last(13.0) == pytest.approx(3.0 - 0.04 + 1 / 30.0, abs=0.05)
    assert st.max_gap_s(13.0) > 2.9
    assert st.rate_hz(13.0) < 25.0


def test_stamp_regression_counted():
    st = StreamStats()
    st.add(1.0, 0.9)
    st.add(1.1, 0.8)
    assert st.stamp_regressions == 1


def test_nearest_offsets():
    rgb = [i / 30.0 for i in range(60)]
    depth_synced = [i / 15.0 for i in range(30)]
    assert max(nearest_offsets_ms(rgb, depth_synced)) == pytest.approx(0.0, abs=1e-6)
    depth_shifted = [i / 15.0 + 0.010 for i in range(30)]
    assert percentile(nearest_offsets_ms(rgb, depth_shifted), 50) == pytest.approx(10.0, abs=1e-6)


def run_dog(dog, schedule, t_end, dt=0.5):
    """schedule(t) -> list of silences. Returns times at which a restart was requested."""
    restarts = []
    t = 0.0
    while t <= t_end:
        if dog.update(t, schedule(t)) == "restart":
            restarts.append(t)
        t += dt
    return restarts


def test_watchdog_healthy_never_restarts():
    dog = Watchdog()
    assert run_dog(dog, lambda t: [0.03, 0.06] if t > 6 else [math.inf, math.inf], 300) == []
    assert dog.state == Watchdog.STREAMING


def test_watchdog_startup_grace_then_restart():
    dog = Watchdog(startup_grace_s=30.0, backoff_initial_s=10.0)
    r = run_dog(dog, lambda t: [math.inf, math.inf], 35)
    assert r == [30.0]
    assert dog.state == Watchdog.RESTARTING


def test_watchdog_stall_restart_and_backoff():
    dog = Watchdog(stale_s=1.0, restart_after_s=5.0, restart_grace_s=30.0, backoff_initial_s=10.0, backoff_max_s=120.0)

    def sched(t):
        if t < 10:
            return [0.03, 0.06]
        return [t - 10.0, t - 10.0]   # everything stops at t = 10 and never comes back

    r = run_dog(dog, sched, 200)
    assert r[0] == 15.0                     # silent for restart_after_s
    assert r[1] == 45.0                     # then restart_grace_s later (backoff 10 < 30)
    gaps = [b - a for a, b in zip(r, r[1:])]
    assert gaps[-1] >= 40.0                 # backoff grew past the grace period
    assert dog.restarts == len(r)


def test_watchdog_recovers_and_resets_backoff():
    dog = Watchdog(stale_s=1.0, restart_after_s=5.0, restart_grace_s=10.0, backoff_initial_s=10.0, healthy_reset_s=60.0)

    def sched(t):
        if 10 <= t < 13 or 200 <= t < 210:
            return [t - 10.0 if t < 100 else t - 200.0] * 2
        return [0.03, 0.06]

    r = run_dog(dog, sched, 260)
    assert r == [205.0]                     # 3 s blip ignored; 10 s stall restarted once
    assert dog.state == Watchdog.STREAMING
