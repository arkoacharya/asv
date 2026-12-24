"""Selection, timeout, invalid data, fallback and coming back without flipping. No ROS."""
import math

import pytest
from asv_localization.core import rules
from asv_localization.core.selector import GOOD, NONE, WEAK, Reading, SourceSelector

SRC = ('vn200', 'um982')
LIM = rules.Limits()                     # the defaults the boat runs with: 1 s timeout


def fix(age=0.1, has_fix=True, sd=1.5, lat=23.78, lon=90.42, lag=0.1):
    return rules.position(age, lag, has_fix, lat, lon, sd, LIM)


def run(sel, steps, dt=0.0625):
    """steps: (seconds, vn200 reading, um982 reading) -> [(t, active)] at every change."""
    t, out = 0.0, []
    for seconds, a, b in steps:
        for _ in range(round(seconds / dt)):
            if sel.step(t, {'vn200': a, 'um982': b}):
                out.append((t, sel.active))
            t += dt
    return out


G, W, N = Reading(GOOD, 'ok'), Reading(WEAK, 'compass'), Reading(NONE, 'bad')


def test_selected_source_is_used_and_each_quantity_is_independent():
    pos, hdg = SourceSelector(SRC, 'vn200'), SourceSelector(SRC, 'um982')
    pos.step(0, {'vn200': G, 'um982': G})
    hdg.step(0, {'vn200': G, 'um982': G})
    assert (pos.active, hdg.active) == ('vn200', 'um982')


def test_operator_can_change_it_while_running():
    s = SourceSelector(SRC, 'vn200')
    s.step(0, {'vn200': G, 'um982': G})
    s.select('um982')
    ch = s.step(0.02, {'vn200': G, 'um982': G})
    assert ch.new == 'um982' and not ch.fallback              # at once, no waiting time
    with pytest.raises(ValueError):
        s.select('um980')
    assert s.selected == 'um982'


def test_choosing_an_unusable_source_keeps_the_boat_on_the_working_one():
    s = SourceSelector(SRC, 'vn200')
    s.step(0, {'vn200': G, 'um982': N})
    s.select('um982')                                         # antennas not there yet
    assert run(s, [(20, G, N)]) == [] and s.active == 'vn200'
    s = SourceSelector(SRC, 'vn200')                           # it appears later: has to prove itself first
    s.step(0, {'vn200': G, 'um982': N})
    s.select('um982')
    assert run(s, [(3, G, N), (10, G, G)]) == [(8.0, 'um982')]


def test_at_start_the_selected_source_gets_time_to_appear():
    assert run(SourceSelector(SRC, 'vn200'), [(3, N, G), (3, G, G)]) == [(3.0, 'vn200')]
    assert run(SourceSelector(SRC, 'vn200'), [(9, N, G)]) == [(5.0, 'um982')]


def test_timeout():
    assert fix(age=0.99).quality == GOOD
    r = fix(age=1.01)
    assert r.quality == NONE and 'for 1.0 s' in r.reason
    assert rules.position(None, 0, False, 0, 0, math.nan, LIM).reason == 'no position received yet'
    assert fix(lag=1.5).quality == NONE                       # arrives, but the content is old


@pytest.mark.parametrize('bad, why', [
    (dict(has_fix=False), 'no GNSS fix'), (dict(sd=9.0), 'sigma 9.0 m'), (dict(sd=math.nan), 'accuracy'),
    (dict(lat=math.nan), 'valid position'), (dict(lat=0.0, lon=0.0), 'valid position')])
def test_invalid_fix(bad, why):
    r = fix(**bad)
    assert r.quality == NONE and why in r.reason


def test_fallback_is_immediate_and_says_why():
    s = SourceSelector(SRC, 'vn200')
    s.step(0, {'vn200': fix(), 'um982': fix()})
    ch = s.step(0.02, {'vn200': fix(has_fix=False), 'um982': fix()})
    assert (ch.old, ch.new, ch.fallback) == ('vn200', 'um982', True)
    assert ch.reason == 'no GNSS fix'


def test_comes_back_only_after_five_healthy_seconds():
    s = SourceSelector(SRC, 'vn200')
    assert run(s, [(1, G, G), (2, N, G), (10, G, G)]) == [(0.0, 'vn200'), (1.0, 'um982'), (8.0, 'vn200')]


def test_a_flickering_source_does_not_flip_back_and_forth():
    s = SourceSelector(SRC, 'vn200')
    flicker = [(4.0, G, G), (0.125, N, G)] * 20                # healthy 4 s, then a dropout, for 82 s
    assert run(s, [(1, G, G), (0.125, N, G)] + flicker) == [(0.0, 'vn200'), (1.0, 'um982')]


def test_fallback_failing_too_uses_whatever_works():
    s = SourceSelector(SRC, 'vn200')
    assert run(s, [(1, G, G), (1, N, G), (1, G, G), (1, G, N)]) == [(0.0, 'vn200'), (1.0, 'um982'), (3.0, 'vn200')]
    assert run(SourceSelector(SRC, 'vn200'), [(1, G, N), (1, N, N), (1, G, N)]) == \
        [(0.0, 'vn200'), (1.0, ''), (2.0, 'vn200')]            # nothing else: no wait either


def test_fallback_switched_off():
    s = SourceSelector(SRC, 'vn200', auto_fallback=False)
    assert run(s, [(1, G, G), (1, N, G), (1, G, G)]) == [(0.0, 'vn200'), (1.0, ''), (2.0, 'vn200')]


def test_weak_heading_is_used_alone_but_loses_to_a_good_one():
    assert run(SourceSelector(SRC, 'vn200'), [(20, W, N)]) == [(0.0, 'vn200')]
    s = SourceSelector(SRC, 'vn200')
    # compass only; the UM982 comes up and proves itself; the VN-200 starts tracking and does too
    assert run(s, [(10, W, N), (10, W, G), (10, G, G)]) == [(0.0, 'vn200'), (15.0, 'um982'), (25.0, 'vn200')]
    # a UM982 that comes and goes does not pull the boat back and forth either
    assert run(SourceSelector(SRC, 'vn200'), [(1, W, N)] + [(3, W, G), (1, W, N)] * 10) == [(0.0, 'vn200')]


# ------------------------------------------------------------------ VN-200 and UM982 heading rules
def vn(mode=2, sd=1.0, age=0.01, dis=0.0, lim=LIM, **k):
    return rules.vn200_heading(age, 0.0, k.pop('orientation', True), rules.Vn200Health(2, mode, sd, **k), dis, lim)


def test_vn200_heading_levels():
    assert vn().quality == GOOD
    for r in (vn(mode=0, sd=90), vn(mode=1), vn(mode=3), vn(sd=4.0), vn(sd=math.nan), vn(dis=12.0)):
        assert r.quality == WEAK, r
    assert 'compass heading only, INS NOT TRACKING' in vn(mode=0).reason
    for r in (vn(age=1.2), vn(orientation=False), vn(imu_error=True), vn(mode=0, mag_error=True),
              vn(mode=1, lim=rules.Limits(allow_compass_heading=False)), rules.vn200_heading(0, 0, True, None, 0, LIM)):
        assert r.quality == NONE, r
    assert vn(mag_error=True).quality == GOOD                  # tracking does not lean on the compass alone


def test_um982_heading_follows_the_drivers_verdict():
    assert rules.um982_heading(0.1, 0.1, True, '', 0.0, LIM).quality == GOOD
    r = rules.um982_heading(0.1, 0.1, False, 'solution NARROW_FLOAT, not NARROW_INT', 0.0, LIM)
    assert (r.quality, r.reason) == (NONE, 'solution NARROW_FLOAT, not NARROW_INT')
    assert rules.um982_heading(0.1, 0.1, True, '', 20.0, LIM).quality == NONE
