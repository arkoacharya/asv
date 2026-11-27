"""Tests for the Python side of asv_common; same values as test_common.cpp."""
import math
import threading

import pytest

from asv_common import angles, geo, tagged
from asv_common.stream_cache import StreamCache


def test_wrap_pi_range():
    a = -20.0
    while a <= 20.0:
        w = angles.wrap_pi(a)
        assert -math.pi <= w < math.pi
        assert math.sin(w) == pytest.approx(math.sin(a), abs=1e-12)
        assert math.cos(w) == pytest.approx(math.cos(a), abs=1e-12)
        a += 0.01
    assert angles.wrap_pi(math.pi) == -math.pi
    assert angles.wrap_2pi(-1e-17) < 2.0 * math.pi


def test_angle_diff_shortest():
    assert angles.angle_diff(math.radians(179), math.radians(-179)) == pytest.approx(
        math.radians(-2), abs=1e-12)
    assert angles.angle_diff(math.radians(-179), math.radians(179)) == pytest.approx(
        math.radians(2), abs=1e-12)


def test_compass_to_enu():
    assert angles.compass_deg_to_enu_yaw(0.0) == pytest.approx(math.pi / 2, abs=1e-12)
    assert angles.compass_deg_to_enu_yaw(90.0) == pytest.approx(0.0, abs=1e-12)
    assert abs(angles.compass_deg_to_enu_yaw(270.0)) == pytest.approx(math.pi, abs=1e-12)
    assert angles.compass_deg_to_enu_yaw(180.0) == pytest.approx(-math.pi / 2, abs=1e-12)
    h = 0.0
    while h < 360.0:
        back = angles.enu_yaw_to_compass_deg(angles.compass_deg_to_enu_yaw(h))
        assert back == pytest.approx(h, abs=1e-9)
        h += 7.3


def test_ecef_known_points():
    x, y, z = geo.geodetic_to_ecef(geo.Geodetic(0.0, 0.0, 0.0))
    assert (x, y, z) == pytest.approx((6378137.0, 0.0, 0.0), abs=1e-6)
    x, y, z = geo.geodetic_to_ecef(geo.Geodetic(90.0, 0.0, 0.0))
    assert z == pytest.approx(6356752.314245, abs=1e-5)
    assert math.hypot(x, y) == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize('g', [
    geo.Geodetic(27.37, -82.45, -25.0), geo.Geodetic(-33.9, 151.2, 40.0),
    geo.Geodetic(0.0, 0.0, 0.0), geo.Geodetic(89.999, 10.0, 5.0),
    geo.Geodetic(-60.0, -179.9, 1000.0)])
def test_ecef_round_trip(g):
    back = geo.ecef_to_geodetic(*geo.geodetic_to_ecef(g))
    assert back.lat_deg == pytest.approx(g.lat_deg, abs=1e-9)
    assert back.lon_deg == pytest.approx(g.lon_deg, abs=1e-9)
    assert back.alt_m == pytest.approx(g.alt_m, abs=1e-4)


def test_tangent_plane_small_offsets_at_equator():
    ltp = geo.LocalTangentPlane(geo.Geodetic(0.0, 0.0, 0.0))
    d = 1e-5
    e, n, u = ltp.to_enu(geo.Geodetic(d, 0.0, 0.0))
    assert n == pytest.approx(geo.A * (1 - geo.E2) * math.radians(d), abs=1e-6)
    assert e == pytest.approx(0.0, abs=1e-9)
    e, n, u = ltp.to_enu(geo.Geodetic(0.0, d, 0.0))
    assert e == pytest.approx(geo.A * math.radians(d), abs=1e-6)
    e, n, u = ltp.to_enu(geo.Geodetic(0.0, 0.0, 3.0))
    assert u == pytest.approx(3.0, abs=1e-9)


def test_tangent_plane_round_trip_over_a_course():
    ltp = geo.LocalTangentPlane(geo.Geodetic(27.3735, -82.4502, -24.0))
    for east in range(-600, 601, 150):
        for north in range(-600, 601, 150):
            g = ltp.to_geodetic(east, north, 0.5)
            assert ltp.to_enu(g) == pytest.approx((east, north, 0.5), abs=1e-6)


def test_tangent_plane_rejects_bad_datum():
    with pytest.raises(ValueError):
        geo.LocalTangentPlane(geo.Geodetic(91.0, 0.0))
    with pytest.raises(ValueError):
        geo.LocalTangentPlane(geo.Geodetic(float('nan'), 0.0))


def test_stream_cache_fresh_and_stale():
    c = StreamCache(100)
    assert c.fresh(0) is None and c.age_ns(0) is None
    assert c.put(1.5, 1000)
    assert c.fresh(1050) == 1.5
    assert c.fresh(1100) == 1.5
    assert c.fresh(1101) is None
    assert c.age_ns(1101) == 101
    assert c.stats().stale_reads == 1
    assert c.latest().stamp_ns == 1000


def test_stream_cache_latest_wins_by_stamp():
    c = StreamCache(10**9)
    assert c.put('b', 2000)
    assert not c.put('a', 1000)
    assert c.put('c', 2000)
    assert c.fresh(2500) == 'c'
    s = c.stats()
    assert (s.accepted, s.out_of_order) == (2, 1)


def test_stream_cache_future_stamp():
    c = StreamCache(10**9, 10)
    c.put(7, 1000)
    assert c.fresh(995) == 7
    assert c.fresh(980) is None
    c.clear()
    assert c.latest() is None


def test_stream_cache_bad_config():
    with pytest.raises(ValueError):
        StreamCache(0)
    with pytest.raises(ValueError):
        StreamCache(10, -1)


def test_stream_cache_concurrent_writers():
    c = StreamCache(10**12)

    def writer(t):
        for i in range(2000):
            stamp = i * 4 + t
            c.put(stamp, stamp)

    threads = [threading.Thread(target=writer, args=(t,)) for t in range(4)]
    for th in threads:
        th.start()
    for th in threads:
        th.join()
    assert c.latest().stamp_ns == 1999 * 4 + 3
    s = c.stats()
    assert s.accepted + s.out_of_order == 8000


def test_tagged_values():
    tree = tagged.load_tagged({
        'mass_kg': {'value': 32.5, 'source': 'measured', 'note': 'scale'},
        'added_mass': [{'value': 3.0, 'source': 'GUESS'}, {'value': 15.0, 'source': 'GUESS'}],
        'thruster': {'max_fwd_n': {'value': 51.0, 'source': 'SPEC'}, 'count': 4},
    })
    assert tree['mass_kg'] == tagged.Tagged(32.5, 'MEASURED', 'scale')
    assert tagged.guesses(tree) == ['added_mass[0]', 'added_mass[1]']
    assert tagged.untag(tree) == {'mass_kg': 32.5, 'added_mass': [3.0, 15.0],
                                  'thruster': {'max_fwd_n': 51.0, 'count': 4}}
    assert tagged.summary(tree) == {'MEASURED': 1, 'TEAM': 0, 'SPEC': 1, 'GUESS': 2}


def test_tagged_rejects_unknown_source_and_keys():
    with pytest.raises(ValueError, match='hull.beam_m'):
        tagged.load_tagged({'hull': {'beam_m': {'value': 0.9, 'source': 'eyeballed'}}})
    with pytest.raises(ValueError, match='unexpected keys'):
        tagged.load_tagged({'x': {'value': 1, 'source': 'SPEC', 'unit': 'm'}})
