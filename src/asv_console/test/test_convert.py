"""ROS message converters with plain objects in place of messages (no ROS needed)."""
import math
import os
import sys
from types import SimpleNamespace as NS

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from asv_console.ros import convert as cv  # noqa: E402


def quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return NS(w=cr * cp * cy + sr * sp * sy, x=sr * cp * cy - cr * sp * sy,
              y=cr * sp * cy + sr * cp * sy, z=cr * cp * sy - sr * sp * cy)


def test_quaternion_round_trip_and_compass():
    for r, p, y in ((0.1, -0.2, 0.3), (-0.5, 0.4, -2.9), (0, 0, math.pi / 2)):
        q = quat(r, p, y)
        assert all(abs(a - b) < 1e-9 for a, b in zip(cv.quat_to_rpy(q.x, q.y, q.z, q.w), (r, p, y)))
    m = NS(orientation=quat(0, 0, 0.0), angular_velocity=NS(x=0, y=0, z=0.1), linear_acceleration=NS(x=0, y=0, z=9.8))
    d = cv.imu(m)
    assert abs(d['yaw_deg'] - 90.0) < 1e-9                 # ENU yaw 0 = east = compass 090
    assert abs(d['gz'] - math.degrees(0.1)) < 1e-9


def test_mag_heading_level_and_tilted():
    # field pointing north and down; boat facing north: heading 0
    assert abs(cv.mag_heading_deg(20, 0, -40, 0, 0)) < 1e-9 or abs(cv.mag_heading_deg(20, 0, -40, 0, 0) - 360) < 1e-9
    # facing east: north is on the left (+y in FLU): heading 90
    assert abs(cv.mag_heading_deg(0, 20, -40, 0, 0) - 90) < 1e-9
    # tilt compensation: the same world field seen from a rolled hull gives the same heading
    roll, pitch = math.radians(15), math.radians(-8)
    world = (0.0, 20.0, -40.0)          # in the level frame (boat facing east)
    # body = Rx(-roll) Ry(-pitch) level  (inverse of level = Ry(pitch) Rx(roll) body)
    x, y, z = world
    x1, z1 = x * math.cos(pitch) - z * math.sin(pitch), x * math.sin(pitch) + z * math.cos(pitch)
    y2, z2 = y * math.cos(roll) + z1 * math.sin(roll), -y * math.sin(roll) + z1 * math.cos(roll)
    assert abs(cv.mag_heading_deg(x1, y2, z2, roll, pitch) - 90) < 1e-6


def test_navsat_velocity_and_nan():
    fix = NS(latitude=27.0, longitude=-82.0, altitude=float('nan'), status=NS(status=0),
             position_covariance=[0.64, 0, 0, 0, 1.0, 0, 0, 0, 4.0])
    d = cv.navsat(fix)
    assert d['sig_e'] == 0.8 and d['sig_n'] == 1.0 and d['sig_u'] == 2.0 and d['alt'] is None
    v = cv.velocity(NS(twist=NS(twist=NS(linear=NS(x=1.0, y=1.0, z=0.0)))))
    assert abs(v['course_deg'] - 45.0) < 1e-9 and abs(v['speed'] - math.sqrt(2)) < 1e-12


def test_detections_bearing_from_intrinsics():
    det = NS(bbox=NS(center=NS(position=NS(x=1460.0, y=600.0)), size_x=40.0, size_y=80.0),
             results=[NS(hypothesis=NS(class_id='red_buoy', score=0.81))], id='')
    out = cv.detections2d(NS(detections=[det]), {'width': 1920.0, 'height': 1200.0, 'fx': 1142.5, 'cx': 960.0})
    d = out['items'][0]
    assert d['cls'] == 'red_buoy' and d['conf'] == 0.81
    assert abs(d['bearing_deg'] - math.degrees(math.atan2(500, 1142.5))) < 0.01 and d['bearing_deg'] > 0
    assert abs(d['x'] - 1440 / 1920) < 1e-9 and abs(d['h'] - 80 / 1200) < 1e-9


def test_diagnostics_byte_level():
    st = NS(status=[NS(name='vn200: link', level=b'\x01', message='m', hardware_id='h', values=[NS(key='k', value='v')])])
    d = cv.diagnostics(st, {}, 1.0)
    assert d['vn200: link']['level'] == 1 and d['vn200: link']['values'] == {'k': 'v'}


def test_gate_status_feeds_the_run_lock_and_the_thruster_tile():
    from types import SimpleNamespace
    from asv_console.ros import convert
    m = SimpleNamespace(state=2, reason='engaged, following /control/dp_controller', source='/control/dp_controller',
                        neutral=False, practice=False, switch_state=4)
    d = convert.gate_status(m)
    assert d['active'] and d['source'] == '/control/dp_controller'
    m.state, m.reason, m.source, m.neutral = 0, 'the pilot has the boat (channel 6 low)', '', True
    d = convert.gate_status(m)
    assert not d['active'] and 'pilot' in d['reason']


def test_navigation_status_is_what_the_map_and_the_tiles_read():
    s = NS(name='vn200', quality=1, reason='compass heading only, INS ALIGNING', age_s=0.01, healthy_s=0.0)
    m = NS(level=1, message='m', position_ok=True, heading_ok=True, latitude_deg=23.78, longitude_deg=90.42,
           position_stddev_m=1.5, heading_deg=60.0, heading_stddev_deg=math.nan, speed_mps=0.02, course_deg=math.nan,
           position_source='vn200', heading_source='vn200', position_selected='vn200', heading_selected='um982',
           position_fallback=False, heading_fallback=True, position_difference_m=math.nan, heading_difference_deg=math.nan,
           position_sources=[], heading_sources=[s])
    d = cv.navigation(m)
    assert (d['lat'], d['hdg'], d['hdg_src'], d['hdg_sel'], d['hdg_fallback']) == (23.78, 60.0, 'vn200', 'um982', True)
    assert d['hdg_sd'] is None and d['cog'] is None and d['hdgs'][0]['quality'] == 1
    m.position_ok = False                      # NaN would reach the page as a number
    assert cv.navigation(m)['lat'] is None
