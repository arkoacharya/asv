"""asv_common.vehicle (T-414): the vehicle mapping model.

The output model is locked to ArduPilot Rover 4.7.3 SITL: SITL_CASES are SERVO_OUTPUT_RAW values
measured on SITL (pixhawk_tools/test/sitl_vehicle.py prints them again)."""
import itertools
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from asv_common import vehicle as V  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_DEFAULT = os.path.join(HERE, '..', '..', 'asv_bringup', 'config', 'boat', 'vehicle.yaml')


def pixhawk_like(cfg=None, **extra):
    """Parameters a Pixhawk would hold with `cfg` applied (plus overrides)."""
    cfg = cfg or V.builtin_default()
    values = {'RCMAP_PITCH': 2.0, 'RC_OPTIONS': 32.0}
    for n in range(1, 17):
        values['SERVO%d_FUNCTION' % n] = 0.0
        values['RC%d_OPTION' % n] = 0.0
        values['RC%d_REVERSED' % n] = 0.0
    values.update({k: v for k, (v, _) in V.expected_params(cfg, values).items()})
    for n in range(1, 17):
        values.setdefault('RC%d_MIN' % n, 1000.0)
        values.setdefault('RC%d_TRIM' % n, 1500.0)
        values.setdefault('RC%d_MAX' % n, 2000.0)
        values.setdefault('RC%d_DZ' % n, 30.0)
    values.update(extra)
    return values


# ------------------------------------------------------------------ config file
def test_builtin_default_is_valid_and_matches_repo_file():
    cfg = V.builtin_default()
    assert not V.errors(V.validate(cfg))
    assert os.path.exists(REPO_DEFAULT)
    repo, problems = V.load(REPO_DEFAULT)
    assert problems == [] and repo is not None
    assert V.fingerprint(repo) == V.fingerprint(cfg)
    assert {c: t.output for c, t in repo.thrusters.items()} == {'front_right': 3, 'rear_right': 4, 'rear_left': 5,
                                                                 'front_left': 6}


def test_round_trip_and_atomic_save(tmp_path):
    cfg = V.builtin_default()
    cfg.thrusters['rear_left'] = V.Thruster(7, True, 'T3', '2026-12-25 01:00 ok')
    cfg.rc['lateral'] = V.Channel(2, True)
    cfg.rc_calibration = {1: V.Calibration(1000, 1500, 2000, 30)}
    p = tmp_path / 'v' / 'active.yaml'
    V.save(cfg, str(p))
    back, problems = V.load(str(p))
    assert problems == []
    assert V.to_dict(back) == V.to_dict(cfg)
    assert V.fingerprint(back) == V.fingerprint(cfg)
    assert not [f for f in os.listdir(p.parent) if f.startswith('.vehicle-')]     # no temp file left


def test_fingerprint_ignores_labels_notes_and_calibration():
    a = V.builtin_default()
    b = a.copy()
    b.thrusters['front_right'].label = 'T9'
    b.thrusters['front_right'].verified = 'yes'
    b.rc_calibration = {3: V.Calibration(1064, 1500, 1958, 10)}
    b.note = 'other'
    assert V.fingerprint(a) == V.fingerprint(b)
    b.thrusters['front_right'].reversed = True
    assert V.fingerprint(a) != V.fingerprint(b)


@pytest.mark.parametrize('mutate, needle', [
    (lambda d: d['vehicle'].update(colour='red'), 'unknown keys'),
    (lambda d: d['vehicle']['thrusters'].pop('rear_left'), 'rear left missing'),
    (lambda d: d['vehicle']['thrusters'].update(middle={'output': 9}), 'unknown corner'),
    (lambda d: d['vehicle']['thrusters']['front_right'].update(output='three'), 'not a whole number'),
    (lambda d: d['vehicle']['rc'].pop('takeover'), 'takeover missing'),
    (lambda d: d['vehicle']['rc'].update(yaw={'channel': 2}), 'unknown function'),
    (lambda d: d['vehicle'].update(frame='skid'), 'only omnix'),
    (lambda d: d['vehicle']['thruster_pwm'].update(source='HOPE'), 'not in'),
])
def test_from_dict_refuses(mutate, needle):
    d = V.to_dict(V.builtin_default())
    mutate(d)
    cfg, problems = V.from_dict(d)
    assert cfg is None
    assert any(needle in p for p in problems), problems


# ------------------------------------------------------------------ validation
def _errs(cfg, **kw):
    return [p.text for p in V.validate(cfg, **kw) if p.level == 'error']


def _warns(cfg, **kw):
    return [p.text for p in V.validate(cfg, **kw) if p.level == 'warn']


def test_validate_duplicate_and_bad_outputs():
    cfg = V.builtin_default()
    cfg.thrusters['front_left'].output = 3
    assert any('output 3 drives both front right and front left' in e for e in _errs(cfg))
    cfg.thrusters['front_left'].output = 17
    assert any('output 17 is not 1-16' in e for e in _errs(cfg))


def test_validate_rc_rules():
    cfg = V.builtin_default()
    cfg.rc['takeover'] = V.Channel(3)
    assert any('channel 3 is both Forward / back and Takeover switch' in e for e in _errs(cfg))
    cfg = V.builtin_default()
    cfg.rc['takeover'] = V.Channel(6, True)
    assert any('reverse switches on the transmitter' in e for e in _errs(cfg))
    cfg = V.builtin_default()
    cfg.rc['takeover'] = V.Channel(0)
    assert any('C-002' in e for e in _errs(cfg))
    cfg = V.builtin_default()
    cfg.rc['mode'] = V.Channel(0)
    cfg.rc['arm'] = V.Channel(0)
    assert not _errs(cfg)
    assert any('no arm switch' in w for w in _warns(cfg))
    cfg = V.builtin_default()
    cfg.rc['mode'] = V.Channel(16)
    assert any('channel 16' in e for e in _errs(cfg))
    cfg = V.builtin_default()
    assert any('receiver sends 6 channels' in w for w in _warns(cfg, receiver_channels=6))   # mode on 8


def test_validate_pwm_and_calibration():
    cfg = V.builtin_default()
    cfg.pwm = V.PwmRange(1500, 1500, 1900)
    assert any('min < trim < max' in e for e in _errs(cfg))
    cfg.pwm = V.PwmRange(1100, 1450, 1900)
    assert any('not centred' in w for w in _warns(cfg))
    cfg = V.builtin_default()
    cfg.rc_calibration = {3: V.Calibration(1064, 1064, 1958, 10)}
    assert any('not min < trim < max' in e for e in _errs(cfg))
    cfg.rc_calibration = {3: V.Calibration(1000, 1064, 2000, 10)}
    assert any('throttle trim 1064' in w for w in _warns(cfg))


# ------------------------------------------------------------------ ArduPilot plan
def test_plan_matches_when_applied():
    cfg = V.builtin_default()
    values = pixhawk_like(cfg)
    p = V.plan(cfg, values)
    assert p.matches, [(w.name, w.old, w.new) for w in p.writes] + p.missing


def test_plan_moves_a_motor_and_clears_its_old_output():
    applied = V.builtin_default()
    values = pixhawk_like(applied)
    cfg = applied.copy()
    cfg.thrusters['front_right'] = V.Thruster(7)
    values.update({'SERVO7_REVERSED': 0.0, 'SERVO7_MIN': 1000.0, 'SERVO7_TRIM': 1500.0, 'SERVO7_MAX': 2000.0})
    w = {x.name: x.new for x in V.plan(cfg, values).writes}
    assert w == {'SERVO7_FUNCTION': 33.0, 'SERVO3_FUNCTION': 0.0, 'SERVO7_MIN': 1100.0, 'SERVO7_MAX': 1900.0}


def test_plan_clears_drive_functions_and_fixes_frame():
    cfg = V.builtin_default()
    values = pixhawk_like(cfg, SERVO1_FUNCTION=26.0, SERVO2_FUNCTION=70.0, FRAME_TYPE=0.0, PILOT_STEER_TYPE=0.0)
    w = {x.name: (x.new, x.why) for x in V.plan(cfg, values).writes}
    assert w['SERVO1_FUNCTION'][0] == 0.0 and 'GroundSteering' in w['SERVO1_FUNCTION'][1]
    assert w['SERVO2_FUNCTION'][0] == 0.0 and 'Throttle' in w['SERVO2_FUNCTION'][1]
    assert w['FRAME_TYPE'][0] == 2.0
    assert w['PILOT_STEER_TYPE'][0] == 3.0


def test_plan_moves_switches_and_cleans_control_channels():
    cfg = V.builtin_default()
    values = pixhawk_like(cfg, RC1_OPTION=41.0, RC6_REVERSED=1.0, RCMAP_PITCH=4.0, RC_OPTIONS=32.0 + 128.0)
    cfg2 = cfg.copy()
    cfg2.rc['takeover'] = V.Channel(7)
    p = V.plan(cfg2, values)
    w = {x.name: x.new for x in p.writes}
    assert w['RC7_OPTION'] == 46.0 and w['RC6_OPTION'] == 0.0      # one takeover channel only
    assert w['RC1_OPTION'] == 0.0                                    # no aux function on a stick
    assert w['RCMAP_PITCH'] == 2.0                                   # off the sideways stick
    assert 'RC7_REVERSED' not in w                                   # already 0
    assert any('bit 7' in n for n in p.notes)
    p1 = V.plan(cfg, values)
    assert {x.name: x.new for x in p1.writes}['RC6_REVERSED'] == 0.0     # switches never reversed on the Pixhawk


def test_plan_lists_missing_params():
    cfg = V.builtin_default()
    values = pixhawk_like(cfg)
    del values['SERVO5_TRIM']
    p = V.plan(cfg, values)
    assert p.missing == ['SERVO5_TRIM'] and not p.matches


def test_params_to_read_two_passes():
    first = V.params_to_read()
    assert 'SERVO16_FUNCTION' in first and 'RC16_OPTION' in first and 'PILOT_STEER_TYPE' in first
    values = pixhawk_like()
    second = V.params_to_read(V.builtin_default(), values)
    assert 'SERVO3_MIN' in second and 'SERVO6_MAX' in second and 'SERVO7_MIN' not in second
    assert 'RC3_TRIM' in second and 'RC4_DZ' in second and 'RC6_TRIM' not in second


def test_from_params_round_trip_and_problems():
    cfg = V.builtin_default()
    cfg.thrusters['front_left'] = V.Thruster(8, True)
    cfg.rc['lateral'] = V.Channel(2, True)
    values = pixhawk_like(cfg)
    back, problems = V.from_params(values, cfg)
    assert problems == []
    assert V.fingerprint(back) == V.fingerprint(cfg)
    assert back.rc_calibration[2] == V.Calibration(1000, 1500, 2000, 30)
    values['SERVO9_FUNCTION'] = 33.0
    values['RC9_OPTION'] = 46.0
    _, problems = V.from_params(values, cfg)
    assert any('Motor1 (front right) is on outputs 3, 9' in p for p in problems)
    assert any('Takeover switch on channels 6, 9' in p for p in problems)


# ------------------------------------------------------------------ stick and servo arithmetic
CALS = [V.Calibration(1000, 1500, 2000, 30), V.Calibration(1100, 1500, 1900, 0), V.Calibration(1064, 1511, 1958, 10)]


@pytest.mark.parametrize('cal', CALS)
@pytest.mark.parametrize('rev', [False, True])
def test_stick_pwm_inverts_stick_norm(cal, rev):
    for k in range(-20, 21):
        v = k / 20.0
        pwm = V.stick_pwm(v, cal, rev)
        assert cal.min <= pwm <= cal.max
        assert abs(V.stick_norm(pwm, cal, rev) - v) < 0.006, (v, pwm)
    assert V.stick_pwm(0.0, cal, rev) == cal.trim
    assert V.stick_norm(cal.trim + cal.dz, cal, rev) == 0.0


def test_reversed_stick_flips_meaning_of_the_same_pwm():
    cal = V.Calibration(1000, 1500, 2000, 30)
    assert V.stick_norm(1800, cal) > 0 > V.stick_norm(1800, cal, True)
    assert V.stick_pwm(0.5, cal, True) < 1500 < V.stick_pwm(0.5, cal, False)


def test_servo_pwm_matches_srv_channel():
    assert V.servo_pwm(0.1, 1100, 1500, 1900) == 1540
    assert V.servo_pwm(0.1, 1100, 1500, 1900, True) == 1460          # [SITL] SERVO5_REVERSED=1, motor test 10 %
    assert V.servo_pwm(0.5, 1000, 1500, 2000) == 1750                 # [SITL] output 7 range 1000-2000, 50 %
    assert V.servo_pwm(-2.0, 1100, 1500, 1900) == 1100


# SERVO_OUTPUT_RAW outputs 3-6 measured on ArduPilot Rover 4.7.3 SITL (MANUAL, armed, RC overrides)
SITL_PARAMS = {"FRAME_CLASS": 2, "FRAME_TYPE": 2, "RC1_DZ": 30, "RC1_MAX": 2000, "RC1_MIN": 1000, "RC1_REVERSED": 0,
               "RC1_TRIM": 1500, "RC3_DZ": 30, "RC3_MAX": 2000, "RC3_MIN": 1000, "RC3_REVERSED": 0, "RC3_TRIM": 1500,
               "RC4_DZ": 30, "RC4_MAX": 1900, "RC4_MIN": 1100, "RC4_REVERSED": 0, "RC4_TRIM": 1500, "RCMAP_ROLL": 1,
               "RCMAP_THROTTLE": 3, "RCMAP_YAW": 4, "SERVO3_FUNCTION": 33, "SERVO3_MAX": 2000, "SERVO3_MIN": 1000,
               "SERVO3_REVERSED": 0, "SERVO4_FUNCTION": 34, "SERVO4_MAX": 1900, "SERVO4_MIN": 1100, "SERVO4_REVERSED": 0,
               "SERVO4_TRIM": 1500, "SERVO5_FUNCTION": 35, "SERVO5_MAX": 1900, "SERVO5_MIN": 1100, "SERVO5_REVERSED": 0,
               "SERVO5_TRIM": 1500, "SERVO6_FUNCTION": 36, "SERVO6_MAX": 1900, "SERVO6_MIN": 1100, "SERVO6_REVERSED": 0,
               "SERVO6_TRIM": 1500, "PILOT_STEER_TYPE": 0, "MANUAL_STR_EXPO": 0}
SITL_CASES = [
    ({}, (1500, 1800, 1500), (1785, 1728, 1728, 1728)),
    ({}, (1700, 1500, 1500), (1320, 1356, 1644, 1644)),
    ({}, (1500, 1500, 1300), (1725, 1320, 1680, 1320)),
    ({}, (1650, 1900, 1750), (1474, 1775, 1603, 1900)),
    ({}, (1700, 1250, 1500), (1451, 1461, 1172, 1172)),        # astern + turn right, steer type 0: turns LEFT
    ({}, (1520, 1510, 1490), (1500, 1500, 1500, 1500)),
    ({}, (1800, 1800, 1800), (1290, 1666, 1565, 1900)),
    ({}, (1300, 1200, 1850), (1000, 1485, 1262, 1645)),
    ({'PILOT_STEER_TYPE': 3}, (1700, 1250, 1500), (1090, 1172, 1461, 1461)),
    ({'PILOT_STEER_TYPE': 3, 'RC3_REVERSED': 1}, (1500, 1800, 1500), (1215, 1272, 1272, 1272)),
    ({'PILOT_STEER_TYPE': 3, 'RC3_REVERSED': 1, 'SERVO4_REVERSED': 1}, (1600, 1700, 1400), (1336, 1775, 1488, 1344)),
    ({'PILOT_STEER_TYPE': 3, 'RC3_REVERSED': 1, 'SERVO4_REVERSED': 1, 'MANUAL_STR_EXPO': 0.3}, (1650, 1500, 1500),
     (1404, 1577, 1577, 1577)),
]


@pytest.mark.parametrize('extra, sticks, sitl', SITL_CASES)
def test_predict_outputs_matches_sitl(extra, sticks, sitl):
    values = dict(SITL_PARAMS, **extra)
    radio = [1500] * 16
    radio[0], radio[2], radio[3] = sticks
    got = V.predict_outputs(values, radio, True)[2:6]
    assert all(abs(a - b) <= 1 for a, b in zip(got, sitl)), (got, sitl)


def test_predict_outputs_disarmed_and_motor_test():
    values = dict(SITL_PARAMS)
    radio = [1500, 1500, 1900, 1500] + [1500] * 12
    assert V.predict_outputs(values, radio, False)[2:6] == [1500, 1500, 1500, 1500]
    out = V.predict_outputs(values, radio, False, motor_test=(3, 10))
    assert out[2:6] == [1500, 1500, 1540, 1500] and out[0] == 0


# ------------------------------------------------------------------ spin-test solver
def observe(tested_map, truth_corner, truth_dir, corner):
    """The operator's view of a spin test of `corner` on a hull wired as truth_*."""
    out, rev = tested_map[corner]
    seen = truth_corner.get(out)
    push = 0 if seen is None else truth_dir[out] * (-1 if rev else 1)
    return V.Observation(corner, out, rev, seen, push)


@pytest.mark.parametrize('perm', list(itertools.permutations([3, 4, 5, 6])))
def test_solver_fixes_every_wiring_and_direction_set(perm):
    """24 wirings x 16 natural directions: one round of four spin tests always gives a mapping
    under which every test shows the right corner pushing forward."""
    for dirs in itertools.product([1, -1], repeat=4):
        truth_corner = dict(zip(perm, V.CORNERS))                 # output -> corner it is wired to
        truth_dir = dict(zip(perm, dirs))                          # output -> natural push for +command
        cfg = V.builtin_default()
        tested = {c: (t.output, t.reversed) for c, t in cfg.thrusters.items()}
        sol = V.solve(observe(tested, truth_corner, truth_dir, c) for c in V.CORNERS)
        assert sol.complete and not sol.problems
        assert sol.all_match == (perm == (3, 4, 5, 6) and dirs == (1, 1, 1, 1))
        fixed = V.apply_solution(cfg, sol)
        assert not V.errors(V.validate(fixed))
        again = {c: (t.output, t.reversed) for c, t in fixed.thrusters.items()}
        check = V.solve(observe(again, truth_corner, truth_dir, c) for c in V.CORNERS)
        assert check.all_match, (perm, dirs, check.lines)


def test_solver_starting_from_reversed_outputs():
    cfg = V.builtin_default()
    cfg.thrusters['rear_left'].reversed = True
    tested = {c: (t.output, t.reversed) for c, t in cfg.thrusters.items()}
    truth_corner = {3: 'front_right', 4: 'rear_right', 5: 'rear_left', 6: 'front_left'}
    truth_dir = {3: 1, 4: 1, 5: 1, 6: 1}
    sol = V.solve(observe(tested, truth_corner, truth_dir, c) for c in V.CORNERS)
    assert sol.thrusters['rear_left'].reversed is False
    assert 'pushed BACKWARD' in ' '.join(sol.lines)


def test_solver_partial_and_problem_cases():
    cfg = V.builtin_default()
    tested = {c: (t.output, t.reversed) for c, t in cfg.thrusters.items()}
    truth_corner = {3: 'front_left', 4: 'rear_right', 5: 'rear_left', 6: 'front_right'}
    truth_dir = {3: 1, 4: 1, 5: 1, 6: 1}
    three = [observe(tested, truth_corner, truth_dir, c) for c in ('front_right', 'rear_right', 'rear_left')]
    sol = V.solve(three, outputs=[3, 4, 5, 6])
    assert not sol.complete
    assert sol.thrusters['front_left'].output == 3
    assert sol.thrusters['front_right'].output == 6 and sol.direction_known['front_right'] is False  # implied
    nothing = V.solve([V.Observation('front_right', 3, False, None, 0)])
    assert 'nothing moved' in nothing.lines[0] and not nothing.complete
    twice = V.solve([V.Observation('front_right', 3, False, 'rear_left', 1),
                     V.Observation('rear_right', 4, False, 'rear_left', 1)])
    assert any('two ESCs on one thruster' in p for p in twice.problems)
    unseen = V.solve([V.Observation('front_right', 3, False, 'front_right', 0)])
    assert unseen.direction_known['front_right'] is False and not unseen.complete


def test_apply_solution_keeps_labels_with_the_physical_thruster():
    cfg = V.builtin_default()
    for i, c in enumerate(V.CORNERS):
        cfg.thrusters[c].label = 'T%d' % (i + 1)
        cfg.thrusters[c].verified = 'old'
    sol = V.solve([V.Observation('front_right', 3, False, 'front_left', 1),
                   V.Observation('front_left', 6, False, 'front_right', 1),
                   V.Observation('rear_right', 4, False, 'rear_right', 1),
                   V.Observation('rear_left', 5, False, 'rear_left', 1)])
    fixed = V.apply_solution(cfg, sol)
    assert fixed.thrusters['front_left'].output == 3 and fixed.thrusters['front_left'].label == 'T1'
    assert fixed.thrusters['front_left'].verified == ''
    assert fixed.thrusters['rear_right'].verified == 'old'


# ------------------------------------------------------------------ RC detector
def test_detector_finds_stick_channel_and_direction():
    base = [1500] * 6
    d = V.Detector('lateral', base, 0.0)
    t = 0.0
    res = None
    for i in range(40):
        t += 0.05
        v = list(base)
        v[3] = 1500 - min(400, 40 * i)        # ch4 moves DOWN when pushed right
        v[0] = 1500 + (i % 3)                 # noise elsewhere
        res = d.feed(v, t) or res
    assert res and res.channel == 4 and res.reversed is True


def test_detector_needs_one_clear_channel_and_times_out():
    base = [1500] * 6
    d = V.Detector('steering', base, 0.0)
    for i in range(30):
        v = [1900, 1500, 1500, 1880, 1500, 1500]      # two channels moved as far: undecided
        assert d.feed(v, 0.1 * i) is None
    assert d.feed(base, 25.0) is None and 'no channel moved' in d.failed


def test_detector_switch_wrong_way_says_reverse_on_transmitter():
    base = [1500, 1500, 1500, 1500, 1000, 1900]
    d = V.Detector('takeover', base, 0.0, ignore=[1, 2, 3, 4])
    res = None
    for i in range(30):
        res = d.feed([1500, 1500, 1500, 1500, 1000, 1000], 0.1 * i) or res
    assert res.channel == 6 and res.reversed is True and 'ON THE TRANSMITTER' in res.note


def test_switch_and_mode_helpers():
    assert V.switch_position(1000) == 'LOW' and V.switch_position(1500) == 'MIDDLE'
    assert V.switch_position(1900) == 'HIGH' and V.switch_position(0) == 'UNKNOWN'
    assert V.mode_slot(1100) == 1 and V.mode_slot(1500) == 4 and V.mode_slot(1900) == 6 and V.mode_slot(0) is None


def test_active_file_and_fallback(tmp_path, monkeypatch):
    monkeypatch.setenv('ASV_VEHICLE_DIR', str(tmp_path))
    cfg, src, problems = V.load_active()
    assert problems and 'nothing has been applied' in problems[0]
    assert V.fingerprint(cfg) == V.fingerprint(V.builtin_default())
    mine = V.builtin_default()
    mine.rc['takeover'] = V.Channel(7)
    V.save(mine, V.active_path())
    cfg, src, problems = V.load_active()
    assert problems == [] and src == V.active_path() and cfg.rc['takeover'].channel == 7
