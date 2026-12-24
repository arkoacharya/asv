"""ROS messages -> the console's telemetry dicts (README: "Telemetry keys").

Pure functions over duck-typed messages: no rclpy import, so they are unit-tested with plain
objects (test/test_convert.py) and the simulator is held to the same layouts. NaN and
infinity become None: the console shows a blank, never a made-up number, and JSON cannot
carry NaN anyway.
"""
import math
from typing import Any, Dict, List, Optional


def finite(v, digits: Optional[int] = None):
    if v is None:
        return None
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v):
        return None
    return round(v, digits) if digits is not None else v


def stamp_ns(msg) -> Optional[int]:
    h = getattr(msg, 'header', None)
    if h is None:
        return None
    return int(h.stamp.sec) * 1_000_000_000 + int(h.stamp.nanosec)


def compass_deg(yaw_enu_rad: float) -> float:
    return (90.0 - math.degrees(yaw_enu_rad)) % 360.0


def quat_to_rpy(x: float, y: float, z: float, w: float):
    """(roll, pitch, yaw) in rad, ZYX, as REP-103 (FLU body, ENU world)."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def imu(msg) -> Dict[str, Any]:
    """sensor_msgs/Imu (VN-200, FLU, ENU yaw). Yaw is reported for display only (D-004)."""
    q = msg.orientation
    r, p, y = quat_to_rpy(q.x, q.y, q.z, q.w)
    w, a = msg.angular_velocity, msg.linear_acceleration
    return {'roll_deg': math.degrees(r), 'pitch_deg': math.degrees(p), 'yaw_deg': compass_deg(y),
            'gx': math.degrees(w.x), 'gy': math.degrees(w.y), 'gz': math.degrees(w.z),
            'ax': finite(a.x), 'ay': finite(a.y), 'az': finite(a.z)}


def mag_heading_deg(bx: float, by: float, bz: float, roll: float, pitch: float) -> float:
    """Tilt-compensated magnetic heading (deg, clockwise from magnetic north) of a FLU body
    with roll/pitch in rad: level the field, then the bow's angle from its horizontal part."""
    xh = bx * math.cos(pitch) + (by * math.sin(roll) + bz * math.cos(roll)) * math.sin(pitch)
    yh = by * math.cos(roll) - bz * math.sin(roll)
    return math.degrees(math.atan2(yh, xh)) % 360.0


def magnetic(msg, roll_deg: Optional[float], pitch_deg: Optional[float]) -> Dict[str, Any]:
    f = msg.magnetic_field
    bx, by, bz = f.x * 1e6, f.y * 1e6, f.z * 1e6          # tesla -> microtesla
    out = {'bx': finite(bx, 2), 'by': finite(by, 2), 'bz': finite(bz, 2),
           'b_ut': finite(math.sqrt(bx * bx + by * by + bz * bz), 2), 'heading_deg': None}
    if roll_deg is not None and pitch_deg is not None:
        out['heading_deg'] = mag_heading_deg(bx, by, bz, math.radians(roll_deg), math.radians(pitch_deg))
    return out


def navsat(msg) -> Dict[str, Any]:
    c = list(msg.position_covariance)
    sd = lambda i: finite(math.sqrt(c[i])) if len(c) > i and c[i] is not None and c[i] >= 0 else None  # noqa: E731
    return {'lat': finite(msg.latitude), 'lon': finite(msg.longitude), 'alt': finite(msg.altitude, 3),
            'status': int(msg.status.status), 'sig_e': sd(0), 'sig_n': sd(4), 'sig_u': sd(8)}


def velocity(msg) -> Dict[str, Any]:
    """TwistWithCovarianceStamped in ENU (UM982 Doppler)."""
    v = msg.twist.twist.linear
    ve, vn = finite(v.x) or 0.0, finite(v.y) or 0.0
    return {'ve': ve, 'vn': vn, 'vu': finite(v.z), 'speed': math.hypot(ve, vn),
            'course_deg': (90.0 - math.degrees(math.atan2(vn, ve))) % 360.0}


def gnss_heading(msg) -> Dict[str, Any]:
    return {'heading_deg': finite(math.degrees(msg.heading), 3), 'yaw_enu': finite(msg.yaw_enu),
            'pitch_deg': finite(math.degrees(msg.pitch), 3), 'sd_deg': finite(math.degrees(msg.heading_stddev), 3),
            'baseline_m': finite(msg.baseline_length_m, 4), 'baseline_expected_m': finite(msg.baseline_expected_m, 4),
            'valid': bool(msg.valid), 'reason': msg.invalid_reason, 'sol_type': int(msg.solution_type),
            'sats': int(msg.num_sats_used)}


def gnss_status(m) -> Dict[str, Any]:
    return {'link': int(m.link), 'position_status': int(m.position_status), 'position_type': int(m.position_type),
            'velocity_type': int(m.velocity_type), 'sats_tracked': int(m.num_sats_tracked), 'sats_used': int(m.num_sats_used),
            'lat_sd': finite(m.latitude_stddev_m, 3), 'lon_sd': finite(m.longitude_stddev_m, 3), 'hgt_sd': finite(m.height_stddev_m, 3),
            'diff_age': finite(m.differential_age_s, 1), 'heading_status': int(m.heading_status),
            'heading_type': int(m.heading_type), 'heading_valid': bool(m.heading_valid),
            'baseline_m': finite(m.baseline_length_m, 4), 'baseline_expected_m': finite(m.baseline_expected_m, 4),
            'heading_sd_deg': finite(m.heading_stddev_deg, 3), 'heading_invalid_reason': m.heading_invalid_reason,
            'pos_hz': finite(m.position_rate_hz, 2), 'hdg_hz': finite(m.heading_rate_hz, 2), 'time_fine': bool(m.time_fine),
            'leap_valid': bool(m.leap_seconds_valid), 'host_minus_gnss_ms': finite(m.host_minus_gnss_ms, 3),
            'latency_ms': finite(m.transport_latency_ms, 2), 'stamps_at_epoch': bool(m.stamps_at_gnss_epoch),
            'time_feed_ok': bool(m.time_feed_ok), 'crc_errors': int(m.crc_errors), 'reconnects': int(m.reconnects),
            'model': m.model, 'firmware': m.firmware, 'serial': m.serial_number, 'port': m.receiver_port}


def inertial_status(m) -> Dict[str, Any]:
    return {'link': int(m.link), 'ins_mode': int(m.ins_mode), 'ins_gnss_fix': bool(m.ins_gnss_fix),
            'imu_error': bool(m.imu_error), 'mag_pres_error': bool(m.mag_pres_error), 'gnss_error': bool(m.gnss_error),
            'filter_time_error': bool(m.filter_time_error), 'gnss_fix': int(m.gnss_fix_type), 'gnss_sats': int(m.gnss_num_sats),
            'roll_sd': finite(m.roll_stddev_deg, 3), 'pitch_sd': finite(m.pitch_stddev_deg, 3), 'yaw_sd': finite(m.yaw_stddev_deg, 3),
            'temp_c': finite(m.temperature_c, 1), 'imu_hz': finite(m.imu_rate_hz, 1), 'gravity_deg': finite(m.gravity_angle_deg, 3),
            'clock_ppm': finite(m.clock_error_ppm, 2), 'jitter_ms': finite(m.latency_jitter_ms, 3),
            'host_minus_gnss_ms': finite(m.host_minus_gnss_ms, 3), 'crc_errors': int(m.crc_errors),
            'reconnects': int(m.reconnects), 'serial': m.serial_number}


def camera_status(m) -> Dict[str, Any]:
    return {'camera': m.camera, 'level': int(m.level), 'message': m.message, 'link': int(m.link),
            'restarts': int(m.restarts), 'outages': int(m.outages), 'chip_c': finite(m.chip_temperature_c, 1),
            'css_cpu': finite(m.css_cpu_percent, 0), 'mss_cpu': finite(m.mss_cpu_percent, 0),
            'rgb_depth_offset_ms': finite(m.rgb_depth_offset_ms, 1),
            'streams': [{'name': s.name, 'topic': s.topic, 'expected_hz': finite(s.expected_hz, 1), 'rate_hz': finite(s.rate_hz, 2),
                         'max_gap_s': finite(s.max_gap_s, 2), 'age_p50_ms': finite(s.age_p50_ms, 1),
                         'age_p95_ms': finite(s.age_p95_ms, 1), 'frames': int(s.frames)} for s in m.streams]}


def mavros_state(m) -> Dict[str, Any]:
    return {'connected': bool(m.connected), 'armed': bool(m.armed), 'guided': bool(m.guided), 'mode': m.mode,
            'system_status': int(getattr(m, 'system_status', 0))}


def battery(m) -> Dict[str, Any]:
    pct = finite(m.percentage)
    return {'voltage': finite(m.voltage, 2), 'current': finite(m.current, 2),
            'percent': None if pct is None or pct < 0 else round(pct * 100.0, 0)}


def diagnostics(m, store: Dict[str, Dict[str, Any]], now: float) -> Dict[str, Dict[str, Any]]:
    """Merge a DiagnosticArray into `store` (newest status per name)."""
    for s in m.status:
        lvl = s.level if isinstance(s.level, int) else int.from_bytes(bytes(s.level), 'little') if s.level else 0
        store[s.name] = {'name': s.name, 'level': int(lvl), 'message': s.message, 'hw': s.hardware_id, 't': now,
                         'values': {kv.key: kv.value for kv in s.values[:20]}}
    return store


def detections2d(m, info: Optional[Dict[str, float]]) -> Dict[str, Any]:
    """vision_msgs/Detection2DArray in pixels of the colour image -> normalized boxes with a
    bearing from the camera intrinsics (right positive). Range comes later from ranging."""
    items: List[Dict[str, Any]] = []
    w = (info or {}).get('width') or 1920.0
    h = (info or {}).get('height') or 1200.0
    fx = (info or {}).get('fx')
    cx = (info or {}).get('cx', w / 2)
    for d in m.detections:
        b = d.bbox
        u = getattr(b.center, 'position', b.center)
        uc, vc = float(u.x), float(u.y)
        bw, bh = float(b.size_x), float(b.size_y)
        cls, score = '', None
        if d.results:
            hyp = getattr(d.results[0], 'hypothesis', d.results[0])
            cls, score = str(hyp.class_id), finite(hyp.score, 3)
        item = {'cls': cls, 'conf': score, 'x': (uc - bw / 2) / w, 'y': (vc - bh / 2) / h, 'w': bw / w, 'h': bh / h,
                'range_m': None, 'bearing_deg': None, 'colour': None}
        if fx:
            item['bearing_deg'] = round(math.degrees(math.atan2(uc - cx, fx)), 2)
        if getattr(d, 'id', ''):
            item['track'] = d.id
        items.append(item)
    return {'items': items}


def mission_status(m) -> Dict[str, Any]:
    return {'state': m.state or 'IDLE', 'mission': m.mission, 'run_id': m.run_id, 'task': m.task, 'node': m.node,
            'elapsed_s': finite(m.elapsed_s, 1), 'budget_s': finite(m.budget_s, 1), 'message': m.message,
            'tasks': [{'id': t.id, 'name': t.name, 'tier': t.tier, 'state': t.state, 'detail': t.detail} for t in m.tasks]}


def camera_info(m) -> Dict[str, float]:
    return {'width': float(m.width), 'height': float(m.height), 'fx': float(m.k[0]) or None, 'cx': float(m.k[2])}


# ---------------------------------------------------------------------- hold view (T-413)
LOCK_NAMES = {0: 'UNLOCKED', 1: 'LOCKED', 2: 'TURNING'}
FEATURE_STATES = ('unavailable', 'stopped', 'idle', 'starting', 'active', 'stopping', 'failed')


def _deg(rad, digits=1):
    v = finite(rad)
    return None if v is None else round(math.degrees(v), digits)


def navigation(m) -> Dict[str, Any]:
    """asv_interfaces/NavigationStatus: the position and heading in use, and from which sensors."""
    def srcs(lst):
        return [{'name': s.name, 'quality': int(s.quality), 'reason': s.reason, 'age_s': finite(s.age_s, 1),
                 'healthy_s': finite(s.healthy_s, 0)} for s in lst]
    return {'level': int(m.level), 'message': m.message,
            'lat': finite(m.latitude_deg, 9) if m.position_ok else None, 'lon': finite(m.longitude_deg, 9) if m.position_ok else None,
            'sig': finite(m.position_stddev_m, 2), 'hdg': finite(m.heading_deg, 2) if m.heading_ok else None,
            'hdg_sd': finite(m.heading_stddev_deg, 2), 'sog': finite(m.speed_mps, 2), 'cog': finite(m.course_deg, 1),
            'pos_src': m.position_source, 'hdg_src': m.heading_source,
            'pos_sel': m.position_selected, 'hdg_sel': m.heading_selected,
            'pos_fallback': bool(m.position_fallback), 'hdg_fallback': bool(m.heading_fallback),
            'pos_diff': finite(m.position_difference_m, 1), 'hdg_diff': finite(m.heading_difference_deg, 1),
            'pos': srcs(m.position_sources), 'hdgs': srcs(m.heading_sources)}


def odometry(m) -> Dict[str, Any]:
    """nav_msgs/Odometry (/odometry/local): odom frame x east, y north (ENU), yaw ENU."""
    p, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
    yaw = quat_to_rpy(q.x, q.y, q.z, q.w)[2]
    x, y = finite(p.x, 3), finite(p.y, 3)
    return {'x': x, 'y': y, 'yaw': finite(yaw, 4), 'u': finite(tw.linear.x, 3), 'v': finite(tw.linear.y, 3),
            'r': finite(tw.angular.z, 4), 'frame': m.header.frame_id,
            'e': x, 'n': y, 'yaw_deg': round(compass_deg(yaw), 1)}


def guidance_status(m) -> Dict[str, Any]:
    t = m.target
    return {'mode': m.mode, 'goal_id': m.goal_id, 'lock': LOCK_NAMES.get(int(m.heading_lock), str(m.heading_lock)),
            'lock_heading': finite(m.lock_heading, 4), 'lock_reason': m.lock_reason,
            'position_error': finite(m.position_error, 3), 'heading_error_deg': _deg(m.heading_error),
            'margin': finite(m.margin, 2), 'inside': bool(m.inside_margin), 'overpowered': bool(m.overpowered),
            'max_excursion': finite(m.max_excursion, 2), 'excursions': int(m.excursions),
            'time_outside': finite(m.time_outside, 1),
            'target': {'x': finite(t.x, 3), 'y': finite(t.y, 3), 'yaw': finite(t.theta, 4)},
            'hold_position': bool(m.hold_position), 'hold_heading': bool(m.hold_heading),
            'segment': int(m.segment), 'remaining': finite(m.remaining, 1), 'cross_track': finite(m.cross_track, 2),
            'speed_ref': finite(m.speed_ref, 2)}


def control_status(m) -> Dict[str, Any]:
    d = m.disturbance
    return {'mode': m.mode, 'source': m.reference_source, 'position_error': finite(m.position_error_m, 3),
            'heading_error_deg': _deg(m.heading_error_rad), 'disturbance': [finite(d.x, 1), finite(d.y, 1), finite(d.z, 2)],
            'thrust_used': finite(m.thrust_used, 3), 'saturated': bool(m.saturated), 'stale': bool(m.reference_stale),
            'locked': bool(m.heading_locked), 'wave_filter': m.wave_filter, 'shadow': bool(m.shadow)}


def control_command(m) -> Dict[str, Any]:
    w = m.wrench
    return {'surge': finite(m.surge, 3), 'sway': finite(m.sway, 3), 'yaw': finite(m.yaw, 3),
            'wrench': [finite(w.x, 1), finite(w.y, 1), finite(w.z, 2)], 'saturated': bool(m.saturated),
            'shadow': bool(m.shadow), 'source': m.source}


def gate_status(m) -> Dict[str, Any]:
    """asv_interfaces/GateStatus (/control/gate/status, T-203). `active` (engaged) locks the console
    in competition mode; the reason says why it is not, or why it is sending neutral."""
    return {'active': int(m.state) == 2, 'state': ('IDLE', 'ENGAGING', 'ENGAGED')[int(m.state)], 'reason': m.reason,
            'source': m.source or ('neutral' if m.neutral else ''), 'latched': False, 'practice': bool(m.practice),
            'switch': int(m.switch_state)}


def auto_hold_status(m) -> Dict[str, Any]:
    return {'enabled': bool(m.enabled), 'engaged': bool(m.engaged), 'state': m.state, 'reason': m.reason,
            'holding': bool(m.holding), 'yielded_to': list(m.yielded_to)}


def features(m) -> Dict[str, Any]:
    """asv_interfaces/FeatureStateArray (/system/features)."""
    items = {}
    for f in m.features:
        st = int(f.state)
        items[f.name] = {'id': f.id, 'state': FEATURE_STATES[st] if 0 <= st < len(FEATURE_STATES) else str(st),
                         'status': f.status, 'reason': f.reason, 'holders': list(f.holders), 'health': int(f.health)}
    return {'profile': m.profile, 'items': items}
