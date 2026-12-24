"""ArduPilot link baseline: what must be set on the Pixhawk for the Jetson link, and checks.

The baseline lives in asv_bringup/config/boat/ardupilot_link.yaml (part of the T-201
ArduPilot baseline). This module turns it into a list of parameter values with the names
the connected firmware uses, compares it with what the Pixhawk reports, and adds the
read-only hazard checks (things the link depends on that T-201 owns).

Names changed in ArduPilot 4.7 (ardupilot.org "Parameter Name Changes"):
    SYSID_THISMAV -> MAV_SYSID,  SYSID_MYGCS -> MAV_GCS_SYSID,  SRn_* -> MAV(n+1)_*,
    SYSID_ENFORCE -> MAV_OPTIONS bit 0.  NET_*, RC_*, FS_* and RCMAP_* are unchanged.
"""

import ipaddress
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from .report import FAIL, INFO, PASS, WARN, Check

# new name (4.7+) -> old name (4.5/4.6)
RENAMED_47 = {
    'MAV_SYSID': 'SYSID_THISMAV',
    'MAV_GCS_SYSID': 'SYSID_MYGCS',
    'MAV_OPTIONS': 'SYSID_ENFORCE',   # bit 0 of MAV_OPTIONS == SYSID_ENFORCE 1
}

LINK_TYPES = ('usb', 'eth', 'serial')
NET_MIN_VERSION = (4, 5)     # ArduPilot networking framework
NEW_NAMES_VERSION = (4, 7)


def name_for(name: str, version: Optional[Tuple[int, int]]) -> str:
    """The parameter name the firmware of `version` (major, minor) uses; None = assume new."""
    if version is not None and tuple(version[:2]) < NEW_NAMES_VERSION and name in RENAMED_47:
        return RENAMED_47[name]
    return name


def candidates(name: str) -> List[str]:
    """Both spellings, newest first: for reading when the firmware version is unknown."""
    return [name, RENAMED_47[name]] if name in RENAMED_47 else [name]


@dataclass
class Setting:
    name: str                      # 4.7+ name
    value: float
    reboot: bool = False           # takes effect only after a reboot
    why: str = ''
    tolerance: float = 0.0         # float params: |value - want| <= tolerance passes
    transport: str = 'eth'         # 'eth' | 'serial' | 'all': only checked/applied for this transport
    requires: Optional[str] = None  # another parameter that must exist first (NET_P1_* after NET_P1_TYPE)
    board_only: bool = False       # exists on boards with an Ethernet MAC, not in SITL (host sockets)


@dataclass
class Hazard:
    """A read-only check: the link relies on it but another task (T-201) sets it."""
    name: str
    level: str                     # WARN or FAIL when violated
    kind: str                      # 'range' | 'nonzero' | 'bits_clear' | 'equals'
    arg: Any = None
    why: str = ''


@dataclass
class Baseline:
    pixhawk_ip: str
    jetson_ip: str
    netmask_bits: int
    mavros_port: int
    tools_port: int
    settings: List[Setting] = field(default_factory=list)
    hazards: List[Hazard] = field(default_factory=list)
    serial_device_param: str = 'SERIAL2'
    # The link the boat uses (section `link:` of the YAML; C-020): usb | eth | serial
    link_type: str = 'eth'
    usb_device: str = '/dev/asv/pixhawk'
    serial_device: str = '/dev/ttyTHS1'
    serial_baud: int = 921600
    mavros_tools_port: int = 14561   # MAVROS GCS endpoint on 127.0.0.1 for the probe (usb/serial links)

    def for_transport(self, transport: str) -> List[Setting]:
        t = 'eth' if transport in ('eth', 'udp') else transport
        return [s for s in self.settings if s.transport in ('all', t)]


def _ip_settings(prefix: str, ip: str, why: str, transport='eth', requires=None, board_only=False) -> List[Setting]:
    octets = ipaddress.IPv4Address(ip).packed
    return [Setting('%s%d' % (prefix, i), float(o), True, why, transport=transport, requires=requires,
                    board_only=board_only) for i, o in enumerate(octets)]


def baseline_from_dict(d: Dict[str, Any]) -> Baseline:
    """Build the baseline from the YAML document (already parsed)."""
    net = d['network']
    ids = d.get('ids', {})
    b = Baseline(pixhawk_ip=net['pixhawk_ip'], jetson_ip=net['jetson_ip'],
                 netmask_bits=int(net.get('netmask_bits', 24)), mavros_port=int(net['mavros_port']),
                 tools_port=int(net['tools_port']))
    link = d.get('link', {}) or {}
    b.link_type = str(link.get('type', 'eth'))
    if b.link_type not in LINK_TYPES:
        raise ValueError("link.type must be one of %s, not '%s'" % ('/'.join(LINK_TYPES), b.link_type))
    b.usb_device = str(link.get('usb_device', b.usb_device))
    b.serial_device = str(link.get('serial_device', b.serial_device))
    b.serial_baud = int(link.get('serial_baud', b.serial_baud))
    b.mavros_tools_port = int(link.get('mavros_tools_port', b.mavros_tools_port))
    if ipaddress.IPv4Network('%s/%d' % (b.pixhawk_ip, b.netmask_bits), strict=False) != \
            ipaddress.IPv4Network('%s/%d' % (b.jetson_ip, b.netmask_bits), strict=False):
        raise ValueError('pixhawk_ip %s and jetson_ip %s are not on one /%d subnet'
                         % (b.pixhawk_ip, b.jetson_ip, b.netmask_bits))
    S = Setting
    b.settings += [
        S('NET_ENABLE', 1, True, 'networking on (ArduPilot >= 4.5); NET_ parameters appear after a reboot'),
        S('NET_DHCP', 0, True, 'fixed address: the boat network has no DHCP server', requires='NET_ENABLE',
          board_only=True),
    ]
    b.settings += _ip_settings('NET_IPADDR', b.pixhawk_ip, 'Pixhawk address on the boat Ethernet',
                               requires='NET_ENABLE', board_only=True)
    b.settings += [S('NET_NETMASK', b.netmask_bits, True, 'subnet', requires='NET_ENABLE', board_only=True)]
    b.settings += [
        S('NET_P1_TYPE', 1, True, 'port 1 = UDP client: the Pixhawk sends to the Jetson unasked (MAVROS)',
          requires='NET_ENABLE'),
        S('NET_P1_PROTOCOL', 2, True, 'MAVLink2', requires='NET_P1_TYPE'),
        S('NET_P1_PORT', b.mavros_port, True, 'Jetson UDP port MAVROS listens on', requires='NET_P1_TYPE'),
    ]
    b.settings += _ip_settings('NET_P1_IP', b.jetson_ip, 'destination: the Jetson', requires='NET_P1_TYPE')
    b.settings += [
        S('NET_P2_TYPE', 2, True, 'port 2 = UDP server: bench tools (probe, a ground station) connect here '
          'while MAVROS holds port 1', requires='NET_ENABLE'),
        S('NET_P2_PROTOCOL', 2, True, 'MAVLink2', requires='NET_P2_TYPE'),
        S('NET_P2_PORT', b.tools_port, True, 'Pixhawk UDP port the tools send to', requires='NET_P2_TYPE'),
    ]
    b.settings += _ip_settings('NET_P2_IP', '0.0.0.0', 'server: listen on the Pixhawk address',
                               requires='NET_P2_TYPE')
    b.settings += [
        S('SERIAL0_PROTOCOL', 2, True, 'USB port speaks MAVLink2 (ArduPilot default)', transport='usb'),
    ]
    gcs = int(ids.get('jetson_sysid', 245))
    b.settings += [
        S('MAV_SYSID', int(ids.get('vehicle_sysid', 1)), False, 'vehicle system id', transport='all'),
        S('MAV_GCS_SYSID', gcs, False, 'RC overrides accepted only from this system: the Jetson', transport='all'),
    ]
    for item in d.get('settings', []):
        b.settings.append(Setting(item['name'], float(item['value']), bool(item.get('reboot', False)),
                                  item.get('why', ''), float(item.get('tolerance', 0.0)),
                                  item.get('transport', 'all'), item.get('requires')))
    for item in d.get('hazards', []):
        b.hazards.append(Hazard(item['name'], item.get('level', WARN), item['kind'], item.get('arg'),
                                item.get('why', '')))
    return b


def load_baseline(path: str) -> Baseline:
    import yaml  # only the loader needs PyYAML
    with open(path, encoding='utf-8') as f:
        return baseline_from_dict(yaml.safe_load(f))


def _close(a: float, b: float, tol: float) -> bool:
    return abs(float(a) - float(b)) <= max(tol, 1e-6 * max(1.0, abs(float(b))))


def compare(baseline: Baseline, values: Dict[str, float], transport: str,
            version: Optional[Tuple[int, int]] = None, sitl: bool = False) -> Tuple[List[Check], List[Setting]]:
    """Compare Pixhawk values (keyed by the names the firmware uses) with the baseline.

    Returns (checks, to_write): to_write are the settings that differ and can be written now
    (a setting whose `requires` parameter does not exist yet waits for the reboot that makes it
    appear)."""
    checks, to_write = [], []
    for s in baseline.for_transport(transport):
        fw_name = name_for(s.name, version)
        have = values.get(fw_name)
        if have is None:
            if s.board_only and sitl:
                checks.append(Check('param ' + fw_name, INFO, 'not in SITL (host sockets, no IP stack)', ''))
                continue
            if s.requires:
                # ArduPilot shows NET_P1_* only after NET_P1_TYPE is set and the board rebooted:
                # a missing child is the expected state until then, not a fault.
                req = name_for(s.requires, version)
                parent = next((p for p in baseline.settings if p.name == s.requires), None)
                parent_ok = req in values and parent is not None and _close(values[req], parent.value, parent.tolerance)
                state = 'reboot pending (%s is set)' % req if parent_ok else 'appears after %s is set and the Pixhawk rebooted' % req
                checks.append(Check('param ' + fw_name, WARN, 'not present: ' + state, 'expected %g' % s.value))
                continue
            checks.append(Check('param ' + fw_name, FAIL, 'missing from this firmware', 'expected %g' % s.value))
            continue
        if _close(have, s.value, s.tolerance):
            checks.append(Check('param ' + fw_name, PASS, '%g' % have, s.why))
        else:
            checks.append(Check('param ' + fw_name, FAIL, '%g, want %g%s' % (have, s.value, ' (reboot after)' if s.reboot else ''), s.why))
            to_write.append(s)
    return checks, to_write


def check_hazards(baseline: Baseline, values: Dict[str, float], version=None) -> List[Check]:
    out = []
    for h in baseline.hazards:
        n = name_for(h.name, version)
        v = values.get(n)
        if v is None:
            out.append(Check('hazard ' + n, WARN, 'not read', h.why))
            continue
        ok = True
        if h.kind == 'range':
            lo, hi = h.arg
            ok = lo <= v <= hi
        elif h.kind == 'nonzero':
            ok = v != 0
        elif h.kind == 'equals':
            ok = _close(v, h.arg, 0.0)
        elif h.kind == 'bits_clear':
            mask = 0
            for bit in h.arg:
                mask |= 1 << int(bit)
            ok = (int(v) & mask) == 0
        else:
            raise ValueError('unknown hazard kind %s' % h.kind)
        out.append(Check('hazard ' + n, PASS if ok else h.level, '%g' % v, h.why))
    return out


def override_time_meaning(v: float) -> str:
    """RC_OVERRIDE_TIME semantics (RC_Channel.cpp has_override): easy to get wrong."""
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return 'unknown'
    if v == 0:
        return 'overrides DISABLED (0 = refuse every override)'
    if v < 0:
        return 'overrides NEVER time out (-1): a dead Jetson keeps the last command'
    return 'overrides time out %.2f s after the last one' % v


def params_to_read(baseline: Baseline, transport: str, extra: List[str], version=None) -> List[str]:
    names = [name_for(s.name, version) for s in baseline.for_transport(transport)]
    names += [name_for(h.name, version) for h in baseline.hazards]
    names += [name_for(n, version) for n in extra]
    seen, out = set(), []
    for n in names:
        if n not in seen:
            seen.add(n)
            out.append(n)
    return out
