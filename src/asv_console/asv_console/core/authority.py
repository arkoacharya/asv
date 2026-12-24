"""Authority: who may change what, and when nobody may change anything.

ROS-free. Every operation from a browser passes `Authority.may()` on the boat, whatever the
page showed; the page only mirrors the answer. Three rules:

1. ONE OPERATOR AT A TIME. Any number of browsers may watch. Changing anything needs the
   control lease, held by one browser and renewed every few seconds; a closed laptop loses
   it in `lease_s`. Another browser takes over only on purpose ("take control"), and the
   takeover is logged, so two laptops cannot fight over a parameter.

2. RUN LOCK. RoboBoat handbook 5.3: "The vehicle cannot send or receive any control
   information while in autonomous mode (to and from Operators Control Station)." In
   competition mode, while the boat is autonomous (mission running or the actuator gate
   active), every operation that reaches the boat is refused, the abort included: stopping
   the boat is the RC takeover switch and the wireless e-stop, which are hardware and never
   depend on this console. Competition mode cannot be switched off during a run.
   In practice mode the operator may abort and tune during a run (logged).

3. THE CONSOLE NEVER STEERS. There is no thruster, setpoint or joystick operation (only the
   actuator gate writes /mavros/rc/override, conventions section 8). Manual driving is the
   RC transmitter's job (handbook 5.3: driving through a laptop is strongly discouraged).
   It may ask the boat to hold where it is, as a mission task does (C-022, core/hold.py):
   a station_keep lease and one hold goal; guidance holds, the console sends no thrust.

Every decision, allowed or refused, goes to the audit log.
"""
import io
import json
import os
import secrets
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Tuple

# Operation classes
READ = 'read'          # no lease, never locked: looking at things
LEASE = 'lease'        # take/renew/release the lease itself
OPERATE = 'operate'    # changes something on the boat: lease, refused in run lock
ABORT = 'abort'        # stops the mission: lease; in practice mode allowed during a run
SHORE = 'shore'        # stays in the console (notes, checklist ticks): lease, allowed in run lock


@dataclass
class Lease:
    client: str
    name: str
    since: float
    renewed: float
    id: str = ''          # shown to every browser; the holder recognises its own lease by it.
                          # Operations are authorised by the client id, which is never broadcast.


class Authority:

    def __init__(self, lease_s: float = 10.0, competition_mode: bool = False,
                 clock: Callable[[], float] = time.monotonic):
        self.lease_s = lease_s
        self.competition_mode = competition_mode
        self.clock = clock
        self._lock = threading.Lock()
        self._lease: Optional[Lease] = None
        self.autonomous = False
        self.autonomous_why = ''

    # ------------------------------------------------------------------ lease
    def holder(self) -> Optional[Lease]:
        with self._lock:
            return self._valid()

    def _valid(self) -> Optional[Lease]:
        if self._lease and self.clock() - self._lease.renewed > self.lease_s:
            self._lease = None
        return self._lease

    def take(self, client: str, name: str, force: bool = False) -> Tuple[bool, str]:
        with self._lock:
            cur = self._valid()
            if cur and cur.client != client and not force:
                return False, f'{cur.name} has control; take over on purpose to continue'
            prev = cur.name if cur and cur.client != client else ''
            now = self.clock()
            self._lease = Lease(client, name or 'operator', now, now, secrets.token_hex(6))
            return True, f'control taken from {prev}' if prev else 'you have control'

    def renew(self, client: str) -> Tuple[bool, str]:
        with self._lock:
            cur = self._valid()
            if not cur or cur.client != client:
                return False, 'you do not have control'
            cur.renewed = self.clock()
            return True, ''

    def release(self, client: str) -> Tuple[bool, str]:
        with self._lock:
            cur = self._valid()
            if cur and cur.client == client:
                self._lease = None
                return True, 'control released'
            return False, 'you do not have control'

    # ------------------------------------------------------------------ run lock
    def set_autonomous(self, on: bool, why: str = '') -> None:
        with self._lock:
            self.autonomous = bool(on)
            self.autonomous_why = why if on else ''

    @property
    def run_lock(self) -> bool:
        return self.competition_mode and self.autonomous

    def set_competition_mode(self, on: bool) -> Tuple[bool, str]:
        with self._lock:
            if not on and self.competition_mode and self.autonomous:
                return False, 'competition mode cannot be switched off while the boat is autonomous'
            self.competition_mode = bool(on)
            return True, 'competition mode ' + ('on: no commands reach the boat during a run' if on else 'off (practice)')

    # ------------------------------------------------------------------ the gate
    def may(self, op_class: str, client: str) -> Tuple[bool, str]:
        if op_class == READ:
            return True, ''
        with self._lock:
            cur = self._valid()
            if op_class == LEASE:
                return True, ''
            if not cur or cur.client != client:
                who = f' ({cur.name} has it)' if cur else ''
                return False, 'take control first' + who
            if op_class == SHORE:
                return True, ''
            if self.competition_mode and self.autonomous:
                return False, ('RUN LOCK: the boat is autonomous (' + (self.autonomous_why or 'run active') +
                               '). Handbook 5.3 forbids control traffic during a run. To stop the boat use '
                               'the RC takeover switch or the wireless e-stop.')
            return True, ''

    def state(self, client: Optional[str] = None) -> Dict[str, Any]:
        with self._lock:
            cur = self._valid()
            return {'holder': cur.name if cur else None, 'lease_id': cur.id if cur else None,
                    'mine': bool(cur and client and cur.client == client),
                    'lease_s': self.lease_s,
                    'competition_mode': self.competition_mode,
                    'autonomous': self.autonomous, 'autonomous_why': self.autonomous_why,
                    'run_lock': self.competition_mode and self.autonomous}


class AuditLog:
    """Every operation and its outcome: a JSON-lines file on the boat plus a ring for the page."""

    def __init__(self, path: Optional[str], capacity: int = 500):
        self.path = path
        self.ring: deque = deque(maxlen=capacity)
        self._lock = threading.Lock()
        self.error = ''
        if path:
            try:
                os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            except OSError as e:
                self.error = str(e)

    def write(self, who: str, op: str, args: Dict[str, Any], ok: bool, msg: str) -> Dict[str, Any]:
        rec = {'t': time.time(), 'who': who, 'op': op, 'args': _brief(args), 'ok': bool(ok), 'msg': msg}
        with self._lock:
            self.ring.append(rec)
            if self.path:
                try:
                    with io.open(self.path, 'a', encoding='utf-8') as f:
                        f.write(json.dumps(rec, default=str) + '\n')
                except OSError as e:
                    self.error = str(e)
        return rec

    def recent(self, n: int = 200) -> List[Dict[str, Any]]:
        with self._lock:
            return list(self.ring)[-n:]


def _brief(args: Dict[str, Any], limit: int = 400) -> Dict[str, Any]:
    out = {}
    for k, v in (args or {}).items():
        if k == 'client':
            continue
        s = json.dumps(v, default=str)
        out[k] = v if len(s) <= limit else s[:limit] + '…'
    return out
