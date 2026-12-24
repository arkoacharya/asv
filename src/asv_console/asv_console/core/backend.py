"""Backend: what the console needs from the boat. Two implementations:

  ros/ros_backend.py   the real boat (ROS 2): subscriptions, parameter services, actions
  core/sim.py          a simulated boat with no ROS at all, for laptops, demos and tests

The console application (app.py) only ever talks to this interface, so every view, verdict
and safety rule is exercised identically against both.

Threading: telemetry is pushed by the backend into `app.telemetry` from its own threads;
the methods below are called from the console's request threads and must not block for more
than their timeout.
"""
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from .params import ParamRow


class Frame:
    """One camera image as the backend holds it."""
    __slots__ = ('seq', 'stamp_ns', 'bgr')

    def __init__(self, seq: int, stamp_ns: int, bgr: np.ndarray):
        self.seq, self.stamp_ns, self.bgr = seq, stamp_ns, bgr


class Backend:
    name = 'backend'
    simulated = False

    def start(self, app) -> None:
        """Begin pushing telemetry into app.telemetry and log lines through app.log()."""
        raise NotImplementedError

    def stop(self) -> None:
        pass

    def now_ns(self) -> int:
        raise NotImplementedError

    # ---------------------------------------------------------------- graph and parameters
    def graph_nodes(self) -> List[str]:
        raise NotImplementedError

    def param_list(self, node: str, timeout: float = 3.0) -> Tuple[bool, str, List[ParamRow]]:
        raise NotImplementedError

    def param_set(self, node: str, values: Dict[str, Any], timeout: float = 3.0) -> List[Dict[str, Any]]:
        """[{name, ok, reason}] in the order given; the node itself has the last word."""
        raise NotImplementedError

    # ---------------------------------------------------------------- camera
    def colour(self) -> Optional[Frame]:
        raise NotImplementedError

    def depth_mm(self) -> Optional[Frame]:
        raise NotImplementedError

    def image_status(self, kind: str) -> str:
        """Why there is no picture (or which topic it comes from); '' when not known."""
        return ''

    def image_lease(self, kind: str) -> None:
        """A browser is looking at `kind` (colour | depth): keep that subscription alive."""

    def video_packets(self, callback) -> Tuple[bool, str]:
        """Deliver the camera's own encoded packets (H.265 in the boat mode) to
        callback(data: bytes, keyframe: bool, stamp_ns: int, encoding: str), or stop with None.
        (ok, which topic or why not)."""
        return False, 'no encoded camera stream in this backend'

    def camera_restart(self, node: str, timeout: float = 30.0) -> Tuple[bool, str]:
        return False, 'not supported by this backend'

    # ---------------------------------------------------------------- mission executive
    def mission_ready(self) -> bool:
        return False

    def mission_start(self, goal: Dict[str, Any]) -> Tuple[bool, str]:
        return False, 'no mission executive'

    def mission_abort(self) -> Tuple[bool, str]:
        return False, 'no mission executive'

    def mission_release(self) -> Tuple[bool, str]:
        return False, 'no mission executive'

    # ---------------------------------------------------------------- hold (T-413, C-022)
    def hold_port(self):
        """A core.hold.HoldPort for the console's Hold buttons, or None if this backend cannot hold."""
        return None

    def auto_hold_set(self, on: bool) -> Tuple[bool, str]:
        return False, 'no auto-hold in this backend'

    def push_ready(self) -> Tuple[bool, str]:
        """(can the console push the boat, why not): only a simulated boat can be pushed."""
        return False, 'only a simulated boat can be pushed from the console: push the real one by hand'

    def push(self, fx: float, fy: float, mz: float, seconds: float) -> Tuple[bool, str]:
        """A hand push on the simulated boat: world force [N] east, north, yaw moment [N m]."""
        return False, 'only a simulated boat can be pushed from the console'

    # ---------------------------------------------------------------- vehicle panel (T-414)
    def vehicle_port(self, url: str = 'auto'):
        """A VehiclePort to the autopilot for the Vehicle panel (core/vehicle.py), not started;
        None if this backend has none. Raise with the reason if it cannot be made."""
        return None

    def sim_rc(self, channel: int, pwm: int) -> Tuple[bool, str]:
        return False, 'only the simulator has a pretend transmitter'

    # ---------------------------------------------------------------- misc
    def info(self) -> Dict[str, Any]:
        return {'name': self.name, 'simulated': self.simulated}
