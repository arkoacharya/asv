"""The feature manager's hands: lifecycle transitions over ROS services (core.manager.Driver).

Called from the manager's worker threads, never from the executor's own callback, and waits
on futures with a timeout (the node is spun by a multi-threaded executor elsewhere).
"""
import threading
from typing import Dict, Set, Tuple

from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.callback_groups import ReentrantCallbackGroup

from ..core import manager as M

_PRIMARY = {State.PRIMARY_STATE_UNCONFIGURED: M.L_UNCONFIGURED, State.PRIMARY_STATE_INACTIVE: M.L_INACTIVE,
            State.PRIMARY_STATE_ACTIVE: M.L_ACTIVE, State.PRIMARY_STATE_FINALIZED: M.L_FINALIZED}
_TRANSITIONS = {'configure': Transition.TRANSITION_CONFIGURE, 'activate': Transition.TRANSITION_ACTIVATE,
                'deactivate': Transition.TRANSITION_DEACTIVATE, 'cleanup': Transition.TRANSITION_CLEANUP}


class RosLifecycleDriver:

    def __init__(self, node, service_timeout_s: float = 1.0):
        self.node = node
        self.timeout = service_timeout_s
        self.cb = ReentrantCallbackGroup()
        self._get: Dict[str, object] = {}
        self._change: Dict[str, object] = {}
        self._lock = threading.Lock()

    def _clients(self, name: str):
        with self._lock:
            if name not in self._get:
                self._get[name] = self.node.create_client(GetState, f'{name}/get_state', callback_group=self.cb)
                self._change[name] = self.node.create_client(ChangeState, f'{name}/change_state',
                                                             callback_group=self.cb)
            return self._get[name], self._change[name]

    def _call(self, client, request, timeout_s: float):
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=min(timeout_s, 0.5)):
            return None
        done = threading.Event()
        fut = client.call_async(request)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            fut.cancel()
            return None
        return fut.result()

    def lifecycle_state(self, node: str) -> str:
        get, _ = self._clients(node)
        r = self._call(get, GetState.Request(), self.timeout)
        if r is None:
            return M.L_MISSING
        return _PRIMARY.get(r.current_state.id, M.L_TRANSITIONING)

    def transition(self, node: str, transition: str, timeout_s: float) -> Tuple[bool, str]:
        _, change = self._clients(node)
        req = ChangeState.Request()
        req.transition.id = _TRANSITIONS[transition]
        r = self._call(change, req, max(timeout_s, 0.2))
        if r is None:
            return False, f'no answer within {timeout_s:.1f} s'
        if not r.success:
            return False, 'the node refused (its log says why; health on /system/health)'
        return True, ''

    def present(self, node: str) -> bool:
        names: Set[str] = set()
        for n, ns in self.node.get_node_names_and_namespaces():
            names.add((ns.rstrip('/') + '/' + n) if ns != '/' else '/' + n)
        return node in names
