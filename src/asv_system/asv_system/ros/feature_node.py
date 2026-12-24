"""FeatureNode: the base class of every on-demand feature node (D-022).

A feature node is a ROS 2 managed (lifecycle) node with four hooks:

    class BlobDetector(FeatureNode):
        def setup(self):        # configure: parameters, heavy one-time work (load a model)
            self.thresh = self.declare_parameter('threshold', 0.4).value
            self.pub = self.create_publisher(DetectionArray, '/perception/blobs', 10)
        def start(self):        # activate: inputs and timers, created with the helpers below
            self.active_subscription(Image, '/oak/rgb/image_rect', self.on_image, 1)
        def stop(self):         # deactivate: anything start() did besides the helpers
            pass
        def teardown(self):     # cleanup: free what setup() allocated
            pass

Rules the base enforces:
- **Inactive costs nothing.** Subscriptions and timers made with `active_subscription` /
  `active_timer` exist only while ACTIVE and are destroyed on deactivate, so an idle feature
  receives no messages and runs no callbacks.
- **Health is reported.** OK on activation (start() may lower it), then every second while
  active on /system/health; `report()` sends a change at once. The feature manager trusts a
  feature only once it has reported, and restarts it when it reports FAILED.
  A node whose readiness depends on inputs sets `self.reports_readiness = True` in setup():
  it then starts UNKNOWN ("starting") and says OK itself once its inputs arrive, and a FAILED
  report in its first `startup_grace_s` (1 s) is held back as UNKNOWN, so the manager waits
  for the first messages instead of refusing the feature.
- **A hook that raises fails the transition**, with the exception text as the reason the
  manager and the console show.
"""
import traceback
from typing import Any, Callable, List, Optional, Tuple

from asv_interfaces.msg import Health
from diagnostic_msgs.msg import KeyValue
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn

from .events import EventLog
from .qos import HEALTH_QOS, TOPIC_HEALTH

OK, DEGRADED, FAILED, UNKNOWN = Health.OK, Health.DEGRADED, Health.FAILED, Health.UNKNOWN


class FeatureNode(LifecycleNode):

    def __init__(self, node_name: str, **kwargs: Any):
        super().__init__(node_name, **kwargs)
        self._fn_health_pub = self.create_publisher(Health, TOPIC_HEALTH, HEALTH_QOS)
        self.events = EventLog(self)
        self._fn_active: List[Tuple[str, Any]] = []
        self._fn_health_timer = None
        self._fn_level, self._fn_message, self._fn_values = UNKNOWN, 'not configured', {}
        self.reports_readiness = False
        self.startup_grace_s = 1.0
        self._fn_active_since = None

    # ------------------------------------------------------------------ hooks (override)
    def setup(self) -> None:
        """configure: declare parameters, create publishers, load models. Raise to refuse."""

    def start(self) -> None:
        """activate: create inputs and timers with active_subscription / active_timer."""

    def stop(self) -> None:
        """deactivate: undo what start() did besides the helpers (they are removed for you)."""

    def teardown(self) -> None:
        """cleanup: free what setup() allocated."""

    # ------------------------------------------------------------------ helpers
    def active_subscription(self, msg_type, topic: str, callback: Callable, qos, **kw):
        sub = self.create_subscription(msg_type, topic, callback, qos, **kw)
        self._fn_active.append(('sub', sub))
        return sub

    def active_timer(self, period_s: float, callback: Callable, **kw):
        t = self.create_timer(period_s, callback, **kw)
        self._fn_active.append(('timer', t))
        return t

    def report(self, level: int, message: str = '', **values: Any) -> None:
        """Set this node's health; published at once if it changed, and every second."""
        if level == FAILED and self._fn_active_since is not None and \
                (self.get_clock().now() - self._fn_active_since).nanoseconds * 1e-9 < self.startup_grace_s:
            level, message = UNKNOWN, 'starting: ' + message
        changed = (level, message) != (self._fn_level, self._fn_message)
        self._fn_level, self._fn_message, self._fn_values = int(level), message, values
        if changed:
            self._fn_publish_health()

    @property
    def health(self) -> Tuple[int, str]:
        return self._fn_level, self._fn_message

    def _fn_publish_health(self) -> None:
        m = Health()
        m.header.stamp = self.get_clock().now().to_msg()
        m.node = self.get_fully_qualified_name()
        m.level, m.message = self._fn_level, self._fn_message
        m.values = [KeyValue(key=str(k), value=str(v)) for k, v in self._fn_values.items()]
        self._fn_health_pub.publish(m)

    def _fn_drop_active(self) -> None:
        for kind, ent in reversed(self._fn_active):
            (self.destroy_subscription if kind == 'sub' else self.destroy_timer)(ent)
        self._fn_active.clear()

    def _fn_run(self, hook: Callable[[], None], what: str) -> Optional[str]:
        try:
            hook()
            return None
        except Exception as e:      # noqa: BLE001  any error refuses the transition, with the reason
            self.get_logger().error(f'{what} failed: {e}\n{traceback.format_exc()}')
            return f'{type(e).__name__}: {e}'

    # ------------------------------------------------------------------ lifecycle callbacks
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        err = self._fn_run(self.setup, 'setup')
        if err:
            self.report(FAILED, f'setup: {err}')
            return TransitionCallbackReturn.FAILURE
        self._fn_level, self._fn_message = UNKNOWN, 'inactive'
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self._fn_active_since = self.get_clock().now()
        if self.reports_readiness:
            self._fn_level, self._fn_message, self._fn_values = UNKNOWN, 'starting', {}
        else:
            self._fn_level, self._fn_message, self._fn_values = OK, 'active', {}
        err = self._fn_run(self.start, 'start')
        if err:
            self._fn_drop_active()
            self.report(FAILED, f'start: {err}')
            return TransitionCallbackReturn.FAILURE
        self._fn_health_timer = self.create_timer(1.0, self._fn_publish_health)
        self._fn_publish_health()
        return super().on_activate(state)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        err = self._fn_run(self.stop, 'stop')
        self._fn_drop_active()
        self._fn_active_since = None
        if self._fn_health_timer is not None:
            self.destroy_timer(self._fn_health_timer)
            self._fn_health_timer = None
        self.report(UNKNOWN, 'inactive')
        if err:
            return TransitionCallbackReturn.FAILURE
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        err = self._fn_run(self.teardown, 'teardown')
        self._fn_level, self._fn_message = UNKNOWN, 'not configured'
        return TransitionCallbackReturn.FAILURE if err else TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self._fn_drop_active()
        self._fn_run(self.teardown, 'teardown')
        return TransitionCallbackReturn.SUCCESS

    def on_error(self, state: State) -> TransitionCallbackReturn:
        self._fn_drop_active()
        self.report(FAILED, 'lifecycle error')
        return TransitionCallbackReturn.SUCCESS     # back to unconfigured: the manager may retry
