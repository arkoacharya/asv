"""feature_manager: activates features only while a task holds a lease on them (D-022).

Services: /system/features/acquire | renew | release (asv_interfaces/srv)
Topics:   /system/features (FeatureStateArray, latched), /system/events (Event)
Listens:  /system/health (Health from every FeatureNode)
Params:   registry_file (default: asv_bringup/config/features.yaml), profile (boat | bench | sim),
          tick_hz (4), publish_hz (1)
"""
import os
import threading
import time

import rclpy
from asv_interfaces.msg import FeatureState, FeatureStateArray, Health
from asv_interfaces.srv import AcquireFeatures, ReleaseFeatures, RenewLease
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool

from ..core.manager import FeatureManagerCore
from ..core.registry import PROFILE_MIN_STATUS, load
from .events import EventLog
from .lifecycle_driver import RosLifecycleDriver
from .qos import (FEATURES_QOS, HEALTH_QOS, SRV_ACQUIRE, SRV_RELEASE, SRV_RENEW, TOPIC_ENGAGED, TOPIC_FEATURES,
                  TOPIC_HEALTH)


def default_registry() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('asv_bringup'), 'config', 'features.yaml')
    except Exception:   # noqa: BLE001  (not installed: running from the source tree)
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.normpath(os.path.join(here, '..', '..', '..', 'asv_bringup', 'config', 'features.yaml'))


class FeatureManagerNode(Node):

    def __init__(self, **kw):
        super().__init__('feature_manager', namespace='/system', **kw)
        p = lambda n, d: self.declare_parameter(n, d).value     # noqa: E731
        self.registry_file = p('registry_file', '') or default_registry()
        self.profile = p('profile', 'bench')
        tick_hz, pub_hz = float(p('tick_hz', 4.0)), float(p('publish_hz', 1.0))
        if self.profile not in PROFILE_MIN_STATUS:
            raise ValueError(f'profile must be one of {sorted(PROFILE_MIN_STATUS)}, got {self.profile!r}')
        self.reg = load(self.registry_file)
        self.events = EventLog(self)
        self.driver = RosLifecycleDriver(self)
        self.core = FeatureManagerCore(self.reg, self.profile, self.driver, time.monotonic, emit=self._emit)
        self.pub = self.create_publisher(FeatureStateArray, TOPIC_FEATURES, FEATURES_QOS)
        svc = ReentrantCallbackGroup()           # an acquire that waits never blocks a renew
        self.create_service(AcquireFeatures, SRV_ACQUIRE, self._acquire, callback_group=svc)
        self.create_service(RenewLease, SRV_RENEW, self._renew, callback_group=svc)
        self.create_service(ReleaseFeatures, SRV_RELEASE, self._release, callback_group=svc)
        self.create_subscription(Health, TOPIC_HEALTH, self._health, HEALTH_QOS,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / tick_hz, self._tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / pub_hz, self._publish, callback_group=MutuallyExclusiveCallbackGroup())
        # The actuator gate (T-203). Engaged -> not engaged ends every task that moves the boat.
        # Silent (profile sim has no gate, or it is not running yet): nothing to revoke.
        self._engaged = False
        self.create_subscription(Bool, TOPIC_ENGAGED, self._on_engaged, 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self._booted = threading.Event()
        threading.Thread(target=self._boot, daemon=True).start()
        self.get_logger().info(f'{len(self.reg.features)} features, profile {self.profile}, '
                               f'registry {self.registry_file}')

    def _emit(self, kind, severity, message, task='', **data):
        self.events(kind, message, severity=severity, task=task, **data)
        self._publish()

    def _boot(self):
        time.sleep(0.5)                          # let the services and discovery settle
        problems = self.core.boot()
        self._booted.set()
        self.events('system.booted', f'boot done, {len(problems)} problem(s)' +
                    (': ' + '; '.join(problems[:3]) if problems else ''), severity=2 if problems else 1)
        self._publish()

    def _health(self, m: Health):
        self.core.on_health(m.node, m.level, m.message)

    def _on_engaged(self, m: Bool):
        was, self._engaged = self._engaged, bool(m.data)
        if was and not self._engaged:
            self.core.revoke_motion('autonomy ended: the actuator gate let go')

    def _tick(self):
        if self._booted.is_set():
            self.core.tick()
        if self.core.changed:
            self._publish()

    def _acquire(self, req, res):
        if not self._booted.wait(10.0):
            res.ok, res.message = False, 'feature manager still booting'
            return res
        ok, lid, msg, held = self.core.acquire(list(req.features), req.holder, req.timeout_s, req.ttl_s)
        res.ok, res.lease_id, res.message, res.active = ok, lid, msg, held
        res.ttl_s = float(self.core.lease_ttl(lid)) if ok else 0.0
        return res

    def _renew(self, req, res):
        res.ok, res.message = self.core.renew(req.lease_id)
        return res

    def _release(self, req, res):
        res.ok, res.message = self.core.release(req.lease_id)
        return res

    def _publish(self):
        now_ros, now_mono = self.get_clock().now(), time.monotonic()
        m = FeatureStateArray()
        m.header.stamp = now_ros.to_msg()
        m.profile = self.profile
        for d in self.core.snapshot():
            s = FeatureState()
            s.name, s.id, s.title, s.status, s.reason = d['name'], d['id'], d['title'], d['status'], d['reason']
            s.activation = (FeatureState.ACTIVATION_BOOT if d['activation'] == 'boot'
                            else FeatureState.ACTIVATION_ON_DEMAND)
            s.state, s.health, s.restarts = d['state'], d['health'], d['restarts']
            s.holders, s.nodes = d['holders'], d['nodes']
            s.since = (now_ros - Duration(seconds=max(0.0, now_mono - d['since']))).to_msg()
            m.features.append(s)
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = FeatureManagerNode()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
