"""FeatureClient: how a task asks for features (D-022).

    features = FeatureClient(node)                   # once, in the skill's node
    with features.use(['guidance', 'tracker'], holder='pass_gates') as lease:
        ...                                           # the features run only inside this block
    # left the block (done, failed or raised): released; the manager stops them after linger_s

or, for the executive, the skill's own needs from the registry:

    with features.use_skill('pass_gates') as lease:   # required + available optional features
        if 'ring_obstacles' in lease.active: ...

The lease is renewed in the background (ttl/3). If this process dies, renewals stop and the
manager releases the lease after its ttl. `acquire` blocks until the features are ACTIVE: call
it from a skill's execute thread with a multi-threaded executor, never from a callback of a
single-threaded one (it would wait for a response that same thread must deliver).
"""
import contextlib
import threading
from typing import Iterable, List, Optional

from asv_interfaces.srv import AcquireFeatures, ReleaseFeatures, RenewLease
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from .qos import SRV_ACQUIRE, SRV_RELEASE, SRV_RENEW


class FeatureUnavailable(RuntimeError):
    """The manager refused (planned feature, over budget, a node failed). str() says why."""


class Lease:

    def __init__(self, client: 'FeatureClient', lease_id: str, active: List[str], ttl_s: float):
        self.client, self.id, self.active = client, lease_id, list(active)
        self.lost = ''                 # set if a renew was refused: the features may be stopping
        period = max(0.2, ttl_s / 3.0)
        self._timer = client.node.create_timer(period, self._renew, callback_group=client.cb_renew)
        self._released = False

    def _renew(self):
        if self._released:
            return
        r = self.client._call(self.client.renew_cli, RenewLease.Request(lease_id=self.id), 1.0)
        if r is not None and not r.ok and not self.lost:
            self.lost = r.message or 'lease lost'
            self.client.node.get_logger().error(f'lease {self.id} lost: {self.lost}')

    def release(self):
        if self._released:
            return
        self._released = True
        self.client.node.destroy_timer(self._timer)
        self.client._call(self.client.release_cli, ReleaseFeatures.Request(lease_id=self.id), 2.0)


class FeatureClient:

    def __init__(self, node, registry=None):
        self.node = node
        self.registry = registry       # core.registry.Registry, for use_skill
        self.cb = MutuallyExclusiveCallbackGroup()
        self.cb_renew = MutuallyExclusiveCallbackGroup()
        # The renew timer waits for the reply, so the reply needs another group: in the timer's own
        # group it could never be delivered, every renew timed out and a lost lease went unnoticed.
        self.cb_renew_reply = MutuallyExclusiveCallbackGroup()
        self.acquire_cli = node.create_client(AcquireFeatures, SRV_ACQUIRE, callback_group=self.cb)
        self.renew_cli = node.create_client(RenewLease, SRV_RENEW, callback_group=self.cb_renew_reply)
        self.release_cli = node.create_client(ReleaseFeatures, SRV_RELEASE, callback_group=self.cb)

    def _call(self, client, request, timeout_s: float):
        if not client.wait_for_service(timeout_sec=min(2.0, timeout_s)):
            return None
        done = threading.Event()
        fut = client.call_async(request)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            fut.cancel()
            return None
        return fut.result()

    def acquire(self, features: Iterable[str], holder: str, timeout_s: float = 0.0, ttl_s: float = 0.0) -> Lease:
        req = AcquireFeatures.Request(features=list(features), holder=holder, timeout_s=float(timeout_s),
                                      ttl_s=float(ttl_s))
        r = self._call(self.acquire_cli, req, (timeout_s or 15.0) + 5.0)
        if r is None:
            raise FeatureUnavailable('feature manager not answering (is feature_manager running?)')
        if not r.ok:
            raise FeatureUnavailable(r.message)
        return Lease(self, r.lease_id, list(r.active), r.ttl_s or ttl_s or 3.0)

    @contextlib.contextmanager
    def use(self, features: Iterable[str], holder: str, timeout_s: float = 0.0, ttl_s: float = 0.0):
        lease = self.acquire(features, holder, timeout_s, ttl_s)
        try:
            yield lease
        finally:
            lease.release()

    @contextlib.contextmanager
    def use_skill(self, skill: str, profile: str = 'boat', timeout_s: float = 0.0):
        """Required features in one lease (all or nothing); each optional feature in its own
        lease, best effort, so a missing optional one never blocks the skill. Yields the
        required lease; `lease.active` lists every feature held, optional ones included."""
        if self.registry is None:
            raise ValueError('FeatureClient(registry=...) is needed for use_skill')
        req, opt, why = self.registry.skill_features(skill, profile)
        if why:
            raise FeatureUnavailable(why)
        lease = self.acquire(req, holder=skill, timeout_s=timeout_s)
        extras = []
        try:
            for o in opt:
                x = self.try_acquire([o], holder=f'{skill}:optional', timeout_s=timeout_s)
                if x is not None:
                    extras.append(x)
                    lease.active += [n for n in x.active if n not in lease.active]
            yield lease
        finally:
            for x in extras:
                x.release()
            lease.release()

    def try_acquire(self, features: Iterable[str], holder: str, **kw) -> Optional[Lease]:
        try:
            return self.acquire(features, holder, **kw)
        except FeatureUnavailable as e:
            self.node.get_logger().warning(f'{holder}: {e}')
            return None
