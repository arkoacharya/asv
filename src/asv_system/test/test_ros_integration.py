"""The whole framework through ROS: manager + real lifecycle feature nodes + client, in one
process with a multi-threaded executor (as on the boat, minus process boundaries)."""
import threading
import time

import pytest
import yaml

rclpy = pytest.importorskip('rclpy')
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Float64  # noqa: E402

from asv_interfaces.msg import Event, FeatureStateArray  # noqa: E402
from asv_system.core.manager import STATE_NAMES  # noqa: E402
from asv_system.ros.demo_feature import DemoFeature  # noqa: E402
from asv_system.ros.feature_client import FeatureClient, FeatureUnavailable  # noqa: E402
from asv_system.ros.feature_manager_node import FeatureManagerNode  # noqa: E402
from asv_system.ros.qos import EVENTS_QOS, FEATURES_QOS, TOPIC_EVENTS, TOPIC_FEATURES  # noqa: E402

REG = {
    'version': 1,
    'defaults': {'linger_s': 0.5, 'lease_ttl_s': 1.0, 'activate_timeout_s': 3.0},
    'features': {
        'plain': {'id': 'T-0', 'title': 'a plain boot node', 'layer': 'test', 'activation': 'boot',
                  'managed': False, 'nodes': ['/test/plain'], 'status': 'implemented'},
        'demo_sensor': {'id': 'T-009', 'title': 's', 'layer': 'test', 'activation': 'on_demand',
                        'nodes': ['/demo/sensor'], 'status': 'implemented'},
        'demo_consumer': {'id': 'T-009', 'title': 'c', 'layer': 'test', 'activation': 'on_demand',
                          'nodes': ['/demo/consumer'], 'requires': ['demo_sensor', 'plain'],
                          'status': 'implemented'},
        'broken': {'id': 'T-009', 'title': 'b', 'layer': 'test', 'activation': 'on_demand',
                   'nodes': ['/demo/broken'], 'status': 'implemented', 'unload_when_idle': True},
    },
}


@pytest.fixture
def system(tmp_path):
    path = tmp_path / 'features.yaml'
    path.write_text(yaml.safe_dump(REG))
    rclpy.init()
    plain = Node('plain', namespace='/test')
    sensor = DemoFeature('sensor', namespace='/demo', parameter_overrides=[Parameter('role', value='sensor')])
    consumer = DemoFeature('consumer', namespace='/demo', parameter_overrides=[Parameter('role', value='consumer')])
    broken = DemoFeature('broken', namespace='/demo', parameter_overrides=[Parameter('fail_setup', value=True)])
    mgr = FeatureManagerNode(parameter_overrides=[Parameter('registry_file', value=str(path)),
                                                  Parameter('profile', value='sim'),
                                                  Parameter('tick_hz', value=10.0)])
    task = Node('task')
    seen = {'values': 0, 'events': [], 'states': None}
    task.create_subscription(Float64, '/demo/value', lambda m: seen.__setitem__('values', seen['values'] + 1), 10)
    task.create_subscription(Event, TOPIC_EVENTS, lambda m: seen['events'].append(m.kind), EVENTS_QOS)
    task.create_subscription(FeatureStateArray, TOPIC_FEATURES, lambda m: seen.__setitem__('states', m), FEATURES_QOS)
    ex = MultiThreadedExecutor(num_threads=8)
    nodes = [plain, sensor, consumer, broken, mgr, task]
    for n in nodes:
        ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    assert mgr._booted.wait(10), 'manager did not boot'
    yield dict(mgr=mgr, task=task, seen=seen, client=FeatureClient(task), plain=plain, ex=ex)
    ex.shutdown()
    for n in nodes:
        try:
            n.destroy_node()
        except Exception:   # noqa: BLE001
            pass
    rclpy.try_shutdown()


def state(sys_, name):
    m = sys_['seen']['states']
    return STATE_NAMES[{f.name: f.state for f in m.features}[name]] if m else None


def wait_for(cond, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.05)
    return False


def test_features_run_only_while_a_task_holds_them(system):
    s = system
    assert wait_for(lambda: state(s, 'demo_consumer') == 'IDLE'), s['seen']['states']
    assert state(s, 'plain') == 'ACTIVE' and state(s, 'demo_sensor') == 'IDLE'
    time.sleep(0.5)
    assert s['seen']['values'] == 0                        # idle: the sensor publishes nothing

    with s['client'].use(['demo_consumer'], holder='demo_task') as lease:
        assert lease.active == ['demo_sensor', 'plain', 'demo_consumer']
        assert wait_for(lambda: s['seen']['values'] > 10)  # dependency started first, data flows
        assert wait_for(lambda: state(s, 'demo_consumer') == 'ACTIVE')
        time.sleep(2.0)                                     # > ttl: the lease is renewed meanwhile
        assert not lease.lost and state(s, 'demo_sensor') == 'ACTIVE'
    assert wait_for(lambda: state(s, 'demo_sensor') == 'IDLE', 4.0)   # after linger
    n = s['seen']['values']
    time.sleep(0.5)
    assert s['seen']['values'] == n                        # stopped means stopped
    for k in ('lease.granted', 'feature.activated', 'lease.released', 'feature.stopped'):
        assert k in s['seen']['events'], (k, s['seen']['events'])


def test_lease_of_a_crashed_holder_expires(system):
    s = system
    lease = s['client'].acquire(['demo_sensor'], holder='crashy', ttl_s=1.0)
    s['task'].destroy_timer(lease._timer)                  # the holder stops renewing (crash)
    assert wait_for(lambda: state(s, 'demo_sensor') == 'IDLE', 5.0)
    assert 'lease.expired' in s['seen']['events']


def test_a_task_learns_that_its_lease_was_taken_away(system):
    """Before: the renew reply could not be delivered (same callback group as the timer waiting for
    it), so `lease.lost` stayed empty for ever and a task kept going after a pilot takeover."""
    s = system
    lease = s['client'].acquire(['demo_sensor'], holder='mover', ttl_s=1.0)
    time.sleep(1.5)
    assert not lease.lost
    s['mgr'].core.release(lease.id, why='autonomy ended: the actuator gate let go')
    assert wait_for(lambda: lease.lost, 2.0) and 'autonomy ended' in lease.lost
    lease.release()


def test_refusal_names_the_reason(system):
    s = system
    with pytest.raises(FeatureUnavailable, match='fail_setup|configure'):
        s['client'].acquire(['broken'], holder='t', timeout_s=3.0)
    with pytest.raises(FeatureUnavailable, match='not in the registry'):
        s['client'].acquire(['nope'], holder='t')


def test_plain_node_disappearing_marks_its_feature_failed(system):
    s = system
    s['ex'].remove_node(s['plain'])
    s['plain'].destroy_node()
    assert wait_for(lambda: state(s, 'plain') == 'FAILED', 5.0)
    with pytest.raises(FeatureUnavailable, match='not running'):
        s['client'].acquire(['demo_consumer'], holder='t', timeout_s=2.0)
