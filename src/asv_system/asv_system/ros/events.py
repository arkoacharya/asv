"""EventLog: one call to record something that happened, with its reason (P-06).

    events = EventLog(node)
    events('skill.retry', 'gate 2 not confirmed, backing off 2 m', severity=Event.WARN,
           task='pass_gates', attempt=2)

Published on /system/events (recorded by the always-on recorder, shown by the console) and
written to the node's log, so a terminal shows the same line.
"""
from typing import Any

from asv_interfaces.msg import Event
from diagnostic_msgs.msg import KeyValue

from .qos import EVENTS_QOS, TOPIC_EVENTS

DEBUG, INFO, WARN, ERROR = Event.DEBUG, Event.INFO, Event.WARN, Event.ERROR


class EventLog:

    def __init__(self, node, topic: str = TOPIC_EVENTS):
        self._node = node
        self._pub = node.create_publisher(Event, topic, EVENTS_QOS)

    def __call__(self, kind: str, message: str, severity: int = INFO, task: str = '', **data: Any) -> None:
        m = Event()
        m.header.stamp = self._node.get_clock().now().to_msg()
        m.source = self._node.get_fully_qualified_name()
        m.kind, m.severity, m.task, m.message = kind, int(severity), task, message
        m.data = [KeyValue(key=str(k), value=str(v)) for k, v in data.items()]
        self._pub.publish(m)
        log = self._node.get_logger()
        line = f'[{kind}] {message}' + (f' ({task})' if task else '')
        (log.error if severity >= ERROR else log.warning if severity == WARN else
         log.info if severity == INFO else log.debug)(line)
