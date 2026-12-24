"""QoS of the system topics (one place, so publishers and subscribers always match)."""
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

TOPIC_FEATURES = '/system/features'
TOPIC_HEALTH = '/system/health'
TOPIC_EVENTS = '/system/events'
SRV_ACQUIRE = '/system/features/acquire'
SRV_RENEW = '/system/features/renew'
SRV_RELEASE = '/system/features/release'

# latest state for late joiners (console, recorder, CLI)
FEATURES_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
# every report counts, none needed by late joiners
HEALTH_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
# recent history for late joiners (console log view, post-run report)
EVENTS_QOS = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
TOPIC_ENGAGED = '/control/autonomy_engaged'      # std_msgs/Bool from the actuator gate (T-203)
