"""QoS profiles for talking to PX4 over the micro-XRCE-DDS agent."""
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# For publishing to PX4. PX4 subscribes best-effort / transient-local.
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

# For reading PX4 state: volatile, so a restarted node never sees a stale message
# the DDS agent kept from a previous flight. PX4 republishes these continuously.
STATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
