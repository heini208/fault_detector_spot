"""Relay changes in Spot charge to the latched UI topic."""

import math

from spot_msgs.msg import PowerState
from std_msgs.msg import Float32

from fault_detector_spot.shared.ros.qos_profiles import LATCHED_QOS


class BatteryMonitor:
    def __init__(self, node):
        self.publisher = node.create_publisher(
            Float32, "fault_detector/state/battery_percentage", LATCHED_QOS,
        )
        self.last_percentage = None
        self.subscription = node.create_subscription(
            PowerState, "/status/power_states", self._process_power_state, 10,
        )

    def _process_power_state(self, message):
        percentage = float(message.locomotion_charge_percentage)
        if not math.isfinite(percentage):
            return
        percentage = min(100.0, max(0.0, percentage))
        if percentage != self.last_percentage:
            self.publisher.publish(Float32(data=percentage))
            self.last_percentage = percentage
