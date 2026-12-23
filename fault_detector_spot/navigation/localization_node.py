"""Landmark supervision composed with the sole RTAB-Map runtime owner."""

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rtabmap_msgs.msg import Info

from fault_detector_spot.navigation.landmark_relocalizer import LandmarkRelocalizer
from fault_detector_spot.shared.ros.qos_profiles import LOCALIZATION_POSE_QOS
from fault_detector_spot.shared.ros.timer_dispatch import TimerDispatch


class LocalizationEstimates:
    """Preserve original stamps and covariance in the node's serial callback group."""

    def __init__(self, node):
        self.pose = None
        self.info = None
        node.create_subscription(PoseWithCovarianceStamped, "/localization_pose", self._pose, LOCALIZATION_POSE_QOS)
        node.create_subscription(Info, "/info", self._info, LOCALIZATION_POSE_QOS)

    def _pose(self, message):
        self.pose = message

    def _info(self, message):
        self.info = message


class LocalizationNode(Node):
    def __init__(self, runtime, tf_buffer, tags, interlock):
        super().__init__("landmark_localization")
        self.recovery = LandmarkRelocalizer(
            runtime, tf_buffer, node=self, tags=tags,
            estimates=LocalizationEstimates(self), interlock=interlock,
        )
        self.recovery.setup()
        self.dispatch = TimerDispatch(self._supervise)
        self.timer = self.create_timer(
            0.05, self.dispatch.tick, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _supervise(self):
        try:
            self.recovery.update()
        except Exception as error:
            # Close admission before the executor propagates the callback
            # failure into the runner's coordinated stop and shutdown.
            self.recovery.interlock.close()
            self.get_logger().error(f"Landmark supervision failed: {error}")
            raise

    def destroy_node(self):
        self.recovery.interlock.close()
        self.dispatch.pause()
        self.timer.cancel()
        self.recovery.shutdown()
        return super().destroy_node()
