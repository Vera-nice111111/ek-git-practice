"""Bridge the SLAM map TF to the exam localization interface.

RTAB-Map publishes map->exam_odom (and thus map->exam_base_footprint) on /tf,
but the exam contract requires the robot pose in map frame on a dedicated
topic at >=10 Hz. This node reads that TF chain and republishes it as
/exam/localization/pose (PoseStamped) and /exam/localization/path (Path).

When the TF chain is stale or missing, the node stops publishing so that the
navigation node can detect the outage and command an emergency stop.
"""
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from .ros_contract import LOC_PATH, POSE, LATCHED


class LocalizationBridge(Node):
    def __init__(self):
        super().__init__('student_localization_bridge')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'exam_base_footprint')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('tf_timeout', 0.3)
        self.declare_parameter('path_length', 200)

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        rate = float(self.get_parameter('publish_rate').value)
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)

        self.pose_pub = self.create_publisher(PoseStamped, POSE, 10)
        self.path_pub = self.create_publisher(Path, LOC_PATH, LATCHED)
        self.path = Path()
        self.path.header.frame_id = self.map_frame
        self.max_path = int(self.get_parameter('path_length').value)

        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            'Localization bridge: %s -> %s at %.0f Hz on %s'
            % (self.map_frame, self.base_frame, rate, POSE))

    def tick(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time(),
                Duration(seconds=self.tf_timeout))
        except (LookupException, ConnectivityException, ExtrapolationException):
            return

        msg = PoseStamped()
        msg.header.stamp = tf.header.stamp
        msg.header.frame_id = self.map_frame
        msg.pose.position.x = tf.transform.translation.x
        msg.pose.position.y = tf.transform.translation.y
        msg.pose.position.z = tf.transform.translation.z
        msg.pose.orientation = tf.transform.rotation
        self.pose_pub.publish(msg)

        self.path.header.stamp = msg.header.stamp
        self.path.poses.append(msg)
        if len(self.path.poses) > self.max_path:
            del self.path.poses[:-self.max_path]
        self.path_pub.publish(self.path)


def main():
    rclpy.init()
    node = LocalizationBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
