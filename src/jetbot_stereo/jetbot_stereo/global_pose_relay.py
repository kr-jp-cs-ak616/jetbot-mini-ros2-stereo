"""Forward fixed-map poses to RTAB-Map as global pose priors.

Two sources hold the robot to the given room walls: AMCL (/amcl_pose, wall scan
matched to the fixed map) and marker fixes sent as /initialpose. Both are passed to
one RTAB-Map global_pose topic. A marker fix is re-stamped to now so RTAB-Map
attaches it to the next node; AMCL poses keep their own stamp. RTAB-Map reads
header.frame_id of a global pose as the frame whose map pose it is (here the robot
base frame), not as the map frame, so it is rewritten. RTAB-Map inverts the 6x6
covariance into an information matrix and aborts on a singular one (AMCL and the
marker fixes leave z, roll and pitch at 0), so a clean diagonal is sent: x, y and
yaw from the source, z/roll/pitch at 9999 (RTAB-Map ignores them).
"""
import math
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def main():
    rclpy.init()
    node = rclpy.create_node('fixedwall_global_pose_relay')
    out_topic = node.declare_parameter('out', '/fixedwall/global_pose').value
    base_frame = node.declare_parameter('base_frame', 'stereo_camera_link').value
    publisher = node.create_publisher(PoseWithCovarianceStamped, out_topic, 10)
    counts = {'amcl': 0, 'marker': 0}

    def forward(message, source):
        if message.header.frame_id != 'map':
            return
        if source == 'marker':
            message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = base_frame
        cov = message.pose.covariance

        def clean(value, low, high):
            return min(max(value, low), high) if math.isfinite(value) else high
        diagonal = [clean(cov[0], 1e-4, 4.), clean(cov[7], 1e-4, 4.), 9999., 9999., 9999.,
                    clean(cov[35], 1e-4, 4.)]
        message.pose.covariance = [diagonal[i // 6] if i % 7 == 0 else 0. for i in range(36)]
        publisher.publish(message)
        counts[source] += 1

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                             lambda m: forward(m, 'amcl'), latched)
    node.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                             lambda m: forward(m, 'marker'), 10)
    node.create_timer(10., lambda: node.get_logger().info(
        f"global poses to RTAB-Map: amcl={counts['amcl']} marker={counts['marker']}"))
    node.get_logger().info(f'/amcl_pose + /initialpose -> {out_topic}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
