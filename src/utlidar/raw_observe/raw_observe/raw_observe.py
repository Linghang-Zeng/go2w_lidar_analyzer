import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from visualization_msgs.msg import Marker, MarkerArray


ACC_SCALE = 0.1
GYRO_SCALE = 0.5
MIN_LEN = 0.05
MAX_LEN = 2.0


class RawObserve(Node):
    def __init__(self):
        super().__init__('raw_observe')
        self.latest = None
        self.pub = self.create_publisher(
            MarkerArray, '/raw_observe/imu_markers', 10
        )
        self.create_subscription(
            Imu, '/utlidar/imu', self.on_imu, qos_profile_sensor_data
        )
        self.create_timer(0.05, self.publish_markers)

    def on_imu(self, msg):
        self.latest = msg

    def publish_markers(self):
        msg = self.latest
        if msg is None:
            return

        frame = msg.header.frame_id.strip()
        if not frame:
            return

        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()

        a = msg.linear_acceleration
        m = self.make_arrow(
            frame, stamp, 0, (a.x, a.y, a.z), ACC_SCALE,
            (1.0, 1.0, 0.0, 1.0),
        )
        if m is not None:
            markers.markers.append(m)

        w = msg.angular_velocity
        m = self.make_arrow(
            frame, stamp, 1, (w.x, w.y, w.z), GYRO_SCALE,
            (0.0, 1.0, 1.0, 1.0),
        )
        if m is not None:
            markers.markers.append(m)

        self.pub.publish(markers)

    def make_arrow(self, frame, stamp, marker_id, vec, scale, color):
        norm = math.sqrt(vec[0] ** 2 + vec[1] ** 2 + vec[2] ** 2)
        if norm < 1e-6:
            return None

        ux, uy, uz = vec[0] / norm, vec[1] / norm, vec[2] / norm
        dot = max(-1.0, min(1.0, ux))
        if dot > 1.0 - 1e-9:
            q = (0.0, 0.0, 0.0, 1.0)
        elif dot < -1.0 + 1e-9:
            q = (0.0, 0.0, 1.0, 0.0)
        else:
            s = math.sqrt(2.0 * (1.0 + dot))
            q = (0.0, -uz / s, uy / s, math.sqrt((1.0 + dot) / 2.0))

        marker = Marker()
        marker.header.frame_id = frame
        marker.header.stamp = stamp
        marker.ns = 'vectors'
        marker.id = marker_id
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.orientation.x = q[0]
        marker.pose.orientation.y = q[1]
        marker.pose.orientation.z = q[2]
        marker.pose.orientation.w = q[3]
        marker.scale.x = min(max(norm * scale, MIN_LEN), MAX_LEN)
        marker.scale.y = 0.02
        marker.scale.z = 0.04
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = color[3]
        marker.frame_locked = True
        return marker


def main():
    rclpy.init()
    node = RawObserve()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()