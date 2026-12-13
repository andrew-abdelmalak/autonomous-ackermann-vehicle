# Copyright 2026 Andrew Abdelmalak and contributors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Publisher-subscriber validation node for the Ackermann vehicle."""

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class VehiclePubSubNode(Node):
    """Publishes velocity commands and subscribes to odometry at 1 Hz."""

    def __init__(self):
        super().__init__('vehicle_pub_sub_node')
        self.declare_parameter('command_topic', '/model/vehicle/cmd_vel')
        self.declare_parameter('state_topic', '/model/vehicle/odometry')
        cmd_topic = self.get_parameter('command_topic').value
        state_topic = self.get_parameter('state_topic').value

        self.publisher_ = self.create_publisher(Twist, cmd_topic, 10)
        self.subscription = self.create_subscription(Odometry, state_topic, self.odom_callback, 10)
        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        """Publish a constant velocity command."""
        msg = Twist()
        msg.linear.x = 0.5
        msg.angular.z = 0.2
        self.publisher_.publish(msg)
        self.get_logger().info(
            'Publishing: linear=%.2f, angular=%.2f' % (msg.linear.x, msg.angular.z)
        )

    def odom_callback(self, msg):
        """Log the received odometry position."""
        pos = msg.pose.pose.position
        self.get_logger().info('Odometry: position=(%.2f, %.2f, %.2f)' % (pos.x, pos.y, pos.z))


def main(args=None):
    """Entry point for the publisher-subscriber node."""
    rclpy.init(args=args)
    node = VehiclePubSubNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
