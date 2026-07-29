#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class SimNode(Node):
    def __init__(self):
        super().__init__('sim_node')

        # Parameters
        self.declare_parameter('wheelbase', 0.33)       # meters, MuSHR default
        self.declare_parameter('max_speed', 2.5)
        self.declare_parameter('max_steering_angle', 0.34)  # radians (~20 deg)
        self.declare_parameter('update_rate_hz', 50.0)

        self.L = self.get_parameter('wheelbase').value
        self.v_max = self.get_parameter('max_speed').value
        self.delta_max = self.get_parameter('max_steering_angle').value
        rate = self.get_parameter('update_rate_hz').value
        self.dt = 1.0 / rate

        # State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v_cmd = 0.0
        self.delta_cmd = 0.0

        # I/O
        self.drive_sub = self.create_subscription(
            AckermannDriveStamped, '/drive', self.drive_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(self.dt, self.step)
        self.get_logger().info('sim_node started (bicycle model)')

    def drive_cb(self, msg: AckermannDriveStamped):
        # Clamp commands to physical limits
        self.v_cmd = max(-self.v_max, min(self.v_max, msg.drive.speed))
        self.delta_cmd = max(-self.delta_max, min(self.delta_max, msg.drive.steering_angle))

    def step(self):
        # Integrate the bicycle model
        self.x += self.v_cmd * math.cos(self.theta) * self.dt
        self.y += self.v_cmd * math.sin(self.theta) * self.dt
        self.theta += (self.v_cmd / self.L) * math.tan(self.delta_cmd) * self.dt

        self.publish_odom()
        self.publish_tf()

    def publish_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.child_frame_id = 'base_link'

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        msg.twist.twist.linear.x = self.v_cmd
        msg.twist.twist.angular.z = (self.v_cmd / self.L) * math.tan(self.delta_cmd)

        self.odom_pub.publish(msg)

    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.theta / 2.0)
        t.transform.rotation.w = math.cos(self.theta / 2.0)
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
