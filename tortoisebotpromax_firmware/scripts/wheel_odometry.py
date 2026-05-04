#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Twist
from tf2_ros import TransformBroadcaster
import math

class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')

        self.wheel_separation = 0.25   
        self.wheel_radius = 0.04       

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = self.get_clock().now()
        
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.lpf_alpha = 0.8


        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10)


        self.timer = self.create_timer(0.02, self.update_odometry) 


        self._publish_tf_and_odom(0.0, 0.0)

        self.get_logger().info('Wheel odometry node (smoothed open-loop) started')

    def cmd_vel_callback(self, msg):

        self.target_linear_vel = msg.linear.x
        self.target_angular_vel = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def update_odometry(self):
   
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time


        cmd_dt = (current_time - self.last_cmd_time).nanoseconds / 1e9
        if cmd_dt > 0.5:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0


        self.linear_vel = (self.lpf_alpha * self.target_linear_vel) + ((1.0 - self.lpf_alpha) * self.linear_vel)
        self.angular_vel = (self.lpf_alpha * self.target_angular_vel) + ((1.0 - self.lpf_alpha) * self.angular_vel)


        if 0.0 < dt <= 1.0:

            delta_theta = self.angular_vel * dt
            avg_theta = self.theta + (delta_theta / 2.0)
            
            delta_x = self.linear_vel * math.cos(avg_theta) * dt
            delta_y = self.linear_vel * math.sin(avg_theta) * dt
            
            self.x += delta_x
            self.y += delta_y
            self.theta += delta_theta

            if int(current_time.nanoseconds / 1e9) != int(self.last_time.nanoseconds / 1e9):
                self.get_logger().info(f'Odom: x={self.x:.2f}, y={self.y:.2f}, theta={self.theta:.2f}, v={self.linear_vel:.2f}, w={self.angular_vel:.2f}')

        self._publish_tf_and_odom(self.linear_vel, self.angular_vel)

    def _publish_tf_and_odom(self, linear_vel: float, angular_vel: float):
        """Publish odom->base_link TF and /odom message for current pose."""
        current_time = self.get_clock().now()

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)


        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)


        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = linear_vel
        odom.twist.twist.angular.z = angular_vel
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
