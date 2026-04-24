#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import time
import gopigo3
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion, Twist
from std_msgs.msg import String
import tf2_ros

TICKS_PER_METER = 2750.0
WHEEL_BASE      = 0.117
WHEEL_RADIUS    = 0.033
CMD_TIMEOUT     = 0.5
MAX_POWER       = 80
MIN_POWER       = 35
SPEED_TO_POWER  = -500.0
ANGULAR_TO_POWER = -80.0


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')
        try:
            self.gpg = gopigo3.GoPiGo3()
            self.gpg.offset_motor_encoder(self.gpg.MOTOR_LEFT,  self.gpg.get_motor_encoder(self.gpg.MOTOR_LEFT))
            self.gpg.offset_motor_encoder(self.gpg.MOTOR_RIGHT, self.gpg.get_motor_encoder(self.gpg.MOTOR_RIGHT))
            self.robot_ok = True
            self.get_logger().info("GoPiGo3 detecte et initialise !")
        except Exception as e:
            self.robot_ok = False
            self.get_logger().error("GoPiGo3 non detecte : " + str(e))

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.old_left = 0
        self.old_right = 0
        self.last_cmd_time = 0.0
        self.motors_active = False

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.create_subscription(String, '/mission_ctrl', self.mission_ctrl_callback, 10)
        self.create_timer(0.05, self.update_odometry)
        self.create_timer(0.1, self.watchdog_check)
        self.get_logger().info("Noeud odometrie demarre (mode POWER)")

    def cmd_vel_callback(self, msg):
        if not self.robot_ok:
            return
        lx = msg.linear.x
        az = msg.angular.z
        self.last_cmd_time = time.time()
        if lx == 0.0 and az == 0.0:
            self.stop_motors()
            return
        left_power = (lx * SPEED_TO_POWER) - (az * ANGULAR_TO_POWER)
        right_power = (lx * SPEED_TO_POWER) + (az * ANGULAR_TO_POWER)
        left_power = max(-MAX_POWER, min(MAX_POWER, int(left_power)))
        right_power = max(-MAX_POWER, min(MAX_POWER, int(right_power)))
        if left_power > 0 and left_power < MIN_POWER:
            left_power = MIN_POWER
        if left_power < 0 and left_power > -MIN_POWER:
            left_power = -MIN_POWER
        self.gpg.set_motor_power(self.gpg.MOTOR_LEFT, left_power)
        self.gpg.set_motor_power(self.gpg.MOTOR_RIGHT, right_power)
        self.motors_active = True

    def watchdog_check(self):
        if not self.motors_active:
            return
        if time.time() - self.last_cmd_time > CMD_TIMEOUT:
            self.stop_motors()
            self.get_logger().warn("Watchdog : moteurs coupes")

    def mission_ctrl_callback(self, msg):
        cmd = msg.data.strip().lower()
        self.get_logger().info("Mission ctrl recu : " + cmd)
        if cmd == 'stop' or cmd == 'pause':
            self.stop_motors()
        elif cmd == 'start':
            self.get_logger().info("Mission demarree")

    def stop_motors(self):
        if self.robot_ok:
            self.gpg.set_motor_power(self.gpg.MOTOR_LEFT, 0)
            self.gpg.set_motor_power(self.gpg.MOTOR_RIGHT, 0)
        self.motors_active = False

    def update_odometry(self):
        if not self.robot_ok:
            return
        try:
            left_ticks = self.gpg.get_motor_encoder(self.gpg.MOTOR_LEFT)
            right_ticks = self.gpg.get_motor_encoder(self.gpg.MOTOR_RIGHT)
        except Exception as e:
            self.get_logger().warn("Erreur encodeurs : " + str(e))
            return
        d_left = (left_ticks - self.old_left) / TICKS_PER_METER
        d_right = (right_ticks - self.old_right) / TICKS_PER_METER
        d_center = (d_left + d_right) / 2.0
        d_theta = (d_right - d_left) / WHEEL_BASE
        self.x += d_center * math.cos(self.theta + d_theta / 2.0)
        self.y += d_center * math.sin(self.theta + d_theta / 2.0)
        self.theta = (self.theta + d_theta + math.pi) % (2 * math.pi) - math.pi
        self.old_left = left_ticks
        self.old_right = right_ticks
        self.publish_odom()

    def publish_odom(self):
        now = self.get_clock().now().to_msg()
        q = self.euler_to_quaternion(0.0, 0.0, self.theta)
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q
        self.odom_pub.publish(odom)
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

    def euler_to_quaternion(self, roll, pitch, yaw):
        cr, sr = math.cos(roll/2), math.sin(roll/2)
        cp, sp = math.cos(pitch/2), math.sin(pitch/2)
        cy, sy = math.cos(yaw/2), math.sin(yaw/2)
        return Quaternion(
            x=sr*cp*cy - cr*sp*sy,
            y=cr*sp*cy + sr*cp*sy,
            z=cr*cp*sy - sr*sp*cy,
            w=cr*cp*cy + sr*sp*sy
        )


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_motors()
        if node.robot_ok:
            node.gpg.reset_all()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()