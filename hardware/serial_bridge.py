
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

import serial
import time
import math


class ArduinoBridge(Node):

    def __init__(self):
        super().__init__('arduino_bridge')

        # Robot parameters
        self.radius = 0.10
        self.separation = 0.52
        self.cpr = 8400.0

        # Serial connection
        self.arduino = serial.Serial(
            '/dev/ttyACM0',
            57600,
            timeout=0,
            write_timeout=0.1,
            exclusive=True
        )

        time.sleep(2)

        self.rx_buffer = ""

        # Velocity commands
        self.v = 0.0
        self.w = 0.0
        self.armed = False
        self.last_command = 0.0

        # Robot position
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_sequence = None
        self.left_angle = 0.0
        self.right_angle = 0.0
        self.joint_pub = self.create_publisher(
            JointState, '/joint_states', 10
        )

        self.send("STOP")

        # Velocity subscriber
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Odometry publisher
        self.odom_pub = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Communication loop: 20 Hz
        self.timer = self.create_timer(
            0.05,
            self.update
        )

        self.get_logger().info(
            "Arduino bridge and odometry ready"
        )

    def send(self, command):
        self.arduino.write(
            (command + '\n').encode()
        )

    def cmd_vel_callback(self, msg):

        v = msg.linear.x
        w = msg.angular.z

        if not math.isfinite(v) or not math.isfinite(w):
            self.v = 0.0
            self.w = 0.0
            self.last_command = 0.0
            return

        # Safety limits
        self.v = max(-0.10, min(0.10, v))
        self.w = max(-0.15, min(0.15, w))

        self.last_command = time.monotonic()

    def read_encoders(self):

        if not self.arduino.in_waiting:
            return

        data = self.arduino.read(
            self.arduino.in_waiting
        )

        self.rx_buffer += data.decode(
            errors='replace'
        )

        while '\n' in self.rx_buffer:

            line, self.rx_buffer = (
                self.rx_buffer.split('\n', 1)
            )

            line = line.strip()

            if line.startswith("ENC:"):
                self.process_encoder(line)

            elif line.startswith("RETOUR_ROBOT"):

                self.armed = False
                self.last_command = 0.0
                self.last_sequence = None

                self.send("STOP")

                self.get_logger().warn(
                    "Arduino restarted"
                )

        if len(self.rx_buffer) > 4096:
            self.rx_buffer = ""

    def process_encoder(self, line):

        try:

            seq, dt_ms, ticks_l, ticks_r = (
                line[4:].split(',')
            )

            seq = int(seq)
            dt = float(dt_ms) / 1000.0
            ticks_l = int(ticks_l)
            ticks_r = int(ticks_r)

            if not math.isfinite(dt):
                return

            if dt <= 0 or dt > 1.0:
                return

        except ValueError:
            return

        # Check for missing encoder messages
        if self.last_sequence is not None:

            expected = (
                self.last_sequence + 1
            ) % (2**32)

            if seq != expected:
                self.get_logger().warn(
                    "Encoder sequence gap"
                )

        self.last_sequence = seq

        # Wheel displacement
        dl = (
            2 * math.pi * self.radius
            * ticks_l / self.cpr
        )

        dr = (
            2 * math.pi * self.radius
            * ticks_r / self.cpr
        )

        # Differential-drive kinematics
        ds = (dr + dl) / 2.0

        dtheta = (
            dr - dl
        ) / self.separation

        # Update robot position
        self.x += ds * math.cos(
            self.theta + dtheta / 2
        )

        self.y += ds * math.sin(
            self.theta + dtheta / 2
        )

        self.theta += dtheta

        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        # Measured velocities
        linear = ds / dt
        angular = dtheta / dt

        self.publish_odometry(linear, angular)

        self.left_angle += 2 * math.pi * ticks_l / self.cpr
        self.right_angle += 2 * math.pi * ticks_r / self.cpr

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [
            'Left_Wheel_Joint',
            'Right_Wheel_Joint',
            'Caster_Fork_Joint',
            'Caster_Wheel_Joint'
        ]
        msg.position = [
            self.left_angle,
            self.right_angle,
            0.0,
            0.0
        ]
        self.joint_pub.publish(msg)

    def publish_odometry(self, v, w):

        stamp = self.get_clock().now().to_msg()

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # Odometry message
        odom = Odometry()

        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w

        # Initial covariance estimates
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[14] = 1e6
        odom.pose.covariance[21] = 1e6
        odom.pose.covariance[28] = 1e6
        odom.pose.covariance[35] = 0.10

        odom.twist.covariance[0] = 0.05
        odom.twist.covariance[7] = 0.10
        odom.twist.covariance[14] = 1e6
        odom.twist.covariance[21] = 1e6
        odom.twist.covariance[28] = 1e6
        odom.twist.covariance[35] = 0.10

        self.odom_pub.publish(odom)

        # TF: odom -> base_link
        tf = TransformStamped()

        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"

        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = 0.0

        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(tf)

    def update(self):

        self.read_encoders()

        elapsed = (
            time.monotonic() - self.last_command
        )

        # Communication watchdog
        if elapsed > 0.35:

            if self.armed:
                self.send("STOP")
                self.armed = False

            return

        # Zero velocity
        if self.v == 0.0 and self.w == 0.0:

            if self.armed:
                self.send("STOP")
                self.armed = False

            return

        # Enable motors
        if not self.armed:

            self.send("ARM")
            self.armed = True

        # Send velocity to Arduino
        command = f'M{self.v:.3f}:{self.w:.3f}'

        self.send(command)

    def stop(self):

        try:
            self.send("STOP")

        finally:
            self.arduino.close()


def main():

    rclpy.init()

    node = ArduinoBridge()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        try:
            node.stop()

        finally:

            node.destroy_node()

            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()

