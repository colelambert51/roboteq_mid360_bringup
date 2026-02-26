#!/usr/bin/env python3
import math
import time
import serial

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class RoboteqOdom(Node):
    """
    Reads encoder counters from two Roboteq SDC2160 controllers (USB serial)
    and publishes /odom plus TF (odom -> base_link).

    Assumes:
      Left controller channels:  1=LF, 2=LR
      Right controller channels: 1=RF, 2=RR

    Uses Roboteq runtime query:
      ?C <ch>  -> reply contains "C=<value>"
    """

    def __init__(self):
        super().__init__('roboteq_odom')

        # ---- Parameters ----
        self.declare_parameter('left_port', '/dev/ttyACM0')
        self.declare_parameter('right_port', '/dev/ttyACM1')
        self.declare_parameter('baud', 115200)

        self.declare_parameter('wheel_diameter_m', 0.12)   # 12 cm
        self.declare_parameter('track_width_m', 0.60)      # MUST set correctly
        self.declare_parameter('counts_per_wheel_rev', 131000.0)  # initial guess

        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_frame', 'odom')

        self.left_port = self.get_parameter('left_port').value
        self.right_port = self.get_parameter('right_port').value
        self.baud = int(self.get_parameter('baud').value)

        d = float(self.get_parameter('wheel_diameter_m').value)
        self.wheel_radius = d / 2.0
        self.track_width = float(self.get_parameter('track_width_m').value)
        self.counts_per_wheel_rev = float(self.get_parameter('counts_per_wheel_rev').value)

        self.base_frame = self.get_parameter('base_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value

        # two motors per side
        self.left_channels = (1, 2)
        self.right_channels = (1, 2)

        self.left_ser = serial.Serial(self.left_port, self.baud, timeout=0.1)
        self.right_ser = serial.Serial(self.right_port, self.baud, timeout=0.1)

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.prev_left = None
        self.prev_right = None
        self.prev_t = time.time()

        rate_hz = float(self.get_parameter('rate_hz').value)
        self.timer = self.create_timer(1.0 / rate_hz, self.step)

        self.get_logger().info(
            f"RoboteqOdom started. left_port={self.left_port} right_port={self.right_port}"
        )

    def _write(self, ser, s: str):
        ser.write((s + "\r").encode("ascii"))

    def _read_some(self, ser) -> str:
        return ser.read(128).decode("ascii", errors="ignore")

    def query_counter(self, ser, channel: int) -> int:
        self._write(ser, f"?C {channel}")
        time.sleep(0.005)
        r = self._read_some(ser)
        i = r.find("C=")
        if i == -1:
            raise RuntimeError(f"Bad reply: {r!r}")
        val = r[i + 2:].strip().split()[0]
        val = val.split(":")[0]
        return int(val)

    def read_side_avg(self, ser, channels) -> float:
        vals = [self.query_counter(ser, ch) for ch in channels]
        return sum(vals) / len(vals)

    def step(self):
        try:
            left_cnt = self.read_side_avg(self.left_ser, self.left_channels)
            right_cnt = self.read_side_avg(self.right_ser, self.right_channels)

            now = time.time()
            dt = max(1e-3, now - self.prev_t)
            self.prev_t = now

            if self.prev_left is None:
                self.prev_left = left_cnt
                self.prev_right = right_cnt
                return

            dL_counts = left_cnt - self.prev_left
            dR_counts = right_cnt - self.prev_right
            self.prev_left = left_cnt
            self.prev_right = right_cnt

            # counts -> wheel revolutions
            revL = dL_counts / self.counts_per_wheel_rev
            revR = dR_counts / self.counts_per_wheel_rev

            # wheel revolutions -> meters
            circ = 2.0 * math.pi * self.wheel_radius
            dL = revL * circ
            dR = revR * circ

            dS = (dR + dL) / 2.0
            dYaw = (dR - dL) / max(1e-6, self.track_width)

            mid_yaw = self.yaw + 0.5 * dYaw
            self.x += dS * math.cos(mid_yaw)
            self.y += dS * math.sin(mid_yaw)
            self.yaw += dYaw

            vx = dS / dt
            wz = dYaw / dt

            # publish odom
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame

            odom.pose.pose.position.x = float(self.x)
            odom.pose.pose.position.y = float(self.y)

            qz = math.sin(self.yaw / 2.0)
            qw = math.cos(self.yaw / 2.0)
            odom.pose.pose.orientation.z = float(qz)
            odom.pose.pose.orientation.w = float(qw)

            odom.twist.twist.linear.x = float(vx)
            odom.twist.twist.angular.z = float(wz)

            self.odom_pub.publish(odom)

            # TF odom->base_link
            tfm = TransformStamped()
            tfm.header.stamp = odom.header.stamp
            tfm.header.frame_id = self.odom_frame
            tfm.child_frame_id = self.base_frame
            tfm.transform.translation.x = float(self.x)
            tfm.transform.translation.y = float(self.y)
            tfm.transform.rotation.z = float(qz)
            tfm.transform.rotation.w = float(qw)
            self.tf_broadcaster.sendTransform(tfm)

        except Exception as e:
            self.get_logger().warn(f"Odom read failed: {e}")

    def destroy_node(self):
        try:
            self.left_ser.close()
            self.right_ser.close()
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    node = RoboteqOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
