#!/usr/bin/env python3
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x

class RoboteqBase(Node):
    """
    Two Roboteq SDC2160 over USB:
      Left controller: CH1=LF, CH2=LR
      Right controller: CH1=RF, CH2=RR

    Subscribes:
      /cmd_vel (geometry_msgs/Twist)
    """

    def __init__(self):
        super().__init__('roboteq_base')

        # ---- Params ----
        self.declare_parameter('left_port', '/dev/roboteq_left')
        self.declare_parameter('right_port', '/dev/roboteq_right')
        self.declare_parameter('baud', 115200)

        self.declare_parameter('max_cmd', 800)      # scale [-1..1] → [-max_cmd..max_cmd]
        self.declare_parameter('deadzone', 0.05)
        self.declare_parameter('timeout_s', 0.5)    # stop if cmd_vel stale

        self.declare_parameter('max_v_mps', 1.0)    # normalization for cmd_vel
        self.declare_parameter('max_w_rps', 1.5)

        self.left_channels = (1, 2)
        self.right_channels = (1, 2)

        self.max_cmd = int(self.get_parameter('max_cmd').value)
        self.deadzone = float(self.get_parameter('deadzone').value)
        self.timeout_s = float(self.get_parameter('timeout_s').value)
        self.max_v = float(self.get_parameter('max_v_mps').value)
        self.max_w = float(self.get_parameter('max_w_rps').value)

        left_port = self.get_parameter('left_port').value
        right_port = self.get_parameter('right_port').value
        baud = int(self.get_parameter('baud').value)

        self.left_ser = serial.Serial(left_port, baud, timeout=0.05)
        self.right_ser = serial.Serial(right_port, baud, timeout=0.05)

        self.last_cmd_time = time.time()
        self.tgt_left = 0
        self.tgt_right = 0

        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.timer = self.create_timer(0.02, self.on_timer)  # 50 Hz send

        self.get_logger().info(f"RoboteqBase running. L={left_port} R={right_port}")

    def send(self, ser, line: str):
        ser.write((line + "\r").encode("ascii"))

    def set_channels(self, ser, channels, value):
        value = int(clamp(value, -1000, 1000))
        for ch in channels:
            self.send(ser, f"!G {ch} {value}")

    def stop_all(self):
        self.set_channels(self.left_ser, self.left_channels, 0)
        self.set_channels(self.right_ser, self.right_channels, 0)

    def on_cmd_vel(self, msg: Twist):
        v = float(msg.linear.x)
        w = float(msg.angular.z)

        # deadzone
        if abs(v) < self.deadzone:
            v = 0.0
        if abs(w) < self.deadzone:
            w = 0.0

        # normalize into [-1..1]
        v_n = clamp(v / self.max_v, -1.0, 1.0) if self.max_v > 1e-6 else 0.0
        w_n = clamp(w / self.max_w, -1.0, 1.0) if self.max_w > 1e-6 else 0.0

        # diff mix
        left = v_n - w_n
        right = v_n + w_n
        m = max(1.0, abs(left), abs(right))
        left /= m
        right /= m

        self.tgt_left = int(clamp(left * self.max_cmd, -1000, 1000))
        self.tgt_right = int(clamp(right * self.max_cmd, -1000, 1000))
        self.last_cmd_time = time.time()

    def on_timer(self):
        if time.time() - self.last_cmd_time > self.timeout_s:
            self.tgt_left = 0
            self.tgt_right = 0

        self.set_channels(self.left_ser, self.left_channels, self.tgt_left)
        self.set_channels(self.right_ser, self.right_channels, self.tgt_right)

    def destroy_node(self):
        try:
            self.stop_all()
            self.left_ser.close()
            self.right_ser.close()
        finally:
            super().destroy_node()

def main():
    rclpy.init()
    node = RoboteqBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
