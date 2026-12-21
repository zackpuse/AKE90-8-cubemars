#!/usr/bin/env python3
"""
ROS 2 bridge node for Jetson Orin <-> Arduino Portenta Hat Carrier (TX2/RX2 UART).

Subscribes:
  /ake90/motor1/target_deg  (std_msgs/Float32)           - Move Motor 1 to angle (deg)
  /ake90/motor2/target_deg  (std_msgs/Float32)           - Move Motor 2 to angle (deg)
  /ake90/cmd_deg            (std_msgs/Float32MultiArray) - [deg1, deg2] move both
  /ake90/motor1/brake       (std_msgs/Bool)              - True=engage/lock, False=release
  /ake90/motor2/brake       (std_msgs/Bool)              - True=engage/lock, False=release
  /ake90/speed_erpm         (std_msgs/Int32)             - Speed (200..10000 ERPM)
  /ake90/accel_erpms        (std_msgs/Int32)             - Accel (200..20000 ERPM/s)
  /ake90/set_zero           (std_msgs/Int32)             - 0=both, 1=M1, 2=M2
  /ake90/stop               (std_msgs/Bool)              - True=STOP ALL immediately

Publishes:
  /ake90/joint_states       (sensor_msgs/JointState)     - angle (rad), vel (rad/s), current (A)
  /ake90/motor1/angle_deg   (std_msgs/Float32)
  /ake90/motor2/angle_deg   (std_msgs/Float32)
  /ake90/motor1/brake_state (std_msgs/Bool)              - True=engaged/locked, False=released
  /ake90/motor2/brake_state (std_msgs/Bool)
  /ake90/status             (std_msgs/String)            - Raw JSON status line

Credit & License:
  Author    : Mohd Fadli
  Email     : paliezas@gmail.com
  GitHub    : https://github.com/zackpuse/AKE90-8-cubemars
  Copyright : Copyright (c) 2026 Mohd Fadli
  License   : MIT License (see LICENSE)
  SPDX-License-Identifier: MIT
"""

import json
import math
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32, String
import serial

GEAR_RATIO = 8.0
POLE_PAIRS = 21.0

# Safety limits (matching Portenta firmware)
ANGLE_MIN_DEG = -180.0
ANGLE_MAX_DEG = 180.0
SPEED_MIN_ERPM = 200
SPEED_MAX_ERPM = 10000
ACCEL_MIN_ERPMS = 200
ACCEL_MAX_ERPMS = 20000


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def erpm_to_rad_s(erpm: int) -> float:
    out_rpm = float(erpm) / POLE_PAIRS / GEAR_RATIO
    return out_rpm * (2.0 * math.pi / 60.0)


class Ake90Ros2Bridge(Node):
    def __init__(self):
        super().__init__('ake90_ros2_bridge')

        self.declare_parameter('port', '/dev/ttyTHS1')
        self.declare_parameter('baud', 115200)

        port = self.get_parameter('port').get_parameter_value().string_value
        baud = self.get_parameter('baud').get_parameter_value().integer_value

        self._tx_lock = threading.Lock()
        self._ser = serial.Serial(port, baudrate=baud, timeout=0.2)
        self._ser.reset_input_buffer()
        self.get_logger().info(f'Connected to Portenta on {port} @ {baud}')

        # Publishers
        self.pub_js = self.create_publisher(JointState, '/ake90/joint_states', 10)
        self.pub_m1_deg = self.create_publisher(Float32, '/ake90/motor1/angle_deg', 10)
        self.pub_m2_deg = self.create_publisher(Float32, '/ake90/motor2/angle_deg', 10)
        self.pub_b1 = self.create_publisher(Bool, '/ake90/motor1/brake_state', 10)
        self.pub_b2 = self.create_publisher(Bool, '/ake90/motor2/brake_state', 10)
        self.pub_raw = self.create_publisher(String, '/ake90/status', 10)

        # Subscribers
        self.create_subscription(Float32, '/ake90/motor1/target_deg', self._on_m1_deg, 10)
        self.create_subscription(Float32, '/ake90/motor2/target_deg', self._on_m2_deg, 10)
        self.create_subscription(Float32MultiArray, '/ake90/cmd_deg', self._on_both_deg, 10)
        self.create_subscription(Bool, '/ake90/motor1/brake', lambda m: self._send(f'B1 {1 if m.data else 0}'), 10)
        self.create_subscription(Bool, '/ake90/motor2/brake', lambda m: self._send(f'B2 {1 if m.data else 0}'), 10)
        self.create_subscription(Int32, '/ake90/speed_erpm', self._on_speed, 10)
        self.create_subscription(Int32, '/ake90/accel_erpms', self._on_accel, 10)
        self.create_subscription(Int32, '/ake90/set_zero', self._on_set_zero, 10)
        self.create_subscription(Bool, '/ake90/stop', self._on_stop, 10)

        self._rx_thread = threading.Thread(target=self._read_loop, daemon=True)
        self._rx_thread.start()

    def _send(self, line: str) -> None:
        with self._tx_lock:
            self._ser.write((line + '\n').encode('ascii'))

    def _clamp_angle(self, deg: float) -> float:
        clamped = clamp(deg, ANGLE_MIN_DEG, ANGLE_MAX_DEG)
        if clamped != deg:
            self.get_logger().warn(
                f'Angle {deg:.2f} deg clamped to {clamped:.2f} deg ([{ANGLE_MIN_DEG}, {ANGLE_MAX_DEG}])',
                throttle_duration_sec=2.0,
            )
        return clamped

    def _on_m1_deg(self, msg: Float32) -> None:
        if math.isfinite(msg.data):
            self._send(f'M1 {self._clamp_angle(msg.data):.2f}')

    def _on_m2_deg(self, msg: Float32) -> None:
        if math.isfinite(msg.data):
            self._send(f'M2 {self._clamp_angle(msg.data):.2f}')

    def _on_both_deg(self, msg: Float32MultiArray) -> None:
        if len(msg.data) >= 2 and math.isfinite(msg.data[0]) and math.isfinite(msg.data[1]):
            d1 = self._clamp_angle(msg.data[0])
            d2 = self._clamp_angle(msg.data[1])
            self._send(f'BOTH {d1:.2f} {d2:.2f}')

    def _on_speed(self, msg: Int32) -> None:
        self._send(f'V {int(clamp(msg.data, SPEED_MIN_ERPM, SPEED_MAX_ERPM))}')

    def _on_accel(self, msg: Int32) -> None:
        self._send(f'A {int(clamp(msg.data, ACCEL_MIN_ERPMS, ACCEL_MAX_ERPMS))}')

    def _on_set_zero(self, msg: Int32) -> None:
        if msg.data in (0, 1, 2):
            self._send(f'Z{msg.data}')

    def _on_stop(self, msg: Bool) -> None:
        if msg.data:
            self._send('S')

    def _read_loop(self) -> None:
        while rclpy.ok():
            try:
                raw = self._ser.readline().decode('ascii', errors='ignore').strip()
                if not raw or not raw.startswith('{'):
                    continue
                data = json.loads(raw)
                if 'm1' not in data or 'm2' not in data:
                    continue
                self._publish_state(raw, data['m1'], data['m2'])
            except (serial.SerialException, OSError, json.JSONDecodeError) as exc:
                if rclpy.ok():
                    self.get_logger().warn(f'UART read issue: {exc}', throttle_duration_sec=2.0)

    def _publish_state(self, raw: str, m1: dict, m2: dict) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['motor1', 'motor2']
        js.position = [math.radians(float(m1['deg'])), math.radians(float(m2['deg']))]
        js.velocity = [erpm_to_rad_s(int(m1['erpm'])), erpm_to_rad_s(int(m2['erpm']))]
        js.effort = [float(m1['i']), float(m2['i'])]
        self.pub_js.publish(js)

        self.pub_m1_deg.publish(Float32(data=float(m1['deg'])))
        self.pub_m2_deg.publish(Float32(data=float(m2['deg'])))
        self.pub_b1.publish(Bool(data=bool(m1['brk'])))
        self.pub_b2.publish(Bool(data=bool(m2['brk'])))
        self.pub_raw.publish(String(data=raw))


def main():
    rclpy.init()
    node = None
    try:
        node = Ake90Ros2Bridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node._send('S')
            node._ser.close()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
