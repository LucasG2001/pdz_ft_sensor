#!/usr/bin/env python3
"""
Franka + KW F/T sensor gravity/inertia compensation node.

Publishes wrench_raw, wrench_nc_estimate, wrench_contact (all in sensor frame).

Mounting assumption: sensor axes = flange axes, which are yaw-rotated relative
to the configured EE axes by `sensor_yaw_from_ee_deg` (read from Desk's F_T_EE
rotation — default -45° for Franka's standard gripper). The sensor origin is
offset from the EE origin along the shared Z axis by signed
`sensor_z_offset_from_ee` (negative: sensor is behind the fingertip EE).

Equations (all in sensor frame {S}, r = com_xyz):
    r_ES = [0, 0, z_offset]
    a_S  = a_E + ω̇ × r_ES + ω × (ω × r_ES)
    F_nc = m·(a_S − g_S) + m·(ω̇ × r) + m·(ω × (ω × r)) + F_bias
    M_nc = r × m·(a_S − g_S) + Ic·ω̇ + ω × (Ic·ω) + M_bias

`z_offset` appears ONLY in the rigid-body shift.
`com_xyz` appears ONLY in F_nc / M_nc.
"""

import math
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation as R

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from franka_msgs.msg import FrankaRobotState

from kwsensor import KWSensor, DecodeMode


G_WORLD = np.array([0.0, 0.0, -9.81])


class FrankaFTCompensationNode(Node):
    def __init__(self):
        super().__init__("franka_ft_compensation")

        self.declare_parameter("sensor_frame", "ft_sensor")
        self.declare_parameter(
            "franka_state_topic",
            "/franka_robot_state_broadcaster/robot_state",
        )
        # Signed distance along sensor/flange Z from EE origin to sensor origin.
        # Negative with Franka's default gripper EE. Example: F_T_EE.z = 0.1034,
        # sensor-origin above flange = 0.0315 → z_offset = -0.0719.
        self.declare_parameter("sensor_z_offset_from_ee", 0.0)
        # Yaw of sensor axes relative to EE axes about Z (degrees).
        # 0 = sensor axes aligned with EE axes (current working assumption).
        # -45 = sensor axes aligned with Franka flange (Desk F_T_EE yaw).
        self.declare_parameter("sensor_yaw_from_ee_deg", 0.0)

        # Payload parameters — identify offline, load via YAML. Defaults = 0
        # publish raw as contact; validate before trusting.
        self.declare_parameter("mass", 0.0)
        self.declare_parameter("com_xyz", [0.0, 0.0, 0.0])
        # [Ixx, Iyy, Izz, Ixy, Ixz, Iyz]
        self.declare_parameter("inertia", [0.0] * 6)
        self.declare_parameter("f_bias", [0.0, 0.0, 0.0])
        self.declare_parameter("m_bias", [0.0, 0.0, 0.0])

        self.declare_parameter("serial_port", "auto")
        self.declare_parameter("baud_rate", 460800)
        self.declare_parameter("decode_mode", 0)  # 0=28B, 1=12B, 2=30B
        self.declare_parameter("units", "N")

        self.declare_parameter("loop_hz", 200.0)

        self.sensor_frame = self.get_parameter("sensor_frame").value
        z_offset = float(self.get_parameter("sensor_z_offset_from_ee").value)
        self.r_ES = np.array([0.0, 0.0, z_offset], dtype=float)
        yaw = math.radians(float(self.get_parameter("sensor_yaw_from_ee_deg").value))
        # R_SE: sensor-from-EE rotation (= R_FE since sensor axes = flange axes)
        self.R_SE = np.array([[ math.cos(yaw), -math.sin(yaw), 0.0],
                              [ math.sin(yaw),  math.cos(yaw), 0.0],
                              [ 0.0,            0.0,           1.0]])
        self.m = float(self.get_parameter("mass").value)
        self.r = np.asarray(self.get_parameter("com_xyz").value, dtype=float)
        Ixx, Iyy, Izz, Ixy, Ixz, Iyz = self.get_parameter("inertia").value
        self.Ic = np.array([[Ixx, Ixy, Ixz],
                            [Ixy, Iyy, Iyz],
                            [Ixz, Iyz, Izz]], dtype=float)
        self.F_bias = np.asarray(self.get_parameter("f_bias").value, dtype=float)
        self.M_bias = np.asarray(self.get_parameter("m_bias").value, dtype=float)

        loop_hz = float(self.get_parameter("loop_hz").value)

        self.pub_raw = self.create_publisher(WrenchStamped, "~/wrench_raw", 10)
        self.pub_nc = self.create_publisher(WrenchStamped, "~/wrench_nc_estimate", 10)
        self.pub_contact = self.create_publisher(WrenchStamped, "~/wrench_contact", 10)

        self.latest_state = None
        self.latest_state_lock = threading.Lock()
        self.latest_ft = None
        self.latest_ft_t = None
        self.ft_lock = threading.Lock()

        # Twist differentiation state (all in {B}).
        self.prev_v_EinB = None
        self.prev_w_EinB = None
        self.prev_t_state = None

        self.create_subscription(
            FrankaRobotState,
            self.get_parameter("franka_state_topic").value,
            self._state_cb,
            10,
        )

        self.running = True
        self._start_sensor()
        self.timer = self.create_timer(1.0 / loop_hz, self._tick)

        self.get_logger().info(
            f"m={self.m:.4f} r={self.r.tolist()} "
            f"Ic=[{Ixx},{Iyy},{Izz},{Ixy},{Ixz},{Iyz}] "
            f"F_bias={self.F_bias.tolist()} M_bias={self.M_bias.tolist()} "
            f"z_offset={z_offset:.4f}"
        )

    def _start_sensor(self):
        decode_map = {0: DecodeMode.MODE_28_BYTE,
                      1: DecodeMode.MODE_12_BYTE,
                      2: DecodeMode.MODE_30_BYTE}
        self.sensor = KWSensor(units=self.get_parameter("units").value)
        self.sensor.connect_serial(
            port_name=self.get_parameter("serial_port").value,
            baud_rate=int(self.get_parameter("baud_rate").value),
            decode_mode=decode_map[int(self.get_parameter("decode_mode").value)],
        )
        self.sensor_thread = threading.Thread(target=self._sensor_loop, daemon=True)
        self.sensor_thread.start()

    def _sensor_loop(self):
        while self.running:
            data = self.sensor.get_current_force_data()
            # reject corrupted frames from USB UART jitter at 460800 baud
            if data and not any(abs(v) > 10000 for v in data):
                t = self.get_clock().now().nanoseconds * 1e-9
                with self.ft_lock:
                    self.latest_ft = np.asarray(data, dtype=float)
                    self.latest_ft_t = t
            time.sleep(0.0005)

    def _state_cb(self, msg: FrankaRobotState):
        with self.latest_state_lock:
            self.latest_state = msg

    @staticmethod
    def _twist_EinB(msg: FrankaRobotState):
        t = msg.o_dp_ee_c.twist
        v = np.array([t.linear.x, t.linear.y, t.linear.z])
        w = np.array([t.angular.x, t.angular.y, t.angular.z])
        s = msg.o_dp_ee_c.header.stamp
        return v, w, s.sec + s.nanosec * 1e-9

    def _tick(self):
        with self.latest_state_lock:
            state = self.latest_state
        if state is None:
            return
        with self.ft_lock:
            if self.latest_ft is None:
                return
            ft = self.latest_ft.copy()

        try:
            v_EinB, w_EinB, t_state = self._twist_EinB(state)
            q = state.o_t_ee.pose.orientation
        except AttributeError as e:
            self.get_logger().error(f"FrankaRobotState field mismatch: {e}",
                                    throttle_duration_sec=5.0)
            return

        R_BE = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        R_SB = self.R_SE @ R_BE.T

        # Finite-difference twist in {B} (inertial frame → no Ṙ·v term).
        if self.prev_v_EinB is not None and self.prev_t_state is not None:
            dt = t_state - self.prev_t_state
            if dt > 1e-6:
                a_EinB = (v_EinB - self.prev_v_EinB) / dt
                wd_EinB = (w_EinB - self.prev_w_EinB) / dt
            else:
                a_EinB = np.zeros(3); wd_EinB = np.zeros(3)
        else:
            a_EinB = np.zeros(3); wd_EinB = np.zeros(3)

        # Rotate into {S}.
        w = R_SB @ w_EinB
        wd = R_SB @ wd_EinB
        a_E = R_SB @ a_EinB
        g_S = R_SB @ G_WORLD

        # Rigid-body shift E → S (uses z_offset via r_ES).
        a_S = (a_E
               + np.cross(wd, self.r_ES)
               + np.cross(w, np.cross(w, self.r_ES)))

        self.prev_v_EinB = v_EinB
        self.prev_w_EinB = w_EinB
        self.prev_t_state = t_state

        # Non-contact wrench in {S}  (uses com_xyz via self.r).
        F_lin = self.m * (a_S - g_S)
        F_nc = (F_lin
                + self.m * np.cross(wd, self.r)
                + self.m * np.cross(w, np.cross(w, self.r))
                + self.F_bias)
        M_nc = (np.cross(self.r, F_lin)
                + self.Ic @ wd
                + np.cross(w, self.Ic @ w)
                + self.M_bias)

        F_m, M_m = ft[:3], ft[3:]
        self._publish(self.pub_raw, F_m, M_m)
        self._publish(self.pub_nc, F_nc, M_nc)
        self._publish(self.pub_contact, F_m - F_nc, M_m - M_nc)

    def _publish(self, pub, F, M):
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.sensor_frame
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, F)
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, M)
        pub.publish(msg)

    def destroy_node(self):
        self.running = False
        try:
            self.sensor_thread.join(timeout=1.0)
        except Exception:
            pass
        try:
            self.sensor.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = FrankaFTCompensationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
