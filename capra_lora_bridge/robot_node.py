"""
capra_lora_bridge - robot node
================================
Receives packed UDP datagrams from the station and publishes to /rove/lora/*.
Subscribes to /dynamic_joint_states and /joint_states, packs telemetry,
and sends it back to the station at a configurable frequency.

Parameters (ROS)
----------------
remote_ip       : str   - station IP                  (default "192.168.1.1")
remote_port     : int   - station RX port             (default 5001)
local_port      : int   - this node's RX port         (default 5000)
publish_rate_hz : float - telemetry TX frequency Hz   (default 10.0)
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from builtin_interfaces.msg import Time as TimeMsg

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from control_msgs.msg import DynamicJointState
from capra_control_msgs.msg import BoolStamped, FlippersStamped, OvisStamped
from capra_control_msgs.msg import Flippers, Ovis

from capra_lora_bridge.packet import (
    pack_robot_to_station,
    unpack_station_to_robot,
    DRIVE_NAMES,
    OVIS_JOINT_NAMES,
)
from capra_lora_bridge.udp_transport import UdpTransport


class RobotNode(Node):

    def __init__(self):
        super().__init__("capra_lora_bridge_robot")

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter("remote_ip", "192.168.1.1")
        self.declare_parameter("remote_port", 5001)
        self.declare_parameter("local_port", 5000)
        self.declare_parameter("publish_rate_hz", 10.0)

        remote_ip = self.get_parameter("remote_ip").value
        remote_port = self.get_parameter("remote_port").value
        local_port = self.get_parameter("local_port").value
        rate_hz = self.get_parameter("publish_rate_hz").value

        # ── Telemetry state (latest from joint topics) ────────────────────────
        # axis_errors[i] = True if drive i has error (axis_error != 0)
        self._axis_errors: list = [False] * 8
        # temperatures[i] = °C float or None if not seen yet
        self._temperatures: list = [None] * 8
        # ovis positions (from joint_states, ovis_joint_1..6)
        self._ovis_positions: list = [0.0] * 6

        # ── Publishers (/rove/lora/* – consumed by other nodes on the robot) ──
        self._pub_enable = self.create_publisher(
            BoolStamped, "/rove/lora/enable_stamped", 10
        )
        self._pub_estop = self.create_publisher(
            BoolStamped, "/rove/lora/estop_stamped", 10
        )
        self._pub_cmd_vel = self.create_publisher(
            TwistStamped, "/rove/lora/cmd_vel", 10
        )
        self._pub_flippers = self.create_publisher(
            FlippersStamped, "/rove/lora/flippers_cmd", 10
        )
        self._pub_ovis = self.create_publisher(
            OvisStamped, "/rove/lora/ovis_cmd", 10
        )

        # ── Subscriptions (telemetry sources) ────────────────────────────────
        self.create_subscription(
            DynamicJointState,
            "/dynamic_joint_states",
            self._cb_dynamic_joint_states,
            10,
        )
        self.create_subscription(
            JointState,
            "/joint_states",
            self._cb_joint_states,
            10,
        )

        # ── UDP transport ─────────────────────────────────────────────────────
        self._udp = UdpTransport(
            remote_ip=remote_ip,
            remote_port=remote_port,
            local_port=local_port,
            on_receive=self._on_udp_receive,
            logger=self.get_logger(),
        )
        self._udp.start()

        # ── Telemetry TX timer ────────────────────────────────────────────────
        period = 1.0 / rate_hz
        self.create_timer(period, self._tx_tick)

        self.get_logger().info(
            f"[robot] started | TX→{remote_ip}:{remote_port} "
            f"RX←:{local_port} @ {rate_hz} Hz"
        )

    # ── UDP RX (station commands) ─────────────────────────────────────────────

    def _on_udp_receive(self, data: bytes):
        try:
            pkt = unpack_station_to_robot(data)
        except ValueError as exc:
            self.get_logger().warn(f"[RX] bad packet: {exc}")
            return

        now = self.get_clock().now()
        stamp = TimeMsg(sec=pkt["timestamp_sec"], nanosec=pkt["timestamp_nanosec"])

        # enable
        enable_msg = BoolStamped()
        enable_msg.header.stamp = stamp
        enable_msg.data = pkt["enable"]
        self._pub_enable.publish(enable_msg)

        # estop
        estop_msg = BoolStamped()
        estop_msg.header.stamp = stamp
        estop_msg.data = pkt["estop"]
        self._pub_estop.publish(estop_msg)

        # cmd_vel
        cmd_vel_msg = TwistStamped()
        cmd_vel_msg.header.stamp = stamp
        cmd_vel_msg.twist.linear.x = pkt["cmd_vel_linear_x"]
        cmd_vel_msg.twist.angular.z = pkt["cmd_vel_angular_z"]
        self._pub_cmd_vel.publish(cmd_vel_msg)

        # flippers
        flippers_msg = FlippersStamped()
        flippers_msg.header.stamp = stamp
        flippers_msg.flippers = Flippers(
            control_mode=0,  # not used
            front_left=pkt["flipper_front_left"],
            rear_left=pkt["flipper_rear_left"],
            front_right=pkt["flipper_front_right"],
            rear_right=pkt["flipper_rear_right"],
        )
        self._pub_flippers.publish(flippers_msg)

        # ovis
        ovis_msg = OvisStamped()
        ovis_msg.header.stamp = stamp
        j = pkt["ovis_joints"]
        ovis_msg.ovis = Ovis(
            joint_1=j[0],
            joint_2=j[1],
            joint_3=j[2],
            joint_4=j[3],
            joint_5=j[4],
            joint_6=j[5],
        )
        self._pub_ovis.publish(ovis_msg)

    # ── Joint state callbacks ─────────────────────────────────────────────────

    def _cb_dynamic_joint_states(self, msg: DynamicJointState):
        """
        Extract axis_error and fet_temperature per drive.
        DynamicJointState structure:
          joint_names: [str, ...]
          interface_values: [InterfaceValue, ...]
            InterfaceValue.interface_names: [str, ...]
            InterfaceValue.values: [float, ...]
        """
        # Build lookup: joint_name → {interface_name: value}
        joint_data: dict = {}
        for jname, iv in zip(msg.joint_names, msg.interface_values):
            joint_data[jname] = dict(zip(iv.interface_names, iv.values))

        for i, drive in enumerate(DRIVE_NAMES):
            interfaces = joint_data.get(drive, {})

            # axis_error – 0 means OK
            if "axis_error" in interfaces:
                self._axis_errors[i] = interfaces["axis_error"] != 0.0

            # fet_temperature
            if "fet_temperature" in interfaces:
                self._temperatures[i] = interfaces["fet_temperature"]

    def _cb_joint_states(self, msg: JointState):
        """
        Extract ovis joint positions by name.
        Joint order in the message is not guaranteed (ros_control populates
        it dynamically), so we look up by name.
        """
        name_to_pos = dict(zip(msg.name, msg.position))
        for i, jname in enumerate(OVIS_JOINT_NAMES):
            if jname in name_to_pos:
                self._ovis_positions[i] = name_to_pos[jname]

    # ── Telemetry TX ──────────────────────────────────────────────────────────

    def _tx_tick(self):
        data = pack_robot_to_station(
            axis_errors=self._axis_errors,
            temperatures=[t if t is not None else 0.0 for t in self._temperatures],
            ovis_positions=self._ovis_positions,
        )
        self._udp.send(data)

    def destroy_node(self):
        self._udp.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
