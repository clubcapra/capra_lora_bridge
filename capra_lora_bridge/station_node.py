"""
capra_lora_bridge - station node
=================================
Subscribes to /rove/to_robot/* topics, keeps the latest value of each,
and sends a packed UDP datagram at a configurable frequency.

Parameters (ROS)
----------------
remote_ip       : str   - robot IP                    (default "192.168.1.2")
remote_port     : int   - robot RX port               (default 5000)
local_port      : int   - this node's RX port         (default 5001)
publish_rate_hz : float - transmit frequency in Hz    (default 10.0)
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import TwistStamped
from capra_control_msgs.msg import BoolStamped, FlippersStamped, OvisStamped

from capra_lora_bridge.packet import (
    pack_station_to_robot,
    unpack_robot_to_station,
    DRIVE_NAMES,
    OVIS_JOINT_NAMES,
)
from capra_lora_bridge.udp_transport import UdpTransport

# Robot-to-station re-published topics (for monitoring at station)
from std_msgs.msg import Bool
from std_msgs.msg import Float32MultiArray


class StationNode(Node):

    def __init__(self):
        super().__init__("capra_lora_bridge_station")

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter("remote_ip", "192.168.1.2")
        self.declare_parameter("remote_port", 5000)
        self.declare_parameter("local_port", 5001)
        self.declare_parameter("publish_rate_hz", 10.0)

        remote_ip = self.get_parameter("remote_ip").value
        remote_port = self.get_parameter("remote_port").value
        local_port = self.get_parameter("local_port").value
        rate_hz = self.get_parameter("publish_rate_hz").value

        # ── Latest values (None = not received yet) ───────────────────────────
        self._enable: bool = False
        self._estop: bool = False
        self._cmd_lin_x: float = 0.0
        self._cmd_ang_z: float = 0.0
        self._flipper_fl: float = 0.0
        self._flipper_rl: float = 0.0
        self._flipper_fr: float = 0.0
        self._flipper_rr: float = 0.0
        self._ovis_joints: list = [0.0] * 6

        # Timestamp forwarded from the original command
        self._ts_sec: int = 0
        self._ts_nsec: int = 0

        # ── Subscriptions (station → robot data) ─────────────────────────────
        self.create_subscription(
            BoolStamped,
            "/rove/to_robot/enable_stamped",
            self._cb_enable,
            10,
        )
        self.create_subscription(
            BoolStamped,
            "/rove/to_robot/estop_stamped",
            self._cb_estop,
            10,
        )
        self.create_subscription(
            TwistStamped,
            "/rove/to_robot/cmd_vel",
            self._cb_cmd_vel,
            10,
        )
        self.create_subscription(
            FlippersStamped,
            "/rove/to_robot/flippers_cmd",
            self._cb_flippers,
            10,
        )
        self.create_subscription(
            OvisStamped,
            "/rove/to_robot/ovis_cmd",
            self._cb_ovis,
            10,
        )

        # ── Publishers (robot → station monitoring) ───────────────────────────
        self._pub_errors = self.create_publisher(
            Float32MultiArray, "/rove/lora/drive_errors", 10
        )
        self._pub_temps = self.create_publisher(
            Float32MultiArray, "/rove/lora/drive_temperatures", 10
        )
        self._pub_ovis_pos = self.create_publisher(
            Float32MultiArray, "/rove/lora/ovis_positions", 10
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

        # ── TX timer ─────────────────────────────────────────────────────────
        period = 1.0 / rate_hz
        self.create_timer(period, self._tx_tick)

        self.get_logger().info(
            f"[station] started | TX→{remote_ip}:{remote_port} "
            f"RX←:{local_port} @ {rate_hz} Hz"
        )

    # ── Subscription callbacks ────────────────────────────────────────────────

    def _cb_enable(self, msg: BoolStamped):
        self._enable = msg.data
        self._update_ts(msg.header)

    def _cb_estop(self, msg: BoolStamped):
        self._estop = msg.data
        self._update_ts(msg.header)

    def _cb_cmd_vel(self, msg: TwistStamped):
        self._cmd_lin_x = msg.twist.linear.x
        self._cmd_ang_z = msg.twist.angular.z
        self._update_ts(msg.header)

    def _cb_flippers(self, msg: FlippersStamped):
        self._flipper_fl = msg.flippers.front_left
        self._flipper_rl = msg.flippers.rear_left
        self._flipper_fr = msg.flippers.front_right
        self._flipper_rr = msg.flippers.rear_right
        self._update_ts(msg.header)

    def _cb_ovis(self, msg: OvisStamped):
        self._ovis_joints = [
            msg.ovis.joint_1,
            msg.ovis.joint_2,
            msg.ovis.joint_3,
            msg.ovis.joint_4,
            msg.ovis.joint_5,
            msg.ovis.joint_6,
        ]
        self._update_ts(msg.header)

    def _update_ts(self, header):
        """Use the most recent command timestamp as the frame timestamp."""
        t = header.stamp
        # Keep the latest timestamp seen across all topics
        new_ns = t.sec * 1_000_000_000 + t.nanosec
        cur_ns = self._ts_sec * 1_000_000_000 + self._ts_nsec
        if new_ns > cur_ns:
            self._ts_sec = t.sec
            self._ts_nsec = t.nanosec

    # ── TX tick ───────────────────────────────────────────────────────────────

    def _tx_tick(self):
        data = pack_station_to_robot(
            timestamp_sec=self._ts_sec,
            timestamp_nanosec=self._ts_nsec,
            enable=self._enable,
            estop=self._estop,
            cmd_vel_linear_x=self._cmd_lin_x,
            cmd_vel_angular_z=self._cmd_ang_z,
            flipper_front_left=self._flipper_fl,
            flipper_rear_left=self._flipper_rl,
            flipper_front_right=self._flipper_fr,
            flipper_rear_right=self._flipper_rr,
            ovis_joints=self._ovis_joints,
        )
        self._udp.send(data)

    # ── RX (robot telemetry) ──────────────────────────────────────────────────

    def _on_udp_receive(self, data: bytes):
        try:
            unpacked = unpack_robot_to_station(data)
        except ValueError as exc:
            self.get_logger().warn(f"[RX] bad packet: {exc}")
            return

        errors_msg = Float32MultiArray()
        errors_msg.data = [float(e) for e in unpacked["axis_errors"]]
        self._pub_errors.publish(errors_msg)

        temps_msg = Float32MultiArray()
        temps_msg.data = unpacked["temperatures"]
        self._pub_temps.publish(temps_msg)

        ovis_msg = Float32MultiArray()
        ovis_msg.data = unpacked["ovis_positions"]
        self._pub_ovis_pos.publish(ovis_msg)

    def destroy_node(self):
        self._udp.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
