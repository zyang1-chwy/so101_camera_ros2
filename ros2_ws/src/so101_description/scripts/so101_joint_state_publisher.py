#!/usr/bin/env python3
"""Read SO-101 Feetech feedback and publish standard ROS joint states.

The publisher is intentionally read-only: no goal position or torque command is
sent.  It uses the calibration created by ``lerobot-setup-motors`` so the
position reported by each STS3215 is in the same coordinate system as LeRobot.
"""

import json
import math
import os
from pathlib import Path
from typing import Any

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
ARM_JOINTS = JOINT_NAMES[:-1]
GRIPPER_URDF_MIN = math.radians(-10.0)
GRIPPER_URDF_MAX = math.radians(100.0)


class SO101JointStatePublisher(Node):
    def __init__(self) -> None:
        super().__init__("so101_joint_state_publisher")
        self.declare_parameter("driver", "feetech")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("robot_id", "so101_follower")
        self.declare_parameter("source_variant", "follower")
        self.declare_parameter("calibration_dir", "")
        self.declare_parameter("rate", 30.0)
        self.declare_parameter("topic", "/joint_states")
        self.declare_parameter("raw_topic", "/so101/raw_joint_states")
        self.declare_parameter("gripper_input_min", 0.0)
        self.declare_parameter("gripper_input_max", 100.0)
        self.declare_parameter("warn_if_static_seconds", 5.0)

        self.driver = str(self.get_parameter("driver").value)
        self.publisher = self.create_publisher(
            JointState, str(self.get_parameter("topic").value), 10
        )
        raw_topic = str(self.get_parameter("raw_topic").value)
        self.raw_publisher = (
            self.create_publisher(JointState, raw_topic, 10) if raw_topic else None
        )
        rate = float(self.get_parameter("rate").value)
        if rate <= 0.0:
            raise ValueError("rate must be greater than zero")

        self.calibration: dict[str, dict[str, int]] = {}
        self.port_handler: Any | None = None
        self.packet_handler: Any | None = None
        self.sync_reader: Any | None = None
        self.comm_success: int | None = None
        self._sample_time = self.get_clock().now()
        self._last_raw_positions: list[int] | None = None
        self._last_encoder_change_time = self._sample_time
        self._static_feedback_reported = False
        if self.driver == "feetech":
            self._connect_feetech()
        elif self.driver != "demo":
            raise ValueError("driver must be 'feetech' or 'demo'")

        self.timer = self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f"Publishing SO-101 joint states on {self.get_parameter('topic').value} "
            f"at {rate:.1f} Hz using the {self.driver} driver."
        )
        if self.raw_publisher is not None and self.driver == "feetech":
            self.get_logger().info(
                f"Publishing uncalibrated encoder counts on {raw_topic} for diagnostics."
            )

    def _calibration_path(self) -> Path:
        """Resolve the JSON produced by ``lerobot-setup-motors``."""
        supplied_path = str(self.get_parameter("calibration_dir").value)
        robot_id = str(self.get_parameter("robot_id").value)
        if supplied_path:
            candidate = Path(supplied_path).expanduser()
            return candidate if candidate.suffix == ".json" else candidate / f"{robot_id}.json"

        calibration_root = Path(
            os.environ.get(
                "HF_LEROBOT_CALIBRATION",
                Path.home() / ".cache" / "huggingface" / "lerobot" / "calibration",
            )
        ).expanduser()
        variant = str(self.get_parameter("source_variant").value)
        subdirectory = (
            Path("robots/so_follower")
            if variant == "follower"
            else Path("teleoperators/so_leader")
        )
        return calibration_root / subdirectory / f"{robot_id}.json"

    def _connect_feetech(self) -> None:
        """Open the STS3215 bus and read its calibration without motor writes."""
        try:
            import scservo_sdk
        except ImportError as error:
            raise RuntimeError(
                "The live publisher needs the 'feetech-servo-sdk' Python package. "
                "Rebuild the supplied Docker image, or install that package before retrying."
            ) from error

        calibration_path = self._calibration_path()
        if not calibration_path.is_file():
            raise RuntimeError(
                f"No LeRobot calibration was found at '{calibration_path}'. Run "
                "lerobot-setup-motors first, or provide calibration_dir:=... ."
            )
        with calibration_path.open(encoding="utf-8") as stream:
            calibration_data = json.load(stream)
        try:
            self.calibration = {
                name: {
                    field: int(calibration_data[name][field])
                    for field in ("id", "drive_mode", "range_min", "range_max")
                }
                for name in JOINT_NAMES
            }
        except (KeyError, TypeError, ValueError) as error:
            raise RuntimeError(
                f"Calibration at '{calibration_path}' does not contain the six SO-101 joints."
            ) from error

        self.port_handler = scservo_sdk.PortHandler(str(self.get_parameter("port").value))
        # The PyPI Feetech SDK has an overly-short default read timeout.  This
        # is the upstream LeRobot workaround and is essential when querying a
        # daisy-chained SO-101 bus.
        def set_packet_timeout(port_handler: Any, packet_length: int) -> None:
            port_handler.packet_start_time = port_handler.getCurrentTime()
            port_handler.packet_timeout = (
                port_handler.tx_time_per_byte * packet_length
                + port_handler.tx_time_per_byte * 3.0
                + 50
            )

        self.port_handler.setPacketTimeout = set_packet_timeout.__get__(
            self.port_handler, type(self.port_handler)
        )
        self.packet_handler = scservo_sdk.PacketHandler(0)
        self.sync_reader = scservo_sdk.GroupSyncRead(
            self.port_handler, self.packet_handler, 56, 2
        )
        self.comm_success = scservo_sdk.COMM_SUCCESS
        if not self.port_handler.openPort():
            raise ConnectionError(f"Unable to open SO-101 serial port '{self.port_handler.getPortName()}'.")
        if not self.port_handler.setBaudRate(1_000_000):
            self.port_handler.closePort()
            raise ConnectionError("Unable to set the SO-101 serial bus to 1,000,000 baud.")

    @staticmethod
    def _decode_sign_magnitude(value: int) -> int:
        """Decode the STS3215's signed 15-bit position representation."""
        return -(value & 0x7FFF) if value & 0x8000 else value

    def _read_feetech_positions(self) -> list[int]:
        """Read all STS3215 Present_Position registers in one bus transaction."""
        assert self.packet_handler is not None
        assert self.port_handler is not None
        assert self.sync_reader is not None
        assert self.comm_success is not None
        self.sync_reader.clearParam()
        for joint in JOINT_NAMES:
            if not self.sync_reader.addParam(self.calibration[joint]["id"]):
                raise RuntimeError(f"Unable to add SO-101 joint '{joint}' to the synchronous read.")

        # STS3215 Present_Position is the two-byte register at address 56.
        communication = self.sync_reader.txRxPacket()
        if communication != self.comm_success:
            raise ConnectionError(self.packet_handler.getTxRxResult(communication))
        return [
            self._decode_sign_magnitude(
                int(self.sync_reader.getData(self.calibration[joint]["id"], 56, 2))
            )
            for joint in JOINT_NAMES
        ]

    def _calibrated_position(self, joint: str, position: int) -> float:
        """Map one raw Feetech position to the LeRobot-calibrated convention."""
        motor = self.calibration[joint]
        range_min = motor["range_min"]
        range_max = motor["range_max"]
        if range_max <= range_min:
            raise ValueError(f"Invalid range in calibration for '{joint}'.")
        bounded = min(range_max, max(range_min, position))
        if joint == "gripper":
            normalized = (bounded - range_min) * 100.0 / (range_max - range_min)
            return 100.0 - normalized if motor["drive_mode"] else normalized
        midpoint = (range_min + range_max) / 2.0
        return (position - midpoint) * 360.0 / 4095.0

    def _feetech_positions(self) -> tuple[list[float], list[int]]:
        raw_positions = self._read_feetech_positions()
        calibrated = {
            joint: self._calibrated_position(joint, raw)
            for joint, raw in zip(JOINT_NAMES, raw_positions)
        }
        arm_positions = [math.radians(calibrated[joint]) for joint in ARM_JOINTS]

        gripper_min = float(self.get_parameter("gripper_input_min").value)
        gripper_max = float(self.get_parameter("gripper_input_max").value)
        if gripper_max <= gripper_min:
            raise ValueError("gripper_input_max must be greater than gripper_input_min")
        gripper_fraction = (calibrated["gripper"] - gripper_min) / (
            gripper_max - gripper_min
        )
        gripper_fraction = max(0.0, min(1.0, gripper_fraction))
        gripper_position = GRIPPER_URDF_MIN + gripper_fraction * (
            GRIPPER_URDF_MAX - GRIPPER_URDF_MIN
        )
        return [*arm_positions, gripper_position], raw_positions

    def _publish_raw_positions(self, stamp: Any, positions: list[int]) -> None:
        if self.raw_publisher is None:
            return
        message = JointState()
        message.header.stamp = stamp.to_msg()
        message.name = list(JOINT_NAMES)
        message.position = [float(position) for position in positions]
        self.raw_publisher.publish(message)

    def _report_encoder_activity(self, positions: list[int], stamp: Any) -> None:
        if self._last_raw_positions != positions:
            if self._static_feedback_reported:
                self.get_logger().info("SO-101 encoder feedback is changing again.")
            self._last_raw_positions = positions
            self._last_encoder_change_time = stamp
            self._static_feedback_reported = False
            return

        static_seconds = float(self.get_parameter("warn_if_static_seconds").value)
        elapsed = (stamp - self._last_encoder_change_time).nanoseconds / 1e9
        if static_seconds > 0.0 and elapsed >= static_seconds and not self._static_feedback_reported:
            self.get_logger().warning(
                "Feetech reads are connected but all encoder counts are unchanged. "
                "Move the follower arm with its torque disabled, verify the selected "
                "USB port is its bus, and inspect /so101/raw_joint_states."
            )
            self._static_feedback_reported = True

    def _demo_positions(self) -> list[float]:
        seconds = (self.get_clock().now() - self._sample_time).nanoseconds / 1e9
        return [
            0.65 * math.sin(0.55 * seconds),
            0.55 * math.sin(0.45 * seconds + 0.5),
            -0.70 * math.sin(0.45 * seconds + 0.5),
            0.45 * math.sin(0.85 * seconds),
            1.2 * math.sin(0.70 * seconds),
            0.5 + 0.5 * math.sin(1.2 * seconds),
        ]

    def _publish(self) -> None:
        try:
            stamp = self.get_clock().now()
            if self.driver == "feetech":
                positions, raw_positions = self._feetech_positions()
                self._publish_raw_positions(stamp, raw_positions)
                self._report_encoder_activity(raw_positions, stamp)
            else:
                positions = self._demo_positions()
        except Exception as error:  # Serial failures should be visible instead of publishing stale poses.
            self.get_logger().error(f"Unable to read SO-101 feedback: {error}")
            self.get_context().shutdown()
            return

        message = JointState()
        message.header.stamp = stamp.to_msg()
        message.name = list(JOINT_NAMES)
        message.position = positions
        self.publisher.publish(message)

    def destroy_node(self) -> bool:
        if self.port_handler is not None:
            try:
                self.port_handler.closePort()
            except Exception as error:  # Keep ROS shutdown robust if USB is gone.
                self.get_logger().warning(f"Unable to disconnect SO-101 cleanly: {error}")
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = SO101JointStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
