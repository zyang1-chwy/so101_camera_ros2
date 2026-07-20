#!/usr/bin/env python3
"""Experimental SO-101 publisher with model-space elbow calibration.

This leaves the established publisher untouched.  It reuses the same
read-only Feetech transport and LeRobot calibration, but maps ``elbow_flex``
from the symmetric calibrated degree span onto the Isaac USD's asymmetric
``[-100, 90]`` degree interval before publishing ``sensor_msgs/JointState``.
"""

import rclpy

from so101_joint_state_publisher import SO101JointStatePublisher
from so101_model_joint_mapping import calibrated_degrees_to_model_degrees


class SO101ModelSpaceJointStatePublisher(SO101JointStatePublisher):
    """Test the USD elbow range mapping without changing the main publisher."""

    def _calibrated_position(self, joint: str, position: int) -> float:
        calibrated_degrees = super()._calibrated_position(joint, position)
        if joint != "elbow_flex":
            return calibrated_degrees

        motor = self.calibration[joint]
        return calibrated_degrees_to_model_degrees(
            joint,
            calibrated_degrees,
            range_min=motor["range_min"],
            range_max=motor["range_max"],
        )


def main() -> None:
    rclpy.init()
    node = SO101ModelSpaceJointStatePublisher()
    node.get_logger().warning(
        "Using the experimental model-space elbow mapping; the standard publisher is unchanged."
    )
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
