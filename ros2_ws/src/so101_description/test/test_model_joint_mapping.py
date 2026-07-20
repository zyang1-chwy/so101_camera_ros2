import math
import sys
import unittest
from pathlib import Path


SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS_DIR))

from so101_model_joint_mapping import calibrated_degrees_to_model_degrees


class ModelJointMappingTest(unittest.TestCase):
    def test_original_elbow_calibration_maps_endpoints_and_midpoint_to_usd(self):
        source_half_span = (2964 - 776) * 180.0 / 4095.0

        self.assertAlmostEqual(
            calibrated_degrees_to_model_degrees(
                "elbow_flex", -source_half_span, range_min=776, range_max=2964
            ),
            -100.0,
        )
        self.assertAlmostEqual(
            calibrated_degrees_to_model_degrees(
                "elbow_flex", 0.0, range_min=776, range_max=2964
            ),
            -5.0,
        )
        self.assertAlmostEqual(
            calibrated_degrees_to_model_degrees(
                "elbow_flex", source_half_span, range_min=776, range_max=2964
            ),
            90.0,
        )

    def test_elbow_mapping_has_the_expected_scale_and_offset(self):
        source_half_span = (2964 - 776) * 180.0 / 4095.0
        expected = -5.0 + 30.0 * (95.0 / source_half_span)

        mapped = calibrated_degrees_to_model_degrees(
            "elbow_flex", 30.0, range_min=776, range_max=2964
        )

        self.assertTrue(math.isfinite(mapped))
        self.assertAlmostEqual(mapped, expected)


if __name__ == "__main__":
    unittest.main()
