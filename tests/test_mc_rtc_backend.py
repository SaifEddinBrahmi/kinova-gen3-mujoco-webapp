import unittest

from simulation.kinova_webapp.app.mc_rtc_backend import McRtcBackend
from simulation.kinova_webapp.app.simulator import MotionRejected


class McRtcSequenceValidationTests(unittest.TestCase):
    def test_cartesian_and_gripper_actions_share_one_mode(self):
        McRtcBackend._validate_sequence_actions(
            [
                {"type": "cartesian"},
                {"type": "gripper"},
                {"type": "cartesian"},
            ]
        )

    def test_pick_place_must_be_atomic(self):
        with self.assertRaisesRegex(MotionRejected, "only motion action"):
            McRtcBackend._validate_sequence_actions(
                [{"type": "pick_place"}, {"type": "cartesian"}]
            )

    def test_joint_and_cartesian_modes_cannot_be_mixed(self):
        with self.assertRaisesRegex(MotionRejected, "cannot mix joint"):
            McRtcBackend._validate_sequence_actions(
                [{"type": "joint"}, {"type": "cartesian"}]
            )


if __name__ == "__main__":
    unittest.main()
