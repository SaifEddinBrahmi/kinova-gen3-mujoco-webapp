# Browser Calibration Exercise

The S2 interface contains a separate **Calibration** section for the simulated
camera. It does not modify the physical robot calibration files.

## What is simulated

- The exact 7 x 5 ChArUco board is rigidly attached at the front of the
  simulated Robotiq gripper. It uses `DICT_5X5_1000`, 35 mm squares, 26 mm markers, marker IDs
  `0` to `16`, and 24 ChArUco corners.
- The board keeps the previous orientation and is mounted beyond the finger
  pads at the gripper end; its plane is perpendicular to the TCP/gripper axis.
- The virtual D435 renders the board into an RGB image.
- OpenCV detects ArUco markers and interpolated ChArUco corners in that image.
- Each accepted sample pairs the detected camera-to-board pose with the robot
  TCP pose.
- The recommended 18-pose route uses the same accepted labels and Cartesian
  translation/RPY offsets as the physical Kinova calibration run. The browser
  solves those targets for the simulated Kinova joints.
- The browser computes and validates an eye-to-hand camera-to-base transform.

This is a simulator exercise. It teaches the same eye-to-hand relationship as
the physical workflow, but it is not a replacement for the real ChArUco
calibration procedure.

## Student workflow

1. Start the simulator in S2 mode.
2. Open the **Calibration** tab. The board becomes visible on the tool.
3. Select **Show next pose**. The selected joint angles appear in the pose card.
4. Select **Move to pose** and wait until the interface reports **Pose reached
   and D435 image updated**. The capture button is enabled automatically.
5. Select **Capture observation**.
6. Repeat until the counter reaches 18 accepted observations. At least 12 are
   required for computation. The virtual detector accepts a view with at least
   4 ChArUco corners; the oblique edge view uses the planar iterative-PnP
   fallback. The
   board remains centred on the gripper and perpendicular
   to the TCP/gripper axis, as in the physical calibration setup. A capture is
   also rejected if the robot has not settled.
7. Select **Compute calibration**.
8. Select **Validate** and check the holdout result.
9. Select **Apply simulated result** only to test the student estimate in the
   virtual perception panel.
10. Select **Restore reference** before returning to the normal S2 exercises.

The reference transform remains available throughout the session. Applying a
student result changes only the simulator's displayed camera-to-base transform;
it does not overwrite `calibration/charuco/results/` or any physical-robot
configuration.

## Instructor note

For the real robot, use the existing ChArUco calibration runbook and the
physical camera/robot workflow. The browser section is intentionally isolated
so students can practise the same pose diversity, paired observations,
validation, and restore behavior without risking the real calibration. The
simulator route is a teaching mirror of the physical route, not a replacement
for the real calibration result.
