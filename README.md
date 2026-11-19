# Kinova Gen3 Simulation Control

This is a standalone teaching application for the simulated Kinova Gen3 and
Robotiq 2F-85 workcell. It loads the same MuJoCo model used by the project, but
it never connects to Kortex, ROS, mc_rtc, or the physical robot.

## Included controls

- Seven-joint angular control inside the Joint Angles action editor
- Cartesian TCP control inside the Pose action editor
- Direct numeric entry for joint angles and Cartesian TCP poses
- Smooth Robotiq gripper control with a normalized target from 0 to 1. For
  the included 52.1 mm object, a target of `0.35` is the calibrated grasp
  command; `0` is fully open and `1` is fully closed.
- Standalone end-effector actions that move only the gripper
- Ordered action sequences with explicit delay steps
- Kinova-style action cards, Angular/Pose creation, and action import/export
- Rectangular, spherical, and vertical cylindrical TCP protection zones
- Editable object position and roll/pitch/yaw in the robot-base frame
- Adjustable motion speed, immediate hold, reset, and live simulation view
- Workspace zoom using the mouse wheel or the visible camera controls
- A validated starter sequence that approaches the robot-facing object side,
  picks it, follows one continuous raised Cartesian curve, places it 15 cm to
  the robot's right (`-Y` in the robot-base frame), and returns home

Protection zones are a teaching aid. They reject TCP targets and sampled TCP
paths that enter an enabled box. They are not a certified collision or safety
system and they do not check every robot link.

## Start

On a new computer, create a dedicated environment once:

```bash
cd /home/saif/devel/simulation/kinova_webapp
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

The launcher uses `python3` by default. Activate the environment before launch
when the packages are not installed system-wide:

```bash
source simulation/kinova_webapp/.venv/bin/activate
```

```bash
cd /home/saif/devel
chmod +x simulation/kinova_webapp/run.sh
simulation/kinova_webapp/run.sh
```

Open <http://127.0.0.1:8090>. To allow another laptop on the same trusted
network to open the simulator UI:

```bash
KINOVA_SIM_HOST=0.0.0.0 simulation/kinova_webapp/run.sh
```

Then open `http://ROBOT_PC_IP:8090` from the student laptop. This exposes only
the simulation application. Do not expose the port to an untrusted network.

## Operator workflow

1. Press **Reset** to place the simulated arm at its configured home posture.
   The configured posture uses the measured Kinova home values: `0.818°`,
   `14.870°`, `180.217°`, `229.780°`, `1.249°`, `55.086°`, and `89.215°`.
   The interface displays angles from 0 to 360 degrees and converts them to the
   nearest valid internal equivalent.
   Reset is an explicit simulation reinitialization. The **Home** action card
   instead commands a smooth, path-checked return using the normal motion
   controller.
2. In **Actions**, press `+` and choose **Joint Angles**, **Pose**, or **End
   Effector**. The Actions panel changes into the selected editor without
   opening another window.
3. In **Joint Angles**, type a value or use the controls. Press Enter or leave
   a numeric field to apply it. In **Pose**, edit the six Cartesian values and
   press **Apply Cartesian pose**. Joint and rotation buttons move exactly 1
   degree per click. Translation buttons move exactly 1 millimetre per click.
   The circular-arrow button opens a Kinova-style joint dial. Blue indicates
   allowed motion and red indicates the unavailable range of a limited joint.
   The numeric field remains available for precise entry.
4. In **End Effector**, set the gripper target between `0` (open) and `1`
   (closed). The gripper moves continuously and gradually to that target.
5. Use **Preview** to apply all displayed values, then name and save the action.
   End-effector actions store only a normalized gripper target and never change
   the arm pose. To revise an existing action, open its three-dot menu, choose
   **Edit action**, change its values, and press **Save changes**. Sequences that
   reference that action automatically use the updated version.
6. Build an ordered program in **Sequences**. Add saved actions and delay steps,
   then reorder them with the arrow buttons before saving the sequence.
   The included **Demo - Side pick and place 15 cm right** sequence is ready to run
   after **Reset**. Reset restores both the robot and object before each trial.
   Use **Edit** on any saved sequence to change its name, action order, or delay
   steps, then press **Save changes**. The demo deliberately pauses only for
   grasp and release; its transport phase is a smooth Bezier curve rather than
   three stop-and-go poses.
7. Define forbidden TCP volumes in **Zones**. Choose a rectangular prism,
   sphere, or cylinder. Cylinders are vertical along the robot-base Z axis.
   Test that commands crossing an enabled zone are rejected.
8. Press **Stop** at any time to hold the current simulated position.

After changing bundled actions or sequences in `var/state.json`, stop and
restart the server. Reloading the browser alone does not replace the repository
already held by a running server process.

Use the **Object** tab to change the object's position or orientation before a
student exercise. The gripper must be open. **Restore default** returns the
object to the validated side-grasp start pose at `X=0.65 m`, `Y=0 m`. The
simulated object uses the measured `143.5 x 92.7 x 52.1 mm` dimensions.

Saved actions, sequences, and zones are written under `var/` in this folder.
Delete those JSON files only when you intentionally want a clean classroom
configuration.

## Technical boundary

The model reproduces the project kinematic chain, joint limits, meshes, masses,
and inertias. The teaching console uses a bounded kinematic joint servo and
numerical inverse kinematics so commanded values remain stable and repeatable.
MuJoCo still provides the scene, geometry, rendering, contacts, and object
motion. A small grasp assist holds the object relative to the TCP only when the
closed fingers are correctly centered around it; opening the fingers releases
the object back to MuJoCo physics. Contact and gripper behavior remain
approximations. A
successful simulation sequence must therefore not be treated as approval for
the physical robot.
