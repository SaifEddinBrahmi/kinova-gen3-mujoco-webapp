# Kinova Gen3 Simulation Control

This is a standalone teaching application for the simulated Kinova Gen3 and
Robotiq 2F-85 workcell. Its default backend is self-contained, while the
optional mc_rtc backend connects the same web interface to the MuJoCo model and
the existing ROS 2 controller.

## Included controls

- Seven-joint angular control inside the Joint Angles action editor
- Cartesian TCP control inside the Pose action editor
- Direct numeric entry for joint angles and Cartesian TCP poses
- Smooth Robotiq gripper control with a normalized target from 0 to 1. For
  the included 52.1 mm object, a target of `0.35` is the calibrated grasp
  command; `0` is fully open and `1` is fully closed.
- Standalone end-effector actions that move only the gripper
- A high-level **Pick & Place** action that keeps the grasp frame, TCP offset,
  lift, transfer, release, and retreat inside the mc_rtc QP controller
- Ordered action sequences with explicit delay steps
- Kinova-style action cards, Angular/Pose creation, and action import/export
- Rectangular, spherical, and vertical cylindrical TCP protection zones
- Editable object position and roll/pitch/yaw in the robot-base frame
- Adjustable motion speed, immediate hold, reset, and live simulation view
- Interactive workspace camera: drag to orbit, Shift-drag or right-drag to
  pan, and use the mouse wheel or visible controls to zoom
- A visible D435-style camera and stand loaded from the active eye-to-hand
  calibration, with RGB, depth, mask, and detection views
- OpenCV HSV segmentation with editable thresholds, pixel centroid, metric
  depth, camera-frame coordinates, and robot-base coordinates
- An S2-only Code Lab with six guided browser exercises: mask logic, centroid,
  robust depth, camera deprojection, camera-to-base transformation, and safe
  target qualification
- Two starter programs for the same 15 cm rightward pick and place: an ordered
  action sequence for the default kinematic backend and one atomic QP action
  for the `mc_rtc` backend

Protection zones are a teaching aid. They reject TCP targets and sampled TCP
paths that enter an enabled box. They are not a certified collision or safety
system and they do not check every robot link.

The virtual RGB-D sensor is a teaching model. Its depth is noise-free unless
noise is added explicitly, and the OpenCV detector reports a visible surface
point rather than a full 6D object pose. See
[`TP_VISION_GUIDE.md`](TP_VISION_GUIDE.md) for the student exercise.

### S2 Code Lab

Open **Code Lab** after selecting S2. The student works through the tasks in
order and presses **Run tests** after each function. The editor saves progress
in the browser, so separate student browsers do not share answers. The tests
are local deterministic JavaScript checks; no student code is uploaded or
executed by the server.

Recommended classroom order:

1. Build a foreground decision from HSV values.
2. Compute an image centroid and reject a weak mask.
3. Estimate depth with invalid-sample rejection and a median.
4. Deproject the pixel centre into camera coordinates.
5. Apply the calibrated rigid transform into the robot-base frame.
6. Qualify a target against workspace limits and a restricted zone.

Use the live **Vision** tab to connect each function to the simulated RGB-D
pipeline. After a student passes a task, ask for a short explanation before
allowing the next task. The **Show hint** button is intentionally available;
the **Instructor solution** button uses the classroom PIN `2468` in this local
teaching build. This is a courtesy lock, not a security mechanism. The
solutions are bundled in the browser application and should not be treated as
secret assessment material.

## Classroom modes

The same app supports two independent teaching stages. The mode is selected at
startup, so students cannot accidentally enter the vision exercise during the
first session:

- **S1: Robot Motion and Programming** keeps the robot workspace, actions,
  sequences, object pose, gripper, and protection zones. The D435 model,
  sensor views, and Vision tab are hidden.
- **S2: Vision-Guided Manipulation** includes everything in S1 and adds the
  calibrated virtual D435, RGB/depth/mask/detection views, and the Vision tab.

Launch S1:

```bash
KINOVA_SIM_MODE=s1 simulation/kinova_webapp/run.sh
```

Launch S2:

```bash
KINOVA_SIM_MODE=s2 simulation/kinova_webapp/run.sh
```

The default is S2. Stop the server before switching modes. The mode works with
both the default kinematic backend and the optional isolated mc_rtc backend:

```bash
simulation/kinova_webapp/run.sh --backend mc_rtc --mode s1
simulation/kinova_webapp/run.sh --backend mc_rtc --mode s2
```

The mode only affects this teaching simulator and its browser presentation. It
does not change the physical-robot controller, calibration files, FoundationPose
pipeline, RTMPose pipeline, or any real-robot configuration.

## Start

On a new Linux computer, open a terminal in the folder containing `run.sh`.
The kinematic backend loads its model and meshes from `assets/kinova_gen3/`;
it does not require the parent workspace or ROS 2.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
./run.sh --backend kinematic --mode s1
```

For S2, the standalone simulator uses the virtual camera pose from the
bundled model. Set `KINOVA_SIM_CALIBRATION` to an eye-to-hand calibration
file if you need to override it.

Open <http://127.0.0.1:8101> (student by default). To allow another laptop on the same trusted
network to open the simulator UI:

```bash
./run.sh --backend kinematic --mode s1 --host 0.0.0.0
```

Then open `http://ROBOT_PC_IP:8101` from the student laptop. This exposes only
the simulation application. Do not expose the port to an untrusted network.

### Parallel kinematic instances

For parallel student sessions, use a unique numbered instance for each
student. The launcher assigns port `8100 + student number` and creates a
separate state file under `var/instances/`:

```bash
./simulation/kinova_webapp/run.sh \
  --backend kinematic \
  --mode s1 \
  --instance student01 \
  --host 0.0.0.0
```

The launcher prints the URL, for example:

```text
Instance: student01
Student URL: http://ROBOT_PC_IP:8101/
```

Run the command once per student. Use `student02`, `student03`, and so on.
Each process has its own port and saved actions, sequences, object settings,
and protection zones. This parallel-instance option is for the kinematic
backend; the mc_rtc backend remains a single controller instance for now.

### mc_rtc QP mode

For the simulated robot, use `mc_mujoco`. It advances the MuJoCo model and
runs the same `MyFirstFSMController` and mc_rtc QP tasks used by the control
stack. Do not replace it with `mc_rtc_ticker`: that executable is intended for
the real-robot/display runtime and does not provide the MuJoCo physics loop
needed by this simulation.

The webapp can send joint targets, Cartesian targets, gripper commands, and
pick-and-place commands to the isolated simulation controller. Joint jog uses
the mc_rtc posture task and the QP; it does not write MuJoCo state directly.
The recommended one-command launch is:

```bash
./simulation/kinova_webapp/run.sh --backend mc_rtc --mode s2
```

This starts `mc_mujoco`, waits for `MyFirstFSMController` to become ready, and
then starts the HTTP gateway. Press `Ctrl+C` to stop both processes. The
controller log is saved under `/tmp/kinova_webapp_ros_logs/`.

For debugging the controller in a separate terminal, keep the two-terminal
form available:

```bash
# Terminal 1
./simulation/kinova_webapp/scripts/run_mc_rtc_sim.sh

# Terminal 2
./simulation/kinova_webapp/run.sh --backend mc_rtc --external-mc-rtc
```

The simulation launcher uses a dedicated profile at
[`config/mc_rtc_sim.yaml`](config/mc_rtc_sim.yaml). It disables the physical
Kinova encoder observer because MuJoCo supplies simulated joint measurements
directly. The real-robot configuration in `~/.config/mc_rtc` and the installed
controller profile are not modified.

The simulation controller is isolated under `controller/source/`,
`controller/build/`, and `controller/install/`. Its webapp telemetry, TP mode,
and simulation-only FSM state are loaded only through the private controller
path in `config/mc_rtc_sim.yaml`. The normal physical controller remains under
`/home/saif/devel/install` and is rebuilt separately from
`sandbox/my_first_fsm_controller`.

In this mode the browser never writes MuJoCo state. Commands travel through
ROS 2 to `MyFirstFSMController`, which applies mc_rtc tasks and constraints.
Measured joints, TCP pose, gripper state, and controller status return through
the `/kinova_webapp/*` telemetry topics. The browser then renders a read-only
MuJoCo mirror from that telemetry, so the native `mc_mujoco` window does not
need to be visible. Actions, sequences, delay steps, object pose editing, and
protection zones remain available in the same browser interface. Object pose
editing changes the browser teaching view; it does not rewrite the QP-owned
MuJoCo state.
In mc_rtc mode, sequences wait for joint, gripper, Cartesian, and pick-and-place
targets to reach their feedback conditions before advancing to the next action.
Cartesian and gripper actions can be combined in one continuous sequence.
Pick-and-place remains one atomic action because the controller owns its full
pregrasp, grasp, lift, transfer, release, and retreat path. Joint actions must
also remain in a joint-only sequence. The interface rejects a mixed-mode
sequence before motion starts instead of silently inserting a return-home
transition between small actions.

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
   After **Reset**, run **Demo - Kinematic pick and place 15 cm right** in the
   default backend or **Demo - QP pick and place 15 cm right** in `mc_rtc` mode.
   The interface disables a program when it is incompatible with the active
   backend. Reset restores both the robot and object before each trial.
   Use **Edit** on any saved sequence to change its name, action order, or delay
   steps, then press **Save changes**. The high-level pick-and-place action
   keeps the phase timing and TCP transform in the mc_rtc state, so the browser
   sequence does not split one grasp into incompatible raw TCP targets.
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
and inertias. The default teaching console uses a bounded kinematic joint servo
and numerical inverse kinematics so commanded values remain stable and
repeatable. MuJoCo still provides the scene, geometry, rendering, contacts, and
object motion. A small grasp assist holds the object relative to the TCP only
when the closed fingers are correctly centered around it; opening the fingers
releases the object back to MuJoCo physics. Contact and gripper behavior remain
approximations.

The controller-backed architecture is documented in
[`MC_RTC_ARCHITECTURE.md`](MC_RTC_ARCHITECTURE.md). In that architecture the
webapp sends targets to `MyFirstFSMController`, `mc_rtc` solves the QP, and
`mc_mujoco` advances the Kinova model. The current repository keeps the
kinematic backend as the default. A successful kinematic simulation sequence
must not be treated as approval for the physical robot or as evidence that the
mc_rtc QP is active.

To run the QP-backed simulation with one command:

```sh
./simulation/kinova_webapp/run.sh --backend mc_rtc --mode s2
```

The launcher starts the MuJoCo process, waits for the controller, starts the
webapp, and stops both processes when the command is interrupted. For the
two-terminal debugging workflow, use `scripts/run_mc_rtc_sim.sh` in the first terminal
and `run.sh --backend mc_rtc --external-mc-rtc` in the second.

The QP launcher disables the native MuJoCo renderer and the separate mc_rtc GUI
overlay by default. This leaves the browser as the only visible interface while
`mc_mujoco` continues to run the physics and the mc_rtc QP in the background.
To inspect the native MuJoCo window for debugging only, use:

```sh
KINOVA_MUJOCO_GUI=1 ./simulation/kinova_webapp/scripts/run_mc_rtc_sim.sh
```

For a headless QP run, no `DISPLAY`, X11 access, or MuJoCo window is needed.
The browser mirror uses the same robot XML and the measured QP joint telemetry.

To verify the QP independently of the desktop renderer, run:

```sh
./simulation/kinova_webapp/scripts/run_mc_rtc_sim.sh --without-visualization
```

You should see `MyFirstFSMController init done` and
`[mc_mujoco] Initialized successful.`. The browser gateway can then be started
with `run.sh --backend mc_rtc --external-mc-rtc`. No desktop renderer or
software OpenGL setting is needed for normal use.

The ROS command and telemetry path is implemented in
[`mc_rtc_bridge.py`](mc_rtc_bridge.py). It publishes the existing TP candidate,
gripper, destination, start, cancel, home, Cartesian, joint-target, and
telemetry topics. The joint-target topic is
`/kinova_webapp/joint_targets` and carries seven arm-joint values in radians.
It exists only in the isolated simulation controller.
The backend adapter is in [`mc_rtc_backend.py`](mc_rtc_backend.py). Full motion
validation must be done on the host with a working ROS 2 DDS interface.
