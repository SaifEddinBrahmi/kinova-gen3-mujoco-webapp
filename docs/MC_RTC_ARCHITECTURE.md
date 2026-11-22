# mc_rtc QP Architecture

## Purpose

The web application is a teaching interface. It should describe the requested
motion, while `mc_rtc` remains responsible for solving the robot motion
problem. The browser must not calculate joint trajectories or write MuJoCo
joint states directly in the final architecture.

## Target data flow

```text
Browser
  | HTTP/JSON
  v
Python web gateway
  | ROS 2 topics and status subscriptions
  v
MyFirstFSMController running in mc_mujoco
  | mc_tasks targets and constraints
  v
mc_rtc QP solver
  | torque or position command produced by the controller
  v
MuJoCo Kinova Gen3 model
```

The browser remains responsible for actions, sequences, delays, object pose
editing, and protection-zone requests. The controller remains responsible for
interpolation, posture regulation, Cartesian tracking, joint limits, collision
constraints, and the final command sent to MuJoCo.

## Existing mc_rtc interface

The current controller already provides the useful TP pick-and-place topics:

| Purpose | Topic | Message |
| --- | --- | --- |
| Pregrasp target | `/tp_pick_place/candidate/pregrasp_pose` | `geometry_msgs/msg/PoseStamped` |
| Grasp target | `/tp_pick_place/candidate/grasp_pose` | `geometry_msgs/msg/PoseStamped` |
| Open gripper | `/tp_pick_place/candidate/open` | `std_msgs/msg/Float64` |
| Close gripper | `/tp_pick_place/candidate/close_command` | `std_msgs/msg/Float64` |
| Destination offset | `/tp_pick_place/destination_offset` | controller-defined TP message |
| Start sequence | `/tp_pick_place/start` | `std_msgs/msg/Bool` |
| Cancel sequence | `/tp_pick_place/cancel` | `std_msgs/msg/Bool` |
| Return home | `/tp_pick_place/home` | `std_msgs/msg/Bool` |
| Controller status | `/tp_pick_place/controller_status` | `std_msgs/msg/String` |

The webapp telemetry topics are:

| Measurement | Topic | Message |
| --- | --- | --- |
| Arm joints | `/kinova_webapp/joints` | `std_msgs/msg/Float64MultiArray` |
| TCP pose | `/kinova_webapp/tcp_pose` | `geometry_msgs/msg/PoseStamped` |
| Gripper state | `/kinova_webapp/gripper` | `std_msgs/msg/Float64` |

The exact message type for the destination offset must remain identical to the
message used by the existing controller. It must not be replaced with an ad
hoc JSON or topic type.

## Backend contract

The HTTP layer should call a backend with these operations:

```text
state()
reset()
stop()
go_home()
set_joint_target(joints)
set_cartesian_target(position, quaternion)
set_gripper(target)
execute_action(action)
execute_sequence(sequence)
```

Two implementations are allowed:

1. `KinematicBackend`: the current MuJoCo teaching fallback. It is useful when
   ROS 2 or the controller build is unavailable.
2. `McRtcBackend`: the controller-backed simulation path. It publishes
   commands to the controller and reads controller status and measured state.
   It never writes the physics process state. It maintains a read-only browser
   render mirror from the measured joint telemetry so the native MuJoCo window
   can remain hidden.

The default remains the kinematic backend. Select the QP path explicitly with
`./simulation/kinova_webapp/run.sh --backend mc_rtc`. This starts the isolated
`mc_mujoco` process and the web gateway together. The environment-variable
form remains supported for compatibility. For the two-terminal debugging
workflow, start `scripts/run_mc_rtc_sim.sh` separately and pass `--external-mc-rtc` to
`run.sh`.

## QP responsibilities

For Cartesian actions, `McRtcBackend` sends the target position to the
controller. The current `GoToCartesian` state keeps the measured orientation
fixed while mc_rtc tracks the Cartesian position.
The controller then uses an end-effector task, posture task, and the configured
constraints. The QP chooses a feasible joint motion at every control cycle.

For a pick-and-place sequence, the controller owns this order:

```text
pregrasp -> approach -> open/close -> lift -> destination -> release -> home
```

The webapp only sends validated targets and the explicit start/cancel command.
It does not replay the sequence by repeatedly forcing joint positions.

## Safety rules

- Keep the current protection-zone checks in the gateway as an early rejection.
- Apply them to direct Cartesian commands and to the complete pick-and-place
  target path before publishing a candidate.
- Keep controller-side workspace and collision constraints as the final gate.
- Do not report a command as complete until the controller publishes its
  status.
- Stop and cancel must stop the active sequence and leave the robot holding its
  current target.
- `mc_mujoco` must be started with the Kinova gripper model and the same
  controller configuration used by the tested `mc_rtc` setup.

## Integration gates

The QP backend is ready only after all of these pass:

1. `mc_mujoco` starts with `KinovaWithGripper` and `MyFirstFSMController`.
2. The web gateway can publish a Cartesian target and receives a reached/status
   update.
3. A gripper-only action does not change the arm target.
4. A complete pick-and-place sequence runs without direct MuJoCo state writes.
5. Cancel, home, and protection-zone rejection work from the browser.
6. The kinematic backend still passes its existing unit tests.

The command, telemetry, and browser-render wiring is implemented. A complete
motion demonstration still requires both processes to run on the host with a
working ROS 2 DDS interface. Do not claim that a run uses the mc_rtc QP unless
it was started with `./simulation/kinova_webapp/run.sh --backend mc_rtc` and
the mc_mujoco controller is running.

## Starting the QP simulation

The simulation runtime is `mc_mujoco`, not `mc_rtc_ticker`. `mc_mujoco`
contains the MuJoCo physics loop and embeds the mc_rtc controller, so the
controller QP drives the simulated Kinova model. `mc_rtc_ticker` belongs to the
real-robot/display workflow and cannot replace the simulation physics loop.

The recommended one-command launch is:

```sh
./simulation/kinova_webapp/run.sh --backend mc_rtc
```

For controller debugging, the two-terminal launch remains available: run
`scripts/run_mc_rtc_sim.sh` in one terminal and start the web gateway with
`run.sh --backend mc_rtc --external-mc-rtc` in the other.

The launcher sources ROS 2 Humble and the local mc_rtc installation before
starting `mc_mujoco`. The active mc_rtc configuration must select
`MainRobot: KinovaWithGripper` and `Enabled: [MyFirstFSMController]`.

For a headless startup check, append `--without-visualization`. The ROS bridge
uses the system ROS Python interpreter on this workstation:

```sh
source /opt/ros/humble/setup.bash
/usr/bin/python3 -c 'import rclpy, geometry_msgs, std_msgs; print("ROS 2 Python: OK")'
```
