# TP Vision Exercise: RGB-D Object Localization

This exercise uses the fixed virtual eye-to-hand camera in the Kinova Gen3
MuJoCo workcell. It is designed for pairs of students and does not require ROS,
a physical camera, or a physical robot.

## Learning outcome

At the end of the exercise, students should be able to explain and verify this
chain:

```text
RGB image -> binary mask -> pixel centre -> depth -> camera 3D point
          -> camera-to-base transform -> robot-base point
```

## Start

```bash
cd /home/saif/devel
KINOVA_SIM_MODE=s2 simulation/kinova_webapp/run.sh
```

Open <http://127.0.0.1:8090> and press **Reset**.

Use **S1** for the first robot-motion session. It keeps the workspace and
programming controls but hides the camera and Vision tab:

```bash
KINOVA_SIM_MODE=s1 simulation/kinova_webapp/run.sh
```

Switch to **S2** before starting this vision exercise. Stop the server and
restart it with `KINOVA_SIM_MODE=s2`; the same saved actions, sequences, and
protection zones remain available. The teaching object starts off. Open
**Object** and click **Activate object** before beginning the exercise.

## Part 1: Inspect the sensor

Use the view selector above the image:

1. **Workspace** shows the complete workcell and the D435-style camera at the
   calibrated eye-to-hand pose. Drag to orbit. Shift-drag or right-drag to
   pan. Use the mouse wheel to zoom. The `1:1` button restores the view.
2. **D435 RGB** shows the live image from that fixed calibrated camera.
3. **Depth** shows near surfaces in warm colours and distant surfaces in cool
   colours.
4. **Mask** shows the pixels selected by OpenCV.
5. **Detection** overlays the contour, centroid, and depth.

The Workspace camera can orbit, pan, and zoom. The D435 sensor cannot move
because its calibrated pose and intrinsics define the perception geometry.

## Part 2: Segment the object

Open the **Vision** tab. The default detector converts RGB to HSV and applies:

```text
H min <= hue <= H max
saturation >= S min
value >= V min
```

Open **Mask**, modify one threshold, and select **Apply thresholds**. Find values
that keep the teaching object while rejecting the table and robot. Use
**Restore defaults** before continuing.

## Part 3: Convert the pixel to 3D

Record the detected centre `(u, v)`, its depth `Z`, and the camera intrinsics.
Verify the values shown under **Camera frame**:

```text
Xc = (u - cx) * Z / fx
Yc = (v - cy) * Z / fy
Zc = Z
```

Depth identifies a visible point on the object's surface. It is not by itself
the complete 6D object pose or the geometric centre of the object.

## Part 4: Transform to the robot base

The virtual camera has a known rigid transform from the camera frame to the
robot-base frame:

```text
base_point = base_R_camera * camera_point + base_t_camera
```

Compare the **Camera frame** and **Robot-base frame** values. Move the object in
the **Object** tab, then confirm that the detection and base-frame point move in
the expected direction.

## Part 5: Use the result safely

The detector never commands motion directly. Before execution, the application
still needs a grasp definition, table clearance, workspace checks, protection
zone checks, and operator approval. Restore the object pose, then execute the
included kinematic pick-and-place sequence.

## Questions

1. Why is an RGB pixel not enough to obtain a 3D point?
2. What changes when the object moves but the camera remains fixed?
3. Why are camera-frame coordinates different from robot-base coordinates?
4. Why is the detected depth point not necessarily the object centre?
5. What additional uncertainty would a real RGB-D camera introduce?
