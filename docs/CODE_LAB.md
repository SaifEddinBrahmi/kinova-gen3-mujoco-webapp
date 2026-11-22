# S2 Code Lab

The Code Lab is a six-task browser exercise in S2 mode. Student code is tested
locally and is not uploaded or executed by the server.

1. HSV foreground decision
2. Mask centroid and minimum quality
3. Robust median depth
4. Pixel-to-camera deprojection
5. Camera-to-base transformation
6. Workspace and restricted-zone qualification

Students can run tests, view hints, reset a task, and move to the next task.
The instructor solution uses the local classroom PIN `2468`. This is a
classroom courtesy lock, not a security boundary.

## Final challenge

The final challenge is a separate unnumbered stage after the six coding tasks.
Select **Build target from my functions** after completing the tasks. The app
reads the current virtual RGB-D observation and applies the student depth,
deprojection, camera-to-base, and target-qualification functions. The teaching
object TCP offset and destination offset are visible parameters so the student
can understand the final target.

Select **Prepare pick-and-place actions**, open Sequences, add the prepared
actions in order, save the sequence, and execute it. The student must observe
the simulated robot complete the grasp, lift, place, and release. There is no
human-pose step in this TP. Protection zones and server motion checks remain
active.

Finally, enter a name and select **Submit TP**. The server saves a small JSON
record in `TP/submissions/`.
