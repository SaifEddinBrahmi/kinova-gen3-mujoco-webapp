# Teaching model assets

`xml/gen3_7dof_tp_sim.xml` is the project’s MuJoCo teaching model, copied
from `src/mc_mujoco/robots/kinova_default` (local commit `7d0e19c`). Its
mesh and texture paths are relative to the XML. This folder contains only
the 17 STL files the model references and the two teaching ChArUco images
(one for rendering and one for printing).

- The eight Kinova `.STL` files match the Gen3 7-DOF meshes in the local
  [Kinova ROS 2 Kortex checkout](https://github.com/Kinovarobotics/ros2_kortex)
  (`116d87a`) byte for byte. Its notice and the
  `mc_mujoco` notice are in [notices](notices/).
- The nine lowercase `.stl` Robotiq files are copied verbatim from the
  local model. Their exact upstream source and redistribution terms have
  not been verified. Confirm those before publishing this asset bundle; a
  license on a different Robotiq description does not establish their terms.
- No measured camera calibration is bundled. The standalone app uses the
  camera pose specified in the XML.
