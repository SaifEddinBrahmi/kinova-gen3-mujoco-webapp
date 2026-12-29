"""Guided S2 exercises. Answers and measurements belong to a single RGB-D sample."""
from __future__ import annotations

import base64
import math
import random
import uuid

import cv2
import numpy as np


STAGES = ("calibration", "detection", "localisation", "manipulation")
POSES = ("pregrasp", "grasp", "lift")
WORKSPACE_MM = ((300, 800), (-400, 400), (50, 800))
ALIGNMENT_TOLERANCE_MM = 2


def _number(value, label, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{label} must be between {low} and {high}.")
    return value


def _pick(info, approach_mm, lift_mm):
    pose = info.get("grasp_pose")
    if not pose:
        raise ValueError("Show the whole upright box. Use Object → Restore default, then take a new image.")
    grasp = np.asarray(pose["position"])
    direction = np.asarray(pose["pregrasp_offset"])
    approach = direction / np.linalg.norm(direction) * approach_mm / 1000
    return {
        "pregrasp": (grasp + approach).tolist(), "grasp": grasp.tolist(),
        "lift": (grasp + [0, 0, lift_mm / 1000]).tolist(),
        "quaternion": pose["quaternion"], "closure": pose["closure"],
    }


def _workspace(points):
    for point in points:
        if not all(lo / 1000 <= x <= hi / 1000 for x, (lo, hi) in zip(point, WORKSPACE_MM)):
            raise ValueError("Outside the teaching workspace. Reduce the distance or choose another object pose.")


class VisionLab:
    def __init__(self, simulator):
        self.sim = simulator
        self.sample_id = None
        self.answers = {}
        self._clear_poses()

    def _clear_poses(self):
        self.poses = {}
        self.run_token = None

    def _capture(self):
        info, frames, depth = self.sim.vision_snapshot(require_object=True)
        # Freeze the exercise with the image. Keep the hidden translation and true
        # point out of the student response and never change the applied transform.
        self.reference_point = self.sim.lab_reference_point(info["camera_point_m"])
        offset_mm = [random.choice((-1, 1)) * random.randrange(20, 56, 5) for _ in range(3)]
        # Include the small residual of a student's applied calibration. Round only
        # sub-nanometre noise so exactly 2 mm cannot pass due to float cancellation.
        residual_mm = np.round((np.asarray(info["base_point_m"]) - self.reference_point) * 1000, 6)
        self.alignment_bias_mm = residual_mm + offset_mm
        self.mask = cv2.imdecode(np.frombuffer(frames["mask"], np.uint8), cv2.IMREAD_GRAYSCALE)
        self.depth = cv2.imdecode(np.frombuffer(depth, np.uint8), cv2.IMREAD_UNCHANGED)
        self.info = info
        box = self.sim.state()["object"]
        self.initial_box = np.array([*box["position"], *box["quaternion"]])
        self.sample_id = uuid.uuid4().hex
        self.answers = {}
        self._clear_poses()
        return {"sample": self.sample_id, "info": info, "rgb": base64.b64encode(frames["rgb"]).decode("ascii")}

    def _current(self, sample, *, new_pose=False, allow_held=False):
        if not self.sample_id or sample != self.sample_id:
            raise ValueError("This image has expired. Start the lab again.")
        state = self.sim.state()
        if state["motion_active"] or (state["object_grasped"] and not allow_held):
            raise ValueError("Wait for the arm to stop and release the box.")
        if not new_pose and any(self.info[k] != state[k] for k in ("scene_revision", "grasp_revision")):
            raise ValueError("The scene changed. Take a new image.")
        return state

    def _measure(self, pixel):
        if not isinstance(pixel, list) or len(pixel) != 2 or not all(type(x) is int for x in pixel):
            raise ValueError("Select a point on the box first.")
        u, v = pixel
        h, w = self.mask.shape
        if not (0 <= u < w and 0 <= v < h and self.mask[v, u]):
            raise ValueError("That pixel is outside the box. Click inside the white outline.")
        z = float(self.depth[v, u]) / 1000
        if not 0 < z < 5:
            raise ValueError("No depth at this pixel. Try another point inside the box.")
        k = self.info["intrinsics"]
        camera = [(u-k["cx"]) * z / k["fx"], (v-k["cy"]) * z / k["fy"], z]
        base = np.asarray(self.info["camera_to_base"]) @ [*camera, 1.]
        return {"pixel": pixel, "camera": camera, "base": base[:3].tolist()}

    def instructor_example(self, body):
        """Return display text and draft values, never a pass or a motion command."""
        stage = body.get("stage")
        if stage == "calibration":
            if not body.get("sample"):
                return {"reference": "Apply the calibration, activate the box and take an image to get the XYZ exercise."}
            self._current(body["sample"])
            correction = np.rint(-self.alignment_bias_mm).astype(int).tolist()
            axes = " · ".join(f"{axis} = {value:+d} mm" for axis, value in zip("XYZ", correction))
            return {
                "reference": f"{axes}\n\nThese corrections bring the 3D error below {ALIGNMENT_TOLERANCE_MM} mm for this image.",
                "answer": {"correction_mm": correction},
            }
        if stage == "application":
            return {
                "reference": ("Example: X = 0 mm, Y = −150 mm. Z is automatic.\n\n"
                              "Choose Random pose, then Detect & preview. Check the path before saving the sequence.\n\n"
                              "Open → Pre-grasp → Grasp → Close → Lift → Transfer → Place → Release → Retreat.\n\n"
                              "Execute in Sequences and check the placement result."),
                "answer": {"x": 0, "y": -150},
            }
        self._current(body.get("sample"))
        if stage == "detection":
            box = self.info["bounding_box"]
            x, y = box["x"], box["y"]
            right, bottom = x + box["width"], y + box["height"]
            u, v = (x + right)/2, (y + bottom)/2
            return {
                "reference": (f"u = ({x} + {right}) / 2 = {u:g} px\n"
                              f"v = ({y} + {bottom}) / 2 = {v:g} px\n\n"
                              "This is the rectangle centre. The yellow dot is the contour centroid."),
                "answer": {"u": u, "v": v},
            }
        if stage == "localisation":
            centre = self.info["pixel"]
            pixel = body.get("pixel")
            try:
                point = self._measure(pixel)
            except ValueError:
                point = self._measure([centre["u"], centre["v"]])
            u, v = point["pixel"]
            camera, base = ([round(x * 1000) for x in point[frame]] for frame in ("camera", "base"))
            return {
                "reference": (f"Pixel ({u}, {v}) · Depth {camera[2]} mm\n\n"
                              f"Camera (X, Y, Z): {camera} mm\nRobot (X, Y, Z): {base} mm\n\n"
                              "Both coordinates describe the same point on the visible surface."),
                "answer": {"pixel": point["pixel"]},
            }
        if stage == "manipulation":
            pose = body.get("pose", "pregrasp")
            if pose not in POSES:
                raise ValueError("Choose pre-grasp, grasp or lift.")
            if pose == "lift":
                return {"reference": "Lift vertically by 120 mm. Keep X and Y fixed.",
                        "answer": {"lift": 120}}
            xyz = np.rint(np.array(_pick(self.info, 100, 120)[pose]) * 1000).astype(int).tolist()
            note = ("Leave a 100 mm approach with open fingers." if pose == "pregrasp" else
                    "Centre the box between the fingers. The gripper origin stays outside the box.")
            return {
                "reference": f"X = {xyz[0]} mm · Y = {xyz[1]} mm · Z = {xyz[2]} mm\n\n{note}",
                "answer": {"position_mm": xyz},
            }
        raise ValueError("Unknown Vision Lab exercise.")

    def _pick_view(self, state):
        nominal = _pick(self.info, 100, 120)
        centre = self.info["grasp_pose"]["box_center_m"]
        return {"pick": nominal, "centre": centre,
                "focus": np.mean([centre, nominal["pregrasp"], state["tcp"]["position"]], axis=0)}

    def _manipulation(self, body, state, overlay, check):
        pose = body.get("pose")
        if pose not in POSES or POSES.index(pose) > len(self.poses):
            raise ValueError("Check the previous pose first.")
        if not state["at_home"] or state["gripper"] > .001:
            raise ValueError("Reset to Home before placing the gripper.")
        # A draft always starts from the checked prefix, never from coordinates
        # sent for other poses or a previous capture.
        index = POSES.index(pose)
        poses = {key: self.poses[key] for key in POSES[:index]}
        overlay.update(self._pick_view(state), pose=pose)
        nominal = overlay["pick"]
        result = {}
        if pose == "lift":
            lift = _number(body.get("lift"), "Lift (mm)", 10, 250)
            if check and lift <= 40:
                raise ValueError("Lift the box by more than 40 mm so it clears the table.")
            poses[pose] = (np.array(poses["grasp"]) + [0, 0, lift / 1000]).tolist()
            result["lift"] = lift
        else:
            xyz = body.get("position_mm")
            if not isinstance(xyz, list) or len(xyz) != 3:
                raise ValueError("Set the gripper position in X, Y and Z.")
            for value, axis, limits in zip(xyz, "XYZ", WORKSPACE_MM):
                _number(value, axis + " (mm)", *limits)
            poses[pose] = (np.array(xyz) / 1000).tolist()
            # A straight approach can start 60–100 mm from the fitted grasp.
            # The narrow jaw alignment requires the measured Y millimetre.
            goal = np.rint(np.array(nominal[pose]) * 1000)
            tolerance = np.array([2., 0., 2.])
            if pose == "pregrasp":
                axis = int(np.argmax(np.abs(self.info["grasp_pose"]["pregrasp_offset"])))
                origin = round(nominal["grasp"][axis] * 1000)
                direction = np.sign(goal[axis] - origin)
                goal[axis] = origin + direction * np.clip(direction * (xyz[axis] - origin), 60, 100)
                tolerance[axis] = 0
            delta = goal - xyz
            guidance = np.where(np.abs(delta) > tolerance, np.sign(delta), 0).astype(int).tolist()
            result.update(position_mm=xyz, guidance=guidance)
            overlay["goal"] = goal / 1000
            if check and any(guidance):
                changes = [("Increase " if d > 0 else "Decrease ") + axis
                           for axis, d in zip("XYZ", guidance) if d]
                raise ValueError(" · ".join(changes) + ". Align the blue marker with the green ring.")
        overlay["pick"] = {**nominal, **poses}
        if check:
            _workspace(poses.values())
        self.sim.set_lab_preview(overlay, check=check)
        if check:
            self.poses = poses
            self.run_token = uuid.uuid4().hex if pose == "lift" else None
            self.answers.pop("manipulation", None)
            result.update(checked=list(poses), run_token=self.run_token)
        return {**result, "passed": list(self.answers)}

    def begin_manipulation(self, body):
        state = self._current(body.get("sample"))
        if not self.run_token or body.get("run_token") != self.run_token:
            raise ValueError("Check all three poses before running the manipulation.")
        if not state["at_home"] or state["gripper"] > .001:
            raise ValueError("Reset to Home before running the manipulation.")
        view = self._pick_view(state)
        view["pick"].update(self.poses)
        view.update(pose="lift", scene=self.info["scene_revision"], revision=self.info["grasp_revision"])
        self.sim.set_lab_preview(view, check=True, running=True)
        return view["pick"]

    def finish_manipulation(self, state):
        if not state["object_grasped"] or state["object"]["z"] - self.initial_box[2] <= .04:
            raise ValueError("The box was not lifted by more than 40 mm. Reset and check the grasp.")
        direction = np.asarray(self.info["grasp_pose"]["pregrasp_offset"])
        delta = np.subtract(self.poses["pregrasp"], self.poses["grasp"])
        self.answers["manipulation"] = {
            "approach": round(float(delta @ (direction / np.linalg.norm(direction))) * 1000, 3),
            "lift": round((self.poses["lift"][2] - self.poses["grasp"][2]) * 1000, 3),
        }

    def reset_manipulation(self, sample):
        self._current(sample, allow_held=True)
        if "localisation" not in self.answers:
            raise ValueError("Complete localisation first.")
        # Restore this sample's box, not the global default. Only this known
        # reset may rebind the frozen measurements to a new scene revision.
        state = self.sim.reset(object_pose=self.initial_box)
        self.info["scene_revision"] = state["scene_revision"]
        self.info["grasp_revision"] = state["grasp_revision"]
        return {"scene_revision": state["scene_revision"], "grasp_revision": state["grasp_revision"],
                "passed": list(self.answers)}

    def exercise(self, body):
        stage = body.get("stage")
        if stage == "capture":
            if self.sim.state()["motion_active"] or self.sim.state()["object_grasped"]:
                raise ValueError("Wait for the arm to stop and release the box.")
            return self._capture()
        state = self._current(body.get("sample"))
        if stage not in STAGES or STAGES.index(stage) > len(self.answers):
            raise ValueError("Check the previous exercise first.")
        check = body.get("check") is True
        info = self.info
        result = {}
        overlay = {"stage": stage, "scene": info["scene_revision"], "revision": info["grasp_revision"]}
        if stage == "calibration":
            correction = body.get("correction_mm")
            if not isinstance(correction, list) or len(correction) != 3:
                raise ValueError("Set all three corrections: X, Y and Z.")
            for axis, value in zip("XYZ", correction):
                _number(value, f"{axis} correction (mm)", -100, 100)
            delta_mm = self.alignment_bias_mm + correction
            distance = math.hypot(*delta_mm)
            overlay.update(camera=info["camera_to_base"], reference_point=self.reference_point,
                           point=self.reference_point + delta_mm / 1000)
            result = {"correction_mm": correction, "error_mm": distance}
            if check and distance >= ALIGNMENT_TOLERANCE_MM:
                raise ValueError("The points are still apart in 3D. Try adjusting one axis at a time.")
        elif stage == "detection":
            box = info["bounding_box"]
            u = _number(body.get("u"), "u (px)", 0, info["image_size"]["width"] - 1)
            v = _number(body.get("v"), "v (px)", 0, info["image_size"]["height"] - 1)
            if abs(u - box["x"] - box["width"]/2) > .5:
                raise ValueError("Check u: average the left and right edges, not the width alone.")
            if abs(v - box["y"] - box["height"]/2) > .5:
                raise ValueError("Check v: average the top and bottom edges.")
            result = {"u": u, "v": v}
        elif stage == "localisation":
            result = self._measure(body.get("pixel"))
            overlay.update(camera=info["camera_to_base"], point=result["base"])
        else:
            return self._manipulation(body, state, overlay, check)
        self.sim.set_lab_preview(overlay, check=check)
        if check:
            if self.answers.get(stage) != result:
                self._clear_poses()
                self.answers = {k: self.answers[k] for k in STAGES[:STAGES.index(stage)]}
            self.answers[stage] = result
        return {**result, "passed": list(self.answers)}

    def target(self, sample, destination):
        # The application deliberately uses a NEW image after moving the box.
        self._current(sample, new_pose=True)
        if not all(stage in self.answers for stage in STAGES):
            raise ValueError("Complete the four Vision Lab exercises first.")
        info, _, _ = self.sim.vision_snapshot(require_object=True)
        if (info["calibration_source"] != self.info["calibration_source"] or
                not np.allclose(info["camera_to_base"], self.info["camera_to_base"], atol=1e-8)):
            raise ValueError("Calibration changed. Start the lab again.")
        settings = self.answers["manipulation"]
        pick = _pick(info, settings["approach"], settings["lift"])
        place = np.add(pick["grasp"], destination)
        pick["lift"][2] += max(0., destination[2])
        pick.update(place=place.tolist(), transfer=[*place[:2].tolist(), pick["lift"][2]],
                    retreat=np.add(pick["pregrasp"], destination).tolist())
        _workspace(pick[k] for k in ("pregrasp", "grasp", "lift", "transfer", "place", "retreat"))
        return {**pick, "completed_tasks": {k: True for k in self.answers}, "exercises": self.answers.copy(),
                "cameraPoint": info["camera_point_m"], "surfaceBase": info["base_point_m"],
                "perception": {"pixel": info["pixel"], "depth_m": info["depth_m"]}}
