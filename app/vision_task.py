"""S2 kinematic rehearsal: bind a camera snapshot to a sequence and its result."""
from __future__ import annotations

import math
import uuid

try:
    from .code_lab import run_pipeline
    from .gripper_zones import ZoneVolume
    from .vision_lab import VisionLab
except ImportError:
    from code_lab import run_pipeline
    from gripper_zones import ZoneVolume
    from vision_lab import VisionLab


class VisionTrial:
    def __init__(self, simulator, repository):
        self.sim = simulator
        self.repo = repository
        self.lab = VisionLab(simulator)
        self.plan = None
        self.sequence_id = None
        self.result = None

    def clear(self):
        self.plan = self.sequence_id = self.result = None
        self.sim.set_vision_preview(None)

    def build(self, body):
        self.clear()
        if not isinstance(body.get("offset"), list) or len(body["offset"]) != 3:
            raise ValueError("Provide the three gripper offsets.")
        state = self.sim.state()
        if state["motion_active"] or state["object_grasped"]:
            raise ValueError("Stop the arm and release the object before taking a measurement.")
        destination = body.get("destination")
        if (not isinstance(destination, list) or len(destination) != 3
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in destination)
                or abs(destination[2]) > 1e-6 or math.hypot(*destination[:2]) < .02):
            raise ValueError("Choose a horizontal displacement of at least 20 mm. Z is automatic.")
        revision = self.repo.zone_revision
        origin = state["object"]["position"]
        expected = [x + d for x, d in zip(origin, destination)]
        if not (.05 <= expected[0] <= 1 and abs(expected[1]) <= .45):
            raise ValueError("The destination is outside the teaching table.")
        # Students specify the horizontal displacement. Account for the
        # change of support height before the student's path checks run.
        surfaces = ZoneVolume.active(self.repo.enabled_zones(), envelopes=False)
        start_z = max([0.] + [v.top for v in surfaces if v.top <= origin[2] and v.flat_top_at(origin[:2])])
        end_z = max([0.] + [v.top for v in surfaces if v.flat_top_at(expected[:2])])
        dz = end_z - start_z
        expected[2] += dz
        displacement = [*destination[:2], dz]
        if "sample" in body:
            if body["offset"] != [0, 0, 0]:
                raise ValueError("Vision Lab uses the measured grasp without additional offsets.")
            target = self.lab.target(body["sample"], displacement)
        else:
            target = run_pipeline(self.sim, self.repo, {**body, "destination": displacement})
        target["placement_dz"] = dz
        target.update(id=uuid.uuid4().hex, scene=state["scene_revision"], zones=revision,
                      start=state["tcp"]["position"], objectStart=origin, objectGoal=expected,
                      offset=body["offset"], destination=destination)
        self._check_scene(target)
        path = [target[key] for key in ("start", "pregrasp", "grasp", "lift", "transfer", "place", "retreat")]
        blocked = self.repo.first_path_violation(path)
        if blocked:
            raise ValueError(f"Path intersects protection zone: {blocked['name']}")
        self.sim.set_vision_preview(target)
        self.plan = target
        return target

    def _check_scene(self, plan):
        state = self.sim.state()
        if (state["scene_revision"] != plan["scene"] or self.repo.zone_revision != plan["zones"]
                or state["motion_active"] or not state["object"]["enabled"]
                or math.dist(state["object"]["position"], plan["objectStart"]) > .002
                or math.dist(state["tcp"]["position"], plan["start"]) > .002):
            raise ValueError("The scene changed. Build the target again before moving.")

    def prepare(self, body):
        target = self.plan
        if not target or any(body.get(k) != target[k] for k in ("id", "offset", "destination")):
            raise ValueError("Build a fresh target for these settings.")
        if self.sequence_id:
            raise ValueError("Sequence already prepared. Open Sequences to edit it.")
        self._check_scene(target)
        name = "Vision TP · " + target["id"][:6]
        # Keep the transfer at lift height and descend vertically at the destination.
        actions = self._actions(target, name)
        sequence = self.repo.create_vision_sequence(name, actions)
        self.sequence_id = sequence["id"]
        return sequence

    @staticmethod
    def _actions(target, name=None):
        actions = []
        steps = [("Open", 0.), ("Pre-grasp", "pregrasp"), ("Grasp", "grasp"),
                 ("Close", target["closure"]), ("Lift", "lift")]
        if name:
            steps.extend([("Transfer", "transfer"), ("Place", "place"), ("Release", 0.), ("Retreat", "retreat")])
        for label, value in steps:
            action = {"name": f"{name} · {label}" if name else label, "vision_generated": True}
            if isinstance(value, str):
                action.update(type="cartesian", position=target[value], quaternion=target["quaternion"],
                              duration=1.5, smooth=True)
            else:
                action.update(type="gripper", gripper=value, duration=.8)
            actions.append(action)
        return actions

    def manipulation_actions(self, body):
        pick = self.lab.begin_manipulation(body)
        self.clear()
        return self._actions(pick)

    def begin(self, sequence):
        self.result = None
        if not self.plan or not self.sequence_id or self.sequence_id != sequence.get("id"):
            return False
        self._check_scene(self.plan)
        # Retain the verified plan for assessment, not its visual overlays.
        self.sim.set_vision_preview(None)
        self.action_ids = list(sequence["action_ids"])
        self.grasped = self.lifted = self.released = False
        return True

    def observe(self, state):
        held = state["object_grasped"]
        if held:
            self.grasped = True
            if state["object"]["z"] > self.plan["objectStart"][2] + .04:
                self.lifted = True
        elif self.lifted:
            self.released = True

    def finish(self, state):
        self.observe(state)
        error = math.dist(state["object"]["position"], self.plan["objectGoal"])
        checks = [(self.grasped, "The gripper missed the object."),
                  (self.lifted, "The object was not lifted by 40 mm."),
                  (self.released and not state["object_grasped"], "The object was not released."),
                  (state["object"]["enabled"] and error <= .015, "The object missed its destination.")]
        reason = next((msg for ok, msg in checks if not ok), None)
        self.result = {"plan_id": self.plan["id"], "sequence_id": self.sequence_id,
                       "action_ids": self.action_ids, "verified": not reason, "error_mm": round(error * 1000, 1),
                       "message": reason or "Grasp, lift, release and placement verified.",
                       "final_position": state["object"]["position"]}

    def verified_record(self, payload):
        if (not self.result or not self.result["verified"]
                or payload.get("sequence_id") != self.sequence_id
                or payload.get("plan_id") != self.result["plan_id"]
                or self.sim.state()["scene_revision"] != self.plan["scene"]
                or self.repo.zone_revision != self.plan["zones"]):
            raise ValueError("Run and verify the prepared vision sequence before submitting.")
        return {"completed_tasks": self.plan["completed_tasks"], "target": self.plan,
                "verification": self.result, "sequence_id": self.sequence_id,
                "action_ids": self.result["action_ids"], "backend": "kinematic"}
