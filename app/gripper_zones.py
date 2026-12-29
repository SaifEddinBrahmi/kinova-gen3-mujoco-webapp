"""Swept Robotiq geometry checks for kinematic teaching motions."""

import math

import mujoco
import numpy as np

try:
    from .repository import zone_envelope
except ImportError:
    from repository import zone_envelope


class ZoneVolume:
    """MuJoCo primitive corresponding to a red zone or its blue envelope."""

    def __init__(self, zone, limit=None):
        self.name = zone.get("name", "unnamed")
        self.limit = limit
        shape = zone.get("shape", "box")
        if shape == "box":
            lo, hi = np.asarray(zone["min"]), np.asarray(zone["max"])
            self.center, self.size = (lo + hi) / 2, (hi - lo) / 2
            self.kind = mujoco.mjtGeom.mjGEOM_BOX
        else:
            center = zone["center"]
            self.center = [center[k] for k in "xyz"] if isinstance(center, dict) else center
            if shape == "sphere":
                self.kind = mujoco.mjtGeom.mjGEOM_SPHERE
                self.size = (zone["radius"], 0, 0)
            else:
                self.kind = mujoco.mjtGeom.mjGEOM_CYLINDER
                self.size = (zone["radius"], zone["height"] / 2, 0)
        self.center = np.asarray(self.center, dtype=float)
        self.size = np.asarray(self.size, dtype=float)
        self.radius = float(np.linalg.norm(self.size))
        self.half = self.size if shape == "box" else np.array([
            self.size[0], self.size[0], self.size[1] if shape == "cylinder" else self.size[0]])
        self.top = self.center[2] + self.half[2]

    def set_shape(self, model, geom):
        model.geom_type[geom] = self.kind
        model.geom_size[geom] = self.size
        model.geom_rbound[geom] = self.radius
        model.geom_aabb[geom, 3:] = self.half

    def flat_top_at(self, xy):
        delta = np.abs(xy - self.center[:2])
        if self.kind == mujoco.mjtGeom.mjGEOM_BOX:
            return bool(np.all(delta <= self.half[:2]))
        return self.kind == mujoco.mjtGeom.mjGEOM_CYLINDER and math.hypot(*delta) <= self.size[0]

    @classmethod
    def active(cls, zones, envelopes):
        volumes = [cls(zone) for zone in zones]
        if envelopes:
            for zone in zones:
                if outer := zone_envelope(zone):
                    volumes.append(cls(outer, zone["envelope"]["speed_mps"]))
        return volumes


class ZoneSurfaces:
    """MuJoCo contact bodies for the free teaching object, never the arm."""

    def __init__(self, model):
        self.model = model
        self.geoms = [g for g in range(model.ngeom) if model.geom(g).name.startswith("tp_zone_surface")]
        self.slots = model.body_mocapid[model.geom_bodyid[self.geoms]]
        self.bound = None

    def sync(self, data, volumes, position):
        # Only the nearest surfaces need contact pairs. The swept-motion
        # checks for the arm and carried box always include every zone.
        if len(volumes) > len(self.geoms):
            def distance(v):
                return np.linalg.norm(np.maximum(0., np.abs(position - v.center) - v.half))
            volumes = sorted(volumes, key=distance)[:len(self.geoms)]
        selected = tuple(volumes)
        if selected == self.bound:
            return
        self.bound = selected
        for i, (g, slot) in enumerate(zip(self.geoms, self.slots)):
            if i < len(selected):
                selected[i].set_shape(self.model, g)
                data.mocap_pos[slot] = selected[i].center
            else:
                # Explicit contact pairs bypass contype, so park unused
                # bodies away from the workcell, including on deactivation.
                data.mocap_pos[slot] = [0., 0., -10. - self.model.geom_rbound[g]]


class GripperSweep:
    """Probe the real gripper shapes without moving the live robot or object.

    All calls are under the simulator lock. The only model field changes are
    on an invisible, non-contact primitive reserved for distance queries.
    """

    # Resolve ambiguous near-tangencies to within 0.02 mm, conservatively.
    TOLERANCE = 2e-5
    # Allow actual surface contact, including solver settling and sub-mm IK
    # error, without treating contact as a licence to travel through a solid.
    CONTACT = .00035

    def __init__(self, model, arm_joints, finger_joints, signs, meshes, arm_reach):
        self.model = model
        self.data = mujoco.MjData(model)
        self.slot = model.geom("tp_zone_probe").id
        self.object_geom = model.geom("tp_object_collision").id
        self.box_half = model.geom_size[self.object_geom].copy()
        self.box_radius = np.linalg.norm(self.box_half)
        self.geoms = [*meshes, *(model.geom(name).id for name in
                                ("left_finger_pad", "right_finger_pad", "tp_zone_tcp"))]
        self.arm_q = model.jnt_qposadr[arm_joints]
        self.arm_v = model.jnt_dofadr[arm_joints]
        self.jaw_q = model.jnt_qposadr[finger_joints]
        self.jaw_v = model.jnt_dofadr[finger_joints]
        self.jaw_scale = signs * .8
        # Bound the radius about every arm hinge, including the open fingers.
        self.reach = arm_reach + max(self._tool_reach(g) for g in self.geoms)
        # On the 2F-85, each jaw link rotates about a fixed hinge or translates
        # on a circular arc (the two fingertip hinge rates cancel). Its maximum
        # point speed per unit closure is independent of the opening.
        self.data.qvel[self.jaw_v] = self.jaw_scale
        mujoco.mj_fwdPosition(model, self.data)
        self.jaw_travel = self._max_speed()
        self.data.qvel[self.jaw_v] = 0

    def _tool_reach(self, geom):
        body = self.model.geom_bodyid[geom]
        radius = self.model.geom_rbound[geom] + np.linalg.norm(self.model.geom_pos[geom])
        while body != self.model.body("end_effector_link").id:
            radius += np.linalg.norm(self.model.body_pos[body])
            body = self.model.body_parentid[body]
        return radius

    def _max_speed(self):
        """Bound speed everywhere on each rigid part, not just at its origin."""
        mujoco.mj_comVel(self.model, self.data)
        v = np.empty(6)
        speed = 0.
        for geom in self.geoms:
            mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_GEOM, geom, v, 0)
            speed = max(speed, math.hypot(*v[3:]) + self.model.geom_rbound[geom] * math.hypot(*v[:3]))
        return speed

    def _distance(self, zone, cutoff):
        model, data, slot = self.model, self.data, self.slot
        zone.set_shape(model, slot)
        data.geom_xpos[slot] = zone.center
        gap = cutoff
        for geom in self.geoms:
            gap = min(gap, mujoco.mj_geomDistance(model, data, geom, slot, gap, None))
            if gap <= 0:
                break
        return gap

    def object_gap(self, center, rotation, zone):
        """Signed separating gap for the oriented teaching box and a solid."""
        delta = center - zone.center
        extents = np.abs(rotation) @ self.box_half
        gap = np.max(np.abs(delta) - zone.half - extents)
        if gap > 0:
            return gap
        if zone.kind == mujoco.mjtGeom.mjGEOM_BOX:
            # Box/box distance may report zero for containment. Test all
            # separating axes, including the nine edge cross products.
            local = np.max(np.abs(rotation.T @ delta) - self.box_half - np.abs(rotation.T) @ zone.half)
            axes = np.cross(np.eye(3)[:, None], rotation.T[None, :]).reshape(-1, 3)
            norms = np.linalg.norm(axes, axis=1)
            valid = norms > 1e-8
            axes = axes[valid] / norms[valid, None]
            edge = np.max(np.abs(axes @ delta) - np.abs(axes) @ zone.half
                          - np.abs(axes @ rotation) @ self.box_half)
            return max(gap, local, edge)
        if zone.kind == mujoco.mjtGeom.mjGEOM_SPHERE:
            return np.linalg.norm(np.maximum(0., np.abs(rotation.T @ delta) - self.box_half)) - zone.size[0]
        zone.set_shape(self.model, self.slot)
        self.data.geom_xpos[self.slot] = zone.center
        self.data.geom_xpos[self.object_geom] = center
        self.data.geom_xmat[self.object_geom] = rotation.ravel()
        return mujoco.mj_geomDistance(self.model, self.data, self.object_geom, self.slot, 1., None)

    def carried_hit(self, q0, q1, grasp, volumes, pose_at):
        """Sweep the attached box between two joint configurations."""
        offset, orientation = grasp
        reach = np.linalg.norm(offset) + self.box_radius

        def pose(q):
            tcp, r = pose_at(q)
            return tcp + r @ offset, r @ orientation

        def sweep(a, b, start, end, candidates):
            # Bound deviation from the chord of every corner, including
            # during wrist rotations where the TCP itself does not move.
            curve = (self.reach + reach) * np.abs(b - a).sum()**2 / 8
            travel = (np.linalg.norm(end[0] - start[0]) +
                      self.box_radius * np.linalg.norm(end[1] - start[1])) + 2 * curve
            uncertain = []
            for zone in candidates:
                ga = self.object_gap(*start, zone)
                gb = self.object_gap(*end, zone)
                if min(ga, gb) < -self.CONTACT:
                    return zone
                floor = min(p[2] - np.abs(r[2]) @ self.box_half for p, r in (start, end))
                if floor - curve >= zone.top - self.CONTACT:
                    continue
                if min(ga, gb) + self.CONTACT < travel / 2 and travel > self.TOLERANCE:
                    uncertain.append(zone)
            if uncertain:
                mid = (a + b) / 2
                middle = pose(mid)
                return sweep(a, mid, start, middle, uncertain) or sweep(mid, b, middle, end, uncertain)
            return None

        return sweep(q0, q1, pose(q0), pose(q1), [v for v in volumes if v.limit is None])

    def check(self, q0, q1, c0, c1, volumes):
        """Return blocking volume, lowest speed cap and a point-travel bound.

        Check the joint-space span and the whole range of jaw openings. Arm
        and fingers may finish at different times. Subdivide only near a
        boundary, so even thin obstacles between samples are protected.
        """
        mid, closure = (q0 + q1) / 2, (c0 + c1) / 2
        dq = q1 - q0
        self.data.qpos[self.arm_q] = mid
        self.data.qpos[self.jaw_q] = closure * self.jaw_scale
        self.data.qvel[self.arm_v] = dq
        mujoco.mj_fwdPosition(self.model, self.data)
        angle = np.abs(dq).sum()
        jaw = self.jaw_travel * abs(c1 - c0)
        # For a unit span, |p''| <= reach * (sum |dq|)^2. Extend the
        # midpoint velocity bound to both ends and all intermediate openings.
        arm = self._max_speed() + .5 * angle * (self.reach * angle + jaw) if angle else 0.
        travel = arm + jaw
        margin = travel / 2
        limit = math.inf
        uncertain = []
        for zone in volumes:
            gap = self._distance(zone, margin + 1e-6)
            if gap > margin + 1e-8:
                continue
            # MuJoCo's box/box routine can report zero for two separated
            # boxes inside a positive query margin. Recheck at contact
            # tolerance before treating a pad as touching the zone.
            if gap == 0 and margin > self.TOLERANCE:
                gap = self._distance(zone, 1e-7)
            if gap > 0 and margin > self.TOLERANCE:
                uncertain.append(zone)
            elif zone.limit is None:
                return zone, None, travel
            else:
                limit = min(limit, zone.limit)
        if uncertain:
            halves = ((q0, mid, c0, c1), (mid, q1, c0, c1)) if arm >= jaw else (
                (q0, q1, c0, closure), (q0, q1, closure, c1))
            for span in halves:
                blocked, cap, _ = self.check(*span, uncertain)
                if blocked is not None:
                    return blocked, None, travel
                if cap is not None:
                    limit = min(limit, cap)
        return None, None if limit == math.inf else limit, travel
