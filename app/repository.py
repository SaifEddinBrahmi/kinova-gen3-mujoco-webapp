"""Thread-safe persistent storage and protection-zone geometry."""

from __future__ import annotations

import json
import math
import os
import re
import threading
import uuid
from copy import deepcopy
from pathlib import Path
from typing import Any, Callable, Iterable


KINDS = ("actions", "sequences", "zones")
HOME_ACTION_ID = "__home__"
PREVIEW_ZONE_ID = "__preview__"


class RepositoryError(ValueError):
    """Raised when stored API data is invalid or missing."""


def point_in_zone(point: Iterable[float], zone: dict[str, Any]) -> bool:
    """Return whether a point is inside an enabled protection zone."""
    if not zone.get("enabled", True):
        return False
    p = [float(value) for value in point]
    shape = zone.get("shape", "box")
    if shape == "sphere":
        center = _zone_center(zone)
        return sum((p[i] - center[i]) ** 2 for i in range(3)) <= float(zone["radius"]) ** 2
    if shape == "cylinder":
        center = _zone_center(zone)
        radial = (p[0] - center[0]) ** 2 + (p[1] - center[1]) ** 2
        return radial <= float(zone["radius"]) ** 2 and abs(p[2] - center[2]) <= float(zone["height"]) / 2
    lo, hi = zone["min"], zone["max"]
    return all(float(lo[i]) <= float(p[i]) <= float(hi[i]) for i in range(3))


def segment_intersects_zone(
    start: Iterable[float], end: Iterable[float], zone: dict[str, Any]
) -> bool:
    """Test a closed line segment against an enabled protection zone."""
    if not zone.get("enabled", True):
        return False
    a, b = [float(value) for value in start], [float(value) for value in end]
    shape = zone.get("shape", "box")
    if shape == "sphere":
        center = _zone_center(zone)
        delta = [b[i] - a[i] for i in range(3)]
        denominator = sum(value * value for value in delta)
        t = 0.0 if denominator < 1e-15 else max(
            0.0, min(1.0, sum((center[i] - a[i]) * delta[i] for i in range(3)) / denominator)
        )
        return sum((a[i] + t * delta[i] - center[i]) ** 2 for i in range(3)) <= float(zone["radius"]) ** 2
    if shape == "cylinder":
        return _segment_intersects_cylinder(a, b, zone)
    t_min, t_max = 0.0, 1.0
    for i in range(3):
        lo, hi = float(zone["min"][i]), float(zone["max"][i])
        delta = float(b[i]) - float(a[i])
        if abs(delta) < 1e-12:
            if float(a[i]) < lo or float(a[i]) > hi:
                return False
            continue
        enter, leave = (lo - float(a[i])) / delta, (hi - float(a[i])) / delta
        if enter > leave:
            enter, leave = leave, enter
        t_min, t_max = max(t_min, enter), min(t_max, leave)
        if t_min > t_max:
            return False
    return True


def _zone_center(zone: dict[str, Any]) -> list[float]:
    center = zone["center"]
    if isinstance(center, dict):
        return [float(center[axis]) for axis in ("x", "y", "z")]
    return [float(value) for value in center]


def zone_envelope(zone: dict[str, Any]) -> dict[str, Any] | None:
    """Return the enlarged geometry, independent of the inner zone's active flag."""
    settings = zone.get("envelope")
    if not settings:
        return None
    return expanded_zone(zone, settings["thickness_m"])


def expanded_zone(zone: dict[str, Any], thickness: float) -> dict[str, Any]:
    """Conservative outer geometry, also covering the original caps/corners."""
    outer = {**zone, "enabled": True}
    if zone.get("shape", "box") == "box":
        outer["min"] = [value - thickness for value in zone["min"]]
        outer["max"] = [value + thickness for value in zone["max"]]
    else:
        outer["radius"] += thickness
        if zone["shape"] == "cylinder":
            outer["height"] += 2 * thickness
    return outer


def zone_overlaps_bounds(zone: dict[str, Any], low: Iterable[float], high: Iterable[float]) -> bool:
    """Test a zone against a robot geometry's world-aligned bounding box."""
    lo, hi = list(low), list(high)
    if zone.get("shape", "box") == "box":
        return all(lo[i] <= zone["max"][i] and hi[i] >= zone["min"][i] for i in range(3))
    center = _zone_center(zone)
    gap = [max(lo[i] - center[i], center[i] - hi[i], 0.0) for i in range(3)]
    if zone["shape"] == "cylinder":
        return gap[2] <= zone["height"] / 2 and sum(d * d for d in gap[:2]) <= zone["radius"] ** 2
    return sum(d * d for d in gap) <= zone["radius"] ** 2


def _segment_intersects_cylinder(a: list[float], b: list[float], zone: dict[str, Any]) -> bool:
    center = _zone_center(zone)
    radius = float(zone["radius"])
    half_height = float(zone["height"]) / 2
    delta = [b[i] - a[i] for i in range(3)]

    if abs(delta[2]) < 1e-15:
        if abs(a[2] - center[2]) > half_height:
            return False
        z_interval = (0.0, 1.0)
    else:
        z0 = (center[2] - half_height - a[2]) / delta[2]
        z1 = (center[2] + half_height - a[2]) / delta[2]
        z_interval = (max(0.0, min(z0, z1)), min(1.0, max(z0, z1)))
        if z_interval[0] > z_interval[1]:
            return False

    x0, y0 = a[0] - center[0], a[1] - center[1]
    dx, dy = delta[0], delta[1]
    qa = dx * dx + dy * dy
    qc = x0 * x0 + y0 * y0 - radius * radius
    if qa < 1e-15:
        radial_interval = (0.0, 1.0) if qc <= 0 else None
    else:
        qb = 2 * (x0 * dx + y0 * dy)
        discriminant = qb * qb - 4 * qa * qc
        if discriminant < 0:
            radial_interval = (0.0, 1.0) if qc <= 0 else None
        else:
            root = math.sqrt(discriminant)
            radial_interval = (
                max(0.0, (-qb - root) / (2 * qa)),
                min(1.0, (-qb + root) / (2 * qa)),
            )
            if radial_interval[0] > radial_interval[1]:
                radial_interval = None
    return radial_interval is not None and max(z_interval[0], radial_interval[0]) <= min(z_interval[1], radial_interval[1])


class Repository:
    """Small JSON document store; every mutation is persisted atomically."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self._lock = threading.RLock()
        self._data: dict[str, list[dict[str, Any]]] = {kind: [] for kind in KINDS}
        self._preview_zone: dict[str, Any] | None = None
        self.zone_revision = 0
        self._load()

    def _load(self) -> None:
        with self._lock:
            if not self.path.exists():
                return
            try:
                raw = json.loads(self.path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError) as exc:
                raise RepositoryError(f"cannot read repository: {exc}") from exc
            if not isinstance(raw, dict) or any(not isinstance(raw.get(k, []), list) for k in KINDS):
                raise RepositoryError("repository must contain action, sequence and zone lists")
            self._data = {kind: deepcopy(raw.get(kind, [])) for kind in KINDS}

    def _save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_name(f".{self.path.name}.{uuid.uuid4().hex}.tmp")
        try:
            temporary.write_text(
                json.dumps(self._data, indent=2, sort_keys=True) + "\n", encoding="utf-8"
            )
            os.replace(temporary, self.path)
        finally:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass

    @staticmethod
    def _validate(kind: str, item: dict[str, Any]) -> dict[str, Any]:
        if kind not in KINDS or not isinstance(item, dict):
            raise RepositoryError("invalid resource")
        value = deepcopy(item)
        if not isinstance(value.get("name"), str) or not value["name"].strip():
            raise RepositoryError("name is required")
        value["name"] = value["name"].strip()
        if kind == "actions":
            action_type = value.get("type")
            if action_type not in ("joint", "cartesian", "gripper", "pick_place"):
                raise RepositoryError("action type must be joint, cartesian, gripper or pick_place")
            if action_type == "pick_place":
                for key in ("pregrasp_position", "grasp_position"):
                    if not _number_list(value.get(key), 3):
                        raise RepositoryError(f"{key} must contain three finite numbers")
                    value[key] = [float(v) for v in value[key]]
                for key in ("pregrasp_quaternion", "grasp_quaternion"):
                    if key in value:
                        if not _number_list(value[key], 4):
                            raise RepositoryError(f"{key} must contain four finite numbers")
                        value[key] = [float(v) for v in value[key]]
                offset = value.get("destination_offset", [0.0, 0.15, 0.0])
                if not _number_list(offset, 3):
                    raise RepositoryError("destination_offset must contain three finite numbers")
                value["destination_offset"] = [float(v) for v in offset]
                for key in ("open", "close"):
                    if key in value:
                        try:
                            value[key] = float(value[key])
                        except (TypeError, ValueError) as exc:
                            raise RepositoryError(f"{key} must be between 0 and 1") from exc
                        if not 0.0 <= value[key] <= 1.0:
                            raise RepositoryError(f"{key} must be between 0 and 1")
            elif action_type != "gripper":
                key, length = ("joints", 7) if action_type == "joint" else ("position", 3)
                if not _number_list(value.get(key), length):
                    raise RepositoryError(f"{key} must contain {length} finite numbers")
                value[key] = [float(v) for v in value[key]]
            if action_type == "cartesian" and "quaternion" in value:
                if not _number_list(value["quaternion"], 4):
                    raise RepositoryError("quaternion must contain four finite numbers")
                value["quaternion"] = [float(v) for v in value["quaternion"]]
            if action_type == "cartesian" and "bezier_controls" in value:
                controls = value["bezier_controls"]
                if (
                    not isinstance(controls, list)
                    or len(controls) != 2
                    or any(not _number_list(point, 3) for point in controls)
                ):
                    raise RepositoryError(
                        "bezier_controls must contain two Cartesian control points"
                    )
                value["bezier_controls"] = [
                    [float(component) for component in point] for point in controls
                ]
                value["smooth"] = True
            if "duration" in value:
                try:
                    value["duration"] = float(value["duration"])
                except (TypeError, ValueError) as exc:
                    raise RepositoryError("duration must be positive") from exc
                if not 0.05 <= value["duration"] <= 120.0:
                    raise RepositoryError("duration must be between 0.05 and 120 seconds")
            if "gripper" in value:
                try:
                    value["gripper"] = float(value["gripper"])
                except (TypeError, ValueError) as exc:
                    raise RepositoryError("gripper must be between 0 and 1") from exc
                if not 0.0 <= value["gripper"] <= 1.0:
                    raise RepositoryError("gripper must be between 0 and 1")
            elif action_type == "gripper":
                raise RepositoryError("gripper action requires a target between 0 and 1")
            if "timeout" in value:
                try:
                    value["timeout"] = float(value["timeout"])
                except (TypeError, ValueError) as exc:
                    raise RepositoryError("timeout must be positive") from exc
                if not 0.0 < value["timeout"] < float("inf"):
                    raise RepositoryError("timeout must be positive")
        elif kind == "sequences":
            steps = value.get("steps")
            if steps is None:
                ids = value.get("action_ids")
                if not isinstance(ids, list) or any(not isinstance(v, str) for v in ids):
                    raise RepositoryError("action_ids must be a list of strings")
                steps = [{"type": "action", "action_id": action_id} for action_id in ids]
            if not isinstance(steps, list) or not steps:
                raise RepositoryError("sequence must contain at least one step")
            normalized_steps = []
            for step in steps:
                if not isinstance(step, dict):
                    raise RepositoryError("each sequence step must be an object")
                if step.get("type") == "action" and isinstance(step.get("action_id"), str):
                    normalized_steps.append({"type": "action", "action_id": step["action_id"]})
                elif step.get("type") == "delay":
                    try:
                        seconds = float(step.get("seconds"))
                    except (TypeError, ValueError) as exc:
                        raise RepositoryError("delay must be a positive number of seconds") from exc
                    if not 0.0 < seconds <= 300.0:
                        raise RepositoryError("delay must be between 0 and 300 seconds")
                    normalized_steps.append({"type": "delay", "seconds": seconds})
                else:
                    raise RepositoryError("sequence step must be an action or delay")
            value["steps"] = normalized_steps
            value["action_ids"] = [
                step["action_id"] for step in normalized_steps if step["type"] == "action"
            ]
        else:
            value.pop("preview", None)
            shape = value.get("shape", "box")
            if shape not in ("box", "sphere", "cylinder"):
                raise RepositoryError("zone shape must be box, sphere or cylinder")
            value["shape"] = shape
            if shape == "box":
                if ("min" not in value or "max" not in value) and isinstance(value.get("center"), dict) and isinstance(value.get("size"), dict):
                    center = [value["center"].get(axis) for axis in ("x", "y", "z")]
                    size = [value["size"].get(axis) for axis in ("x", "y", "z")]
                    if _number_list(center, 3) and _number_list(size, 3):
                        value["min"] = [float(center[i]) - float(size[i]) / 2 for i in range(3)]
                        value["max"] = [float(center[i]) + float(size[i]) / 2 for i in range(3)]
                if not _number_list(value.get("min"), 3) or not _number_list(value.get("max"), 3):
                    raise RepositoryError("zone min and max must contain three finite numbers")
                value["min"] = [float(v) for v in value["min"]]
                value["max"] = [float(v) for v in value["max"]]
                if any(value["min"][i] >= value["max"][i] for i in range(3)):
                    raise RepositoryError("each zone min must be less than max")
                value["center"] = {
                    axis: (value["min"][i] + value["max"][i]) / 2
                    for i, axis in enumerate(("x", "y", "z"))
                }
                value["size"] = {
                    axis: value["max"][i] - value["min"][i]
                    for i, axis in enumerate(("x", "y", "z"))
                }
            else:
                center_value = value.get("center")
                center = (
                    [center_value.get(axis) for axis in ("x", "y", "z")]
                    if isinstance(center_value, dict) else center_value
                )
                if not _number_list(center, 3):
                    raise RepositoryError("zone center must contain three finite numbers")
                value["center"] = {
                    axis: float(center[i]) for i, axis in enumerate(("x", "y", "z"))
                }
                try:
                    value["radius"] = float(value.get("radius"))
                    if shape == "cylinder":
                        value["height"] = float(value.get("height"))
                except (TypeError, ValueError) as exc:
                    raise RepositoryError("zone dimensions must be positive numbers") from exc
                if value["radius"] <= 0 or (shape == "cylinder" and value["height"] <= 0):
                    raise RepositoryError("zone dimensions must be positive numbers")
            value["enabled"] = bool(value.get("enabled", True))
            if value.get("envelope") is not None:
                try:
                    thickness = float(value["envelope"]["thickness_m"])
                    speed = float(value["envelope"]["speed_mps"])
                except (KeyError, TypeError, ValueError) as exc:
                    raise RepositoryError("envelope requires a thickness and a speed limit") from exc
                if not 0.001 <= thickness <= 2.0 or not 0.001 <= speed <= 0.10:
                    raise RepositoryError("envelope thickness must be 0.1–200 cm and speed must be 0.1–10 cm/s")
                value["envelope"] = {"thickness_m": thickness, "speed_mps": speed}
        return value

    def list(self, kind: str) -> list[dict[str, Any]]:
        self._require_kind(kind)
        with self._lock:
            return deepcopy(self._data[kind])

    def get(self, kind: str, item_id: str) -> dict[str, Any]:
        self._require_kind(kind)
        with self._lock:
            for item in self._data[kind]:
                if item.get("id") == item_id:
                    return deepcopy(item)
        raise KeyError(item_id)

    def copy_action(self, item_id: str, changes: dict[str, Any] | None = None) -> dict[str, Any]:
        """Create an independent action, including any edits, in one write."""
        with self._lock:
            action = self.get("actions", item_id)
            if changes:
                if changes.get("type", action["type"]) != action["type"]:
                    raise RepositoryError("cannot change the action type when copying")
                action = self._validate("actions", {**action, **changes})
            del action["id"]
            names = {item["name"].casefold() for item in self._data["actions"]}
            if action["name"].casefold() in names:
                action["name"] = self._copy_name(action["name"], names)
            return self.create("actions", action)

    @staticmethod
    def _copy_name(original, names):
        base = re.sub(r"_copy_[0-9]+$", "", original, flags=re.IGNORECASE) or original
        number = 1
        while True:
            suffix = f"_copy_{number}"
            name = base[:60 - len(suffix)].rstrip() + suffix
            if name.casefold() not in names:
                return name
            number += 1

    def copy_sequence(self, item_id: str) -> dict[str, Any]:
        """Clone each distinct action once. Repeated steps still share their copy."""
        with self._lock:
            source = self.get("sequences", item_id)
            name = self._copy_name(source["name"], {s["name"].casefold() for s in self._data["sequences"]})
            steps = source.get("steps") or [
                {"type": "action", "action_id": key} for key in source.get("action_ids", [])
            ]
            names = {a["name"].casefold() for a in self._data["actions"]}
            copies = {}
            for step in steps:
                if step["type"] != "action" or step["action_id"] == HOME_ACTION_ID:
                    continue
                key = step["action_id"]
                if key not in copies:
                    action = self.get("actions", key)
                    action["name"] = self._copy_name(action["name"], names)
                    names.add(action["name"].casefold())
                    action["id"] = str(uuid.uuid4())
                    copies[key] = self._validate("actions", action)
                step["action_id"] = copies[key]["id"]
            return self._publish_sequence(name, steps, list(copies.values()))

    def create_vision_sequence(self, name, definitions):
        """Publish the complete new draft in one write; preserve all older trials."""
        actions = [self._validate("actions", {**item, "id": str(uuid.uuid4())}) for item in definitions]
        steps = [{"type": "action", "action_id": a["id"]} for a in actions]
        return self._publish_sequence(name, steps, actions)

    def _publish_sequence(self, name, steps, actions):
        sequence = self._validate("sequences", {
            "id": str(uuid.uuid4()), "name": name, "steps": steps,
        })
        with self._lock:
            previous = self._data
            self._data = {**previous, "actions": previous["actions"] + actions,
                          "sequences": previous["sequences"] + [sequence]}
            try:
                self._save()
            except Exception:
                self._data = previous
                raise
        return deepcopy(sequence)

    def create(
        self, kind: str, item: dict[str, Any], *, validate_candidate: Callable[[dict[str, Any]], None] | None = None,
    ) -> dict[str, Any]:
        self._require_kind(kind)
        value = self._validate(kind, item)
        item_id = item.get("id")
        if kind == "zones" and item_id == PREVIEW_ZONE_ID:
            item_id = None
        value["id"] = str(item_id or uuid.uuid4())
        with self._lock:
            if any(v.get("id") == value["id"] for v in self._data[kind]):
                raise RepositoryError("id already exists")
            self._validate_references(kind, value)
            if validate_candidate is not None:
                validate_candidate(value)
            self._data[kind].append(value)
            if kind == "zones":
                self.zone_revision += 1
            self._save()
            return deepcopy(value)

    def update(
        self, kind: str, item_id: str, changes: dict[str, Any], *,
        validate_candidate: Callable[[dict[str, Any]], None] | None = None,
    ) -> dict[str, Any]:
        self._require_kind(kind)
        with self._lock:
            for index, current in enumerate(self._data[kind]):
                if current.get("id") == item_id:
                    merged = {**current, **deepcopy(changes), "id": item_id}
                    if kind == "sequences" and "action_ids" in changes and "steps" not in changes:
                        merged.pop("steps", None)
                    value = self._validate(kind, merged)
                    value["id"] = item_id
                    self._validate_references(kind, value)
                    if validate_candidate is not None:
                        validate_candidate(value)
                    self._data[kind][index] = value
                    if kind == "zones":
                        self.zone_revision += 1
                    self._save()
                    return deepcopy(value)
        raise KeyError(item_id)

    def delete(self, kind: str, item_id: str) -> dict[str, Any]:
        self._require_kind(kind)
        with self._lock:
            for index, item in enumerate(self._data[kind]):
                if item.get("id") == item_id:
                    removed = self._data[kind].pop(index)
                    if kind == "zones":
                        self.zone_revision += 1
                    if kind == "actions":
                        for sequence in self._data["sequences"]:
                            sequence["action_ids"] = [
                                value for value in sequence["action_ids"] if value != item_id
                            ]
                            sequence["steps"] = [
                                step for step in sequence.get("steps", [])
                                if step.get("type") != "action" or step.get("action_id") != item_id
                            ]
                    self._save()
                    return deepcopy(removed)
        raise KeyError(item_id)

    def enabled_zones(self) -> list[dict[str, Any]]:
        with self._lock:
            return [deepcopy(zone) for zone in self._data["zones"] if zone.get("enabled", True)]

    def display_zones(self) -> list[dict[str, Any]]:
        with self._lock:
            zones = self.enabled_zones()
            if self._preview_zone is not None:
                zones.append(deepcopy(self._preview_zone))
            return zones

    def active_envelopes(self) -> list[dict[str, Any]]:
        with self._lock:
            return [
                outer for zone in self._data["zones"]
                if zone.get("enabled", True) and (outer := zone_envelope(zone)) is not None
            ]

    def set_preview_zone(self, item: dict[str, Any]) -> dict[str, Any]:
        """Display a non-persistent zone without applying motion restrictions."""
        value = self._validate("zones", item)
        value["id"] = PREVIEW_ZONE_ID
        value["preview"] = True
        value["enabled"] = False
        with self._lock:
            self._preview_zone = value
            return deepcopy(value)

    def get_preview_zone(self) -> dict[str, Any] | None:
        with self._lock:
            return deepcopy(self._preview_zone)

    def clear_preview_zone(self) -> None:
        with self._lock:
            self._preview_zone = None

    def first_path_violation(
        self, points: Iterable[Iterable[float]]
    ) -> dict[str, Any] | None:
        path = [list(point) for point in points]
        if not path:
            return None
        for zone in self.enabled_zones():
            if point_in_zone(path[0], zone) or any(
                segment_intersects_zone(a, b, zone) for a, b in zip(path, path[1:])
            ):
                return zone
        return None

    def _validate_references(self, kind: str, item: dict[str, Any]) -> None:
        if kind == "sequences":
            known = {action["id"] for action in self._data["actions"]}
            known.add(HOME_ACTION_ID)
            missing = [value for value in item["action_ids"] if value not in known]
            if missing:
                raise RepositoryError(f"unknown action ids: {', '.join(missing)}")

    @staticmethod
    def _require_kind(kind: str) -> None:
        if kind not in KINDS:
            raise RepositoryError(f"unknown resource: {kind}")


def _number_list(value: Any, length: int) -> bool:
    if not isinstance(value, (list, tuple)) or len(value) != length:
        return False
    try:
        return all(abs(float(v)) < float("inf") for v in value)
    except (TypeError, ValueError):
        return False
