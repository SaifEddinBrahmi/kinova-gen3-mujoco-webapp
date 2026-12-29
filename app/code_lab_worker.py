#!/usr/bin/env python3
"""Restricted Python/OpenCV worker for the browser Code Lab.

The HTTP server launches this module in a short-lived subprocess. It never
imports or calls the simulator controller, so student code cannot command the
robot directly.
"""

from __future__ import annotations

import ast
import base64
import json
import sys
from typing import Any, Callable

import cv2
import numpy as np


TASK_FUNCTIONS = {
    "mask-quality": "build_mask",
    "centroid": "find_object_centre",
    "robust-depth": "robust_depth",
    "deproject": "pixel_to_camera",
    "transform": "camera_to_base",
    "visual-correction": "compute_correction",
    "safe-target": "qualify_target",
}

SAFE_BUILTINS = {
    "abs": abs,
    "bool": bool,
    "enumerate": enumerate,
    "float": float,
    "int": int,
    "len": len,
    "max": max,
    "min": min,
    "range": range,
    "sum": sum,
    "zip": zip,
}

ALLOWED_MODULE_CALLS = {
    "cv2": {"cvtColor", "inRange", "moments"},
    "np": {
        "all",
        "any",
        "append",
        "array",
        "asarray",
        "clip",
        "isfinite",
        "median",
        "zeros",
        "norm",
    },
}


class StudentCodeError(ValueError):
    """A clear, student-facing source or result error."""


def _apply_limits() -> None:
    """Limit the short-lived worker without using preexec_fn in the web thread."""
    if sys.platform == "win32":
        # The parent still enforces a hard wall-clock timeout on Windows.
        return
    try:
        import resource
        resource.setrlimit(resource.RLIMIT_CPU, (3, 3))
        resource.setrlimit(resource.RLIMIT_AS, (2_500_000_000, 2_500_000_000))
        resource.setrlimit(resource.RLIMIT_NOFILE, (64, 64))
    except (ImportError, OSError, ValueError):
        pass


def _attribute_parts(node: ast.AST) -> list[str]:
    parts: list[str] = []
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    if isinstance(node, ast.Name):
        parts.append(node.id)
    return list(reversed(parts))


def _validate_source(source: str, expected_function: str) -> ast.Module:
    if not isinstance(source, str) or not source.strip():
        raise StudentCodeError("Python source is required")
    if len(source) > 12_000:
        raise StudentCodeError("The exercise source is too long")
    try:
        tree = ast.parse(source, mode="exec")
    except SyntaxError as exc:
        location = f"line {exc.lineno}" if exc.lineno else "the edited line"
        raise StudentCodeError(f"Python syntax error near {location}: {exc.msg}") from exc

    allowed_top_level = (ast.Import, ast.FunctionDef)
    for statement in tree.body:
        if not isinstance(statement, allowed_top_level):
            raise StudentCodeError("Keep imports and function definitions only")

    functions = [node.name for node in tree.body if isinstance(node, ast.FunctionDef)]
    if expected_function not in functions:
        raise StudentCodeError(f"Keep the function named {expected_function}")
    if len(functions) != 1:
        raise StudentCodeError("Keep one function in this exercise")

    forbidden = (
        ast.AsyncFunctionDef,
        ast.Await,
        ast.ClassDef,
        ast.Delete,
        ast.Global,
        ast.Nonlocal,
        ast.Raise,
        ast.Try,
        ast.While,
        ast.With,
        ast.Yield,
        ast.YieldFrom,
    )
    for node in ast.walk(tree):
        if isinstance(node, forbidden):
            raise StudentCodeError(f"{type(node).__name__} is not needed in this exercise")
        if isinstance(node, ast.Name) and node.id.startswith("_"):
            raise StudentCodeError("Private Python names are not available in the Code Lab")
        if isinstance(node, ast.Attribute) and node.attr.startswith("_"):
            raise StudentCodeError("Private attributes are not available in the Code Lab")
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name not in ("cv2", "numpy"):
                    raise StudentCodeError("Only cv2 and numpy imports are available")
                if alias.name == "numpy" and alias.asname not in (None, "np"):
                    raise StudentCodeError("Import NumPy as np")
        if isinstance(node, ast.ImportFrom):
            raise StudentCodeError("Use 'import cv2' and 'import numpy as np'")
        if isinstance(node, ast.Call):
            if isinstance(node.func, ast.Name):
                if node.func.id not in SAFE_BUILTINS:
                    raise StudentCodeError(f"Function {node.func.id} is not needed in this exercise")
            elif isinstance(node.func, ast.Attribute):
                parts = _attribute_parts(node.func)
                root = parts[0] if parts else ""
                leaf = parts[-1] if parts else ""
                if root not in ALLOWED_MODULE_CALLS or leaf not in ALLOWED_MODULE_CALLS[root]:
                    raise StudentCodeError(f"Call {'.'.join(parts)} is not available in this exercise")
            else:
                raise StudentCodeError("Use the prepared OpenCV and NumPy calls only")
    return tree


def _restricted_import(name: str, globals_: Any = None, locals_: Any = None, fromlist: Any = (), level: int = 0) -> Any:
    del globals_, locals_, fromlist, level
    if name == "cv2":
        return cv2
    if name == "numpy":
        return np
    raise ImportError("Only cv2 and numpy are available")


def _load_function(task_id: str, source: str) -> Callable[..., Any]:
    function_name = TASK_FUNCTIONS.get(task_id)
    if function_name is None:
        raise StudentCodeError("Unknown Code Lab task")
    tree = _validate_source(source, function_name)
    builtins = dict(SAFE_BUILTINS)
    builtins["__import__"] = _restricted_import
    namespace: dict[str, Any] = {"__builtins__": builtins, "cv2": cv2, "np": np}
    exec(compile(tree, "<code-lab>", "exec"), namespace, namespace)
    function = namespace.get(function_name)
    if not callable(function):
        raise StudentCodeError(f"Function {function_name} is not callable")
    return function


def _json_value(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, tuple):
        return [_json_value(item) for item in value]
    if isinstance(value, list):
        return [_json_value(item) for item in value]
    if isinstance(value, dict):
        return {str(key): _json_value(item) for key, item in value.items()}
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    return str(value)


def _equal(actual: Any, expected: Any) -> bool:
    if isinstance(expected, np.ndarray):
        try:
            return np.array_equal(np.asarray(actual), expected)
        except (TypeError, ValueError):
            return False
    if isinstance(expected, (list, tuple)):
        try:
            a = np.asarray(actual, dtype=float)
            e = np.asarray(expected, dtype=float)
            return a.shape == e.shape and bool(np.allclose(a, e, atol=1e-6))
        except (TypeError, ValueError):
            return _json_value(actual) == _json_value(expected)
    if isinstance(expected, float):
        try:
            return abs(float(actual) - expected) < 1e-6
        except (TypeError, ValueError):
            return False
    return _json_value(actual) == _json_value(expected)


def _task_cases(task_id: str) -> list[tuple[list[Any], Any]]:
    if task_id == "mask-quality":
        image = np.array(
            [[[0, 255, 0], [0, 0, 255]], [[0, 180, 0], [255, 0, 0]]],
            dtype=np.uint8,
        )
        return [
            ([image, np.array([35, 80, 40]), np.array([90, 255, 255])], np.array([[255, 0], [255, 0]], dtype=np.uint8)),
        ]
    if task_id == "centroid":
        mask = np.zeros((5, 5), dtype=np.uint8)
        mask[1:3, 2:4] = 255
        return [([mask], [2, 1]), ([np.zeros((4, 4), dtype=np.uint8)], None)]
    if task_id == "robust-depth":
        return [
            ([[0.61, 0.60, 0.0, 0.62, 99.0]], 0.61),
            ([[0.5, 0.7, 0.6, 0.9]], 0.65),
            ([[0.0, -1.0, float("inf")]], None),
        ]
    if task_id == "deproject":
        matrix = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])
        return [([(340, 250), 0.5, matrix], [0.02, 0.01, 0.5]), ([(320, 240), 0.8, matrix], [0.0, 0.0, 0.8])]
    if task_id == "transform":
        identity = np.eye(4)
        identity[:3, 3] = [0.4, -0.1, 0.2]
        rotated = np.array([[0.0, -1.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
        return [([[0.1, 0.2, 0.3], identity], [0.5, 0.1, 0.5]), ([[1.0, 0.0, 0.0], rotated], [0.0, 1.0, 0.0])]
    if task_id == "visual-correction":
        return [
            ([[0.0, 0.0, 0.0], [0.1, -0.2, 0.05], 0.5, [0.2, 0.2, 0.2]], [0.05, -0.1, 0.025]),
            ([[0.2, 0.1, 0.4], [0.5, 0.1, 0.0], 1.0, [0.1, 0.08, 0.12]], [0.1, 0.0, -0.12]),
        ]
    if task_id == "safe-target":
        workspace = {"min": [0.3, -0.4, 0.05], "max": [0.8, 0.4, 0.8]}
        zone = {"center": [0.5, 0.0, 0.3], "radius": 0.08, "enabled": True}
        return [
            ([[0.5, 0.0, 0.3], workspace, []], {"accepted": True, "reason": "accepted"}),
            ([[0.9, 0.0, 0.3], workspace, []], {"accepted": False, "reason": "outside workspace"}),
            ([[0.5, 0.0, 0.3], workspace, [zone]], {"accepted": False, "reason": "inside restricted zone"}),
        ]
    raise StudentCodeError("Unknown Code Lab task")


def _decode_image(encoded: str | None, flags: int) -> np.ndarray | None:
    if not encoded:
        return None
    raw = np.frombuffer(base64.b64decode(encoded), dtype=np.uint8)
    return cv2.imdecode(raw, flags)


def _encode_png(image: np.ndarray) -> str:
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise StudentCodeError("Could not create the visual result")
    return base64.b64encode(encoded.tobytes()).decode("ascii")


def _visual_case(task_id: str, function: Callable[..., Any], context: dict[str, Any]) -> dict[str, Any]:
    perception = context.get("perception") or {}
    if task_id == "mask-quality":
        image = _decode_image(context.get("rgb"), cv2.IMREAD_COLOR)
        reference = _decode_image(context.get("mask"), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise StudentCodeError("The virtual D435 RGB image is not ready")
        config = perception.get("config") or {}
        lower = np.array([config.get("h_min", 0), config.get("s_min", 0), config.get("v_min", 0)], dtype=np.uint8)
        upper = np.array([config.get("h_max", 179), 255, 255], dtype=np.uint8)
        mask = np.asarray(function(image, lower, upper), dtype=np.uint8)
        if mask.shape != image.shape[:2]:
            raise StudentCodeError("build_mask must return one mask value per image pixel")
        overlap = 0.0
        if reference is not None and reference.shape == mask.shape:
            student = mask > 0
            target = reference > 0
            union = np.logical_or(student, target).sum()
            overlap = float(np.logical_and(student, target).sum() / union) if union else 0.0
        return {
            "mask_png": _encode_png(mask),
            "foreground_pixels": int(np.count_nonzero(mask)),
            "total_pixels": int(mask.size),
            "overlap": overlap,
        }
    if task_id == "centroid":
        mask = _decode_image(context.get("mask"), cv2.IMREAD_GRAYSCALE)
        if mask is None:
            raise StudentCodeError("The virtual object mask is not ready")
        centre = function(mask)
        overlay = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        valid = isinstance(centre, (tuple, list, np.ndarray)) and len(centre) == 2
        if valid:
            u, v = int(centre[0]), int(centre[1])
            cv2.drawMarker(overlay, (u, v), (0, 0, 255), cv2.MARKER_CROSS, 24, 2)
            centre = [u, v]
        else:
            centre = None
        return {"centre": centre, "valid": valid, "mask_pixels": int(np.count_nonzero(mask)), "overlay_png": _encode_png(overlay)}
    if task_id == "robust-depth":
        depth = _decode_image(context.get("depth_mm"), cv2.IMREAD_UNCHANGED)
        pixel = perception.get("pixel")
        if depth is None or not pixel:
            raise StudentCodeError("Activate the object in Vision and check its detection.")
        u, v = int(pixel["u"]), int(pixel["v"])
        samples = (depth[v, max(0, u-2):u+3] / 1000.0).tolist()
        valid = [z for z in samples if 0 < z < 5]
        return {"samples": samples, "output": _json_value(function(samples)),
                "expected": float(np.median(valid)) if valid else None}
    if task_id == "deproject":
        pixel = perception.get("pixel") or {"u": 0.0, "v": 0.0}
        intrinsics = perception.get("intrinsics") or {}
        matrix = np.array([[intrinsics.get("fx", 1.0), 0.0, intrinsics.get("cx", 0.0)], [0.0, intrinsics.get("fy", 1.0), intrinsics.get("cy", 0.0)], [0.0, 0.0, 1.0]])
        output = function((pixel.get("u", 0.0), pixel.get("v", 0.0)), float(perception.get("depth_m", 0.0)), matrix)
        return {"pixel": [pixel.get("u", 0.0), pixel.get("v", 0.0)], "depth": perception.get("depth_m", 0.0), "output": _json_value(output)}
    if task_id in {"transform", "visual-correction"} and not perception.get("camera_to_base"):
        raise StudentCodeError("Camera calibration is required to calculate robot coordinates.")
    if task_id == "transform":
        point = perception.get("camera_point_m") or [0.0, 0.0, 0.0]
        matrix = np.asarray(perception["camera_to_base"], dtype=float)
        return {"input": point, "reference": perception.get("base_point_m"), "output": _json_value(function(point, matrix))}
    if task_id == "visual-correction":
        current = np.asarray(perception.get("base_point_m") or [0.45, 0.0, 0.35], dtype=float)
        target = current + np.array([0.10, -0.06, 0.04])
        correction = np.asarray(function(current, target, 0.6, [0.05, 0.05, 0.05]), dtype=float)
        return {"current": current.tolist(), "target": target.tolist(), "output": correction.tolist(), "next": (current + correction).tolist()}
    if task_id == "safe-target":
        # Keep the demo TCP inside the zone but off its centre so the distance
        # calculation is visible in the visual result.
        point = [0.56, 0.0, 0.3]
        workspace = {"min": [0.3, -0.4, 0.05], "max": [0.8, 0.4, 0.8]}
        zones = [{"center": [0.5, 0.0, 0.3], "radius": 0.08, "enabled": True}]
        inside_workspace = bool(np.all(np.asarray(point) >= np.asarray(workspace["min"])) and np.all(np.asarray(point) <= np.asarray(workspace["max"])))
        distance = float(np.linalg.norm(np.asarray(point) - np.asarray(zones[0]["center"])))
        return {"point": point, "workspace": workspace, "inside_workspace": inside_workspace, "distance": distance, "zones": zones, "output": _json_value(function(point, workspace, zones))}
    raise StudentCodeError("Unknown Code Lab task")


def _run_task(payload: dict[str, Any]) -> dict[str, Any]:
    task_id = str(payload.get("task_id", ""))
    function = _load_function(task_id, str(payload.get("source", "")))
    result: dict[str, Any] = {"ok": True, "passed": 0, "total": 0, "details": []}
    if payload.get("include_tests", True):
        cases = _task_cases(task_id)
        details = []
        passed = 0
        for index, (args, expected) in enumerate(cases, start=1):
            try:
                actual = function(*args)
                ok = _equal(actual, expected)
                if ok:
                    passed += 1
                details.append({"ok": ok, "label": f"Test {index}", "actual": _json_value(actual), "expected": _json_value(expected)})
            except Exception as exc:  # Student-facing execution error.
                details.append({"ok": False, "label": f"Test {index}", "actual": f"{type(exc).__name__}: {exc}", "expected": _json_value(expected)})
        result.update({"ok": passed == len(cases), "passed": passed, "total": len(cases), "details": details})
        if not result["ok"]:
            result["message"] = {
                "mask-quality": "Keep matching pixels white (255) and all others black (0).",
                "centroid": "Check the order (u, v) and handle a mask with no white pixels.",
                "robust-depth": "Ignore invalid samples. Return None if no valid depth remains.",
                "deproject": "Subtract the principal point before dividing by the focal length.",
                "transform": "Use a homogeneous point and return only X, Y and Z.",
                "visual-correction": "Check the sign of the error and limit each axis separately.",
                "safe-target": "Check workspace bounds first, then each enabled sphere including its boundary.",
            }[task_id]
    if payload.get("include_visual", False):
        try:
            result["visual"] = _visual_case(task_id, function, payload.get("context") or {})
        except Exception as exc:
            result["visual_error"] = f"{type(exc).__name__}: {exc}"
    return result


def _run_pipeline(payload: dict[str, Any]) -> dict[str, Any]:
    sources = payload.get("sources")
    context = payload.get("context") or {}
    if not isinstance(sources, dict):
        raise StudentCodeError("Complete all Code Lab tasks first")
    # Current classes start with a supplied mask. Older submissions can
    # still provide and run their own segmentation exercise.
    functions = {
        task_id: _load_function(task_id, str(sources.get(task_id, "")))
        for task_id in TASK_FUNCTIONS if task_id != "mask-quality" or task_id in sources
    }
    for task_id, function in functions.items():
        if not all(_equal(function(*args), expected) for args, expected in _task_cases(task_id)):
            raise StudentCodeError(f"Check your answer for {task_id} before building a target")
    perception = context.get("perception") or {}
    image = _decode_image(context.get("rgb"), cv2.IMREAD_COLOR)
    if image is None:
        raise StudentCodeError("The virtual D435 RGB image is not ready")
    if "mask-quality" in functions:
        config = perception.get("config") or {}
        lower = np.array([config.get("h_min", 0), config.get("s_min", 0), config.get("v_min", 0)], dtype=np.uint8)
        upper = np.array([config.get("h_max", 179), 255, 255], dtype=np.uint8)
        mask = np.asarray(functions["mask-quality"](image, lower, upper), dtype=np.uint8)
    else:
        mask = _decode_image(context.get("mask"), cv2.IMREAD_GRAYSCALE)
        if mask is None:
            raise StudentCodeError("The virtual object mask is not ready")
    centre = functions["centroid"](mask)
    if not isinstance(centre, (tuple, list, np.ndarray)) or len(centre) != 2:
        raise StudentCodeError("find_object_centre did not return a valid pixel")
    pixel = [float(centre[0]), float(centre[1])]
    depth_map = _decode_image(context.get("depth_mm"), cv2.IMREAD_UNCHANGED)
    if depth_map is None or depth_map.shape != mask.shape or mask.shape != image.shape[:2]:
        raise StudentCodeError("A matching depth image and object mask are required")
    u, v = map(round, pixel)
    if not (0 <= u < mask.shape[1] and 0 <= v < mask.shape[0]):
        raise StudentCodeError("The selected pixel is outside the camera image")
    window = np.s_[max(0, v-4):v+5, max(0, u-4):u+5]
    samples = depth_map[window][mask[window] > 0] / 1000.0
    if not samples.size:
        raise StudentCodeError("No object pixels near the centre. Check the object mask and centroid.")
    depth = functions["robust-depth"](samples.tolist())
    if depth is None or not np.isfinite(depth) or float(depth) <= 0:
        raise StudentCodeError("robust_depth returned an invalid depth")
    intrinsics = perception.get("intrinsics") or {}
    camera_matrix = np.array([[intrinsics.get("fx", 1.0), 0.0, intrinsics.get("cx", 0.0)], [0.0, intrinsics.get("fy", 1.0), intrinsics.get("cy", 0.0)], [0.0, 0.0, 1.0]])
    camera_point = np.asarray(functions["deproject"](pixel, float(depth), camera_matrix), dtype=float)
    if not perception.get("camera_to_base"):
        raise StudentCodeError("Camera calibration is required to calculate robot coordinates.")
    transform = np.asarray(perception["camera_to_base"], dtype=float)
    surface_base = np.asarray(functions["transform"](camera_point, transform), dtype=float)
    offset = np.asarray(payload.get("offset") or [0.0, 0.0, 0.0], dtype=float)
    destination = np.asarray(payload.get("destination") or [0.0, -0.15, 0.0], dtype=float)
    for vector in (camera_point, surface_base, offset, destination):
        if vector.shape != (3,) or not np.isfinite(vector).all():
            raise StudentCodeError("Expected three finite coordinates")
    if np.any(np.abs(offset) > 0.15):
        raise StudentCodeError("Grasp correction exceeds 150 mm per axis")
    pose = perception.get("grasp_pose")
    if not pose:
        raise StudentCodeError("Show the whole upright box on the table, or try Random pose.")
    # The measured pixel is on the surface, not the gripper origin. Use
    # Vision's RGB-D fit for the goal and apply any extra student adjustment.
    desired_grasp = np.asarray(pose["position"]) + offset
    correction = np.asarray(functions["visual-correction"](
        surface_base, desired_grasp, 1.0, [0.4, 0.4, 0.4]), dtype=float)
    if correction.shape != (3,) or not np.all(np.isfinite(correction)):
        raise StudentCodeError("compute_correction must return three finite values")
    grasp = surface_base + correction
    if not np.allclose(grasp, desired_grasp, atol=.0005, rtol=0):
        raise StudentCodeError("Correction did not reach the grasp. Check the measured surface and correction.")
    # The approach and lift are different motions for a front grasp.
    approach = np.asarray(pose["pregrasp_offset"])
    up = np.array([0., 0., pose["lift_height"]])
    pregrasp = grasp + approach
    place = grasp + destination
    lift = grasp + up
    lift[2] += max(0., destination[2])
    transfer = place.copy()
    transfer[2] = lift[2]
    retreat = place + approach
    workspace = {"min": [0.3, -0.4, 0.05], "max": [0.8, 0.4, 0.8]}
    zones = payload.get("zones") or []
    for point in (grasp, pregrasp, lift, transfer, place, retreat):
        if not np.all((point >= workspace["min"]) & (point <= workspace["max"])):
            raise StudentCodeError("Target outside the teaching workspace")
        result = functions["safe-target"](point, workspace, zones)
        if not isinstance(result, dict) or not result.get("accepted"):
            reason = result.get("reason", "qualification failed") if isinstance(result, dict) else "invalid qualification result"
            raise StudentCodeError(f"Target rejected: {reason}")
    return {
        "completed_tasks": {name: True for name in functions},
        "depth_samples": int(samples.size),
        "transfer": transfer.tolist(),
        "cameraPoint": camera_point.tolist(),
        "surfaceBase": surface_base.tolist(),
        "desiredGrasp": desired_grasp.tolist(),
        "servoCorrection": correction.tolist(),
        "grasp": grasp.tolist(),
        "pregrasp": pregrasp.tolist(),
        "lift": lift.tolist(),
        "place": place.tolist(),
        "retreat": retreat.tolist(),
        "quaternion": pose["quaternion"],
        "closure": pose["closure"],
        "reason": "accepted",
        "perception": {"pixel": {"u": pixel[0], "v": pixel[1]}, "foreground_pixels": int(np.count_nonzero(mask)), "depth_m": float(depth)},
    }


def main() -> int:
    _apply_limits()
    try:
        payload = json.load(sys.stdin)
        if not isinstance(payload, dict):
            raise StudentCodeError("Worker input must be an object")
        action = payload.get("action", "task")
        result = _run_pipeline(payload) if action == "pipeline" else _run_task(payload)
        print(json.dumps({"result": _json_value(result)}, allow_nan=False))
    except Exception as exc:
        print(json.dumps({"error": f"{type(exc).__name__}: {exc}"}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
