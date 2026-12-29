"""Instructor-only worked examples for the optional Advanced Python exercises."""

PYTHON_REFERENCES = {
    "centroid": """import cv2

def find_object_centre(mask):
    moments = cv2.moments(mask, binaryImage=True)
    if moments["m00"] == 0:
        return None

    u = int(moments["m10"] / moments["m00"])
    v = int(moments["m01"] / moments["m00"])
    return (u, v)""",
    "robust-depth": """import numpy as np

def robust_depth(samples):
    values = np.asarray(samples, dtype=float)
    valid = values[np.isfinite(values) & (values > 0.0) & (values < 5.0)]
    if len(valid) == 0:
        return None

    return float(np.median(valid))""",
    "deproject": """import numpy as np

def pixel_to_camera(pixel, depth, camera_matrix):
    u, v = pixel
    fx = camera_matrix[0, 0]
    fy = camera_matrix[1, 1]
    cx = camera_matrix[0, 2]
    cy = camera_matrix[1, 2]

    x = (u - cx) * depth / fx
    y = (v - cy) * depth / fy
    return np.array([x, y, depth], dtype=float)""",
    "transform": """import numpy as np

def camera_to_base(camera_point, camera_to_base_matrix):
    point = np.asarray(camera_point, dtype=float)
    point_h = np.append(point, 1.0)

    base_h = camera_to_base_matrix @ point_h
    return base_h[:3]""",
    "visual-correction": """import numpy as np

def compute_correction(current, target, gain, limits):
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    limits = np.asarray(limits, dtype=float)
    raw_correction = gain * (target - current)

    correction = np.clip(raw_correction, -limits, limits)
    return correction""",
    "safe-target": """import numpy as np

def qualify_target(point, workspace, zones):
    point = np.asarray(point, dtype=float)
    lower = np.asarray(workspace["min"], dtype=float)
    upper = np.asarray(workspace["max"], dtype=float)
    if not np.all((point >= lower) & (point <= upper)):
        return {"accepted": False, "reason": "outside workspace"}

    for zone in zones:
        if not zone["enabled"]:
            continue
        centre = np.asarray(zone["center"], dtype=float)
        distance = np.linalg.norm(point - centre)
        if distance <= zone["radius"]:
            return {"accepted": False, "reason": "inside restricted zone"}

    return {"accepted": True, "reason": "accepted"}""",
}
