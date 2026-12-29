"""Isolated launcher and simulator context for Python/OpenCV Code Lab tasks."""

from __future__ import annotations

import base64
import json
import os
import subprocess
import sys
from pathlib import Path
from typing import Any


WORKER = Path(__file__).with_name("code_lab_worker.py")


def _run(payload: dict[str, Any]) -> dict[str, Any]:
    environment = dict(os.environ)
    environment.update(
        {
            "OPENBLAS_NUM_THREADS": "1",
            "OMP_NUM_THREADS": "1",
            "MKL_NUM_THREADS": "1",
        }
    )
    try:
        completed = subprocess.run(
            [sys.executable, "-I", str(WORKER)],
            input=json.dumps(payload, allow_nan=True),
            text=True,
            capture_output=True,
            timeout=5.0,
            env=environment,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise ValueError("The Python exercise took too long. Check the edited line.") from exc
    if completed.returncode != 0:
        detail = completed.stderr.strip().splitlines()[-1] if completed.stderr.strip() else "worker failed"
        raise ValueError(f"Python exercise failed: {detail}")
    try:
        message = json.loads(completed.stdout)
    except json.JSONDecodeError as exc:
        raise ValueError("The Python exercise returned an invalid result") from exc
    if message.get("error"):
        raise ValueError(str(message["error"]))
    result = message.get("result")
    if not isinstance(result, dict):
        raise ValueError("The Python exercise returned no result")
    return result


def exercise_context(simulator: Any, *, pipeline=False) -> dict[str, Any]:
    perception, frames, depth = simulator.vision_snapshot(require_object=pipeline)
    def encode(raw):
        return base64.b64encode(raw).decode("ascii") if raw else None

    return {"perception": perception, "rgb": encode(frames["rgb"]),
            "mask": encode(frames["mask"]), "depth_mm": encode(depth)}


def run_task(simulator: Any, task_id: str, source: str, *, include_tests: bool = True, include_visual: bool = False) -> dict[str, Any]:
    payload: dict[str, Any] = {
        "action": "task",
        "task_id": task_id,
        "source": source,
        "include_tests": include_tests,
        "include_visual": include_visual,
    }
    if include_visual:
        try:
            payload["context"] = exercise_context(simulator)
        except (AttributeError, RuntimeError, ValueError):
            payload["context"] = {}
    try:
        return _run(payload)
    except ValueError as exc:
        return {"ok": False, "passed": 0, "total": 0, "details": [], "message": str(exc), "visual_error": str(exc)}


def run_pipeline(simulator: Any, repository: Any, body: dict[str, Any]) -> dict[str, Any]:
    sources = body.get("sources")
    if not isinstance(sources, dict):
        raise ValueError("Code Lab sources are required")
    payload = {
        "action": "pipeline",
        "sources": sources,
        "context": exercise_context(simulator, pipeline=True),
        "offset": body.get("offset", [0.0, 0.0, 0.0]),
        "destination": body.get("destination", [0.0, -0.15, 0.0]),
        # The exercise uses a spherical distance check. The server independently
        # validates all segments against the exact S1 box/cylinder/sphere geometry.
        "zones": [{"center": [z["center"][axis] for axis in "xyz"],
                   "radius": z["radius"], "enabled": True}
                  for z in repository.list("zones") if z.get("enabled") and z["shape"] == "sphere"],
    }
    target = _run(payload)
    if hasattr(repository, "first_path_violation"):
        zone = repository.first_path_violation([target[key] for key in
            ("pregrasp", "grasp", "lift", "transfer", "place", "retreat")])
        if zone:
            raise ValueError(f"Path intersects protection zone: {zone['name']}")
    return target
