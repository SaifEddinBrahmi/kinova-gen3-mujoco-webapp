#!/usr/bin/env python3
"""Kinova simulation HTTP server.

JSON API (all request bodies and successful non-frame responses are JSON):
  GET  /api/state                         -> live simulator state
  GET  /api/mode                          -> active classroom mode
  GET  /api/frame (also /api/frame.jpg)   -> image/jpeg (503 until available)
  GET  /api/frame/axes.jpg                -> workspace JPEG with robot-base axes
  GET  /api/frame/camera[-axes].jpg       -> S2 workspace with floating D435 housing
  GET  /api/frame/poses[-axes].jpg        -> S2 pick and place preview
  GET  /api/frame/trajectory[-axes].jpg   -> same preview with the planned tool path
  GET  /api/perception                    -> virtual RGB-D detection result
  GET  /api/perception/detection.json     -> paired RGB frame and overlay geometry
  GET  /api/perception/{view}             -> rgb/depth/mask/detection image
  PATCH /api/perception/config            -> update OpenCV HSV thresholds
  GET  /api/calibration                    -> virtual ChArUco calibration state
  GET  /api/calibration/board.png          -> the exact printed ChArUco target
  GET  /api/calibration/target.jpg         -> RGB with the current pose cue
  GET  /api/calibration/overlay.jpg        -> pose cue plus detected markers
  POST /api/calibration/{step}             -> run a calibration exercise step
  POST /api/reset | /api/stop             -> state
  POST /api/home                          -> smooth motion to configured home
  POST /api/jog {type:"joint",joint:0..6,delta:radians}
                 or {type:"cartesian",delta:[dx,dy,dz]} -> state
  POST /api/targets/joints {joints:[7]}    -> state
  POST /api/targets/cartesian
       {position:[x,y,z],quaternion?:[w,x,y,z]} -> state
  POST /api/gripper {target:0..1}          -> state
  PATCH /api/object {enabled:true|false}  -> state

  GET  /api/actions                       -> {items:[action]}
  POST /api/actions {name,type,...}        -> action (201). Missing pose values
       are captured from state; joint actions use joints:[7], Cartesian actions
       use position:[3], quaternion?:[4], gripper actions use gripper:0..1,
       and mc_rtc pick_place actions use pregrasp_position/grasp_position.
  GET|PUT|PATCH|DELETE /api/actions/{id}   -> action
  POST /api/actions/{id}/copy              -> independent numbered copy (201)
  POST /api/actions/{id}/run|execute       -> state

  GET|POST /api/sequences                  -> {items:[sequence]} | sequence
       Sequence schema: {name,steps:[{type:"action",action_id:id},
       {type:"delay",seconds:1.0},...]}. In kinematic mode, use
       action_id "__home__" for the built-in Home step.
  GET|PUT|PATCH|DELETE /api/sequences/{id} -> sequence
  POST /api/sequences/{id}/copy            -> independent sequence and actions
  POST /api/sequences/{id}/run|execute     -> {started:id}, optional {step_by_step:true}
  POST /api/sequences/{id}/next            -> release one waiting step with {token}
  POST /api/cancel                         -> cancel sequence and hold
  POST /api/submissions                    -> save a completed TP submission
  POST /api/code-lab/run                   -> test one guided Python/OpenCV task
  POST /api/code-lab/pipeline              -> compose the passed Python tasks
  POST /api/code-lab/exercise              -> preview or check a guided Vision Lab exercise
  POST /api/code-lab/instructor            -> read one PIN-protected exercise reference

  GET|POST /api/zones                      -> {items:[zone]} | zone
  GET|POST|DELETE /api/zones/preview       -> temporary non-persistent zone
  GET|PUT|PATCH|DELETE /api/zones/{id}      -> zone
       Zone shapes are box, sphere and vertical cylinder. Box POST accepts
       {name,shape:"box",center:{x,y,z},size:{x,y,z}}. Sphere uses radius;
       cylinder uses radius and height. Cylinders are aligned with base Z.
       Optional envelope: {thickness_m, speed_mps}, or null to turn it off.

Errors use {"error":"message"}. Unknown API routes return 404. Files beneath
this directory are served for the standalone frontend, with index.html as root.
"""

from __future__ import annotations

import argparse
import base64
import json
import logging
import mimetypes
import os
import re
import secrets
import signal
import threading
import time
import uuid
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import unquote, urlsplit

try:  # Support both `python server.py` and package-style imports.
    from .vision_task import VisionTrial
    from .lab_references import PYTHON_REFERENCES
    from .code_lab import run_task as run_code_lab_task
    from .repository import HOME_ACTION_ID, KINDS, Repository, RepositoryError
    from .mc_rtc_backend import McRtcBackend, McRtcBridgeError
    from .simulator import MODEL_ASSETS, MotionRejected, Simulator
except ImportError:
    from vision_task import VisionTrial
    from lab_references import PYTHON_REFERENCES
    from code_lab import run_task as run_code_lab_task
    from repository import HOME_ACTION_ID, KINDS, Repository, RepositoryError
    from mc_rtc_backend import McRtcBackend, McRtcBridgeError
    from simulator import MODEL_ASSETS, MotionRejected, Simulator


APP_ROOT = Path(__file__).resolve().parent.parent
STATIC_DIR = APP_ROOT / "frontend"
INSTRUCTOR_DATA = APP_ROOT / "var" / "state.json"
STUDENT_DATA = {"s1": APP_ROOT / "var" / "instances" / "tp1.json",
                "s2": APP_ROOT / "var" / "instances" / "tp2.json"}
BOARD_IMAGE = MODEL_ASSETS / "textures" / "charuco_7x5_35mm_26mm_dict5x5_1000_600dpi.png"
LOGGER = logging.getLogger("kinova_webapp.server")


def _pin_matches(value, expected: str) -> bool:
    return (isinstance(value, str) and re.fullmatch(r"[0-9]{4}", value) is not None
            and secrets.compare_digest(value, expected))


class ApiHandler(BaseHTTPRequestHandler):
    server_version = "KinovaWeb/1.0"

    @property
    def app(self) -> "KinovaServer":
        return self.server  # type: ignore[return-value]

    def do_GET(self) -> None:
        self._dispatch("GET")

    def do_POST(self) -> None:
        self._dispatch("POST")

    def do_PUT(self) -> None:
        self._dispatch("PUT")

    def do_PATCH(self) -> None:
        self._dispatch("PATCH")

    def do_DELETE(self) -> None:
        self._dispatch("DELETE")

    def do_OPTIONS(self) -> None:
        self.send_response(HTTPStatus.NO_CONTENT)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,PUT,PATCH,DELETE,OPTIONS")
        self.end_headers()

    def _dispatch(self, method: str) -> None:
        path = unquote(urlsplit(self.path).path)
        parts = [part for part in path[5:].split("/") if part] if path.startswith("/api/") else []
        is_motion_request = (
            method in {"POST", "PATCH"} and parts and (
                parts[0] in {"home", "jog", "gripper", "object", "speed", "targets", "reset"}
                or (parts[0] == "calibration" and parts[1:] != ["leave"])
                or parts[0] == "perception"
                or (parts[0] == "code-lab" and parts[1:] not in (["run"], ["instructor"]))
                or parts == ["submissions"]
                or (len(parts) == 3 and parts[0] in {"actions", "sequences"}
                    and parts[2] in {"run", "execute"})
            )
        )
        # A running sequence resolves each action when its step starts.
        # Serialize program edits with execution, including other browser tabs.
        if method == "POST" and len(parts) == 3 and parts[0] == "sequences" and parts[2] == "next":
            with self.app.motion_lock:
                return self._route(method, path)
        program_edit = (method in {"POST", "PUT", "PATCH", "DELETE"}
                        and parts[:1] in (["actions"], ["sequences"]) and not is_motion_request)
        if program_edit or is_motion_request or (method == "POST" and parts in (["stop"], ["cancel"])):
            with self.app.motion_lock:
                history = self.app.sequence_status()
                if program_edit and history["running"]:
                    return self._error(HTTPStatus.CONFLICT, "Stop the sequence before editing actions or sequences.")
                if is_motion_request and history["running"]:
                    return self._error(
                        HTTPStatus.CONFLICT, "Stop the running sequence before sending another motion command."
                    )
                if (not history["running"] and history["status"] != "idle" and
                        (parts == ["stop"] or (is_motion_request and parts[0] in
                         {"home", "jog", "gripper", "targets", "actions"}))):
                    self.app.reset_sequence_status()
                return self._route(method, path)
        return self._route(method, path)

    def _route(self, method: str, path: str) -> None:
        try:
            if not path.startswith("/api/"):
                if method != "GET":
                    return self._error(HTTPStatus.METHOD_NOT_ALLOWED, "method not allowed")
                return self._static(path)
            parts = [part for part in path.removeprefix("/api/").split("/") if part]
            if method == "GET" and parts == ["state"]:
                state = self.app.simulator.state()
                state.setdefault("backend", getattr(self.app.simulator, "backend_name", "kinematic"))
                state["role"] = self.app.role
                state["sequence"] = self.app.sequence_status()
                state["zone_revision"] = self.app.repository.zone_revision
                return self._json(HTTPStatus.OK, state)
            if method == "GET" and parts == ["mode"]:
                state = self.app.simulator.state()
                return self._json(
                    HTTPStatus.OK,
                    {
                        "mode": state.get("mode", "s2"),
                        "role": self.app.role,
                        "title": state.get("mode_title", ""),
                        "description": state.get("mode_description", ""),
                        "perception_enabled": bool(state.get("perception_enabled", True)),
                    },
                )
            if parts[:1] == ["code-lab"] and not self.app.simulator.state().get("perception_enabled"):
                return self._error(HTTPStatus.BAD_REQUEST, "Open S2 to use Vision Lab.")
            if method == "POST" and parts == ["code-lab", "instructor"]:
                body = self._body()
                if not _pin_matches(body.get("pin"), self.app.lab_pin):
                    return self._error(HTTPStatus.FORBIDDEN, "Incorrect instructor PIN.")
                if "task_id" in body:
                    reference = PYTHON_REFERENCES.get(str(body["task_id"]))
                    if not reference:
                        raise ValueError("Unknown Python exercise.")
                    return self._json(HTTPStatus.OK, {"reference": reference})
                # Keep the frozen image, mask and depth together during a concurrent capture.
                with self.app.motion_lock:
                    example = self.app.trial.lab.instructor_example(body)
                return self._json(HTTPStatus.OK, example)
            if method == "POST" and parts == ["code-lab", "run"]:
                body = self._body()
                return self._json(
                    HTTPStatus.OK,
                    run_code_lab_task(
                        self.app.simulator,
                        str(body.get("task_id", "")),
                        str(body.get("source", "")),
                        include_tests=bool(body.get("include_tests", True)),
                        include_visual=bool(body.get("include_visual", False)),
                    ),
                )
            if parts[:1] == ["code-lab"] and not isinstance(self.app.simulator, Simulator):
                raise ValueError("Vision practice requires the kinematic simulator.")
            if method == "POST" and parts == ["code-lab", "exercise"]:
                return self._json(HTTPStatus.OK, self.app.trial.lab.exercise(self._body()))
            if method == "POST" and parts == ["code-lab", "manipulation", "run"]:
                actions = self.app.trial.manipulation_actions(self._body())
                run_id = "lab-pick-" + uuid.uuid4().hex
                self.app.start_sequence({"id": run_id, "name": "Vision Lab · Manipulation",
                                         "action_ids": [HOME_ACTION_ID, *range(len(actions))]},
                                        lab_actions=actions)
                return self._json(HTTPStatus.OK, {"started": run_id})
            if method == "POST" and parts == ["code-lab", "manipulation", "reset"]:
                result = self.app.trial.lab.reset_manipulation(self._body().get("sample"))
                self.app.reset_sequence_status()
                self.app.trial.clear()
                return self._json(HTTPStatus.OK, result)
            if method == "POST" and parts == ["code-lab", "pipeline"]:
                return self._json(HTTPStatus.OK, self.app.trial.build(self._body()))
            if method == "POST" and parts == ["code-lab", "prepare"]:
                return self._json(HTTPStatus.CREATED, self.app.trial.prepare(self._body()))
            if method == "POST" and parts == ["code-lab", "clear"]:
                self.app.trial.clear()
                return self._json(HTTPStatus.OK, {"cleared": True})
            if method == "GET" and parts == ["perception", "detection.json"]:
                rgb, info = self.app.simulator.detection_frame()
                if not rgb or not info.get("enabled"):
                    return self._error(HTTPStatus.SERVICE_UNAVAILABLE, "Detection frame is not ready")
                return self._json(HTTPStatus.OK, {"info": info, "rgb": base64.b64encode(rgb).decode("ascii")})
            if method == "GET" and parts == ["perception", "snapshot"]:
                info, frames, _ = self.app.simulator.vision_snapshot()
                return self._json(HTTPStatus.OK, {"info": info, "frames": {
                    name: base64.b64encode(frame).decode("ascii") for name, frame in frames.items() if frame
                }})
            if (method == "GET" and len(parts) == 2 and parts[0] == "frame"
                    and parts[1] in ("lab.jpg", "lab-axes.jpg", "poses.jpg", "poses-axes.jpg",
                                     "trajectory.jpg", "trajectory-axes.jpg")):
                if not isinstance(self.app.simulator, Simulator):
                    raise ValueError("Vision Lab requires the kinematic simulator.")
                view = parts[1].removesuffix(".jpg").removesuffix("-axes")
                frame = self.app.simulator.frame(show_camera=True, base_axes=parts[1].endswith("-axes.jpg"),
                                                 preview=view)
                if frame is None:
                    return self._error(HTTPStatus.SERVICE_UNAVAILABLE, "frame is not ready")
                return self._bytes(HTTPStatus.OK, frame, "image/jpeg", "no-store")
            if method == "GET" and parts in (["frame"], ["frame.jpg"], ["frame", "axes.jpg"],
                                             ["frame", "camera.jpg"], ["frame", "camera-axes.jpg"]):
                frame = self.app.simulator.frame(
                    base_axes=parts[-1] in ("axes.jpg", "camera-axes.jpg"),
                    show_camera=parts[-1] in ("camera.jpg", "camera-axes.jpg"),
                )
                if frame is None:
                    return self._error(HTTPStatus.SERVICE_UNAVAILABLE, "frame is not ready")
                return self._bytes(HTTPStatus.OK, frame, "image/jpeg", "no-store")
            if method == "GET" and parts == ["perception"]:
                return self._json(
                    HTTPStatus.OK, self.app.simulator.perception()
                )
            if method == "GET" and parts == ["calibration"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_state())
            if method == "GET" and len(parts) == 3 and parts[:2] == ["calibration", "samples"]:
                image = self.app.simulator.calibration_image(int(parts[2]))
                return self._bytes(HTTPStatus.OK, image, "image/jpeg", "no-store")
            if method == "POST" and parts == ["calibration", "leave"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_leave())
            if method == "GET" and parts == ["calibration", "board.png"]:
                if not BOARD_IMAGE.is_file():
                    return self._error(HTTPStatus.NOT_FOUND, "ChArUco board image not found")
                return self._bytes(HTTPStatus.OK, BOARD_IMAGE.read_bytes(), "image/png", "public, max-age=3600")
            if method == "GET" and parts in (["calibration", "target.jpg"], ["calibration", "overlay.jpg"]):
                frame = self.app.simulator.calibration_display_frame(markers=parts[1] == "overlay.jpg")
                if frame is None:
                    return self._error(HTTPStatus.SERVICE_UNAVAILABLE, "ChArUco detection view is not ready")
                return self._bytes(HTTPStatus.OK, frame, "image/jpeg", "no-store")
            if method == "POST" and parts == ["calibration", "reset"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_reset())
            if method == "POST" and parts == ["calibration", "start"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_start())
            if method == "POST" and parts == ["calibration", "next"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_next())
            if method == "POST" and parts == ["calibration", "skip"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_next(skip=True))
            if method == "POST" and parts == ["calibration", "move"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_move())
            if method == "POST" and parts == ["calibration", "capture"]:
                body = self._body() if self.headers.get("Content-Length", "0") != "0" else {}
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_capture(
                    return_home=body.get("return_home", False)
                ))
            if method == "POST" and parts == ["calibration", "compute"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_compute())
            if method == "POST" and parts == ["calibration", "validate"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_validate())
            if method == "POST" and parts == ["calibration", "apply"]:
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_apply())
            if method == "POST" and parts == ["calibration", "restore"]:
                pin = self._body().get("pin")
                if not _pin_matches(pin, self.app.calibration_pin):
                    return self._error(HTTPStatus.FORBIDDEN, "Incorrect instructor PIN.")
                return self._json(HTTPStatus.OK, self.app.simulator.calibration_restore())
            if method == "GET" and len(parts) == 2 and parts[0] == "perception":
                requested = parts[1].lower()
                view = requested.rsplit(".", 1)[0]
                frame = self.app.simulator.sensor_frame(view)
                if frame is None:
                    return self._error(
                        HTTPStatus.SERVICE_UNAVAILABLE,
                        f"{view} sensor frame is not ready",
                    )
                content_type = "image/png" if view == "mask" else "image/jpeg"
                return self._bytes(HTTPStatus.OK, frame, content_type, "no-store")
            if method in ("POST", "PATCH") and parts == ["perception", "config"]:
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.set_perception_config(self._body()),
                )
            if method == "POST" and parts == ["perception", "reset"]:
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.reset_perception_config(),
                )
            if method == "POST" and parts in (["reset"], ["stop"]):
                self.app.cancel_sequence()
                if parts[0] == "reset":
                    result = self.app.simulator.reset()
                    self.app.reset_sequence_status()
                else:
                    result = self.app.simulator.stop()
                return self._json(HTTPStatus.OK, result)
            if method == "POST" and parts == ["home"]:
                return self._json(HTTPStatus.OK, self.app.simulator.go_home())
            if method == "POST" and parts == ["cancel"]:
                self.app.cancel_sequence()
                return self._json(HTTPStatus.OK, self.app.simulator.stop())
            if method == "POST" and parts == ["jog", "joint"]:
                body = self._body()
                delta = body.get("delta")
                if delta is None:
                    delta = float(body.get("delta_deg")) * 3.141592653589793 / 180.0
                return self._json(
                    HTTPStatus.OK, self.app.simulator.jog_joint(body.get("joint"), delta)
                )
            if method == "POST" and parts == ["jog", "cartesian"]:
                body = self._body()
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.jog_cartesian_axis(body.get("axis"), body.get("delta")),
                )
            if method == "POST" and parts == ["jog"]:
                body = self._body()
                if body.get("type") == "joint":
                    result = self.app.simulator.jog_joint(body.get("joint"), body.get("delta"))
                elif body.get("type") == "cartesian":
                    result = self.app.simulator.jog_cartesian(body.get("delta"))
                else:
                    raise ValueError("jog type must be joint or cartesian")
                return self._json(HTTPStatus.OK, result)
            if method == "POST" and parts == ["gripper"]:
                body = self._body()
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.set_gripper(body.get("target", body.get("position")), **self._draft_label(body)),
                )
            if method == "PATCH" and parts == ["object"]:
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.set_object_enabled(self._body().get("enabled")),
                )
            if method == "POST" and parts == ["object", "pose"]:
                body = self._body()
                options = {}
                if body.get("on_surface") is True:
                    if getattr(self.app.simulator, "backend_name", "kinematic") != "kinematic":
                        raise ValueError("Automatic placement requires the kinematic simulator.")
                    options["on_surface"] = True
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.set_object_pose(
                        body.get("position"), body.get("quaternion"), **options
                    ),
                )
            if method == "POST" and parts == ["object", "reset"]:
                return self._json(HTTPStatus.OK, self.app.simulator.reset_object())
            if method == "POST" and parts == ["speed"]:
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.set_speed_scale(self._body().get("scale")),
                )
            if method == "POST" and parts == ["camera", "zoom"]:
                body = self._body()
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.zoom_camera(
                        body.get("delta", 0.0), reset=bool(body.get("reset", False))
                    ),
                )
            if method == "POST" and parts == ["camera", "move"]:
                body = self._body()
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.move_camera(
                        azimuth=body.get("azimuth", 0.0),
                        elevation=body.get("elevation", 0.0),
                        pan_x=body.get("pan_x", 0.0),
                        pan_y=body.get("pan_y", 0.0),
                    ),
                )
            if method == "POST" and parts == ["targets", "joints"]:
                body = self._body()
                label = self._draft_label(body)
                return self._json(
                    HTTPStatus.OK, self.app.simulator.set_joint_targets(body.get("joints"), **label)
                )
            if method == "POST" and parts == ["targets", "cartesian"]:
                body = self._body()
                return self._json(
                    HTTPStatus.OK,
                    self.app.simulator.set_cartesian_target(
                        body.get("position"), body.get("quaternion"), **self._draft_label(body)
                    ),
                )
            # Keep the temporary zone workflow outside the generic resource
            # matcher.  "preview" is a route, not a persisted zone id.
            if parts == ["zones", "preview"]:
                if method == "GET":
                    preview = self.app.repository.get_preview_zone()
                    return self._json(HTTPStatus.OK, self._zone_with_warning(preview) if preview is not None else None)
                if method == "POST":
                    body = self._normalize_zone(self._body())
                    preview = self.app.repository.set_preview_zone(body)
                    return self._json(HTTPStatus.OK, self._zone_with_warning(preview))
                if method == "DELETE":
                    self.app.repository.clear_preview_zone()
                    return self._json(HTTPStatus.OK, {"cleared": True})
                return self._error(HTTPStatus.METHOD_NOT_ALLOWED, "invalid preview method")
            if method == "POST" and parts == ["submissions"]:
                return self._json(
                    HTTPStatus.CREATED,
                    self.app.record_submission(self._body()),
                )
            if parts and parts[0] in KINDS:
                return self._resource(method, parts)
            return self._error(HTTPStatus.NOT_FOUND, "route not found")
        except KeyError:
            self._error(HTTPStatus.NOT_FOUND, "resource not found")
        except (MotionRejected, RepositoryError, TypeError, ValueError) as exc:
            if (isinstance(exc, MotionRejected) and isinstance(self.app.simulator, Simulator)
                    and method == "POST" and (parts[0] in {"home", "targets", "jog", "gripper"}
                    or (parts[0] == "actions" and parts[-1] in {"execute", "run"}))):
                self.app.simulator.report_rejection(str(exc))
            self._error(HTTPStatus.BAD_REQUEST, str(exc))
        except json.JSONDecodeError:
            self._error(HTTPStatus.BAD_REQUEST, "invalid JSON body")
        except Exception as exc:
            self.log_error("request failed: %s", exc)
            self._error(HTTPStatus.INTERNAL_SERVER_ERROR, "internal server error")

    def _draft_label(self, body):
        if isinstance(self.app.simulator, Simulator) and isinstance(body.get("name"), str) and body["name"].strip():
            return {"label": body["name"].strip()[:60]}
        return {}

    def _resource(self, method: str, parts: list[str]) -> None:
        kind = parts[0]
        repository = self.app.repository
        if len(parts) == 1:
            if method == "GET":
                return self._json(HTTPStatus.OK, {"items": repository.list(kind)})
            if method == "POST":
                body = self._body()
                if kind == "actions":
                    body = self._complete_snapshot(body)
                elif kind == "zones":
                    body = self._normalize_zone(body)
                    with self.app.simulator.zone_activation_guard() as validate:
                        zone = repository.create(kind, body, validate_candidate=validate)
                    return self._json(HTTPStatus.CREATED, self._zone_with_warning(zone))
                return self._json(HTTPStatus.CREATED, repository.create(kind, body))
            return self._error(HTTPStatus.METHOD_NOT_ALLOWED, "method not allowed")
        item_id = parts[1]
        if method == "POST" and kind == "actions" and parts[2:] == ["copy"]:
            changes = self._body() if self.headers.get("Content-Length", "0") != "0" else None
            return self._json(HTTPStatus.CREATED, repository.copy_action(item_id, changes))
        if method == "POST" and kind == "sequences" and parts[2:] == ["copy"]:
            return self._json(HTTPStatus.CREATED, repository.copy_sequence(item_id))
        if method == "POST" and kind == "sequences" and parts[2:] == ["next"]:
            if not self.app.next_step(item_id, self._body().get("token")):
                return self._error(HTTPStatus.CONFLICT, "This step is no longer waiting.")
            return self._json(HTTPStatus.OK, {"continued": item_id})
        if len(parts) == 3 and parts[2] in ("run", "execute") and method == "POST":
            if kind == "actions":
                result = self.app.simulator.execute_action(repository.get(kind, item_id))
            elif kind == "sequences":
                options = self._body() if self.headers.get("Content-Length", "0") != "0" else {}
                self.app.start_sequence(repository.get(kind, item_id), step_by_step=options.get("step_by_step", False))
                result = {"started": item_id}
            else:
                return self._error(HTTPStatus.METHOD_NOT_ALLOWED, "zones cannot run")
            return self._json(HTTPStatus.OK, result)
        if len(parts) != 2:
            return self._error(HTTPStatus.NOT_FOUND, "route not found")
        if method == "GET":
            return self._json(HTTPStatus.OK, repository.get(kind, item_id))
        if method in ("PUT", "PATCH"):
            body = self._body()
            if kind == "zones" and ("center" in body or "size" in body):
                current = repository.get(kind, item_id)
                shape = body.get("shape", current.get("shape", "box"))
                body["shape"] = shape
                if shape == "box" and ("center" not in body or "size" not in body):
                    center = current.get("center")
                    size = current.get("size")
                    if not isinstance(center, dict) or not isinstance(size, dict):
                        center = [(current["min"][i] + current["max"][i]) / 2 for i in range(3)]
                        size = [current["max"][i] - current["min"][i] for i in range(3)]
                        center = dict(zip(("x", "y", "z"), center))
                        size = dict(zip(("x", "y", "z"), size))
                    body.setdefault("center", center)
                    body.setdefault("size", size)
                body = self._normalize_zone(body)
            if method == "PUT" and "name" not in body:
                raise RepositoryError("name is required")
            if kind == "zones":
                with self.app.simulator.zone_activation_guard() as validate:
                    zone = repository.update(kind, item_id, body, validate_candidate=validate)
                return self._json(HTTPStatus.OK, self._zone_with_warning(zone))
            return self._json(HTTPStatus.OK, repository.update(kind, item_id, body))
        if method == "DELETE":
            repository.delete(kind, item_id)
            return self._json(HTTPStatus.OK, {"deleted": item_id})
        return self._error(HTTPStatus.METHOD_NOT_ALLOWED, "method not allowed")

    def _zone_with_warning(self, zone: dict[str, Any]) -> dict[str, Any]:
        return {**zone, "warning": self.app.simulator.zone_overlap_warning(zone)}

    def _complete_snapshot(self, body: dict[str, Any]) -> dict[str, Any]:
        result = dict(body)
        state = self.app.simulator.state()
        if result.get("type") == "joint" and "joints" not in result:
            result["joints"] = state["joints"]
        elif result.get("type") == "cartesian" and "position" not in result:
            result.update(state["tcp"])
        if result.get("gripper") == "current":
            result["gripper"] = state["gripper"]
        if result.pop("capture_gripper", False):
            result["gripper"] = state["gripper"]
        return result

    @staticmethod
    def _normalize_zone(body: dict[str, Any]) -> dict[str, Any]:
        result = dict(body)
        shape = result.get("shape", "box")
        center = result.pop("center", None)
        size = result.pop("size", None)
        if shape != "box":
            if not isinstance(center, dict):
                raise ValueError("zone center must be an object")
            result["center"] = center
            return result
        if center is None and size is None:
            return result
        if not isinstance(center, dict) or not isinstance(size, dict):
            raise ValueError("zone center and size must be objects")
        c = [float(center[key]) for key in ("x", "y", "z")]
        s = [float(size[key]) for key in ("x", "y", "z")]
        if any(value <= 0 for value in s):
            raise ValueError("zone size values must be positive")
        result["min"] = [c[i] - s[i] / 2 for i in range(3)]
        result["max"] = [c[i] + s[i] / 2 for i in range(3)]
        return result

    def _body(self) -> dict[str, Any]:
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError as exc:
            raise ValueError("invalid Content-Length") from exc
        if length <= 0 or length > 1_000_000:
            raise ValueError("a JSON body is required")
        value = json.loads(self.rfile.read(length))
        if not isinstance(value, dict):
            raise ValueError("JSON body must be an object")
        return value

    def _static(self, path: str) -> None:
        relative = "index.html" if path == "/" else path.removeprefix("/static/").lstrip("/")
        candidate = (STATIC_DIR / relative).resolve()
        if STATIC_DIR not in candidate.parents or not candidate.is_file():
            return self._error(HTTPStatus.NOT_FOUND, "not found")
        content_type = mimetypes.guess_type(candidate.name)[0] or "application/octet-stream"
        self._bytes(HTTPStatus.OK, candidate.read_bytes(), content_type, "no-cache")

    def _json(self, status: HTTPStatus, value: Any) -> None:
        self._bytes(status, json.dumps(value, allow_nan=False).encode(), "application/json", "no-store")

    def _error(self, status: HTTPStatus, message: str) -> None:
        self._json(status, {"error": message, "detail": message})

    def _bytes(self, status: HTTPStatus, body: bytes, content_type: str, cache: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", cache)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)


class KinovaServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(
        self,
        address: tuple[str, int],
        repository: Repository,
        simulator: Any,
        submissions_dir: str | Path | None = None,
        *,
        role: str = "student",
    ):
        self.repository = repository
        self.simulator = simulator
        self.role = role
        self.calibration_pin = os.environ.get("KINOVA_CALIBRATION_PIN", "0003")
        if not re.fullmatch(r"[0-9]{4}", self.calibration_pin):
            raise ValueError("KINOVA_CALIBRATION_PIN must contain four digits.")
        self.lab_pin = os.environ.get("KINOVA_LAB_PIN", "2468")
        if not re.fullmatch(r"[0-9]{4}", self.lab_pin):
            raise ValueError("KINOVA_LAB_PIN must contain four digits.")
        self.trial = VisionTrial(simulator, repository)
        self.submissions_dir = Path(submissions_dir or APP_ROOT / "TP" / "submissions")
        self.motion_lock = threading.Lock()
        self._sequence_cancel = threading.Event()
        self._step_release = threading.Event()
        self._step_by_step = False
        self._step_token = None
        self._sequence_thread: threading.Thread | None = None
        self._sequence_status = "idle"
        self._sequence_error: str | None = None
        self._sequence_id: str | None = None
        self._sequence_name: str | None = None
        self._sequence_current_step = 0
        self._sequence_step_label = ""
        self._sequence_total_steps = 0
        super().__init__(address, ApiHandler)

    def record_submission(self, payload: dict[str, Any]) -> dict[str, Any]:
        """Store a small instructor-facing record after a completed TP."""
        if not isinstance(payload, dict):
            raise ValueError("submission must be an object")
        student = str(payload.get("student", "")).strip()
        if not student:
            raise ValueError("student name is required")
        if payload.get("challenge") != "vision-guided-pick-place":
            raise ValueError("unsupported TP challenge")
        if payload.get("sequence_completed") is not True:
            raise ValueError("the pick-and-place sequence must be completed before submission")
        status = self.sequence_status()
        if status["running"] or status["status"] != "completed" or status["id"] != payload.get("sequence_id"):
            raise ValueError("The prepared sequence must finish before submission.")
        verified = self.trial.verified_record(payload)
        safe_student = re.sub(r"[^A-Za-z0-9_-]+", "_", student).strip("_") or "student"
        timestamp = time.strftime("%Y%m%d-%H%M%S")
        submission_id = f"{timestamp}-{uuid.uuid4().hex[:8]}"
        record = {
            "id": submission_id,
            "submitted_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "student": student,
            "challenge": payload["challenge"],
            **verified,
            "sequence_completed": True,
        }
        self.submissions_dir.mkdir(parents=True, exist_ok=True)
        path = self.submissions_dir / f"{safe_student}-{submission_id}.json"
        path.write_text(json.dumps(record, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        return {"submitted": True, "id": submission_id, "message": "TP submitted successfully"}

    def sequence_status(self) -> dict[str, Any]:
        thread = self._sequence_thread
        return {
            "running": bool(thread and thread.is_alive()),
            "status": self._sequence_status,
            "error": self._sequence_error,
            "id": self._sequence_id,
            "name": self._sequence_name,
            "current_step": self._sequence_current_step,
            "step_label": self._sequence_step_label,
            "step_by_step": self._step_by_step,
            "step_token": self._step_token,
            "total_steps": self._sequence_total_steps,
            "vision": self.trial.result,
        }

    def next_step(self, sequence_id, token):
        # A late double-click or request from a second tab must not release
        # another step, even if the same sequence has already restarted.
        if (self._sequence_status != "waiting" or self._sequence_id != sequence_id
                or not token or token != self._step_token or self._sequence_cancel.is_set()):
            return False
        self._step_token = None
        self._sequence_status = "running"
        self._step_release.set()
        return True

    def start_sequence(self, sequence: dict[str, Any], *, step_by_step=False, lab_actions=None) -> None:
        if not isinstance(step_by_step, bool):
            raise ValueError("step_by_step must be true or false")
        if self._sequence_thread and self._sequence_thread.is_alive():
            raise MotionRejected("another sequence is already running")
        steps = sequence.get("steps") or [
            {"type": "action", "action_id": action_id}
            for action_id in sequence.get("action_ids", [])
        ]
        if getattr(self.simulator, "backend_name", "kinematic") == "mc_rtc" and any(
            step.get("action_id") == HOME_ACTION_ID for step in steps
        ):
            raise MotionRejected("the built-in Home sequence step is available in kinematic mode")
        assess = self.trial.begin(sequence)
        self._sequence_cancel.clear()
        self._step_release.clear()
        self._step_by_step = step_by_step
        self._step_token = None
        self._sequence_status = "running"
        self._sequence_error = None
        self._sequence_id = str(sequence.get("id", "")) or None
        self._sequence_name = str(sequence.get("name", "")) or None
        self._sequence_current_step = 0
        self._sequence_total_steps = len(steps)
        self._sequence_step_label = ""

        def before_step(index, label):
            self._sequence_current_step = index
            self._sequence_step_label = label
            if step_by_step and index > 1 and not self._sequence_cancel.is_set():
                self._step_token = uuid.uuid4().hex
                self._sequence_status = "waiting"
                self._step_release.wait()
                self._step_release.clear()
                self._step_token = None
            return not self._sequence_cancel.is_set()

        def run() -> None:
            try:
                if getattr(self.simulator, "backend_name", "kinematic") == "mc_rtc":
                    self.simulator.execute_sequence(sequence, self.repository, self._sequence_cancel,
                                                    before_step=before_step)
                    self._sequence_status = "cancelled" if self._sequence_cancel.is_set() else "completed"
                    if self._sequence_status == "completed":
                        self._sequence_current_step = self._sequence_total_steps
                    return
                for step_index, step in enumerate(steps, start=1):
                    if step["type"] == "delay":
                        label = f"Wait {float(step['seconds']):g} s"
                    else:
                        action_id = step["action_id"]
                        try:
                            if action_id == HOME_ACTION_ID:
                                action = {}
                            elif lab_actions is not None:
                                # Exercise 4 uses checked, in-memory actions only.
                                action = lab_actions[action_id]
                            else:
                                action = self.repository.get("actions", action_id)
                        except KeyError:
                            self._sequence_current_step = step_index
                            self._sequence_step_label = "Missing action"
                            raise MotionRejected("The saved action no longer exists.") from None
                        label = action.get("name", "Home")
                    if not before_step(step_index, label):
                        self._sequence_status = "cancelled"
                        return
                    if step["type"] == "delay":
                        if self._sequence_cancel.wait(float(step["seconds"])):
                            self._sequence_status = "cancelled"
                            return
                        continue
                    with self.motion_lock:
                        if self._sequence_cancel.is_set():
                            self._sequence_status = "cancelled"
                            return
                        if action_id == HOME_ACTION_ID:
                            self.simulator.go_home()
                        else:
                            self.simulator.execute_action(action)
                    timeout = 90.0 if action_id == HOME_ACTION_ID else float(action.get("duration", 2.0)) + 6.0
                    # The time needed for the same action increases at lower servo speeds.
                    estimate = getattr(self.simulator, "motion_time_remaining", None)
                    if estimate is not None:
                        timeout = max(timeout, 1.5 * estimate() + 2.0)
                    last_poll = time.monotonic()
                    deadline = last_poll + timeout
                    best_error = float("inf")
                    while time.monotonic() < deadline:
                        if self._sequence_cancel.is_set():
                            self._sequence_status = "cancelled"
                            return
                        state = self.simulator.state()
                        if assess:
                            self.trial.observe(state)
                        if state.get("stopped") and state.get("error"):
                            raise MotionRejected(state["error"])
                        joint_errors = [
                            abs(a - b)
                            for a, b in zip(state["joints"], state["joint_targets"])
                        ]
                        gripper_error = abs(
                            float(state["gripper"]) - float(state["gripper_target"])
                        )
                        now = time.monotonic()
                        error = sum(joint_errors) + gripper_error
                        if error < best_error - 1e-8:
                            # Do not charge progress made under a slowdown cap
                            # against the nominal travel budget. A stalled
                            # action still times out.
                            if state.get("envelope_limit_mps") is not None:
                                deadline += now - last_poll
                            best_error = error
                        last_poll = now
                        if (not state.get("motion_active")
                                and max(joint_errors, default=0.0) < 0.025 and gripper_error < 0.01):
                            break
                        time.sleep(0.02)
                    else:
                        self.simulator.stop()
                        self._sequence_status = "failed"
                        self._sequence_error = "action did not reach its target"
                        return
                    if lab_actions is not None and label == "Close" and not state["object_grasped"]:
                        raise MotionRejected("The fingers missed the box. Reset and adjust the grasp.")
                if self._sequence_cancel.is_set():
                    self._sequence_status = "cancelled"
                    return
                if assess:
                    self.trial.finish(self.simulator.state())
                if lab_actions is not None:
                    self.trial.lab.finish_manipulation(self.simulator.state())
                self._sequence_status = "completed"
            except (KeyError, MotionRejected, ValueError) as exc:
                self.simulator.stop()
                self._sequence_status = "failed"
                self._sequence_error = str(exc)
                LOGGER.exception("Sequence failed")
            except Exception as exc:  # Keep background failures visible to the operator.
                self.simulator.stop()
                self._sequence_status = "failed"
                self._sequence_error = str(exc)
                LOGGER.exception("Unexpected sequence failure")

        self._sequence_thread = threading.Thread(
            target=run, name="kinova-sequence", daemon=True
        )
        self._sequence_thread.start()

    def cancel_sequence(self) -> None:
        self._sequence_cancel.set()
        self._step_release.set()

    def reset_sequence_status(self) -> None:
        thread = self._sequence_thread
        if thread and thread.is_alive():
            thread.join(timeout=0.5)
        self._sequence_status = "idle"
        self._sequence_error = None
        self._step_token = None
        self._step_by_step = False
        self._sequence_id = None
        self._sequence_name = None
        self._sequence_current_step = 0
        self._sequence_step_label = ""
        self._sequence_total_steps = 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Kinova Gen3 simulation web app")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--role", choices=("student", "instructor"), default="student",
                        help="Student workspace (default) or instructor demos with S2 auto capture")
    parser.add_argument("--port", type=int, help="Default: 8101 for students, 8090 for instructors")
    parser.add_argument("--data", type=Path, help="Override the role's default workspace JSON file")
    parser.add_argument("--backend", choices=("kinematic", "mc_rtc"), default="kinematic")
    parser.add_argument("--mode", choices=("s1", "s2"), default="s2")
    parser.add_argument("--submissions", type=Path, default=APP_ROOT / "TP" / "submissions")
    args = parser.parse_args(argv)
    if args.port is None:
        args.port = 8090 if args.role == "instructor" else 8101
    if args.data is None:
        args.data = INSTRUCTOR_DATA if args.role == "instructor" else STUDENT_DATA[args.mode]
    return args


def main() -> int:
    args = parse_args()
    repository = Repository(args.data)
    try:
        simulator = (
            McRtcBackend(repository, mode=args.mode)
            if args.backend == "mc_rtc"
            else Simulator(repository, mode=args.mode)
        )
    except McRtcBridgeError as exc:
        raise SystemExit(f"cannot start mc_rtc backend: {exc}") from exc
    except RuntimeError as exc:
        if args.backend != "mc_rtc":
            raise
        raise SystemExit(f"cannot start mc_rtc ROS 2 node: {exc}") from exc
    server = KinovaServer((args.host, args.port), repository, simulator, args.submissions, role=args.role)
    stopping = threading.Event()

    def stop_server(*_: object) -> None:
        if not stopping.is_set():
            stopping.set()
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop_server)
    signal.signal(signal.SIGTERM, stop_server)
    print(f"Role: {args.role} | Workspace: {args.data}")
    if args.host == "0.0.0.0":
        print(f"Listening on all interfaces (port {server.server_port})")
    else:
        print(f"Kinova web app: http://{args.host}:{server.server_port}/")
    try:
        server.serve_forever()
    finally:
        server.server_close()
        simulator.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
