"use strict";

const appState = {
  robot: {},
  actions: [],
  sequences: [],
  zones: [],
  sequenceSteps: [],
  editingActionId: null,
  editingAction: null,
  editingSequenceId: null,
  frameTimer: null,
  stateTimer: null,
  jointDial: { index: null, value: 0, dragging: false },
};

const $ = (selector, root = document) => root.querySelector(selector);
const $$ = (selector, root = document) => [...root.querySelectorAll(selector)];

function escapeHtml(value) {
  return String(value ?? "")
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#039;");
}

function readNumber(value, fallback = 0) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

function formatNumber(value, digits = 2) {
  return Number.isFinite(Number(value)) ? Number(value).toFixed(digits) : "--";
}

async function api(path, options = {}) {
  const config = { ...options, headers: { ...options.headers } };
  if (config.body && typeof config.body !== "string") {
    config.headers["Content-Type"] = "application/json";
    config.body = JSON.stringify(config.body);
  }
  const response = await fetch(path, config);
  if (!response.ok) {
    let message = `${response.status} ${response.statusText}`;
    try {
      const detail = await response.json();
      message = detail.detail || detail.message || message;
    } catch (_) {
      // Keep the HTTP status when the server does not return JSON.
    }
    throw new Error(message);
  }
  if (response.status === 204) return null;
  const contentType = response.headers.get("content-type") || "";
  return contentType.includes("application/json") ? response.json() : null;
}

function toast(message, type = "info") {
  const element = document.createElement("div");
  element.className = `toast ${type}`;
  element.textContent = message;
  $("#toast-region").append(element);
  window.setTimeout(() => element.remove(), 3600);
}

async function withBusy(button, operation) {
  if (button) button.disabled = true;
  try {
    return await operation();
  } catch (error) {
    toast(error.message || "Request failed", "error");
    throw error;
  } finally {
    if (button) button.disabled = false;
  }
}

function normalizeList(data, key) {
  if (Array.isArray(data)) return data;
  if (Array.isArray(data?.[key])) return data[key];
  return Array.isArray(data?.items) ? data.items : [];
}

function getJointTargets() {
  const joints = appState.robot.joint_targets || appState.robot.joints || [];
  return Array.from({ length: 7 }, (_, index) => readNumber(joints[index], 0) * 180 / Math.PI);
}

function getActualJoints() {
  const joints = appState.robot.joints || [];
  return Array.from({ length: 7 }, (_, index) => readNumber(joints[index], 0) * 180 / Math.PI);
}

function displayAngle(value) {
  const normalized = ((readNumber(value) % 360) + 360) % 360;
  return Math.abs(normalized - 360) < 1e-9 ? 0 : normalized;
}

function nearestEquivalentAngle(displayed, reference) {
  const normalized = displayAngle(displayed);
  return normalized + 360 * Math.round((reference - normalized) / 360);
}

function jointLimit(index) {
  return appState.robot.joint_limits?.[index] || null;
}

function internalJointAngle(index, displayed) {
  const reference = getJointTargets()[index];
  const candidate = nearestEquivalentAngle(displayed, reference);
  const limit = jointLimit(index);
  if (!limit) return candidate;
  const equivalents = [-2, -1, 0, 1, 2].map((turn) => candidate + 360 * turn);
  const valid = equivalents.filter((value) => value >= limit[0] - 1e-7 && value <= limit[1] + 1e-7);
  if (!valid.length) {
    throw new Error(`Joint ${index + 1} must remain between ${displayAngle(limit[0]).toFixed(1)}° and ${displayAngle(limit[1]).toFixed(1)}° on the dial`);
  }
  return valid.reduce((best, value) => Math.abs(value - reference) < Math.abs(best - reference) ? value : best);
}

function getTcp() {
  const tcp = appState.robot.tcp || appState.robot.cartesian || appState.robot.pose || {};
  if (Array.isArray(tcp)) {
    return { x: tcp[0], y: tcp[1], z: tcp[2], roll: tcp[3], pitch: tcp[4], yaw: tcp[5] };
  }
  return {
    x: tcp.x, y: tcp.y, z: tcp.z,
    roll: tcp.roll ?? tcp.rx, pitch: tcp.pitch ?? tcp.ry, yaw: tcp.yaw ?? tcp.rz,
  };
}

function getTcpTarget() {
  const tcp = appState.robot.tcp_target || appState.robot.tcp || {};
  return {
    x: tcp.x, y: tcp.y, z: tcp.z,
    roll: tcp.roll ?? tcp.rx, pitch: tcp.pitch ?? tcp.ry, yaw: tcp.yaw ?? tcp.rz,
  };
}

function renderRobotState() {
  const rawState = appState.robot.simulation_state || appState.robot.state || appState.robot.status || "Connected";
  const stateText = typeof rawState === "string" ? rawState : "Connected";
  const stateClass = /error|fault|stop/i.test(stateText) ? "stopped" : /pause|idle/i.test(stateText) ? "paused" : "running";
  $("#simulation-state").textContent = stateText;
  $("#state-dot").className = `status-dot ${stateClass}`;

  const tcp = getTcp();
  $("#tcp-state").textContent = `X ${formatNumber(tcp.x, 3)}  Y ${formatNumber(tcp.y, 3)}  Z ${formatNumber(tcp.z, 3)}`;
  const joints = getJointTargets();
  const actualJoints = getActualJoints();
  $$("[data-joint-input]").forEach((element) => {
    if (appState.editingActionId == null && document.activeElement !== element) {
      element.value = formatNumber(displayAngle(joints[Number(element.dataset.jointInput)]), 2);
    }
  });
  $$("[data-joint-actual]").forEach((element) => {
    element.textContent = `Actual ${formatNumber(displayAngle(actualJoints[Number(element.dataset.jointActual)]), 2)}°`;
  });
  const tcpTarget = getTcpTarget();
  const axisMap = {
    x: readNumber(tcpTarget.x) * 1000,
    y: readNumber(tcpTarget.y) * 1000,
    z: readNumber(tcpTarget.z) * 1000,
    roll: tcpTarget.roll,
    pitch: tcpTarget.pitch,
    yaw: tcpTarget.yaw,
  };
  $$("[data-axis-input]").forEach((element) => {
    if (appState.editingActionId == null && document.activeElement !== element) {
      const axis = element.dataset.axisInput;
      element.value = ["x", "y", "z"].includes(axis)
        ? formatNumber(axisMap[axis], 1)
        : formatNumber(axisMap[axis], 1);
    }
  });
  const gripper = appState.robot.gripper_position ?? appState.robot.gripper;
  $("#gripper-state").textContent = gripper == null
    ? "Current --"
    : `Current ${formatNumber(gripper, 2)}${appState.robot.object_grasped ? " · Object secured" : ""}`;
  const gripperInput = $("#gripper-input");
  if (appState.editingActionId == null && document.activeElement !== gripperInput) {
    gripperInput.value = formatNumber(appState.robot.gripper_target ?? gripper, 2);
  }
  const gripperSlider = $("#gripper-slider");
  if (gripperSlider && appState.editingActionId == null && document.activeElement !== gripperSlider) {
    gripperSlider.value = String(readNumber(appState.robot.gripper_target ?? gripper, 0));
  }
  const object = appState.robot.object || {};
  const objectValues = {
    x: object.x,
    y: object.y,
    z: object.z,
    roll: object.roll,
    pitch: object.pitch,
    yaw: object.yaw,
  };
  $$('[data-object-input]').forEach((input) => {
    if (document.activeElement !== input && objectValues[input.dataset.objectInput] != null) {
      input.value = formatNumber(objectValues[input.dataset.objectInput], 3);
    }
  });
}

async function refreshState({ silent = true } = {}) {
  try {
    appState.robot = (await api("/api/state")) || {};
    renderRobotState();
  } catch (error) {
    $("#simulation-state").textContent = "Disconnected";
    $("#state-dot").className = "status-dot error";
    if (!silent) toast(error.message || "Unable to load robot state", "error");
  }
}

function buildJogControls() {
  $("#joint-list").innerHTML = Array.from({ length: 7 }, (_, index) => `
    <div class="joint-row">
      <span class="joint-name">Joint ${index + 1}</span>
      <div class="joint-values">
        <label class="pose-value"><span class="sr-only">Joint ${index + 1} target angle</span><input type="number" min="0" max="360" step="0.1" data-joint-input="${index}" aria-label="Joint ${index + 1} target in degrees"><span>°</span></label>
        <span class="joint-actual" data-joint-actual="${index}">Actual --</span>
      </div>
      <button class="button secondary step-button" type="button" aria-label="Decrease joint ${index + 1}" data-joint="${index}" data-direction="-1">−</button>
      <button class="button secondary step-button" type="button" aria-label="Increase joint ${index + 1}" data-joint="${index}" data-direction="1">+</button>
      <button class="button secondary step-button dial-button" type="button" aria-label="Open circular editor for joint ${index + 1}" title="Circular joint editor" data-joint-dial="${index}">↻</button>
    </div>`).join("");

  const axes = [["X", "x"], ["Y", "y"], ["Z", "z"], ["Roll", "roll"], ["Pitch", "pitch"], ["Yaw", "yaw"]];
  $("#cartesian-list").innerHTML = axes.map(([label, axis]) => `
    <div class="axis-row">
      <span class="axis-label">${label}</span>
      <label class="pose-value"><span class="sr-only">${label} target</span><input type="number" step="1" data-axis-input="${axis}" aria-label="${label} target"><span>${["x", "y", "z"].includes(axis) ? "mm" : "°"}</span></label>
      <button class="button secondary step-button" type="button" aria-label="Decrease ${label}" data-axis="${axis}" data-direction="-1">−</button>
      <button class="button secondary step-button" type="button" aria-label="Increase ${label}" data-axis="${axis}" data-direction="1">+</button>
    </div>`).join("");
}

function setupTabs() {
  $$(".tab").forEach((tab) => tab.addEventListener("click", () => {
    $$(".tab").forEach((item) => {
      const active = item === tab;
      item.classList.toggle("active", active);
      item.setAttribute("aria-selected", String(active));
    });
    $$(".tab-panel").forEach((panel) => {
      const active = panel.id === `panel-${tab.dataset.tab}`;
      panel.classList.toggle("active", active);
      panel.hidden = !active;
    });
  }));
}

function setupCamera() {
  const image = $("#live-frame");
  const frame = $("#camera-frame");
  const error = $("#camera-error");
  const refresh = () => {
    image.src = `/api/frame.jpg?t=${Date.now()}`;
  };
  image.addEventListener("load", () => { error.hidden = true; });
  image.addEventListener("error", () => { error.hidden = false; });
  appState.frameTimer = window.setInterval(refresh, 250);

  const zoom = async (delta = 0, reset = false, button = null) => {
    await withBusy(button, () => api("/api/camera/zoom", {
      method: "POST",
      body: { delta, reset },
    }));
    refresh();
  };
  $("#zoom-in-button").addEventListener("click", (event) => {
    zoom(-0.15, false, event.currentTarget).catch(() => {});
  });
  $("#zoom-out-button").addEventListener("click", (event) => {
    zoom(0.15, false, event.currentTarget).catch(() => {});
  });
  $("#zoom-reset-button").addEventListener("click", (event) => {
    zoom(0, true, event.currentTarget).catch(() => {});
  });

  let wheelDelta = 0;
  let wheelTimer = null;
  frame.addEventListener("wheel", (event) => {
    event.preventDefault();
    wheelDelta += Math.sign(event.deltaY) * 0.10;
    window.clearTimeout(wheelTimer);
    wheelTimer = window.setTimeout(() => {
      const delta = wheelDelta;
      wheelDelta = 0;
      zoom(delta).catch(() => {});
    }, 60);
  }, { passive: false });
}

async function jogJoint(button) {
  if (appState.editingActionId != null) {
    const input = $(`[data-joint-input="${button.dataset.joint}"]`);
    input.value = formatNumber(
      (readNumber(input.value) + Number(button.dataset.direction) + 360) % 360,
      2,
    );
    return;
  }
  await withBusy(button, () => api("/api/jog/joint", {
    method: "POST",
    body: { joint: Number(button.dataset.joint), delta_deg: Number(button.dataset.direction) },
  }));
  await refreshState();
}

async function jogCartesian(button) {
  const axis = button.dataset.axis;
  if (appState.editingActionId != null) {
    const input = $(`[data-axis-input="${axis}"]`);
    input.value = formatNumber(
      readNumber(input.value) + Number(button.dataset.direction),
      1,
    );
    return;
  }
  const step = ["roll", "pitch", "yaw"].includes(axis) ? 1 : 0.001;
  await withBusy(button, () => api("/api/jog/cartesian", {
    method: "POST",
    body: { axis, delta: step * Number(button.dataset.direction) },
  }));
  await refreshState();
}

async function setJointValue(input) {
  if (appState.editingActionId != null) return;
  const targets = getJointTargets();
  const index = Number(input.dataset.jointInput);
  targets[index] = internalJointAngle(index, readNumber(input.value, displayAngle(targets[index])));
  await api("/api/targets/joints", {
    method: "POST",
    body: { joints: targets.map((value) => value * Math.PI / 180) },
  });
  await refreshState();
}

function setDialValue(value) {
  appState.jointDial.value = displayAngle(value);
  const angle = appState.jointDial.value;
  const radians = (angle - 90) * Math.PI / 180;
  const radius = 42;
  $("#joint-dial-handle").style.left = `${50 + radius * Math.cos(radians)}%`;
  $("#joint-dial-handle").style.top = `${50 + radius * Math.sin(radians)}%`;
  $("#joint-dial-value").textContent = `${formatNumber(angle, 1)}°`;
  $("#joint-dial").setAttribute("aria-valuenow", String(angle));
}

function updateDialFromPointer(event) {
  const dial = $("#joint-dial");
  const rect = dial.getBoundingClientRect();
  const x = event.clientX - (rect.left + rect.width / 2);
  const y = event.clientY - (rect.top + rect.height / 2);
  setDialValue(Math.atan2(y, x) * 180 / Math.PI + 90);
}

function openJointDial(index) {
  const dialog = $("#joint-dial-dialog");
  const target = displayAngle(getJointTargets()[index]);
  const limit = jointLimit(index);
  appState.jointDial.index = index;
  $("#joint-dial-title").textContent = `Joint ${index + 1} target`;
  $("#joint-dial-limit").textContent = limit
    ? `Allowed physical range: ${limit[0].toFixed(1)}° to ${limit[1].toFixed(1)}°`
    : "Continuous rotation";
  if (limit) {
    const lower = displayAngle(limit[0]);
    const upper = displayAngle(limit[1]);
    $("#joint-dial").style.background = `conic-gradient(#15347f 0deg ${upper}deg, #ef4c4c ${upper}deg ${lower}deg, #15347f ${lower}deg 360deg)`;
  } else {
    $("#joint-dial").style.background = "conic-gradient(#15347f 0deg 360deg)";
  }
  setDialValue(target);
  dialog.showModal();
}

async function applyJointDial(button) {
  const index = appState.jointDial.index;
  if (index == null) return;
  const input = $(`[data-joint-input="${index}"]`);
  input.value = formatNumber(appState.jointDial.value, 2);
  await withBusy(button, () => setJointValue(input));
  $("#joint-dial-dialog").close();
}

function setupJointDial() {
  const dialog = $("#joint-dial-dialog");
  const dial = $("#joint-dial");
  $("#joint-list").addEventListener("click", (event) => {
    const button = event.target.closest("[data-joint-dial]");
    if (button) openJointDial(Number(button.dataset.jointDial));
  });
  $("#joint-dial-close").addEventListener("click", () => dialog.close());
  $("#joint-dial-apply").addEventListener("click", (event) => {
    applyJointDial(event.currentTarget).catch((error) => toast(error.message, "error"));
  });
  $$('[data-dial-step]').forEach((button) => button.addEventListener("click", () => {
    setDialValue(appState.jointDial.value + Number(button.dataset.dialStep));
  }));
  dial.addEventListener("pointerdown", (event) => {
    appState.jointDial.dragging = true;
    dial.setPointerCapture(event.pointerId);
    updateDialFromPointer(event);
  });
  dial.addEventListener("pointermove", (event) => {
    if (appState.jointDial.dragging) updateDialFromPointer(event);
  });
  dial.addEventListener("pointerup", (event) => {
    appState.jointDial.dragging = false;
    if (dial.hasPointerCapture(event.pointerId)) dial.releasePointerCapture(event.pointerId);
  });
  dial.addEventListener("keydown", (event) => {
    if (!["ArrowLeft", "ArrowDown", "ArrowRight", "ArrowUp"].includes(event.key)) return;
    event.preventDefault();
    setDialValue(appState.jointDial.value + (["ArrowLeft", "ArrowDown"].includes(event.key) ? -1 : 1));
  });
}

function eulerDegreesToQuaternion(roll, pitch, yaw) {
  const [r, p, y] = [roll, pitch, yaw].map((value) => value * Math.PI / 360);
  const cr = Math.cos(r), sr = Math.sin(r);
  const cp = Math.cos(p), sp = Math.sin(p);
  const cy = Math.cos(y), sy = Math.sin(y);
  return [
    cr * cp * cy + sr * sp * sy,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
  ];
}

function quaternionToEulerDegrees(quaternion = [1, 0, 0, 0]) {
  let [w, x, y, z] = quaternion.map(Number);
  const norm = Math.hypot(w, x, y, z) || 1;
  [w, x, y, z] = [w / norm, x / norm, y / norm, z / norm];
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitchInput = Math.max(-1, Math.min(1, 2 * (w * y - z * x)));
  const pitch = Math.asin(pitchInput);
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return [roll, pitch, yaw].map((value) => value * 180 / Math.PI);
}

async function applyCartesianPose(button) {
  const value = (axis) => readNumber($(`[data-axis-input="${axis}"]`).value);
  await withBusy(button, () => api("/api/targets/cartesian", {
    method: "POST",
    body: {
      position: [value("x") / 1000, value("y") / 1000, value("z") / 1000],
      quaternion: eulerDegreesToQuaternion(
        value("roll"), value("pitch"), value("yaw")
      ),
    },
  }));
  await refreshState();
}

async function setGripperValue(target, button = null) {
  const value = readNumber(target, NaN);
  if (!Number.isFinite(value) || value < 0 || value > 1) {
    throw new Error("Gripper target must be between 0 and 1");
  }
  if (appState.editingActionId != null) {
    $("#gripper-input").value = value.toFixed(2);
    $("#gripper-slider").value = String(value);
    return;
  }
  await withBusy(button, () => api("/api/gripper", {
    method: "POST",
    body: { position: value },
  }));
  await refreshState();
}

function setupJog() {
  $("#joint-list").addEventListener("click", (event) => {
    const button = event.target.closest("[data-joint]");
    if (button) jogJoint(button).catch(() => {});
  });
  $("#cartesian-list").addEventListener("click", (event) => {
    const button = event.target.closest("[data-axis]");
    if (button) jogCartesian(button).catch(() => {});
  });
  $("#joint-list").addEventListener("change", (event) => {
    const input = event.target.closest("[data-joint-input]");
    if (input) withBusy(input, () => setJointValue(input)).catch(() => {});
  });
  $("#joint-list").addEventListener("keydown", (event) => {
    if (event.key === "Enter" && event.target.matches("[data-joint-input]")) {
      event.preventDefault();
      event.target.blur();
    }
  });
  $("#apply-cartesian-button").addEventListener("click", (event) => {
    applyCartesianPose(event.currentTarget).catch(() => {});
  });
  $$("[data-gripper]").forEach((button) => button.addEventListener("click", () => {
    setGripperValue(Number(button.dataset.gripper), button).catch((error) => toast(error.message, "error"));
  }));
  $("#gripper-input").addEventListener("change", (event) => {
    setGripperValue(event.target.value, event.target).catch((error) => toast(error.message, "error"));
  });
  $("#gripper-slider").addEventListener("input", (event) => {
    $("#gripper-input").value = Number(event.target.value).toFixed(2);
  });
  $("#gripper-slider").addEventListener("change", (event) => {
    setGripperValue(event.target.value, event.target).catch((error) => toast(error.message, "error"));
  });
  $("#gripper-input").addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      event.target.blur();
    }
  });
  $("#speed-slider").addEventListener("input", (event) => { $("#speed-value").textContent = `${event.target.value}%`; });
  $("#speed-slider").addEventListener("change", (event) => {
    api("/api/speed", {
      method: "POST",
      body: { scale: Number(event.target.value) / 100 },
    }).catch((error) => toast(error.message || "Unable to change speed", "error"));
  });

  let holdDelay;
  let holdTimer;
  const stopHold = () => {
    window.clearTimeout(holdDelay);
    window.clearInterval(holdTimer);
  };
  const repeatJog = (button) => {
    const run = () => button.dataset.joint != null ? jogJoint(button) : jogCartesian(button);
    const speed = readNumber($("#speed-slider").value, 50);
    const interval = Math.round(360 - speed * 2.8);
    holdDelay = window.setTimeout(() => {
      run().catch(() => {});
      holdTimer = window.setInterval(() => {
        if (!button.disabled) run().catch(() => {});
      }, interval);
    }, 450);
  };
  $$(".step-button").forEach((button) => {
    button.addEventListener("pointerdown", () => repeatJog(button));
    button.addEventListener("pointerup", stopHold);
    button.addEventListener("pointercancel", stopHold);
    button.addEventListener("pointerleave", stopHold);
  });
}

function actionLabel(action) {
  return action.name || action.label || `Action ${action.id}`;
}

function actionTypeLabel(action) {
  if (action.type === "cartesian") return "Pose";
  if (action.type === "gripper") return "End Effector";
  return "Joint Angles";
}

function actionCard(action) {
  const builtin = action.id === "__home__";
  const detail = builtin
    ? "Measured robot home"
    : action.type === "gripper"
    ? `Target ${formatNumber(action.gripper, 2)}`
    : action.type === "cartesian"
    ? "Cartesian target"
    : "Seven joint targets";
  return `<article class="action-card">
    <div class="action-card-icon" aria-hidden="true">${action.type === "cartesian" ? "XYZ" : action.type === "gripper" ? "EE" : "∠"}</div>
    <div class="action-card-copy">
      <span class="action-card-type">${escapeHtml(actionTypeLabel(action))}</span>
      <strong class="action-card-name">${escapeHtml(actionLabel(action))}</strong>
      <p class="action-card-detail">${detail}</p>
    </div>
    <button class="action-card-control play" type="button" data-action-execute="${escapeHtml(action.id)}" aria-label="Execute ${escapeHtml(actionLabel(action))}" title="Execute">▶</button>
    <button class="action-card-control" type="button" data-action-menu="${escapeHtml(action.id)}" aria-label="Options for ${escapeHtml(actionLabel(action))}" title="More options" ${builtin ? "disabled" : ""}>⋮</button>
    ${builtin ? "" : `<div class="action-card-menu" data-action-menu-panel="${escapeHtml(action.id)}" hidden><button type="button" data-action-edit="${escapeHtml(action.id)}">Edit action</button><button type="button" data-action-delete="${escapeHtml(action.id)}">Delete action</button></div>`}
  </article>`;
}

function actionEditorPayload() {
  const form = $("#action-form");
  const type = form.elements.type.value;
  const payload = {
    name: form.elements.name.value.trim(),
    type,
    duration: appState.editingAction?.duration ?? 2,
  };
  if (type === "joint") {
    payload.joints = $$('[data-joint-input]').map((input) => {
      const index = Number(input.dataset.jointInput);
      return internalJointAngle(index, readNumber(input.value)) * Math.PI / 180;
    });
  } else if (type === "cartesian") {
    const value = (axis) => readNumber($(`[data-axis-input="${axis}"]`).value);
    payload.position = [value("x") / 1000, value("y") / 1000, value("z") / 1000];
    payload.quaternion = eulerDegreesToQuaternion(
      value("roll"), value("pitch"), value("yaw"),
    );
  } else {
    const gripper = readNumber($("#gripper-input").value, NaN);
    if (!Number.isFinite(gripper) || gripper < 0 || gripper > 1) {
      throw new Error("Gripper target must be between 0 and 1");
    }
    payload.gripper = gripper;
  }
  return payload;
}

async function previewActionEditor(button) {
  const action = actionEditorPayload();
  if (action.type === "joint") {
    await withBusy(button, () => api("/api/targets/joints", {
      method: "POST",
      body: { joints: action.joints },
    }));
  } else if (action.type === "cartesian") {
    await withBusy(button, () => api("/api/targets/cartesian", {
      method: "POST",
      body: { position: action.position, quaternion: action.quaternion },
    }));
  } else {
    await withBusy(button, () => api("/api/gripper", {
      method: "POST",
      body: { target: action.gripper },
    }));
  }
  await refreshState();
  toast("Preview target applied");
}

function renderActions() {
  const list = $("#actions-list");
  const home = { id: "__home__", name: "Home", type: "joint" };
  list.innerHTML = [home, ...appState.actions].map(actionCard).join("");
  renderActionPicker();
}

function openActionEditor(type) {
  const form = $("#action-form");
  appState.editingActionId = null;
  appState.editingAction = null;
  const cartesian = type === "cartesian";
  const gripperOnly = type === "gripper";
  form.elements.name.value = "";
  form.elements.type.value = type;
  const title = cartesian ? "New Pose" : gripperOnly ? "New End Effector Action" : "New Joint Angles";
  form.elements.name.placeholder = title;
  $("#action-editor-kind").textContent = actionTypeLabel({ type });
  $("#action-editor-title").textContent = title;
  $("#action-joint-editor").hidden = type !== "joint";
  $("#action-pose-editor").hidden = !cartesian;
  $("#action-gripper-editor").hidden = !gripperOnly;
  $("#actions-library").hidden = true;
  form.hidden = false;
  $("button[type='submit']", form).textContent = "Save action";
  renderRobotState();
  window.setTimeout(() => form.elements.name.focus(), 0);
}

function editAction(actionId) {
  const action = appState.actions.find(
    (item) => String(item.id) === String(actionId),
  );
  if (!action) return;
  openActionEditor(action.type);
  appState.editingActionId = String(action.id);
  appState.editingAction = { ...action };
  const form = $("#action-form");
  form.elements.name.value = action.name || "";
  $("#action-editor-title").textContent = `Edit ${actionTypeLabel(action)}`;
  $("button[type='submit']", form).textContent = "Save changes";
  if (action.type === "joint") {
    $$('[data-joint-input]').forEach((input) => {
      const index = Number(input.dataset.jointInput);
      const degrees = readNumber(action.joints?.[index]) * 180 / Math.PI;
      input.value = formatNumber(displayAngle(degrees), 2);
    });
  } else if (action.type === "cartesian") {
    const position = action.position || [0, 0, 0];
    const [roll, pitch, yaw] = quaternionToEulerDegrees(action.quaternion);
    const values = {
      x: readNumber(position[0]) * 1000,
      y: readNumber(position[1]) * 1000,
      z: readNumber(position[2]) * 1000,
      roll, pitch, yaw,
    };
    $$('[data-axis-input]').forEach((input) => {
      input.value = formatNumber(values[input.dataset.axisInput], 1);
    });
  } else {
    const target = readNumber(action.gripper, 0);
    $("#gripper-input").value = formatNumber(target, 2);
    $("#gripper-slider").value = String(target);
  }
  window.setTimeout(() => form.elements.name.focus(), 0);
}

function closeActionEditor() {
  const form = $("#action-form");
  form.hidden = true;
  $("#actions-library").hidden = false;
  form.elements.name.value = "";
  appState.editingActionId = null;
  appState.editingAction = null;
  $("button[type='submit']", form).textContent = "Save action";
}

function setupActionEditor() {
  const menu = $("#action-create-menu");
  const add = $("#action-add-button");
  const closeMenu = () => {
    menu.hidden = true;
    add.setAttribute("aria-expanded", "false");
  };
  add.addEventListener("click", () => {
    const opening = menu.hidden;
    menu.hidden = !opening;
    add.setAttribute("aria-expanded", String(opening));
  });
  menu.addEventListener("click", (event) => {
    const button = event.target.closest("[data-new-action]");
    if (!button) return;
    closeMenu();
    openActionEditor(button.dataset.newAction);
  });
  $("#action-editor-close").addEventListener("click", closeActionEditor);
  $("#action-editor-cancel").addEventListener("click", closeActionEditor);
  $("#action-editor-preview").addEventListener("click", (event) => {
    previewActionEditor(event.currentTarget).catch(() => {});
  });

  const fileInput = $("#action-import-file");
  $("#action-import-button").addEventListener("click", () => fileInput.click());
  $("#action-export-button").addEventListener("click", () => {
    const payload = JSON.stringify({ format: "kinova-tp-actions", version: 1, actions: appState.actions }, null, 2);
    const link = document.createElement("a");
    link.href = URL.createObjectURL(new Blob([payload], { type: "application/json" }));
    link.download = "kinova_tp_actions.json";
    link.click();
    window.setTimeout(() => URL.revokeObjectURL(link.href), 0);
  });
  fileInput.addEventListener("change", async () => {
    const file = fileInput.files?.[0];
    if (!file) return;
    try {
      const payload = JSON.parse(await file.text());
      const actions = Array.isArray(payload) ? payload : payload.actions;
      if (!Array.isArray(actions)) throw new Error("The file does not contain an actions list");
      for (const action of actions) {
        const { id: _ignored, ...copy } = action;
        await api("/api/actions", { method: "POST", body: copy });
      }
      await loadActions();
      toast(`${actions.length} action${actions.length === 1 ? "" : "s"} imported`);
    } catch (error) {
      toast(error.message || "Unable to import actions", "error");
    } finally {
      fileInput.value = "";
    }
  });
}

function renderActionPicker() {
  const picker = $("#sequence-action-picker");
  if (!appState.actions.length) {
    picker.innerHTML = '<div class="empty-state">Save an action first</div>';
    renderSequenceSteps();
    return;
  }
  picker.innerHTML = appState.actions.map((action) => {
    const id = String(action.id);
    return `<div class="sequence-source-item">
      <span class="sequence-source-type">${escapeHtml(actionTypeLabel(action))}</span>
      <strong>${escapeHtml(actionLabel(action))}</strong>
      <button class="button secondary sequence-add" type="button" data-add-sequence-action="${escapeHtml(id)}">Add</button>
    </div>`;
  }).join("");
  renderSequenceSteps();
}

function sequenceStepKey() {
  return `${Date.now()}-${Math.random().toString(16).slice(2)}`;
}

function renderSequenceSteps() {
  const list = $("#sequence-step-list");
  if (!list) return;
  if (!appState.sequenceSteps.length) {
    list.innerHTML = '<div class="empty-state">Add actions or delays in execution order</div>';
    return;
  }
  list.innerHTML = appState.sequenceSteps.map((step, index) => {
    const action = step.type === "action"
      ? appState.actions.find((item) => String(item.id) === String(step.action_id))
      : null;
    const label = step.type === "delay"
      ? `Delay ${formatNumber(step.seconds, 1)} s`
      : action ? actionLabel(action) : "Missing action";
    const detail = step.type === "delay" ? "Wait" : action ? actionTypeLabel(action) : "Action";
    return `<div class="sequence-step-item">
      <span class="sequence-step-number">${index + 1}</span>
      <div><strong>${escapeHtml(label)}</strong><span>${escapeHtml(detail)}</span></div>
      <button class="button secondary picker-order" type="button" data-sequence-step="${escapeHtml(step.key)}" data-step-direction="-1" aria-label="Move step up" ${index === 0 ? "disabled" : ""}>↑</button>
      <button class="button secondary picker-order" type="button" data-sequence-step="${escapeHtml(step.key)}" data-step-direction="1" aria-label="Move step down" ${index === appState.sequenceSteps.length - 1 ? "disabled" : ""}>↓</button>
      <button class="button ghost-danger picker-order" type="button" data-remove-sequence-step="${escapeHtml(step.key)}" aria-label="Remove step">×</button>
    </div>`;
  }).join("");
}

async function loadActions() {
  appState.actions = normalizeList(await api("/api/actions"), "actions");
  renderActions();
}

function renderSequences() {
  const list = $("#sequences-list");
  if (!appState.sequences.length) {
    list.innerHTML = '<div class="empty-state">No sequences created</div>';
    return;
  }
  list.innerHTML = appState.sequences.map((sequence) => {
    const steps = sequence.steps || (sequence.action_ids || sequence.actions || []).map((actionId) => ({
      type: "action",
      action_id: actionId,
    }));
    const actionCount = steps.filter((step) => step.type === "action").length;
    const delaySeconds = steps
      .filter((step) => step.type === "delay")
      .reduce((total, step) => total + Number(step.seconds || 0), 0);
    const delaySummary = delaySeconds > 0 ? ` · ${formatNumber(delaySeconds, 1)} s delay` : "";
    return `<article class="resource-item">
      <div class="resource-heading">
        <div class="resource-title">
          <strong>${escapeHtml(sequence.name || `Sequence ${sequence.id}`)}</strong>
          <p class="resource-meta">${steps.length} step${steps.length === 1 ? "" : "s"} · ${actionCount} action${actionCount === 1 ? "" : "s"}${delaySummary}${sequence.running ? " · running" : ""}</p>
        </div>
        <div class="resource-actions">
          <button class="button primary" type="button" data-sequence-execute="${escapeHtml(sequence.id)}">Execute</button>
          <button class="button secondary" type="button" data-sequence-edit="${escapeHtml(sequence.id)}">Edit</button>
          <button class="button secondary" type="button" data-sequence-cancel="${escapeHtml(sequence.id)}">Cancel</button>
          <button class="button ghost-danger" type="button" data-sequence-delete="${escapeHtml(sequence.id)}">Delete</button>
        </div>
      </div>
    </article>`;
  }).join("");
}

function resetSequenceEditor() {
  const form = $("#sequence-form");
  form.reset();
  appState.sequenceSteps = [];
  appState.editingSequenceId = null;
  $("#sequence-submit").textContent = "Create sequence";
  $("#sequence-edit-cancel").hidden = true;
  renderActionPicker();
}

function editSequence(sequenceId) {
  const sequence = appState.sequences.find(
    (item) => String(item.id) === String(sequenceId),
  );
  if (!sequence) return;
  const steps = sequence.steps || (sequence.action_ids || sequence.actions || []).map(
    (actionId) => ({ type: "action", action_id: actionId }),
  );
  appState.editingSequenceId = String(sequence.id);
  appState.sequenceSteps = steps.map((step) => ({ ...step, key: sequenceStepKey() }));
  $("#sequence-form [name='name']").value = sequence.name || "";
  $("#sequence-submit").textContent = "Save changes";
  $("#sequence-edit-cancel").hidden = false;
  renderActionPicker();
  $("#sequence-form").scrollIntoView({ behavior: "smooth", block: "start" });
}

async function loadSequences() {
  appState.sequences = normalizeList(await api("/api/sequences"), "sequences");
  renderSequences();
}

function vectorFrom(zone, name) {
  const value = zone[name] || {};
  if (Array.isArray(value)) return { x: value[0], y: value[1], z: value[2] };
  if (Array.isArray(zone.min) && Array.isArray(zone.max)) {
    if (name === "center") return {
      x: (zone.min[0] + zone.max[0]) / 2,
      y: (zone.min[1] + zone.max[1]) / 2,
      z: (zone.min[2] + zone.max[2]) / 2,
    };
    if (name === "size") return {
      x: zone.max[0] - zone.min[0],
      y: zone.max[1] - zone.min[1],
      z: zone.max[2] - zone.min[2],
    };
  }
  return { x: value.x ?? zone[`${name}_x`], y: value.y ?? zone[`${name}_y`], z: value.z ?? zone[`${name}_z`] };
}

function renderZones() {
  const list = $("#zones-list");
  if (!appState.zones.length) {
    list.innerHTML = '<div class="empty-state">No restricted zones</div>';
    return;
  }
  list.innerHTML = appState.zones.map((zone) => {
    const center = vectorFrom(zone, "center");
    const shape = zone.shape || "box";
    const shapeLabel = shape === "sphere" ? "Sphere" : shape === "cylinder" ? "Cylinder" : "Rectangular prism";
    let dimensions;
    if (shape === "sphere") {
      dimensions = `Radius ${formatNumber(zone.radius, 3)} m`;
    } else if (shape === "cylinder") {
      dimensions = `Radius ${formatNumber(zone.radius, 3)} m · Height ${formatNumber(zone.height, 3)} m`;
    } else {
      const size = vectorFrom(zone, "size");
      dimensions = `Size ${formatNumber(size.x, 3)} × ${formatNumber(size.y, 3)} × ${formatNumber(size.z, 3)} m`;
    }
    return `<article class="resource-item">
      <div class="resource-heading">
        <div class="resource-title">
          <strong>${escapeHtml(zone.name || `Zone ${zone.id}`)}</strong>
          <p class="resource-meta">${shapeLabel} · Center ${formatNumber(center.x, 3)}, ${formatNumber(center.y, 3)}, ${formatNumber(center.z, 3)} m · ${dimensions}</p>
        </div>
        <div class="resource-actions">
          <label class="toggle-label"><input type="checkbox" data-zone-toggle="${escapeHtml(zone.id)}" ${zone.enabled !== false ? "checked" : ""}> Enabled</label>
          <button class="button ghost-danger" type="button" data-zone-delete="${escapeHtml(zone.id)}">Delete</button>
        </div>
      </div>
    </article>`;
  }).join("");
}

async function loadZones() {
  appState.zones = normalizeList(await api("/api/zones"), "zones");
  renderZones();
}

function setupResourceForms() {
  $("#action-form").addEventListener("submit", (event) => {
    event.preventDefault();
    const form = event.currentTarget;
    withBusy($("button[type='submit']", form), async () => {
      const editingId = appState.editingActionId;
      await api(editingId ? `/api/actions/${encodeURIComponent(editingId)}` : "/api/actions", {
        method: editingId ? "PUT" : "POST",
        body: actionEditorPayload(),
      });
      await loadActions();
      closeActionEditor();
      toast(editingId ? "Action updated" : "Action saved");
    }).catch(() => {});
  });

  $("#sequence-form").addEventListener("submit", (event) => {
    event.preventDefault();
    const form = event.currentTarget;
    if (!appState.sequenceSteps.length) {
      toast("Add at least one action or delay", "error");
      return;
    }
    const data = new FormData(form);
    withBusy($("button[type='submit']", form), async () => {
      const steps = appState.sequenceSteps.map(({ key: _key, ...step }) => step);
      const editingId = appState.editingSequenceId;
      await api(editingId ? `/api/sequences/${encodeURIComponent(editingId)}` : "/api/sequences", {
        method: editingId ? "PUT" : "POST",
        body: { name: data.get("name").trim(), steps },
      });
      resetSequenceEditor();
      await loadSequences();
      toast(editingId ? "Sequence updated" : "Sequence created");
    }).catch(() => {});
  });

  $("#sequence-edit-cancel").addEventListener("click", resetSequenceEditor);

  $("#object-form").addEventListener("submit", (event) => {
    event.preventDefault();
    const form = event.currentTarget;
    const value = (axis) => readNumber($(`[data-object-input="${axis}"]`).value, NaN);
    withBusy($("button[type='submit']", form), async () => {
      await api("/api/object/pose", {
        method: "POST",
        body: {
          position: [value("x"), value("y"), value("z")],
          quaternion: eulerDegreesToQuaternion(
            value("roll"), value("pitch"), value("yaw"),
          ),
        },
      });
      await refreshState({ silent: false });
      toast("Object pose applied");
    }).catch(() => {});
  });

  $("#object-reset").addEventListener("click", (event) => {
    withBusy(event.currentTarget, async () => {
      await api("/api/object/reset", { method: "POST" });
      await refreshState({ silent: false });
      toast("Default object pose restored");
    }).catch(() => {});
  });

  const zoneForm = $("#zone-form");
  const updateZoneDimensionFields = () => {
    const shape = $("#zone-shape").value;
    $$('[data-zone-dimensions]').forEach((group) => {
      const active = group.dataset.zoneDimensions === shape;
      group.hidden = !active;
      $$('input', group).forEach((input) => { input.disabled = !active; });
    });
  };
  $("#zone-shape").addEventListener("change", updateZoneDimensionFields);
  updateZoneDimensionFields();

  zoneForm.addEventListener("submit", (event) => {
    event.preventDefault();
    const form = event.currentTarget;
    const data = new FormData(form);
    withBusy($("button[type='submit']", form), async () => {
      const shape = data.get("shape");
      const body = {
        name: data.get("name").trim(),
        shape,
        center: { x: readNumber(data.get("center_x")), y: readNumber(data.get("center_y")), z: readNumber(data.get("center_z")) },
        enabled: true,
      };
      if (shape === "box") {
        body.size = { x: readNumber(data.get("size_x")), y: readNumber(data.get("size_y")), z: readNumber(data.get("size_z")) };
      } else if (shape === "cylinder") {
        body.radius = readNumber(data.get("cylinder_radius"));
        body.height = readNumber(data.get("cylinder_height"));
      } else {
        body.radius = readNumber(data.get("sphere_radius"));
      }
      await api("/api/zones", {
        method: "POST",
        body,
      });
      form.reset();
      updateZoneDimensionFields();
      await loadZones();
      toast("Restricted zone created");
    }).catch(() => {});
  });
}

function setupResourceEvents() {
  $("#actions-list").addEventListener("click", (event) => {
    const execute = event.target.closest("[data-action-execute]");
    const menu = event.target.closest("[data-action-menu]");
    const edit = event.target.closest("[data-action-edit]");
    const remove = event.target.closest("[data-action-delete]");
    if (execute) withBusy(execute, async () => {
      const id = execute.dataset.actionExecute;
      await api(id === "__home__" ? "/api/home" : `/api/actions/${encodeURIComponent(id)}/execute`, { method: "POST" });
      toast("Action started");
    }).catch(() => {});
    if (menu) {
      const id = menu.dataset.actionMenu;
      $$("[data-action-menu-panel]").forEach((panel) => {
        panel.hidden = panel.dataset.actionMenuPanel !== id ? true : !panel.hidden;
      });
    }
    if (edit) editAction(edit.dataset.actionEdit);
    if (remove) withBusy(remove, async () => {
      await api(`/api/actions/${encodeURIComponent(remove.dataset.actionDelete)}`, { method: "DELETE" });
      await loadActions();
      toast("Action deleted");
    }).catch(() => {});
  });

  $("#sequence-action-picker").addEventListener("click", (event) => {
    const button = event.target.closest("[data-add-sequence-action]");
    if (!button) return;
    event.preventDefault();
    appState.sequenceSteps.push({
      key: sequenceStepKey(),
      type: "action",
      action_id: button.dataset.addSequenceAction,
    });
    renderSequenceSteps();
  });

  $("#sequence-add-delay").addEventListener("click", () => {
    const input = $("#sequence-delay-seconds");
    const seconds = Number(input.value);
    if (!Number.isFinite(seconds) || seconds < 0.1 || seconds > 300) {
      toast("Delay must be between 0.1 and 300 seconds", "error");
      return;
    }
    appState.sequenceSteps.push({ key: sequenceStepKey(), type: "delay", seconds });
    renderSequenceSteps();
  });

  $("#sequence-step-list").addEventListener("click", (event) => {
    const remove = event.target.closest("[data-remove-sequence-step]");
    if (remove) {
      appState.sequenceSteps = appState.sequenceSteps.filter(
        (step) => step.key !== remove.dataset.removeSequenceStep,
      );
      renderSequenceSteps();
      return;
    }
    const move = event.target.closest("[data-sequence-step]");
    if (!move) return;
    const index = appState.sequenceSteps.findIndex((step) => step.key === move.dataset.sequenceStep);
    const target = index + Number(move.dataset.stepDirection);
    if (index < 0 || target < 0 || target >= appState.sequenceSteps.length) return;
    [appState.sequenceSteps[index], appState.sequenceSteps[target]] = [
      appState.sequenceSteps[target],
      appState.sequenceSteps[index],
    ];
    renderSequenceSteps();
  });

  $("#sequences-list").addEventListener("click", (event) => {
    const execute = event.target.closest("[data-sequence-execute]");
    const edit = event.target.closest("[data-sequence-edit]");
    const cancel = event.target.closest("[data-sequence-cancel]");
    const remove = event.target.closest("[data-sequence-delete]");
    if (execute) withBusy(execute, async () => {
      await api(`/api/sequences/${encodeURIComponent(execute.dataset.sequenceExecute)}/execute`, { method: "POST" });
      toast("Sequence started");
    }).catch(() => {});
    if (edit) editSequence(edit.dataset.sequenceEdit);
    if (cancel) withBusy(cancel, async () => {
      await api("/api/cancel", { method: "POST" });
      toast("Motion cancelled");
    }).catch(() => {});
    if (remove) withBusy(remove, async () => {
      if (String(appState.editingSequenceId) === String(remove.dataset.sequenceDelete)) {
        resetSequenceEditor();
      }
      await api(`/api/sequences/${encodeURIComponent(remove.dataset.sequenceDelete)}`, { method: "DELETE" });
      await loadSequences();
      toast("Sequence deleted");
    }).catch(() => {});
  });

  $("#zones-list").addEventListener("change", (event) => {
    const toggle = event.target.closest("[data-zone-toggle]");
    if (!toggle) return;
    toggle.disabled = true;
    api(`/api/zones/${encodeURIComponent(toggle.dataset.zoneToggle)}`, { method: "PATCH", body: { enabled: toggle.checked } })
      .then(() => toast(toggle.checked ? "Zone enabled" : "Zone disabled"))
      .catch((error) => { toggle.checked = !toggle.checked; toast(error.message || "Unable to update zone", "error"); })
      .finally(() => { toggle.disabled = false; });
  });
  $("#zones-list").addEventListener("click", (event) => {
    const remove = event.target.closest("[data-zone-delete]");
    if (remove) withBusy(remove, async () => {
      await api(`/api/zones/${encodeURIComponent(remove.dataset.zoneDelete)}`, { method: "DELETE" });
      await loadZones();
      toast("Zone deleted");
    }).catch(() => {});
  });
}

function setupGlobalCommands() {
  $("#reset-button").addEventListener("click", (event) => withBusy(event.currentTarget, async () => {
    await api("/api/reset", { method: "POST" });
    await refreshState({ silent: false });
    toast("Simulation reset");
  }).catch(() => {}));
  $("#stop-button").addEventListener("click", (event) => withBusy(event.currentTarget, async () => {
    await api("/api/stop", { method: "POST" });
    await refreshState({ silent: false });
    toast("Stop command sent");
  }).catch(() => {}));
}

async function initialize() {
  buildJogControls();
  setupTabs();
  setupCamera();
  setupJog();
  setupJointDial();
  setupActionEditor();
  setupResourceForms();
  setupResourceEvents();
  setupGlobalCommands();
  renderRobotState();

  await Promise.allSettled([
    refreshState({ silent: false }),
    loadActions().catch((error) => { renderActions(); toast(`Actions: ${error.message}`, "error"); }),
    loadSequences().catch((error) => { renderSequences(); toast(`Sequences: ${error.message}`, "error"); }),
    loadZones().catch((error) => { renderZones(); toast(`Zones: ${error.message}`, "error"); }),
  ]);
  appState.stateTimer = window.setInterval(() => refreshState(), 1000);
}

document.addEventListener("DOMContentLoaded", initialize);
