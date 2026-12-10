"use strict";

const HOME_ACTION = { id: "__home__", name: "Home", type: "joint" };

const appState = {
  robot: {},
  actions: [],
  sequences: [],
  zones: [],
  zonePreview: null,
  zoneAppliedSignature: "",
  editingZoneId: null,
  editingZoneEnabled: false,
  perception: {},
  calibration: {},
  mode: "s2",
  cameraView: "workspace",
  baseAxesEnabled: false,
  charucoOverlay: false,
  sequenceSteps: [],
  editingActionId: null,
  editingAction: null,
  actionEditBaseline: null,
  editingSequenceId: null,
  refreshFrame: null,
  stateTimer: null,
  lastSequenceNotice: null,
  actionQuery: "",
  actionType: "all",
  lastBackend: null,
  lastSequenceSignature: "",
  jointDial: { index: null, value: 0, dragging: false },
  visionTarget: null,
  visionActionIds: [],
  visionPrepared: false,
  visionSequenceCompleted: false,
  visionCompletedSequenceId: null,
  visionSubmitted: false,
  visionMessage: null,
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
      message = detail.error || detail.detail || detail.message || message;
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
  if (button) {
    button.dataset.pending = "true";
    button.disabled = true;
  }
  try {
    return await operation();
  } catch (error) {
    toast(error.message || "Request failed", "error");
    throw error;
  } finally {
    if (button) {
      delete button.dataset.pending;
      button.disabled = button.hasAttribute("data-manual-motion") && motionIsRunning();
    }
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

function internalJointAngle(index, displayed, reference = getJointTargets()[index]) {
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

function humanizeStatus(value) {
  return String(value || "")
    .replaceAll("_", " ")
    .replace(/\b\w/g, (letter) => letter.toUpperCase());
}

function motionIsRunning() {
  return Boolean(appState.robot.sequence?.running);
}

function updateMotionStatus() {
  const sequence = appState.robot.sequence || {};
  const controllerStatus = String(appState.robot.controller_status || "");
  const statusbar = $("#motion-statusbar");
  const dot = $("#motion-state-dot");
  const cancel = $("#cancel-motion-button");
  let title = "Ready";
  let detail = appState.robot.backend === "mc_rtc" ? "QP controller ready" : "Waiting for a command";
  let appearance = "ready";

  if (sequence.running) {
    title = sequence.name || "Sequence running";
    const progress = sequence.total_steps
      ? `Step ${Math.max(1, Number(sequence.current_step || 1))}/${sequence.total_steps}${sequence.step_label ? " · " + sequence.step_label : ""}`
      : "Sequence in progress";
    detail = controllerStatus && !/^(READY|DISCONNECTED)$/i.test(controllerStatus)
      ? `${progress} · ${humanizeStatus(controllerStatus)}`
      : progress;
    appearance = "running";
  } else if (sequence.status === "failed") {
    title = "Sequence failed";
    detail = sequence.error || "The controller rejected the command";
    appearance = "failed";
  } else if (sequence.status === "completed") {
    title = "Sequence completed";
    detail = sequence.name || "Robot is ready for the next command";
  } else if (sequence.status === "cancelled") {
    title = "Sequence cancelled";
    detail = "Robot is holding its current target";
  } else if (appState.robot.error) {
    const message = String(appState.robot.error);
    title = message.startsWith("path intersects protection zone: ") ? "Blocked by zone" : "Motion rejected";
    detail = message.replace(/^path intersects protection zone: /, "");
    appearance = "failed";
  } else if (appState.robot.stopped) {
    title = "Stopped";
    detail = "Robot is holding its current position";
  } else if (appState.robot.motion_active) {
    title = "Moving";
    detail = appState.robot.motion_label || "Moving to target";
    appearance = "running";
  } else if (appState.robot.motion_label) {
    title = "Target reached";
    detail = appState.robot.motion_label;
  } else if (controllerStatus && !/^(READY|DISCONNECTED|WAITING)/i.test(controllerStatus)) {
    title = humanizeStatus(controllerStatus);
    detail = "mc_rtc controller active";
    appearance = /ERROR|REJECT/i.test(controllerStatus) ? "failed" : "running";
  }

  statusbar.className = `motion-statusbar ${appearance}`;
  dot.className = `status-dot ${appearance === "failed" ? "error" : "running"}`;
  if ($("#motion-state").textContent !== title) $("#motion-state").textContent = title;
  if ($("#motion-detail").textContent !== detail) $("#motion-detail").textContent = detail;
  cancel.hidden = !sequence.running;
}

function applyMode() {
  const mode = appState.mode === "s1" ? "s1" : "s2";
  const visionEnabled = mode === "s2";
  document.body.dataset.mode = mode;
  $$('[data-mode="s2"]').forEach((element) => {
    element.hidden = !visionEnabled;
  });
  const badge = $("#mode-badge");
  if (badge) {
    badge.textContent = visionEnabled ? "S2 · Vision" : "S1 · Motion";
    badge.title = appState.robot.mode_description || (
      visionEnabled
        ? "Vision-guided manipulation mode"
        : "Robot motion and programming mode"
    );
  }
  if (!visionEnabled) {
    if (appState.cameraView !== "workspace") setCameraView("workspace");
    const s2Tab = $("#tab-vision");
    const codeLabTab = $("#tab-code-lab");
    if (s2Tab?.classList.contains("active") || codeLabTab?.classList.contains("active")) {
      $$(".tab").forEach((tab) => {
        const active = tab.id === "tab-actions";
        tab.classList.toggle("active", active);
        tab.setAttribute("aria-selected", String(active));
      });
    }
  }
  // Mode updates must never reveal multiple panels or leave a hidden tab active.
  const activeTab = $(".tab.active:not([hidden])") || $("#tab-actions");
  $$(".tab").forEach((tab) => {
    const active = tab === activeTab && !tab.hidden;
    tab.classList.toggle("active", active);
    tab.setAttribute("aria-selected", String(active));
  });
  $$(".tab-panel").forEach((panel) => {
    const visible = activeTab && panel.id === `panel-${activeTab.dataset.tab}`;
    panel.classList.toggle("active", visible);
    panel.hidden = !visible;
  });
  $("#workspace-layout")?.classList.toggle(
    "code-lab-active",
    activeTab?.dataset.tab === "code-lab",
  );
  updateBaseAxesControls();
}

function renderRobotState() {
  appState.mode = appState.robot.mode === "s1" ? "s1" : "s2";
  applyMode();
  const mcRtcMode = appState.robot.backend === "mc_rtc";
  syncZoneEnvelopeControls();
  const backendBadge = $("#backend-badge");
  if (backendBadge) backendBadge.textContent = mcRtcMode ? "mc_rtc QP" : "Kinematic";
  const liveFrame = $("#live-frame");
  const mcRtcView = $("#mc-rtc-view");
  if (mcRtcView) mcRtcView.hidden = true;
  if (liveFrame) liveFrame.hidden = false;
  const sequence = appState.robot.sequence || {};
  const rawState = sequence.running
    ? "SEQUENCE RUNNING"
    : sequence.status === "failed"
      ? "SEQUENCE FAILED"
      : appState.robot.simulation_state || appState.robot.state || appState.robot.status || "Connected";
  const stateText = typeof rawState === "string" ? rawState : "Connected";
  const stateClass = /error|fault|stop/i.test(stateText) ? "stopped" : /pause|idle/i.test(stateText) ? "paused" : "running";
  $("#simulation-state").textContent = stateText;
  $("#state-dot").className = `status-dot ${stateClass}`;

  $$("[data-manual-motion]").forEach((control) => {
    control.disabled = motionIsRunning() || control.dataset.pending === "true";
  });
  syncMotionSpeed();
  if (motionIsRunning() && $("#joint-dial-dialog").open) {
    $("#joint-dial-dialog").close();
  }
  const tcp = getTcp();
  $("#tcp-state").textContent = `X ${formatNumber(tcp.x, 3)}  Y ${formatNumber(tcp.y, 3)}  Z ${formatNumber(tcp.z, 3)}`;
  const joints = getJointTargets();
  const actualJoints = getActualJoints();
  $$("[data-joint-input]").forEach((element) => {
    if ($("#action-form").hidden) {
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
    if ($("#action-form").hidden) {
      element.value = formatNumber(axisMap[element.dataset.axisInput], 1);
    }
  });
  const gripper = appState.robot.gripper_position ?? appState.robot.gripper;
  $("#gripper-summary").textContent = gripper == null ? "--" : formatNumber(gripper, 2);
  $("#gripper-state").textContent = gripper == null
    ? "Current --"
    : `Current ${formatNumber(gripper, 2)}${appState.robot.object_grasped ? " · Object secured" : ""}`;
  const gripperInput = $("#gripper-input");
  if ($("#action-form").hidden) {
    gripperInput.value = formatNumber(appState.robot.gripper_target ?? gripper, 2);
  }
  const gripperSlider = $("#gripper-slider");
  if ($("#action-form").hidden) {
    gripperSlider.value = String(readNumber(appState.robot.gripper_target ?? gripper, 0));
  }
  updateGripperPercent();
  const object = appState.robot.object || {};
  const objectToggle = $("#object-toggle");
  objectToggle.textContent = object.enabled === true ? "Deactivate object" : "Activate object";
  objectToggle.disabled = motionIsRunning() || object.enabled == null || objectToggle.dataset.pending === "true";
  $("#object-form").inert = motionIsRunning();
  $("#object-form").hidden = object.enabled !== true;
  const objectValues = {
    x: object.x,
    y: object.y,
    z: object.z,
    roll: object.roll,
    pitch: object.pitch,
    yaw: object.yaw,
  };
  $$('[data-object-input]').forEach((input) => {
    if (!input.dataset.dirty && document.activeElement !== input && objectValues[input.dataset.objectInput] != null) {
      input.value = formatNumber(objectValues[input.dataset.objectInput], 3);
    }
  });
  updateMotionStatus();
  appState.calibration = appState.robot.calibration || appState.calibration || {};
  renderCalibration();
  updateVisionChallengeState();
  if (appState.lastBackend !== appState.robot.backend) {
    appState.lastBackend = appState.robot.backend;
    renderActions();
    renderSequences();
  }
}

let stateRequest = 0, latestState = 0;
async function refreshState({ silent = true } = {}) {
  const request = ++stateRequest;
  try {
    const state = (await api("/api/state")) || {};
    if (request < latestState) return;
    latestState = request;
    appState.robot = state;
    const sequence = appState.robot.sequence || {};
    const sequenceSignature = JSON.stringify([
      sequence.id, sequence.status, sequence.running, sequence.current_step, sequence.total_steps,
    ]);
    if (sequence.status === "running") {
      appState.lastSequenceNotice = null;
    } else if (sequence.status === "failed" && sequence.error
               && appState.lastSequenceNotice !== sequence.error) {
      appState.lastSequenceNotice = sequence.error;
      toast(`Sequence failed: ${sequence.error}`, "error");
    }
    renderRobotState();
    if (sequenceSignature !== appState.lastSequenceSignature) {
      appState.lastSequenceSignature = sequenceSignature;
      renderActions();
      renderSequences();
    }
  } catch (error) {
    if (request < latestState) return;
    latestState = request;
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
        <label class="pose-value"><span class="sr-only">Joint ${index + 1} target angle</span><input type="number" min="0" max="360" step="any" data-joint-input="${index}" aria-label="Joint ${index + 1} target in degrees"><span>°</span></label>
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
      <label class="pose-value"><span class="sr-only">${label} target</span><input type="number" step="any" data-axis-input="${axis}" aria-label="${label} target"><span>${["x", "y", "z"].includes(axis) ? "mm" : "°"}</span></label>
      <button class="button secondary step-button" type="button" aria-label="Decrease ${label}" data-axis="${axis}" data-direction="-1">−</button>
      <button class="button secondary step-button" type="button" aria-label="Increase ${label}" data-axis="${axis}" data-direction="1">+</button>
    </div>`).join("");
}

const LAYOUT_STORAGE_KEY = "kinova-webapp-layout";
const PANEL_MIN_RATIO = 0.40;
const PANEL_MAX_RATIO = 0.65;

function setupWorkspaceLayout() {
  const workspace = $("#workspace-layout");
  const resizer = $("#workspace-resizer");
  const reset = $("#layout-reset-button");
  if (!workspace || !resizer) return;

  let ratio = 0.58;
  try {
    const saved = Number(window.localStorage.getItem(LAYOUT_STORAGE_KEY));
    if (Number.isFinite(saved)) ratio = saved;
  } catch (_) {
    // Layout persistence is optional when storage is unavailable.
  }

  const clamp = (value, min = PANEL_MIN_RATIO, max = PANEL_MAX_RATIO) =>
    Math.min(max, Math.max(min, value));
  const availableWidth = () => Math.max(
    1,
    workspace.clientWidth - 36 - resizer.offsetWidth,
  );
  const effectiveMax = () => {
    const available = availableWidth();
    // Keep the control panel usable on smaller desktop windows.
    return Math.min(PANEL_MAX_RATIO, Math.max(PANEL_MIN_RATIO, (available - 440) / available));
  };
  const applyRatio = (value, persist = true) => {
    ratio = clamp(value, PANEL_MIN_RATIO, effectiveMax());
    workspace.style.setProperty("--camera-flex", `${ratio / (1 - ratio)}fr`);
    resizer.setAttribute("aria-valuenow", String(Math.round(ratio * 100)));
    if (persist) {
      try {
        window.localStorage.setItem(LAYOUT_STORAGE_KEY, String(ratio));
      } catch (_) {
        // Ignore private-mode or disabled-storage errors.
      }
    }
  };

  const resetLayout = () => applyRatio(0.58);
  applyRatio(ratio, false);
  window.addEventListener("resize", () => applyRatio(ratio, false));
  reset?.addEventListener("click", resetLayout);

  let dragging = false;
  const updateFromPointer = (clientX) => {
    const bounds = workspace.getBoundingClientRect();
    const available = availableWidth();
    const firstColumn = clientX - bounds.left - 24;
    applyRatio(firstColumn / available);
  };
  resizer.addEventListener("pointerdown", (event) => {
    if (event.button !== 0) return;
    dragging = true;
    workspace.classList.add("is-resizing");
    resizer.setPointerCapture(event.pointerId);
    updateFromPointer(event.clientX);
    event.preventDefault();
  });
  resizer.addEventListener("pointermove", (event) => {
    if (!dragging) return;
    updateFromPointer(event.clientX);
  });
  const stopDragging = (event) => {
    if (!dragging) return;
    dragging = false;
    workspace.classList.remove("is-resizing");
    if (resizer.hasPointerCapture(event.pointerId)) resizer.releasePointerCapture(event.pointerId);
  };
  resizer.addEventListener("pointerup", stopDragging);
  resizer.addEventListener("pointercancel", stopDragging);
  resizer.addEventListener("keydown", (event) => {
    if (!["ArrowLeft", "ArrowRight", "Home", "End"].includes(event.key)) return;
    event.preventDefault();
    if (event.key === "Home") applyRatio(PANEL_MIN_RATIO);
    else if (event.key === "End") applyRatio(effectiveMax());
    else applyRatio(ratio + (event.key === "ArrowRight" ? 0.02 : -0.02));
  });
}

function setupTabs() {
  const tabs = $$(".tab");
  const activate = (tab) => {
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
    $("#workspace-layout")?.classList.toggle(
      "code-lab-active",
      tab.dataset.tab === "code-lab",
    );
    updateBaseAxesControls();
  };
  tabs.forEach((tab, index) => {
    tab.addEventListener("click", () => {
      activate(tab);
      if (tab.dataset.tab === "calibration") {
        appState.charucoOverlay = false;
        setCameraView("rgb");
        api("/api/calibration/start", { method: "POST" })
          .then((value) => {
            appState.calibration = value;
            renderCalibration();
            refreshState();
          })
          .catch((error) => toast(error.message || "Unable to start calibration view", "error"));
      }
      window.history.replaceState(null, "", `${window.location.pathname}${window.location.search}#${tab.dataset.tab}`);
    });
    tab.addEventListener("keydown", (event) => {
      if (!["ArrowLeft", "ArrowRight", "Home", "End"].includes(event.key)) return;
      event.preventDefault();
      const visibleTabs = tabs.filter((item) => !item.hidden);
      const currentIndex = Math.max(0, visibleTabs.indexOf(tab));
      const nextIndex = event.key === "Home"
        ? 0
        : event.key === "End"
        ? visibleTabs.length - 1
        : (currentIndex + (event.key === "ArrowRight" ? 1 : -1) + visibleTabs.length) % visibleTabs.length;
      const nextTab = visibleTabs[nextIndex];
      if (!nextTab) return;
      nextTab.focus();
      activate(nextTab);
    });
  });
  const requested = window.location.hash.replace(/^#/, "");
  const initial = tabs.find((tab) => tab.dataset.tab === requested);
  if (initial) {
    activate(initial);
    if (initial.dataset.tab === "calibration") {
      appState.charucoOverlay = false;
      setCameraView("rgb");
      api("/api/calibration/start", { method: "POST" })
        .then((value) => {
          appState.calibration = value;
          renderCalibration();
        })
        .catch((error) => toast(error.message || "Unable to start calibration view", "error"));
    }
  }
}

const cameraViews = {
  workspace: {
    title: "Live workspace",
    subtitle: "MuJoCo workcell view",
    endpoint: "/api/frame.jpg",
    alt: "Live view of the Kinova robot workspace",
  },
  rgb: {
    title: "D435 live view",
    subtitle: "RGB perception from the calibrated eye-to-hand camera",
    endpoint: "/api/perception/rgb.jpg",
    alt: "RGB image from the virtual perception camera",
  },
  depth: {
    title: "Sensor depth",
    subtitle: "Metric depth rendered as a colour map",
    endpoint: "/api/perception/depth.jpg",
    alt: "Depth image from the virtual perception camera",
  },
  mask: {
    title: "Object mask",
    subtitle: "OpenCV HSV segmentation result",
    endpoint: "/api/perception/mask.png",
    alt: "Binary OpenCV segmentation mask",
  },
  detection: {
    title: "Object detection",
    subtitle: "Contour, image centre and measured depth",
    endpoint: "/api/perception/detection.jpg",
    alt: "Detected teaching object with its pixel centre and depth",
  },
};

function shouldShowBaseAxes() {
  return appState.cameraView === "workspace" && appState.baseAxesEnabled;
}

function updateBaseAxesControls() {
  const visible = shouldShowBaseAxes();
  $("#base-axes-controls").hidden = appState.cameraView !== "workspace";
  $("#base-axes-toggle").checked = visible;
  $("#base-axes-key").hidden = !visible;
}

function cameraEndpoint() {
  if (appState.cameraView === "rgb" && appState.charucoOverlay) {
    return "/api/calibration/overlay.jpg";
  }
  if (shouldShowBaseAxes()) return "/api/frame/axes.jpg";
  return cameraViews[appState.cameraView].endpoint;
}

function setCameraView(view) {
  if (!cameraViews[view]) return;
  if (appState.mode === "s1" && view !== "workspace") view = "workspace";
  appState.cameraView = view;
  updateBaseAxesControls();
  const details = cameraViews[view];
  $("#camera-title").textContent = details.title;
  $("#camera-subtitle").textContent = view === "rgb" && appState.charucoOverlay
    ? "RGB perception with ChArUco marker and corner overlay"
    : details.subtitle;
  const image = $("#live-frame");
  image.alt = view === "rgb" && appState.charucoOverlay
    ? "D435 RGB image with ChArUco marker and corner detections"
    : details.alt;
  $("#camera-frame").classList.toggle("sensor-view", view !== "workspace");
  $("#camera-frame").classList.toggle("workspace-view", view === "workspace");
  $("#camera-frame").title = view === "workspace"
    ? "Drag to orbit, Shift-drag to pan, and use the wheel to zoom"
    : view === "rgb" && appState.charucoOverlay
      ? "Detected ChArUco markers and refined corners from the D435 RGB image"
      : details.subtitle;
  $(".camera-tools").hidden = view !== "workspace";
  $$("[data-camera-view]").forEach((button) => {
    const active = button.dataset.cameraView === view;
    button.classList.toggle("active", active);
    button.setAttribute("aria-pressed", String(active));
  });
  const overlayControls = $("#rgb-overlay-controls");
  if (overlayControls) overlayControls.hidden = view !== "rgb";
  const overlayToggle = $("#rgb-charuco-toggle");
  if (overlayToggle) overlayToggle.checked = view === "rgb" && appState.charucoOverlay;
  const summary = $("#rgb-charuco-summary");
  if (summary && view !== "rgb") summary.textContent = "Calibration markers are hidden.";
  appState.refreshFrame?.();
}

function workspaceFramePeriod() {
  if (document.hidden) return 1000;
  if (appState.cameraView !== "workspace") return 120;
  return appState.robot.motion_active || appState.robot.sequence?.running ||
    (appState.robot.backend === "mc_rtc" && appState.robot.connected) ? 55 : 250;
}

function setupCamera() {
  const image = $("#live-frame");
  const frame = $("#camera-frame");
  const error = $("#camera-error");
  let pending = false, timer, started, dirty = false;
  const refresh = () => {
    window.clearTimeout(timer);
    if (pending) { dirty = true; return; }
    dirty = false;
    pending = true;
    started = performance.now();
    image.src = `${cameraEndpoint()}?t=${Date.now()}`;
  };
  appState.refreshFrame = refresh;
  const finished = (failed) => {
    pending = false;
    const period = failed ? 500 : workspaceFramePeriod();
    timer = window.setTimeout(refresh, dirty ? 0 : Math.max(0, period - (performance.now() - started)));
  };
  $("#base-axes-toggle").addEventListener("change", (event) => {
    appState.baseAxesEnabled = event.target.checked;
    updateBaseAxesControls();
    refresh();
  });
  image.addEventListener("load", () => {
    error.hidden = true;
    finished(false);
  });
  image.addEventListener("error", () => {
    error.textContent = appState.cameraView === "workspace"
      ? "Workspace render unavailable"
      : "Virtual sensor output unavailable";
    error.hidden = false;
    finished(true);
  });
  $$("[data-camera-view]").forEach((button) => {
    button.addEventListener("click", () => setCameraView(button.dataset.cameraView));
  });
  const overlayToggle = $("#rgb-charuco-toggle");
  overlayToggle?.addEventListener("change", () => {
    appState.charucoOverlay = overlayToggle.checked;
    if (appState.cameraView === "rgb") {
      const details = cameraViews.rgb;
      $("#camera-subtitle").textContent = appState.charucoOverlay
        ? "RGB perception with ChArUco marker and corner overlay"
        : details.subtitle;
      $("#live-frame").alt = appState.charucoOverlay
        ? "D435 RGB image with ChArUco marker and corner detections"
        : details.alt;
      refresh();
    }
  });
  const requestedView = new URLSearchParams(window.location.search).get("view");
  setCameraView(cameraViews[requestedView] ? requestedView : appState.cameraView);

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
    if (appState.cameraView !== "workspace") return;
    event.preventDefault();
    wheelDelta += Math.sign(event.deltaY) * 0.10;
    window.clearTimeout(wheelTimer);
    wheelTimer = window.setTimeout(() => {
      const delta = wheelDelta;
      wheelDelta = 0;
      zoom(delta).catch(() => {});
    }, 60);
  }, { passive: false });

  let drag = null;
  let queuedMove = { azimuth: 0, elevation: 0, pan_x: 0, pan_y: 0 };
  let moveSending = false;
  let moveScheduled = false;

  const flushCameraMove = async () => {
    moveScheduled = false;
    if (moveSending) return;
    const payload = queuedMove;
    queuedMove = { azimuth: 0, elevation: 0, pan_x: 0, pan_y: 0 };
    if (Object.values(payload).every((value) => Math.abs(value) < 1e-9)) return;
    moveSending = true;
    try {
      await api("/api/camera/move", { method: "POST", body: payload });
      refresh();
    } finally {
      moveSending = false;
      if (Object.values(queuedMove).some((value) => Math.abs(value) >= 1e-9)) {
        scheduleCameraMove();
      }
    }
  };

  const scheduleCameraMove = () => {
    if (moveScheduled) return;
    moveScheduled = true;
    window.requestAnimationFrame(flushCameraMove);
  };

  const queueCameraMove = (values) => {
    Object.keys(queuedMove).forEach((key) => {
      queuedMove[key] += Number(values[key] || 0);
    });
    scheduleCameraMove();
  };

  frame.addEventListener("pointerdown", (event) => {
    if (appState.cameraView !== "workspace" || ![0, 2].includes(event.button)) return;
    event.preventDefault();
    drag = {
      x: event.clientX,
      y: event.clientY,
      mode: event.shiftKey || event.button === 2 ? "pan" : "orbit",
    };
    frame.setPointerCapture(event.pointerId);
    frame.classList.add("camera-dragging");
  });

  frame.addEventListener("pointermove", (event) => {
    if (!drag || appState.cameraView !== "workspace") return;
    const dx = event.clientX - drag.x;
    const dy = event.clientY - drag.y;
    drag.x = event.clientX;
    drag.y = event.clientY;
    if (drag.mode === "orbit") {
      queueCameraMove({ azimuth: -dx * 0.35, elevation: -dy * 0.28 });
      return;
    }
    const distance = Number(appState.robot.camera_distance || 1.5);
    queueCameraMove({
      pan_x: -dx * distance * 0.0012,
      pan_y: dy * distance * 0.0012,
    });
  });

  const stopCameraDrag = (event) => {
    if (!drag) return;
    drag = null;
    frame.classList.remove("camera-dragging");
    if (frame.hasPointerCapture(event.pointerId)) {
      frame.releasePointerCapture(event.pointerId);
    }
  };
  frame.addEventListener("pointerup", stopCameraDrag);
  frame.addEventListener("pointercancel", stopCameraDrag);
  frame.addEventListener("contextmenu", (event) => {
    if (appState.cameraView === "workspace") event.preventDefault();
  });
}

function renderPerception() {
  const perception = appState.perception || {};
  const detected = Boolean(perception.detected);
  const ready = Boolean(perception.ready);
  const status = $("#vision-status");
  status.className = `vision-status ${detected ? "detected" : ready ? "missing" : "waiting"}`;
  status.innerHTML = `<span class="status-dot ${detected ? "running" : ready ? "paused" : "error"}" aria-hidden="true"></span>${detected ? "Detected" : ready ? "Not detected" : "Unavailable"}`;

  const pixel = perception.pixel || {};
  const cameraPoint = perception.camera_point_m || [];
  const basePoint = perception.base_point_m || [];
  const intrinsics = perception.intrinsics || {};
  $("#vision-pixel-u").textContent = detected ? formatNumber(pixel.u, 0) : "--";
  $("#vision-pixel-v").textContent = detected ? formatNumber(pixel.v, 0) : "--";
  $("#vision-depth").textContent = detected ? `${formatNumber(perception.depth_m, 3)} m` : "-- m";
  ["x", "y", "z"].forEach((axis, index) => {
    $(`#vision-camera-${axis}`).textContent = detected ? `${formatNumber(cameraPoint[index], 3)} m` : "-- m";
    $(`#vision-base-${axis}`).textContent = detected ? `${formatNumber(basePoint[index], 3)} m` : "-- m";
  });
  ["fx", "fy", "cx", "cy"].forEach((key) => {
    $(`#vision-${key}`).textContent = formatNumber(intrinsics[key], 1);
  });

  const form = $("#vision-form");
  const config = perception.config || {};
  ["h_min", "h_max", "s_min", "v_min", "min_area"].forEach((key) => {
    const input = form.elements.namedItem(key);
    if (input && document.activeElement !== input && config[key] != null) {
      input.value = String(config[key]);
    }
  });
}

async function refreshPerception({ silent = true } = {}) {
  try {
    appState.perception = await api("/api/perception");
    renderPerception();
  } catch (error) {
    appState.perception = { ready: false, detected: false, error: error.message };
    renderPerception();
    if (!silent) toast(error.message || "Unable to load perception state", "error");
  }
}

function calibrationTranslation(summary) {
  const values = summary?.translation_mm || [];
  return values.length === 3 ? values.map((value) => Number(value).toFixed(1)).join(" / ") + " mm" : "--";
}

function renderCalibration() {
  const state = appState.calibration || {};
  const route = state.route || {};
  const samples = Array.isArray(state.samples) ? state.samples : [];
  const candidate = route.candidate;
  const status = String(state.status || "ready").replaceAll("_", " ");
  const badge = $("#calibration-status-badge");
  if (badge) badge.textContent = status.replace(/\b\w/g, (letter) => letter.toUpperCase());
  const count = $("#calibration-sample-count");
  if (count) count.textContent = `${samples.length} / ${route.total || 18}`;
  const candidateText = $("#calibration-candidate-text");
  if (candidateText) {
    candidateText.textContent = candidate
      ? `${candidate.label || `Pose ${candidate.number}`} · J1 ${Number(candidate.joints_deg?.[0] || 0).toFixed(1)}° · J2 ${Number(candidate.joints_deg?.[1] || 0).toFixed(1)}°`
      : "Select the next safe robot pose.";
  }
  const move = $("#calibration-move");
  const next = $("#calibration-next");
  const capture = $("#calibration-capture");
  const captureStatus = $("#calibration-capture-status");
  const compute = $("#calibration-compute");
  const validate = $("#calibration-validate");
  const apply = $("#calibration-apply");
  if (move) move.disabled = motionIsRunning() || !candidate || state.status === "moving" || move.dataset.pending === "true";
  if (next) next.disabled = state.status === "moving";
  if (capture) {
    const alreadyCaptured = state.readiness?.already_captured === true;
    const ready = state.readiness?.capture_ready === true && !alreadyCaptured;
    capture.disabled = !ready;
    capture.classList.toggle("ready", ready);
  }
  if (captureStatus) {
    captureStatus.textContent = state.status === "moving"
      ? "Moving... capture is locked until the pose settles."
      : state.readiness?.already_captured === true
        ? "Observation already accepted. Show the next pose."
      : state.readiness?.capture_ready === true
        ? "Pose and D435 frame are ready. Capture this observation."
        : state.status === "captured"
          ? "Observation accepted. Show the next pose."
          : "Wait for the robot and D435 frame.";
  }
  if (compute) compute.disabled = samples.length < 12;
  if (validate) validate.disabled = !state.estimate;
  if (apply) apply.disabled = state.validation?.accepted !== true;
  const detectionStatus = $("#calibration-detection-status");
  if (detectionStatus) {
    const detection = state.detection || {};
    const ready = detection.ready === true;
    detectionStatus.className = `calibration-detection-status ${ready ? "ready" : "waiting"}`;
    $("strong", detectionStatus).textContent = ready ? "Ready to capture" : "Camera detection";
    $("span:last-child", detectionStatus).textContent = `${Number(detection.markers || 0)} markers · ${Number(detection.corners || 0)} corners detected`;
  }
  const rgbSummary = $("#rgb-charuco-summary");
  if (rgbSummary) {
    const detection = state.detection || {};
    rgbSummary.textContent = appState.charucoOverlay
      ? `${detection.ready === true ? "Ready" : "Waiting"} · ${Number(detection.markers || 0)} markers · ${Number(detection.corners || 0)} corners`
      : "Calibration markers are hidden.";
  }
  const reference = $("#calibration-reference");
  const estimate = $("#calibration-estimate");
  const validation = $("#calibration-validation");
  if (reference) reference.textContent = state.reference ? calibrationTranslation(state.reference) : "--";
  if (estimate) estimate.textContent = state.estimate ? calibrationTranslation(state.estimate) : "--";
  if (validation) {
    const result = state.validation;
    validation.textContent = result
      ? `${result.translation_rms_mm} mm / ${result.rotation_rms_deg}°${result.accepted ? " · accepted" : " · review"}`
      : "--";
  }
  const feedback = $("#calibration-feedback");
  if (feedback) {
    let title = "Ready";
    let detail = "Show the first pose to begin.";
    let level = "";
    if (state.status === "candidate") detail = "Move to the displayed pose, then capture it.";
    if (state.status === "moving") { detail = "The robot is moving to the selected calibration pose."; level = "warning"; }
    if (state.status === "ready_to_capture") detail = "Pose reached and D435 image updated. Capture this observation.";
    if (state.status === "captured") { detail = "Observation accepted. Continue with the next pose."; level = "success"; }
    if (state.status === "computed") detail = "Calibration computed. Validate it before applying it.";
    if (state.status === "validated") { detail = "Calibration passed the simulated holdout check."; level = "success"; }
    if (state.status === "applied") { detail = "The simulated perception transform is now using the student result."; level = "success"; }
    if (state.status === "reference_restored") detail = "The reference transform is active again.";
    if (state.status === "validation_failed") { detail = "The estimate did not pass the holdout check."; level = "error"; }
    if (samples.length) title = `${samples.length} observation${samples.length === 1 ? "" : "s"} recorded`;
    feedback.className = `calibration-feedback${level ? ` ${level}` : ""}`;
    feedback.innerHTML = `<strong>${escapeHtml(title)}</strong><span>${escapeHtml(detail)}</span>`;
  }
}

async function refreshCalibration({ silent = true } = {}) {
  try {
    appState.calibration = await api("/api/calibration");
    renderCalibration();
  } catch (error) {
    if (!silent) toast(error.message || "Unable to load calibration state", "error");
  }
}

function setupCalibration() {
  const actions = {
    "#calibration-reset": ["/api/calibration/reset", "Calibration exercise reset"],
    "#calibration-next": ["/api/calibration/next", "Next calibration pose selected"],
    "#calibration-move": ["/api/calibration/move", "Moving to calibration pose"],
    "#calibration-capture": ["/api/calibration/capture", "Observation captured"],
    "#calibration-compute": ["/api/calibration/compute", "Calibration computed"],
    "#calibration-validate": ["/api/calibration/validate", "Calibration validated"],
    "#calibration-apply": ["/api/calibration/apply", "Simulated calibration applied"],
    "#calibration-restore": ["/api/calibration/restore", "Reference calibration restored"],
  };
  Object.entries(actions).forEach(([selector, [endpoint, message]]) => {
    const button = $(selector);
    if (!button) return;
    button.addEventListener("click", () => withBusy(button, async () => {
      appState.calibration = await api(endpoint, { method: "POST" });
      renderCalibration();
      await refreshState();
      toast(message);
    }).catch(() => {}));
  });
}

function setVisionChallengeMessage(title, detail, level = "") {
  appState.visionMessage = { title, detail, level };
  updateVisionChallengeState();
}

function visionChallengeValue(id, fallback = 0) {
  return readNumber($(`#${id}`)?.value, fallback);
}

function visionZoneAsSphere(zone) {
  const center = vectorFrom(zone, "center");
  const point = [readNumber(center.x), readNumber(center.y), readNumber(center.z)];
  if (zone.shape === "sphere") {
    return { center: point, radius: readNumber(zone.radius), enabled: zone.enabled !== false };
  }
  if (zone.shape === "cylinder") {
    return {
      center: point,
      radius: Math.sqrt(readNumber(zone.radius) ** 2 + (readNumber(zone.height) / 2) ** 2),
      enabled: zone.enabled !== false,
    };
  }
  const size = vectorFrom(zone, "size");
  return {
    center: point,
    radius: 0.5 * Math.sqrt(
      readNumber(size.x) ** 2 + readNumber(size.y) ** 2 + readNumber(size.z) ** 2,
    ),
    enabled: zone.enabled !== false,
  };
}

function visionTargetPoints(target) {
  return [target.grasp, target.pregrasp, target.lift, target.place, target.retreat];
}

function visionFormatPoint(point) {
  return point.map((value) => `${(Number(value) * 1000).toFixed(0)} mm`).join(" · ");
}

function updateVisionChallengeState() {
  const panel = $("#vision-challenge");
  if (!panel) return;
  const completion = window.codeLabGetCompletion?.() || {};
  const allTasksPassed = [
    "mask-quality",
    "centroid",
    "robust-depth",
    "deproject",
    "transform",
    "safe-target",
  ].every((taskId) => completion[taskId]);
  const build = $("#vision-build-target");
  const prepare = $("#vision-prepare-actions");
  const submit = $("#vision-submit");
  const status = $("#vision-challenge-status");
  const summary = $("#vision-target-summary");
  const sequence = appState.robot.sequence || {};
  if (appState.visionPrepared && sequence.status === "completed" && !sequence.running) {
    appState.visionSequenceCompleted = true;
    appState.visionCompletedSequenceId = sequence.id || null;
  }
  const hasTarget = Boolean(appState.visionTarget);
  build.disabled = !allTasksPassed;
  prepare.disabled = !hasTarget;
  submit.disabled = !hasTarget || !appState.visionPrepared || !appState.visionSequenceCompleted;

  let message;
  if (!allTasksPassed) {
    message = { title: "Complete the six coding tasks first", detail: "The final challenge is ready after all six functions pass their tests.", level: "" };
  } else if (appState.visionSubmitted && appState.visionMessage) {
    message = appState.visionMessage;
  } else if (!hasTarget) {
    message = { title: "Ready for the final challenge", detail: "Pass the six Code Lab functions, then build and qualify a target.", level: "" };
  } else if (appState.visionSequenceCompleted) {
    message = { title: "Sequence completed", detail: "The simulated pick-and-place finished. Enter your name and submit the TP.", level: "success" };
  } else if (!appState.visionPrepared) {
    message = appState.visionMessage || { title: "Target accepted", detail: "Prepare the pick-and-place actions, then build and run a sequence from the Sequences tab.", level: "success" };
  } else {
    message = appState.visionMessage || { title: "Actions prepared", detail: "Open Sequences, add the prepared actions in order, save the sequence, and execute it.", level: "" };
  }
  status.className = `vision-challenge-status ${message.level || ""}`.trim();
  status.innerHTML = `<strong>${escapeHtml(message.title)}</strong><span>${escapeHtml(message.detail)}</span>`;
  if (hasTarget) {
    const target = appState.visionTarget;
    summary.hidden = false;
    summary.innerHTML = `
      <div><small>Camera point</small><strong>${visionFormatPoint(target.cameraPoint)}</strong></div>
      <div><small>Robot-base grasp</small><strong>${visionFormatPoint(target.grasp)}</strong></div>
      <div><small>Place target</small><strong>${visionFormatPoint(target.place)}</strong></div>
      <div><small>Qualification</small><strong>${escapeHtml(target.reason || "accepted")}</strong></div>`;
  } else {
    summary.hidden = true;
    summary.innerHTML = "";
  }
}

async function buildVisionTarget(button) {
  if (appState.mode !== "s2") throw new Error("Switch to S2 Vision mode first");
  if (typeof window.codeLabGetStudentFunctions !== "function") {
    throw new Error("Code Lab is not ready");
  }
  const functions = window.codeLabGetStudentFunctions();
  const perception = await api("/api/perception");
  if (!perception.detected) throw new Error("The virtual camera does not currently detect the object");
  const intrinsics = perception.intrinsics || {};
  const depth = functions["robust-depth"]([perception.depth_m]);
  if (!Number.isFinite(depth) || depth <= 0) throw new Error("Your robustDepth function returned an invalid depth");
  const cameraPoint = functions.deproject(
    perception.pixel,
    depth,
    intrinsics,
  );
  if (!Array.isArray(cameraPoint) || cameraPoint.length !== 3 || cameraPoint.some((value) => !Number.isFinite(value))) {
    throw new Error("Your pixelToCamera function must return three finite values");
  }
  const matrix = perception.camera_to_base;
  if (!Array.isArray(matrix) || matrix.length !== 4) throw new Error("Camera calibration is unavailable");
  const rotation = matrix.slice(0, 3).map((row) => row.slice(0, 3));
  const translation = matrix.slice(0, 3).map((row) => row[3]);
  const surfaceBase = functions["transform"](cameraPoint, rotation, translation);
  if (!Array.isArray(surfaceBase) || surfaceBase.length !== 3 || surfaceBase.some((value) => !Number.isFinite(value))) {
    throw new Error("Your cameraToBase function must return three finite values");
  }
  const offset = [
    visionChallengeValue("vision-offset-x") / 1000,
    visionChallengeValue("vision-offset-y") / 1000,
    visionChallengeValue("vision-offset-z") / 1000,
  ];
  const destination = [
    visionChallengeValue("vision-place-x") / 1000,
    visionChallengeValue("vision-place-y") / 1000,
    visionChallengeValue("vision-place-z") / 1000,
  ];
  const add = (a, b) => a.map((value, index) => value + b[index]);
  const grasp = add(surfaceBase, offset);
  const pregrasp = add(grasp, [0, 0, 0.12]);
  const lift = add(grasp, [0, 0, 0.12]);
  const place = add(grasp, destination);
  const retreat = add(place, [0, 0, 0.12]);
  const zones = appState.zones.filter((zone) => zone.enabled !== false).map(visionZoneAsSphere);
  const workspace = { min: [0.3, -0.4, 0.05], max: [0.8, 0.4, 0.8] };
  const qualifications = visionTargetPoints({ grasp, pregrasp, lift, place, retreat }).map((point) =>
    functions["safe-target"](point, workspace, zones)
  );
  const failed = qualifications.find((result) => !result?.accepted);
  if (failed) throw new Error(`Target rejected: ${failed.reason || "qualification failed"}`);
  appState.visionTarget = {
    cameraPoint,
    surfaceBase,
    grasp,
    pregrasp,
    lift,
    place,
    retreat,
    quaternion: [0.5, 0.5, 0.5, 0.5],
    reason: "accepted",
    perception: { pixel: perception.pixel, depth_m: perception.depth_m },
  };
  appState.visionPrepared = false;
  appState.visionSequenceCompleted = false;
  appState.visionCompletedSequenceId = null;
  appState.visionSubmitted = false;
  setVisionChallengeMessage("Target accepted", "Prepare the pick-and-place actions, then create the sequence from the Sequences tab.", "success");
  toast("Vision target qualified");
}

async function prepareVisionActions(button) {
  if (!appState.visionTarget) throw new Error("Build and qualify a vision target first");
  for (const action of appState.actions.filter((item) => item.vision_generated)) {
    await api(`/api/actions/${encodeURIComponent(action.id)}`, { method: "DELETE" });
  }
  const target = appState.visionTarget;
  const suffix = Date.now().toString().slice(-6);
  const base = `Vision TP ${suffix}`;
  const definitions = [
    { name: `${base} - Pregrasp`, type: "cartesian", position: target.pregrasp, quaternion: target.quaternion, duration: 2.0, smooth: true },
    { name: `${base} - Open`, type: "gripper", gripper: 0.0, duration: 0.8 },
    { name: `${base} - Grasp`, type: "cartesian", position: target.grasp, quaternion: target.quaternion, duration: 1.5, smooth: true },
    { name: `${base} - Close`, type: "gripper", gripper: 0.35, duration: 0.8 },
    { name: `${base} - Lift`, type: "cartesian", position: target.lift, quaternion: target.quaternion, duration: 1.5, smooth: true },
    { name: `${base} - Place`, type: "cartesian", position: target.place, quaternion: target.quaternion, duration: 2.0, smooth: true },
    { name: `${base} - Release`, type: "gripper", gripper: 0.0, duration: 0.8 },
    { name: `${base} - Retreat`, type: "cartesian", position: target.retreat, quaternion: target.quaternion, duration: 1.5, smooth: true },
  ];
  const created = [];
  for (const definition of definitions) {
    created.push(await api("/api/actions", {
      method: "POST",
      body: { ...definition, vision_generated: true },
    }));
  }
  appState.visionActionIds = created.map((action) => action.id);
  appState.visionPrepared = true;
  appState.visionSequenceCompleted = false;
  appState.visionCompletedSequenceId = null;
  appState.visionSubmitted = false;
  await loadActions();
  setVisionChallengeMessage("Actions prepared", "Open Sequences, add the prepared actions in order, save the sequence, and execute it.");
  document.querySelector("#tab-sequences")?.click();
  toast("Eight pick-and-place actions prepared");
}

async function submitVisionTp(button) {
  if (!appState.visionTarget || !appState.visionPrepared || !appState.visionSequenceCompleted) {
    throw new Error("Complete the qualified pick-and-place sequence first");
  }
  const student = String($("#vision-student-name")?.value || "").trim();
  if (!student) throw new Error("Enter your name before submitting");
  const result = await api("/api/submissions", {
    method: "POST",
    body: {
      student,
      challenge: "vision-guided-pick-place",
      completed_tasks: window.codeLabGetCompletion?.() || {},
      target: appState.visionTarget,
      action_ids: appState.visionActionIds,
      sequence_id: appState.visionCompletedSequenceId,
      sequence_completed: true,
      backend: appState.robot.backend,
    },
  });
  appState.visionSubmitted = true;
  setVisionChallengeMessage("TP submitted successfully", result?.message || "The instructor can review the submission on the server.", "success");
  toast("TP submitted successfully");
}

function setupCodeLabIntegration() {
  $("#vision-build-target")?.addEventListener("click", (event) => withBusy(event.currentTarget, () => buildVisionTarget(event.currentTarget)).catch(() => {}));
  $("#vision-prepare-actions")?.addEventListener("click", (event) => withBusy(event.currentTarget, () => prepareVisionActions(event.currentTarget)).catch(() => {}));
  $("#vision-submit")?.addEventListener("click", (event) => withBusy(event.currentTarget, () => submitVisionTp(event.currentTarget)).catch(() => {}));
  updateVisionChallengeState();
}

function setupVision() {
  $("#vision-form").addEventListener("submit", (event) => {
    event.preventDefault();
    const button = event.submitter;
    const data = Object.fromEntries(new FormData(event.currentTarget).entries());
    Object.keys(data).forEach((key) => { data[key] = Number(data[key]); });
    withBusy(button, async () => {
      appState.perception = await api("/api/perception/config", { method: "PATCH", body: data });
      await new Promise((resolve) => window.setTimeout(resolve, 120));
      await refreshPerception({ silent: false });
      setCameraView("detection");
      toast("Segmentation thresholds applied");
    }).catch(() => {});
  });
  $("#vision-reset").addEventListener("click", (event) => withBusy(event.currentTarget, async () => {
    appState.perception = await api("/api/perception/reset", { method: "POST" });
    await new Promise((resolve) => window.setTimeout(resolve, 120));
    await refreshPerception({ silent: false });
    setCameraView("detection");
    toast("Segmentation thresholds restored");
  }).catch(() => {}));
}

function stepActionDraft(button) {
  const joint = button.dataset.joint;
  const direction = Number(button.dataset.direction);
  if (joint != null) {
    const input = $(`[data-joint-input="${joint}"]`);
    input.value = formatNumber(displayAngle(readNumber(input.value) + direction), 2);
  } else {
    const input = $(`[data-axis-input="${button.dataset.axis}"]`);
    input.value = formatNumber(readNumber(input.value) + direction, 1);
  }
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
  if (motionIsRunning()) return;
  const dialog = $("#joint-dial-dialog");
  const target = readNumber($(`[data-joint-input="${index}"]`).value, displayAngle(getJointTargets()[index]));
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

function applyJointDial() {
  const index = appState.jointDial.index;
  if (index == null) return;
  const input = $(`[data-joint-input="${index}"]`);
  input.value = formatNumber(appState.jointDial.value, 2);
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
  $("#joint-dial-apply").addEventListener("click", applyJointDial);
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
  const pitchInput = Math.max(-1, Math.min(1, 2 * (w * y - z * x)));
  if (Math.abs(pitchInput) >= 1 - 1e-12) {
    // At vertical pitch only the combined roll/yaw is observable. Use yaw = 0.
    const roll = 2 * Math.atan2(x, w) * 180 / Math.PI;
    return [displayAngle(roll + 180) - 180, Math.sign(pitchInput) * 90, 0];
  }
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitch = Math.asin(pitchInput);
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return [roll, pitch, yaw].map((value) => value * 180 / Math.PI);
}

function syncMotionSpeed({ force = false, draft = false } = {}) {
  const slider = $("#speed-slider");
  const { speed_scale: scale, full_scale_speed_estimate_mps: fullSpeed, tcp_speed_mps: measured,
    envelope_limit_mps: limit } = appState.robot;
  const available = appState.robot.backend !== "mc_rtc" && Number.isFinite(scale);
  slider.disabled = !available || motionIsRunning() || slider.dataset.pending === "true";
  const moving = available && Number.isFinite(measured) && measured >= 0.0005;
  const workspaceReadout = $("#zone-motion-speed");
  workspaceReadout.hidden = !moving;
  workspaceReadout.textContent = moving
    ? `Measured speed: ${formatNumber(measured * 100, 1)} cm/s`
      + (Number.isFinite(limit) ? ` · Envelope limit: ${formatNumber(limit * 100, 1)} cm/s` : "")
    : "";
  const useDraft = draft || (!force && (slider.dataset.adjusting === "true" || slider.matches(":active")));
  const percent = available ? (useDraft ? Number(slider.value) : Math.round(scale * 100)) : null;
  if (available && !useDraft) slider.value = String(percent);
  $("#speed-value").textContent = available ? `${percent}%` : "—";
  const editorReadout = $("#action-tcp-speed");
  editorReadout.hidden = appState.robot.backend === "mc_rtc";
  editorReadout.textContent = available && Number.isFinite(fullSpeed)
    ? `Estimated maximum: ${formatNumber(fullSpeed * percent, 1)} cm/s`
    : "Estimated maximum: —";
}

function updateGripperPercent() {
  const input = $("#gripper-input");
  const value = input.valueAsNumber;
  const percent = Math.round(value * 100);
  $("#gripper-percent").textContent = Number.isFinite(value) && value >= 0 && value <= 1
    ? `Closure ${percent}% · Opening ${100-percent}%` : "Closure — · Opening —";
}

function setupActionDraftControls() {
  $("#joint-list").addEventListener("click", (event) => {
    const button = event.target.closest("[data-joint]");
    if (button) stepActionDraft(button);
  });
  $("#cartesian-list").addEventListener("click", (event) => {
    const button = event.target.closest("[data-axis]");
    if (button) stepActionDraft(button);
  });
  $("#joint-list").addEventListener("keydown", (event) => {
    if (event.key === "Enter" && event.target.matches("[data-joint-input]")) {
      event.preventDefault();
      event.target.blur();
    }
  });
  $$("[data-gripper]").forEach((button) => button.addEventListener("click", () => {
    $("#gripper-input").value = Number(button.dataset.gripper).toFixed(2);
    $("#gripper-slider").value = button.dataset.gripper;
    updateGripperPercent();
  }));
  $("#gripper-input").addEventListener("input", updateGripperPercent);
  $("#gripper-input").addEventListener("change", (event) => {
    if (event.target.value !== "" && event.target.validity.valid) {
      $("#gripper-slider").value = event.target.value;
    }
  });
  $("#gripper-slider").addEventListener("input", (event) => {
    $("#gripper-input").value = Number(event.target.value).toFixed(2);
    updateGripperPercent();
  });
  $("#gripper-input").addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      event.target.blur();
    }
  });
  const speedSlider = $("#speed-slider");
  let speedTimer, speedSending = false, queuedSpeed = null;
  const flushSpeed = async () => {
    window.clearTimeout(speedTimer);
    speedTimer = null;
    if (speedSending || queuedSpeed === null) return;
    speedSending = true;
    const scale = queuedSpeed;
    queuedSpeed = null;
    try {
      const state = await api("/api/speed", { method: "POST", body: { scale } });
      appState.robot.speed_scale = state.speed_scale;
      appState.robot.full_scale_speed_estimate_mps = state.full_scale_speed_estimate_mps;
    } catch (error) {
      toast(error.message, "error");
      await refreshState();
    } finally {
      speedSending = false;
      if (queuedSpeed !== null) speedTimer = window.setTimeout(flushSpeed, 60);
      else {
        delete speedSlider.dataset.adjusting;
        syncMotionSpeed({ force: true });
      }
    }
  };
  const queueSpeed = (event) => {
    speedSlider.dataset.adjusting = "true";
    queuedSpeed = Number(speedSlider.value) / 100;
    syncMotionSpeed({ draft: true });
    if (event.type === "change") { window.clearTimeout(speedTimer); flushSpeed(); }
    else if (!speedSending && !speedTimer) speedTimer = window.setTimeout(() => {
      speedTimer = null; flushSpeed();
    }, 60);
  };
  speedSlider.addEventListener("input", queueSpeed);
  speedSlider.addEventListener("change", queueSpeed);

  let holdDelay;
  let holdTimer;
  const stopHold = () => {
    window.clearTimeout(holdDelay);
    window.clearInterval(holdTimer);
  };
  const repeatDraftStep = (button) => {
    stopHold();
    const step = () => stepActionDraft(button);
    holdDelay = window.setTimeout(() => {
      step();
      holdTimer = window.setInterval(step, 160);
    }, 450);
  };
  $$("[data-joint], [data-axis]").forEach((button) => {
    button.addEventListener("pointerdown", () => repeatDraftStep(button));
    button.addEventListener("pointerup", stopHold);
    button.addEventListener("pointercancel", stopHold);
    button.addEventListener("pointerleave", stopHold);
  });
  window.addEventListener("blur", stopHold);
}

function actionLabel(action) {
  return action.name || action.label || `Action ${action.id}`;
}

function actionTypeLabel(action) {
  if (action.type === "cartesian") return "Pose";
  if (action.type === "gripper") return "End Effector";
  if (action.type === "pick_place") return "Pick & Place";
  return "Joint Angles";
}

function actionCompatibility(action) {
  if (action.type === "pick_place" && appState.robot.backend !== "mc_rtc") {
    return { valid: false, detail: "Requires mc_rtc QP mode" };
  }
  return { valid: true, detail: "" };
}

function actionCard(action) {
  const builtin = action.id === "__home__";
  const motionDisabled = motionIsRunning();
  const compatibility = actionCompatibility(action);
  const detail = builtin
    ? "Measured robot home"
    : action.type === "gripper"
    ? `Target ${formatNumber(action.gripper, 2)}`
    : action.type === "pick_place"
    ? `Close ${formatNumber(action.close, 2)} · Offset ${formatNumber((action.destination_offset || [0, 0, 0])[1] * 1000, 0)} mm Y`
    : action.type === "cartesian"
    ? "Cartesian target"
    : "Seven joint targets";
  const disabled = motionDisabled || !compatibility.valid;
  return `<article class="action-card${disabled ? " motion-disabled" : ""}" data-action-type="${escapeHtml(action.type)}">
    <div class="action-card-icon" aria-hidden="true">${action.type === "cartesian" ? "XYZ" : action.type === "gripper" ? "EE" : action.type === "pick_place" ? "PP" : "∠"}</div>
    <div class="action-card-copy">
      <span class="action-card-type">${escapeHtml(actionTypeLabel(action))}</span>
      <strong class="action-card-name">${escapeHtml(actionLabel(action))}</strong>
      <p class="action-card-detail">${compatibility.valid ? detail : escapeHtml(compatibility.detail)}</p>
    </div>
    <button class="action-card-control play" type="button" data-action-execute="${escapeHtml(action.id)}" data-motion-command aria-label="Execute ${escapeHtml(actionLabel(action))}" title="${compatibility.valid ? "Execute" : escapeHtml(compatibility.detail)}" ${disabled ? "disabled" : ""}>▶</button>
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
  const draftValue = (input) => {
    if (!Number.isFinite(input.valueAsNumber) || !input.validity.valid) {
      throw new Error(`Enter a valid value for ${input.getAttribute("aria-label")}`);
    }
    return input.valueAsNumber;
  };
  const unchanged = (input, value) => appState.actionEditBaseline?.get(input) === value;
  if (type === "joint") {
    payload.joints = $$('[data-joint-input]').map((input) => {
      const index = Number(input.dataset.jointInput);
      const degrees = draftValue(input);
      const saved = appState.editingAction?.joints?.[index];
      if (Number.isFinite(saved)) {
        return unchanged(input, degrees) ? saved : internalJointAngle(index, degrees, saved * 180 / Math.PI) * Math.PI / 180;
      }
      return internalJointAngle(index, degrees) * Math.PI / 180;
    });
  } else if (type === "cartesian") {
    const axisInput = (axis) => $(`[data-axis-input="${axis}"]`);
    payload.position = ["x", "y", "z"].map((axis, index) => {
      const input = axisInput(axis);
      const millimetres = draftValue(input);
      const saved = appState.editingAction?.position?.[index];
      return Number.isFinite(saved) && unchanged(input, millimetres) ? saved : millimetres / 1000;
    });
    const rotationInputs = ["roll", "pitch", "yaw"].map(axisInput);
    const angles = rotationInputs.map(draftValue);
    const savedRotation = appState.editingAction?.quaternion;
    if (rotationInputs.every((input, index) => unchanged(input, angles[index]))) {
      if (Array.isArray(savedRotation)) payload.quaternion = savedRotation.slice();
    } else {
      payload.quaternion = eulerDegreesToQuaternion(...angles);
    }
  } else if (type === "pick_place") {
    const value = (name) => readNumber(form.elements[name].value, NaN);
    const millimetres = (names, saved) => names.map((name, index) => {
      const current = value(name);
      return Number.isFinite(saved?.[index]) && unchanged(form.elements[name], current) ? saved[index] : current / 1000;
    });
    const orientation = eulerDegreesToQuaternion(
      value("grasp_roll"), value("grasp_pitch"), value("grasp_yaw"),
    );
    const open = value("open_command");
    const close = value("close_command");
    if (![...millimetres(["pregrasp_x", "pregrasp_y", "pregrasp_z"]),
      ...millimetres(["grasp_x", "grasp_y", "grasp_z"]),
      ...millimetres(["offset_x", "offset_y", "offset_z"]), ...orientation, open, close]
      .some((item) => !Number.isFinite(item))) {
      throw new Error("Pick-and-place values must be finite");
    }
    if (open < 0 || open > 1 || close < 0 || close > 1) {
      throw new Error("Gripper commands must be between 0 and 1");
    }
    const saved = appState.editingAction;
    const sameOrientation = ["grasp_roll", "grasp_pitch", "grasp_yaw"]
      .every((name) => unchanged(form.elements[name], value(name)));
    payload.pregrasp_position = millimetres(["pregrasp_x", "pregrasp_y", "pregrasp_z"], saved?.pregrasp_position);
    payload.grasp_position = millimetres(["grasp_x", "grasp_y", "grasp_z"], saved?.grasp_position);
    payload.pregrasp_quaternion = sameOrientation && saved?.pregrasp_quaternion ? saved.pregrasp_quaternion.slice() : orientation;
    payload.grasp_quaternion = sameOrientation && saved?.grasp_quaternion ? saved.grasp_quaternion.slice() : orientation;
    payload.destination_offset = millimetres(["offset_x", "offset_y", "offset_z"], saved?.destination_offset);
    payload.open = Number.isFinite(saved?.open) && unchanged(form.elements.open_command, open) ? saved.open : open;
    payload.close = Number.isFinite(saved?.close) && unchanged(form.elements.close_command, close) ? saved.close : close;
  } else {
    const input = $("#gripper-input");
    const target = draftValue(input);
    const saved = appState.editingAction?.gripper;
    payload.gripper = Number.isFinite(saved) && unchanged(input, target) ? saved : target;
  }
  return payload;
}

async function testActionMotion() {
  const action = actionEditorPayload();
  if (action.type === "pick_place") {
    throw new Error("Save the pick-and-place action, then run it from the Actions list");
  }
  if (action.type === "joint") {
    await api("/api/targets/joints", {
      method: "POST",
      body: { joints: action.joints, name: action.name },
    });
  } else if (action.type === "cartesian") {
    await api("/api/targets/cartesian", {
      method: "POST",
      body: { position: action.position, quaternion: action.quaternion, name: action.name },
    });
  } else {
    await api("/api/gripper", {
      method: "POST",
      body: { target: action.gripper, name: action.name },
    });
  }
  await refreshState();
  toast("Test motion command sent");
}

function renderActions() {
  const list = $("#actions-list");
  const home = HOME_ACTION;
  const query = appState.actionQuery.trim().toLowerCase();
  const actions = [home, ...appState.actions].filter((action) => {
    const typeMatch = appState.actionType === "all" || action.type === appState.actionType;
    const textMatch = !query || `${actionLabel(action)} ${actionTypeLabel(action)}`.toLowerCase().includes(query);
    return typeMatch && textMatch;
  });
  $("#actions-count").textContent = String(appState.actions.length + 1);
  list.innerHTML = actions.length
    ? actions.map(actionCard).join("")
    : '<div class="empty-state">No actions match this filter</div>';
  renderActionPicker();
}

function openActionEditor(type) {
  const form = $("#action-form");
  appState.editingActionId = null;
  appState.editingAction = null;
  appState.actionEditBaseline = null;
  const cartesian = type === "cartesian";
  const gripperOnly = type === "gripper";
  const pickPlace = type === "pick_place";
  form.elements.name.value = "";
  form.elements.type.value = type;
  const title = cartesian
    ? "New Pose"
    : gripperOnly
    ? "New End Effector Action"
    : pickPlace
    ? "New Pick & Place"
    : "New Joint Angles";
  form.elements.name.placeholder = title;
  if (pickPlace) {
    const defaults = {
      pregrasp_x: 650, pregrasp_y: 0, pregrasp_z: 220,
      grasp_x: 650, grasp_y: 0, grasp_z: 72,
      grasp_roll: 0, grasp_pitch: 0, grasp_yaw: 0,
      offset_x: 0, offset_y: -150, offset_z: 0,
      open_command: 0, close_command: 0.35,
    };
    Object.entries(defaults).forEach(([name, value]) => {
      form.elements[name].value = String(value);
    });
  }
  $("#action-editor-kind").textContent = actionTypeLabel({ type });
  $("#action-editor-title").textContent = title;
  $("#action-joint-editor").hidden = type !== "joint";
  $("#action-pose-editor").hidden = !cartesian;
  $("#action-gripper-editor").hidden = !gripperOnly;
  $("#action-pick-place-editor").hidden = !pickPlace;
  $("#action-editor-preview").hidden = pickPlace;
  $("#actions-library").hidden = true;
  $("button[type='submit']", form).textContent = "Save action";
  form.hidden = true;
  renderRobotState();
  form.hidden = false;
  updateBaseAxesControls();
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
  } else if (action.type === "pick_place") {
    const set = (name, value, digits = 1) => { form.elements[name].value = formatNumber(value, digits); };
    const pregrasp = action.pregrasp_position || [0, 0, 0];
    const grasp = action.grasp_position || [0, 0, 0];
    const offset = action.destination_offset || [0, 0, 0];
    const [roll, pitch, yaw] = quaternionToEulerDegrees(action.grasp_quaternion || [1, 0, 0, 0]);
    ["x", "y", "z"].forEach((axis, index) => {
      set(`pregrasp_${axis}`, readNumber(pregrasp[index]) * 1000);
      set(`grasp_${axis}`, readNumber(grasp[index]) * 1000);
      set(`offset_${axis}`, readNumber(offset[index]) * 1000);
    });
    set("grasp_roll", roll);
    set("grasp_pitch", pitch);
    set("grasp_yaw", yaw);
    set("open_command", readNumber(action.open, 0), 2);
    set("close_command", readNumber(action.close, 0.35), 2);
  } else {
    const target = readNumber(action.gripper, 0);
    $("#gripper-input").value = formatNumber(target, 2);
    $("#gripper-slider").value = String(target);
    updateGripperPercent();
  }
  appState.actionEditBaseline = new Map(
    $$('input[type="number"]', form).map((input) => [input, input.valueAsNumber]),
  );
  window.setTimeout(() => form.elements.name.focus(), 0);
}

function closeActionEditor() {
  const form = $("#action-form");
  form.hidden = true;
  $("#actions-library").hidden = false;
  form.elements.name.value = "";
  appState.editingActionId = null;
  appState.editingAction = null;
  appState.actionEditBaseline = null;
  $("button[type='submit']", form).textContent = "Save action";
  $("#action-editor-preview").hidden = false;
  updateBaseAxesControls();
}

function setupActionEditor() {
  const menu = $("#action-create-menu");
  const add = $("#action-add-button");
  const closeMenu = () => {
    menu.hidden = true;
    add.setAttribute("aria-expanded", "false");
  };
  $("#action-search").addEventListener("input", (event) => {
    appState.actionQuery = event.target.value;
    renderActions();
  });
  $("#action-type-filter").addEventListener("change", (event) => {
    appState.actionType = event.target.value;
    renderActions();
  });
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
    withBusy(event.currentTarget, testActionMotion).catch(() => {});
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
  document.addEventListener("click", (event) => {
    if (!event.target.closest(".action-create")) closeMenu();
    if (!event.target.closest(".action-card-menu") && !event.target.closest("[data-action-menu]")) {
      $$('[data-action-menu-panel]').forEach((panel) => { panel.hidden = true; });
    }
  });
  document.addEventListener("keydown", (event) => {
    if (event.key !== "Escape") return;
    closeMenu();
    $$('[data-action-menu-panel]').forEach((panel) => { panel.hidden = true; });
  });
}

function renderActionPicker() {
  const picker = $("#sequence-action-picker");
  const actions = appState.robot.backend === "mc_rtc"
    ? appState.actions
    : [HOME_ACTION, ...appState.actions];
  if (!actions.length) {
    picker.innerHTML = '<div class="empty-state">Save an action first</div>';
    renderSequenceSteps();
    return;
  }
  picker.innerHTML = actions.map((action) => {
    const id = String(action.id);
    const compatibility = actionCompatibility(action);
    return `<div class="sequence-source-item">
      <span class="sequence-source-type">${escapeHtml(compatibility.valid ? actionTypeLabel(action) : "QP only")}</span>
      <strong>${escapeHtml(actionLabel(action))}</strong>
      <button class="button secondary sequence-add" type="button" data-add-sequence-action="${escapeHtml(id)}" ${compatibility.valid ? "" : "disabled"} title="${escapeHtml(compatibility.detail || "Add action")}">Add</button>
    </div>`;
  }).join("");
  renderSequenceSteps();
}

function sequenceStepKey() {
  return `${Date.now()}-${Math.random().toString(16).slice(2)}`;
}

function findSequenceAction(id) {
  return id === HOME_ACTION.id
    ? HOME_ACTION
    : appState.actions.find((action) => String(action.id) === String(id));
}

function sequenceCompatibility(steps) {
  const actionSteps = steps.filter((step) => step.type === "action");
  if (!actionSteps.length) {
    return { valid: false, level: "warning", title: "No motion actions", detail: "Add at least one action." };
  }
  const actions = actionSteps.map((step) => findSequenceAction(step.action_id));
  if (actions.some((action) => !action)) {
    return { valid: false, level: "error", title: "Missing action", detail: "Remove the missing step or restore its saved action." };
  }
  if (appState.robot.backend !== "mc_rtc") {
    if (actions.some((action) => action.type === "pick_place")) {
      return { valid: false, level: "error", title: "QP action in kinematic mode", detail: "Switch to mc_rtc QP mode or use joint, pose, and end-effector actions." };
    }
    return { valid: true, level: "ready", title: "Sequence ready", detail: `${actionSteps.length} motion action${actionSteps.length === 1 ? "" : "s"} in kinematic mode.` };
  }

  if (actions.includes(HOME_ACTION)) {
    return { valid: false, level: "error", title: "Home requires kinematic mode", detail: "The built-in Home step is available in kinematic mode." };
  }
  const types = actions.map((action) => action.type);
  if (types.includes("pick_place") && types.some((type) => type !== "pick_place")) {
    return { valid: false, level: "error", title: "QP mode conflict", detail: "Pick & Place is atomic and cannot be combined with other motion actions." };
  }
  const families = new Set(types
    .filter((type) => ["joint", "cartesian", "gripper"].includes(type))
    .map((type) => type === "joint" ? "joint" : "cartesian"));
  if (families.size > 1) {
    return { valid: false, level: "error", title: "QP mode conflict", detail: "Joint actions cannot be mixed with pose or end-effector actions in one sequence." };
  }
  const family = types.includes("pick_place")
    ? "Atomic Pick & Place"
    : families.has("joint") ? "Joint QP" : "Cartesian QP";
  return { valid: true, level: "ready", title: "QP-compatible sequence", detail: `${family} · ${actionSteps.length} motion action${actionSteps.length === 1 ? "" : "s"}.` };
}

function renderSequenceCompatibility() {
  const element = $("#sequence-compatibility");
  if (!element) return { valid: true };
  const result = sequenceCompatibility(appState.sequenceSteps);
  element.className = `compatibility-status span-2 ${result.level === "ready" ? "" : result.level}`.trim();
  $("strong", element).textContent = result.title;
  $("p", element).textContent = result.detail;
  $(".compatibility-icon", element).textContent = result.valid ? "✓" : result.level === "error" ? "!" : "i";
  $("#sequence-submit").disabled = !result.valid;
  return result;
}

function renderSequenceSteps() {
  const list = $("#sequence-step-list");
  if (!list) return;
  if (!appState.sequenceSteps.length) {
    list.innerHTML = '<div class="empty-state">Add actions or delays in execution order</div>';
    renderSequenceCompatibility();
    return;
  }
  list.innerHTML = appState.sequenceSteps.map((step, index) => {
    const action = step.type === "action"
      ? findSequenceAction(step.action_id)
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
  renderSequenceCompatibility();
}

async function loadActions() {
  appState.actions = normalizeList(await api("/api/actions"), "actions");
  renderActions();
  renderSequences();
}

function renderSequences() {
  const list = $("#sequences-list");
  $("#sequences-count").textContent = String(appState.sequences.length);
  if (!appState.sequences.length) {
    list.innerHTML = '<div class="empty-state">No sequences created</div>';
    return;
  }
  const activeId = String(appState.robot.sequence?.id ?? "");
  const sequenceRunning = motionIsRunning();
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
    const compatibility = sequenceCompatibility(steps);
    const running = sequenceRunning && String(sequence.id) === activeId;
    const modeSummary = appState.robot.backend === "mc_rtc"
      ? ` · ${compatibility.valid ? "QP ready" : "Needs edit"}`
      : "";
    return `<article class="resource-item${running ? " running" : ""}">
      <div class="resource-heading">
        <div class="resource-title">
          <strong>${escapeHtml(sequence.name || `Sequence ${sequence.id}`)}</strong>
          <p class="resource-meta">${steps.length} step${steps.length === 1 ? "" : "s"} · ${actionCount} action${actionCount === 1 ? "" : "s"}${delaySummary}${modeSummary}${running ? ' · <span class="resource-status">Running</span>' : ""}</p>
        </div>
        <div class="resource-actions">
          <button class="button primary" type="button" data-sequence-execute="${escapeHtml(sequence.id)}" data-motion-command ${sequenceRunning || !compatibility.valid ? "disabled" : ""} title="${compatibility.valid ? "Execute sequence" : escapeHtml(compatibility.detail)}">Execute</button>
          <button class="button secondary" type="button" data-sequence-edit="${escapeHtml(sequence.id)}">Edit</button>
          ${running ? `<button class="button secondary" type="button" data-sequence-cancel="${escapeHtml(sequence.id)}">Cancel</button>` : ""}
          <button class="button ghost-danger" type="button" data-sequence-delete="${escapeHtml(sequence.id)}">Delete</button>
        </div>
      </div>
    </article>`;
  }).join("");
}

function closeSequenceEditor() {
  const form = $("#sequence-form");
  form.reset();
  appState.sequenceSteps = [];
  appState.editingSequenceId = null;
  $("#sequence-submit").textContent = "Create sequence";
  $("#sequence-edit-cancel").hidden = true;
  $("#sequence-editor-title").textContent = "New sequence";
  form.hidden = true;
  $("#sequences-library").hidden = false;
  renderActionPicker();
}

function openSequenceEditor() {
  const form = $("#sequence-form");
  appState.sequenceSteps = [];
  appState.editingSequenceId = null;
  form.reset();
  $("#sequence-submit").textContent = "Create sequence";
  $("#sequence-edit-cancel").hidden = true;
  $("#sequence-editor-title").textContent = "New sequence";
  $("#sequences-library").hidden = true;
  form.hidden = false;
  renderActionPicker();
  window.setTimeout(() => form.elements.name.focus(), 0);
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
  $("#sequence-editor-title").textContent = "Edit sequence";
  $("#sequences-library").hidden = true;
  $("#sequence-form").hidden = false;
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
  const zones = appState.zones;
  if (!zones.length) {
    list.innerHTML = '<div class="empty-state">No restricted zones</div>';
    return;
  }
  list.innerHTML = zones.map((zone) => {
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
    if (zone.envelope && appState.robot.backend !== "mc_rtc") {
      dimensions += ` · Slowdown: ${formatNumber(zone.envelope.thickness_m * 100, 1)} cm · ${formatNumber(zone.envelope.speed_mps * 100, 1)} cm/s`;
    }
    const enabled = zone.enabled !== false;
    const actions = `<label class="zone-toggle${enabled ? " active" : ""}">
        <input type="checkbox" data-zone-toggle="${escapeHtml(zone.id)}" ${enabled ? "checked" : ""}>
        <span>${enabled ? "Active" : "Inactive"}</span>
      </label>
      <button class="button secondary" type="button" data-zone-edit="${escapeHtml(zone.id)}">Edit</button>
      <button class="button ghost-danger" type="button" data-zone-delete="${escapeHtml(zone.id)}">Delete</button>`;
    return `<article class="resource-item${String(appState.editingZoneId) === String(zone.id) ? " editing" : ""}">
      <div class="resource-heading">
        <div class="resource-title">
          <strong>${escapeHtml(zone.name || `Zone ${zone.id}`)}</strong>
          <p class="resource-meta">${shapeLabel} · Center ${formatNumber(center.x, 3)}, ${formatNumber(center.y, 3)}, ${formatNumber(center.z, 3)} m · ${dimensions}</p>
        </div>
        <div class="resource-actions">${actions}</div>
      </div>
    </article>`;
  }).join("");
}

function syncZoneEnvelopeControls() {
  const supported = appState.robot.backend !== "mc_rtc";
  const showOptions = supported && $("#zone-envelope-toggle").checked;
  $("#zone-envelope").hidden = !supported;
  $("#zone-envelope-options").hidden = !showOptions;
  $$("#zone-envelope-options input").forEach((input) => { input.disabled = !showOptions; });
}

function updateZoneEditorPresentation() {
  const status = $("#zone-editor-status");
  const cancel = $("#zone-cancel");
  const apply = $("#zone-apply");
  const save = $("#zone-save");
  if (!status || !cancel || !apply || !save) return;

  const editing = appState.editingZoneId !== null;
  if (appState.zonePreview && save.disabled) {
    status.textContent = "Preview the current values again before saving.";
  } else if (appState.zonePreview) {
    status.textContent = editing
      ? "Preview only; the saved zone is unchanged. Save to update it."
      : "Preview only; motion is not restricted. Save as inactive, then activate when ready.";
  } else if (editing) {
    status.textContent = "Edit the values, then preview the changes before saving.";
  } else {
    status.textContent = "Define a zone, then preview it.";
  }
  const warning = $("#zone-editor-warning");
  if (warning) {
    warning.textContent = appState.zonePreview?.warning || "";
    warning.hidden = !warning.textContent;
  }
  cancel.hidden = !editing && !appState.zonePreview;
  cancel.textContent = editing ? "Cancel edit" : "Discard preview";
  apply.textContent = editing ? "Preview changes" : "Preview zone";
  save.textContent = editing ? "Save changes" : "Save zone";
}

async function loadZones() {
  const [zones, preview] = await Promise.all([
    api("/api/zones"),
    api("/api/zones/preview"),
  ]);
  appState.zones = normalizeList(zones, "zones");
  appState.zonePreview = preview || null;
  renderZones();
  updateZoneEditorPresentation();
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
    const compatibility = sequenceCompatibility(appState.sequenceSteps);
    if (!compatibility.valid) {
      toast(compatibility.detail, "error");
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
      closeSequenceEditor();
      await loadSequences();
      toast(editingId ? "Sequence updated" : "Sequence created");
    }).catch(() => {});
  });

  $("#sequence-new-button").addEventListener("click", openSequenceEditor);
  $("#sequence-editor-back").addEventListener("click", closeSequenceEditor);
  $("#sequence-edit-cancel").addEventListener("click", closeSequenceEditor);

  const objectInputs = $$("[data-object-input]");
  const clearObjectDraft = () => {
    objectInputs.forEach((input) => { delete input.dataset.dirty; });
  };
  objectInputs.forEach((input) => {
    input.addEventListener("input", () => { input.dataset.dirty = "true"; });
  });
  $("#object-toggle").addEventListener("click", (event) => {
    const enabled = appState.robot.object?.enabled === false;
    withBusy(event.currentTarget, async () => {
      await api("/api/object", { method: "PATCH", body: { enabled } });
      clearObjectDraft();
      await refreshState({ silent: false });
      toast(enabled ? "Object activated" : "Object deactivated");
    }).catch(() => {});
  });

  $("#object-form").addEventListener("submit", (event) => {
    event.preventDefault();
    const form = event.currentTarget;
    const input = (axis) => $(`[data-object-input="${axis}"]`, form);
    const value = (axis) => input(axis).valueAsNumber;
    const orientationAxes = ["roll", "pitch", "yaw"];
    const rotationEdited = orientationAxes.some((axis) => input(axis).dataset.dirty);
    const quaternion = rotationEdited || !appState.robot.object?.quaternion
      ? eulerDegreesToQuaternion(...orientationAxes.map(value))
      : appState.robot.object.quaternion;
    withBusy($("button[type='submit']", form), async () => {
      await api("/api/object/pose", {
        method: "POST",
        body: {
          position: [value("x"), value("y"), value("z")],
          quaternion,
        },
      });
      clearObjectDraft();
      await refreshState({ silent: false });
      toast("Object pose applied");
    }).catch(() => {});
  });

  $("#object-reset").addEventListener("click", (event) => {
    withBusy(event.currentTarget, async () => {
      await api("/api/object/reset", { method: "POST" });
      clearObjectDraft();
      await refreshState({ silent: false });
      toast("Default object pose restored");
    }).catch(() => {});
  });

  const zoneForm = $("#zone-form");
  const zoneApply = $("#zone-apply");
  const zoneSave = $("#zone-save");
  const zoneCancel = $("#zone-cancel");
  const zonePayload = () => {
    const data = new FormData(zoneForm);
    const shape = data.get("shape");
    const body = {
      name: String(data.get("name") || "").trim(),
      shape,
      center: { x: readNumber(data.get("center_x")), y: readNumber(data.get("center_y")), z: readNumber(data.get("center_z")) },
      enabled: true,
    };
    if (appState.robot.backend !== "mc_rtc") {
      body.envelope = data.has("envelope_on") ? {
        thickness_m: Number(data.get("envelope_thickness")) / 100,
        speed_mps: Number(data.get("envelope_speed")) / 100,
      } : null;
    }
    if (shape === "box") {
      body.size = { x: readNumber(data.get("size_x")), y: readNumber(data.get("size_y")), z: readNumber(data.get("size_z")) };
    } else if (shape === "cylinder") {
      body.radius = readNumber(data.get("cylinder_radius"));
      body.height = readNumber(data.get("cylinder_height"));
    } else {
      body.radius = readNumber(data.get("sphere_radius"));
    }
    return body;
  };
  const zoneSignature = () => JSON.stringify(zonePayload());
  const markZoneDraftDirty = () => {
    zoneSave.disabled = !appState.zonePreview || zoneSignature() !== appState.zoneAppliedSignature;
    updateZoneEditorPresentation();
  };
  const updateZoneDimensionFields = () => {
    const shape = $("#zone-shape").value;
    $$('[data-zone-dimensions]').forEach((group) => {
      const active = group.dataset.zoneDimensions === shape;
      group.hidden = !active;
      $$('input', group).forEach((input) => { input.disabled = !active; });
    });
    syncZoneEnvelopeControls();
  };
  $("#zone-shape").addEventListener("change", () => {
    updateZoneDimensionFields();
    markZoneDraftDirty();
  });
  $("#zone-envelope-toggle").addEventListener("change", () => {
    updateZoneDimensionFields();
    markZoneDraftDirty();
  });
  updateZoneDimensionFields();
  zoneForm.addEventListener("input", markZoneDraftDirty);

  zoneApply.addEventListener("click", (event) => {
    if (!zoneForm.reportValidity()) return;
    withBusy(event.currentTarget, async () => {
      const body = zonePayload();
      appState.zonePreview = await api("/api/zones/preview", { method: "POST", body });
      appState.zoneAppliedSignature = JSON.stringify(body);
      markZoneDraftDirty();
      renderZones();
      toast("Preview updated");
    }).catch(() => {});
  });

  zoneCancel.addEventListener("click", (event) => {
    withBusy(event.currentTarget, async () => {
      if (appState.zonePreview) {
        await api("/api/zones/preview", { method: "DELETE" });
      }
      zoneForm.reset();
      updateZoneDimensionFields();
      appState.zonePreview = null;
      appState.zoneAppliedSignature = "";
      appState.editingZoneId = null;
      appState.editingZoneEnabled = false;
      zoneSave.disabled = true;
      renderZones();
      updateZoneEditorPresentation();
      toast("Zone editor cleared");
    }).catch(() => {});
  });

  zoneForm.addEventListener("submit", (event) => {
    event.preventDefault();
    if (!appState.zonePreview || zoneSignature() !== appState.zoneAppliedSignature) {
      toast("Preview the zone before saving it", "error");
      return;
    }
    withBusy(zoneSave, async () => {
      const editingId = appState.editingZoneId;
      await api(editingId ? `/api/zones/${encodeURIComponent(editingId)}` : "/api/zones", {
        method: editingId ? "PUT" : "POST",
        body: {
          ...zonePayload(),
          enabled: editingId ? appState.editingZoneEnabled : false,
        },
      });
      await api("/api/zones/preview", { method: "DELETE" });
      zoneForm.reset();
      updateZoneDimensionFields();
      appState.zonePreview = null;
      appState.zoneAppliedSignature = "";
      appState.editingZoneId = null;
      appState.editingZoneEnabled = false;
      zoneSave.disabled = true;
      await loadZones();
      toast(editingId ? "Zone updated" : "Zone saved as inactive");
    }).catch(() => {}).finally(markZoneDraftDirty);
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
      await refreshState();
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
      if (!window.confirm("Delete this action? Sequences that use it will also lose that step.")) return;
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
      await refreshState({ silent: false });
      renderSequences();
      toast("Sequence started");
    }).catch(() => {});
    if (edit) editSequence(edit.dataset.sequenceEdit);
    if (cancel) withBusy(cancel, async () => {
      await api("/api/cancel", { method: "POST" });
      toast("Motion cancelled");
    }).catch(() => {});
    if (remove) withBusy(remove, async () => {
      if (!window.confirm("Delete this sequence?")) return;
      if (String(appState.editingSequenceId) === String(remove.dataset.sequenceDelete)) {
        closeSequenceEditor();
      }
      await api(`/api/sequences/${encodeURIComponent(remove.dataset.sequenceDelete)}`, { method: "DELETE" });
      await loadSequences();
      toast("Sequence deleted");
    }).catch(() => {});
  });

  $("#zones-list").addEventListener("change", (event) => {
    const toggle = event.target.closest("[data-zone-toggle]");
    if (!toggle) return;
    const enabled = toggle.checked;
    toggle.disabled = true;
    api(`/api/zones/${encodeURIComponent(toggle.dataset.zoneToggle)}`, { method: "PATCH", body: { enabled } })
      .then(async (zone) => {
        if (String(appState.editingZoneId) === String(toggle.dataset.zoneToggle)) {
          appState.editingZoneEnabled = zone.enabled;
        }
        await loadZones();
        toast(enabled ? (zone.warning || "Zone activated") : "Zone deactivated");
      })
      .catch((error) => { toggle.checked = !toggle.checked; toast(error.message || "Unable to update zone", "error"); })
      .finally(() => { toggle.disabled = false; });
  });
  $("#zones-list").addEventListener("click", (event) => {
    const edit = event.target.closest("[data-zone-edit]");
    if (edit) withBusy(edit, async () => {
      const zone = appState.zones.find((item) => String(item.id) === String(edit.dataset.zoneEdit));
      if (!zone) return;
      if (appState.zonePreview) {
        await api("/api/zones/preview", { method: "DELETE" });
      }
      const center = vectorFrom(zone, "center");
      const size = vectorFrom(zone, "size");
      const form = $("#zone-form");
      form.elements.name.value = zone.name || "";
      form.elements.shape.value = zone.shape || "box";
      form.elements.center_x.value = center.x;
      form.elements.center_y.value = center.y;
      form.elements.center_z.value = center.z;
      form.elements.size_x.value = size.x ?? 0.1;
      form.elements.size_y.value = size.y ?? 0.1;
      form.elements.size_z.value = size.z ?? 0.1;
      form.elements.cylinder_radius.value = zone.shape === "cylinder" ? zone.radius : 0.1;
      form.elements.cylinder_height.value = zone.shape === "cylinder" ? zone.height : 0.2;
      form.elements.sphere_radius.value = zone.shape === "sphere" ? zone.radius : 0.1;
      form.elements.envelope_on.checked = Boolean(zone.envelope);
      form.elements.envelope_thickness.value = zone.envelope ? formatNumber(zone.envelope.thickness_m * 100, 1) : 10;
      form.elements.envelope_speed.value = zone.envelope ? formatNumber(zone.envelope.speed_mps * 100, 1) : 5;
      form.elements.shape.dispatchEvent(new Event("change", { bubbles: true }));
      appState.editingZoneId = String(zone.id);
      appState.editingZoneEnabled = zone.enabled !== false;
      appState.zonePreview = null;
      appState.zoneAppliedSignature = "";
      $("#zone-save").disabled = true;
      renderZones();
      updateZoneEditorPresentation();
      form.scrollIntoView({ behavior: "smooth", block: "start" });
    }).catch(() => {});
    const remove = event.target.closest("[data-zone-delete]");
    if (remove) withBusy(remove, async () => {
      if (!window.confirm("Delete this restricted zone?")) return;
      if (String(appState.editingZoneId) === String(remove.dataset.zoneDelete)) {
        if (appState.zonePreview) {
          await api("/api/zones/preview", { method: "DELETE" });
        }
        appState.editingZoneId = null;
        appState.editingZoneEnabled = false;
        appState.zonePreview = null;
        appState.zoneAppliedSignature = "";
        $("#zone-form").reset();
        $("#zone-shape").dispatchEvent(new Event("change", { bubbles: true }));
        $("#zone-save").disabled = true;
      }
      await api(`/api/zones/${encodeURIComponent(remove.dataset.zoneDelete)}`, { method: "DELETE" });
      await loadZones();
      toast("Zone deleted");
    }).catch(() => {});
  });
}

function setupGlobalCommands() {
  $("#home-button").addEventListener("click", (event) => withBusy(event.currentTarget, async () => {
    await api("/api/home", { method: "POST" });
    await refreshState({ silent: false });
    toast("Returning to home position");
  }).catch(() => {}));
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
  $("#cancel-motion-button").addEventListener("click", (event) => withBusy(event.currentTarget, async () => {
    await api("/api/cancel", { method: "POST" });
    await refreshState({ silent: false });
    renderSequences();
    toast("Sequence cancelled");
  }).catch(() => {}));
}

async function initialize() {
  buildJogControls();
  setupWorkspaceLayout();
  setupTabs();
  setupCamera();
  setupVision();
  setupCalibration();
  setupCodeLab();
  setupCodeLabIntegration();
  setupActionDraftControls();
  setupJointDial();
  setupActionEditor();
  setupResourceForms();
  setupResourceEvents();
  setupGlobalCommands();
  applyMode();
  renderRobotState();

  await Promise.allSettled([
    refreshState({ silent: false }),
    refreshPerception({ silent: false }),
    loadActions().catch((error) => { renderActions(); toast(`Actions: ${error.message}`, "error"); }),
    loadSequences().catch((error) => { renderSequences(); toast(`Sequences: ${error.message}`, "error"); }),
    loadZones().catch((error) => { renderZones(); toast(`Zones: ${error.message}`, "error"); }),
  ]);
  const pollState = async () => {
    await refreshState();
    appState.stateTimer = window.setTimeout(pollState, document.hidden ? 1000 : 150);
  };
  appState.stateTimer = window.setTimeout(pollState, 150);
  window.setInterval(() => { if (!document.hidden && appState.mode === "s2") refreshPerception(); }, 1000);
}

document.addEventListener("DOMContentLoaded", initialize);
