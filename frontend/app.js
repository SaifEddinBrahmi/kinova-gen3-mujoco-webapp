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
  editingStep: null,
  editingDelay: null,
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
  visionSequence: null,
  frozenFrame: null,
  graspScene: null,
  visionSubmitted: false,
  visionMessage: null,
  advancedLab: false,
  labOverlay: false,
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

function syncProgramLocks() {
  const running = motionIsRunning();
  for (const form of [$("#action-form"), $("#sequence-form")]) {
    form.inert = running || form.dataset.saving === "true";
  }
  // There is one shared action editor. Keep an in-progress step edit
  // intact even if the student visits the Actions library.
  for (const button of [$("#action-add-button"), $("#action-import-button")]) {
    button.disabled = running || !!appState.editingStep;
  }
}

function sequenceStepText(sequence) {
  if (!sequence.current_step) return "Sequence";
  const label = sequence.step_label ? " · " + sequence.step_label : "";
  return "Step " + sequence.current_step + "/" + sequence.total_steps + label;
}

function sequenceFailure(sequence) {
  return sequenceStepText(sequence) + " failed: " + (sequence.error || "The controller rejected the command");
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

  if (sequence.running && sequence.status === "waiting") {
    title = "Waiting for Next step";
    detail = sequenceStepText(sequence);
  } else if (sequence.running) {
    title = sequence.name || "Sequence running";
    const progress = sequence.total_steps
      ? `Step ${Math.max(1, Number(sequence.current_step || 1))}/${sequence.total_steps}${sequence.step_label ? " · " + sequence.step_label : ""}`
      : "Sequence in progress";
    detail = controllerStatus && !/^(READY|DISCONNECTED)$/i.test(controllerStatus)
      ? `${progress} · ${humanizeStatus(controllerStatus)}`
      : progress;
    appearance = "running";
  } else if (sequence.status === "failed") {
    title = sequenceStepText(sequence) + " failed";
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
    activeTab?.dataset.tab === "code-lab" && appState.advancedLab && !codeLabFinalStageSelected,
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
  const rawState = sequence.status === "waiting" ? "WAITING FOR NEXT STEP" : sequence.running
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
  syncProgramLocks();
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
  const current = gripper == null ? "—" : `${Math.round(gripper * 100)}%`;
  $("#gripper-summary").textContent = current;
  $("#gripper-state").textContent = `Current: ${current}${appState.robot.object_grasped ? " · Object secured" : ""}`;
  if ($("#action-form").hidden) {
    setGripperPercent(Math.round((appState.robot.gripper_target ?? gripper ?? 0) * 100));
  }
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
  if (appState.frozenFrame && appState.frozenFrame.info.calibration_source !== appState.calibration.active_source) {
    resumeVision();
  }
  renderRobotMeasurements(appState.frozenFrame?.info || appState.perception);
  renderGraspPose();
  syncVisionLab();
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
    const previousSource = appState.robot.calibration?.active_source;
    appState.robot = state;
    const sequence = appState.robot.sequence || {};
    const sequenceSignature = JSON.stringify([
      sequence.id, sequence.status, sequence.running, sequence.current_step, sequence.total_steps,
      sequence.step_label, sequence.step_token, sequence.error,
    ]);
    if (sequence.running) {
      appState.lastSequenceNotice = null;
    } else if (sequence.status === "failed" && sequence.error
               && appState.lastSequenceNotice !== sequenceSignature) {
      appState.lastSequenceNotice = sequenceSignature;
      toast(sequenceFailure(sequence), "error");
    }
    renderRobotState();
    if (previousSource !== state.calibration?.active_source) refreshCodeLabCalibration();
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

  const groups = [
    { title: "Position (mm)", axes: ["X", "Y", "Z"] },
    { title: "Orientation (°)", axes: ["Roll", "Pitch", "Yaw"] },
  ];
  $("#cartesian-list").innerHTML = groups.map(({ title, axes }) => `
    <fieldset class="pose-group">
      <legend>${title}</legend>
      ${axes.map((label) => {
        const axis = label.toLowerCase();
        return `<div class="axis-row">
          <label class="axis-label" for="pose-${axis}">${label}</label>
          <div class="pose-value"><input id="pose-${axis}" type="number" step="any" data-axis-input="${axis}" aria-label="${label} target"></div>
          <button class="button secondary step-button" type="button" aria-label="Decrease ${label}" data-axis="${axis}" data-direction="-1">−</button>
          <button class="button secondary step-button" type="button" aria-label="Increase ${label}" data-axis="${axis}" data-direction="1">+</button>
        </div>`;
      }).join("")}
    </fieldset>`).join("");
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
      tab.dataset.tab === "code-lab" && appState.advancedLab && !codeLabFinalStageSelected,
    );
    updateBaseAxesControls();
  };
  tabs.forEach((tab, index) => {
    tab.addEventListener("click", () => {
      if (appState.mode === "s1" && tab.dataset.mode === "s2") return;
      const previous = $(".tab.active")?.dataset.tab;
      if (previous === "code-lab" && tab.dataset.tab !== previous) leaveVisionLab();
      if (previous === "vision" && tab.dataset.tab !== previous) resumeVision();
      if (previous === "calibration" && tab.dataset.tab !== previous) leaveCalibration();
      activate(tab);
      if (["actions", "sequences"].includes(tab.dataset.tab)) setCameraView("workspace");
      else if (appState.cameraView === "workspace") appState.refreshFrame?.();
      if (tab.dataset.tab === "vision") {
        setCameraView("detection");
        renderGraspPose();
      }
      if (tab.dataset.tab === "code-lab") openVisionLab();
      if (tab.dataset.tab === "calibration") {
        $(".tab-panels").scrollTop = 0;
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
      nextTab.click();
    });
  });
  const initial = tabs.find((tab) => tab.dataset.tab === window.location.hash.slice(1));
  if (initial && !initial.hidden) initial.click();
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
    subtitle: "Colour image",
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
    subtitle: "White: selected pixels · Black: background",
    endpoint: "/api/perception/mask.png",
    alt: "Binary OpenCV segmentation mask",
  },
  detection: {
    title: "Object detection",
    subtitle: "Choose which markings to show",
    endpoint: "/api/perception/detection.json",
    alt: "Teaching object with optional detection markings",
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
  $("#trajectory-control").hidden = !visionPreviewVisible();
}

function visionWorkspaceActive() {
  if (!appState.visionTarget || appState.mode !== "s2" || appState.cameraView !== "workspace") return false;
  const sequence = appState.robot.sequence;
  if (sequence?.running && sequence.id !== appState.visionSequence?.id) return false;
  const tab = $(".tab.active")?.dataset.tab;
  return (tab === "code-lab" && !$("#vision-challenge").hidden) ||
    (tab === "sequences" && Boolean(appState.visionSequence));
}

function visionPreviewVisible() {
  return visionWorkspaceActive() && appState.robot.vision_preview_id === appState.visionTarget.id &&
    !appState.robot.sequence?.running;
}

function cameraEndpoint() {
  if (appState.mode === "s2" && appState.cameraView === "workspace") {
    if (appState.labOverlay) return shouldShowBaseAxes() ? "/api/frame/lab-axes.jpg" : "/api/frame/lab.jpg";
    if (visionWorkspaceActive()) {
      const view = visionPreviewVisible() && $("#trajectory-toggle").checked ? "trajectory" : "poses";
      return "/api/frame/" + view + (shouldShowBaseAxes() ? "-axes.jpg" : ".jpg");
    }
    return shouldShowBaseAxes() ? "/api/frame/camera-axes.jpg" : "/api/frame/camera.jpg";
  }
  if (appState.cameraView === "rgb" && appState.charucoOverlay) {
    return "/api/calibration/overlay.jpg";
  }
  if (appState.cameraView === "rgb" && appState.calibration.target_preview && $(".tab.active")?.dataset.tab === "calibration") {
    return "/api/calibration/target.jpg";
  }
  if (shouldShowBaseAxes()) return "/api/frame/axes.jpg";
  return cameraViews[appState.cameraView].endpoint;
}

function setCameraView(view) {
  if (!cameraViews[view]) return;
  if (appState.mode === "s1" && view !== "workspace") view = "workspace";
  appState.cameraView = view;
  $("#detection-controls").hidden = view !== "detection";
  if (view !== "detection") $("#detection-overlay").setAttribute("hidden", "");
  if (view === "workspace" && appState.frozenFrame) resumeVision();
  $("#depth-scale").hidden = view !== "depth";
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
  if (overlayControls) overlayControls.hidden = view !== "rgb" || Boolean(appState.frozenFrame) || $("#panel-calibration").hidden;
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

function renderDetectionOverlay(info) {
  const overlay = $("#detection-overlay");
  const visible = info?.detected && info.bounding_box && info.pixel && info.contour?.length;
  overlay.toggleAttribute("hidden", !visible);
  if (!visible) return;
  // Match the sensor's pixel coordinates and the image's object-fit: contain.
  overlay.setAttribute("viewBox", `0 0 ${info.image_size.width} ${info.image_size.height}`);
  const box = $("#detection-box");
  for (const key of ["x", "y", "width", "height"]) {
    box.setAttribute(key, info.bounding_box[key]);
  }
  $("#detection-contour").setAttribute("points", info.contour.map(point => point.join(",")).join(" "));
  $("#detection-centroid").setAttribute("transform", `translate(${info.pixel.u} ${info.pixel.v})`);
}

function setupCamera() {
  const image = $("#live-frame");
  const frame = $("#camera-frame");
  const error = $("#camera-error");
  let pending = null, timer, dirty = false;
  const finished = (failed) => {
    const request = pending;
    if (!request) return;
    pending = null;
    const current = request.view === appState.cameraView && request.frozen === appState.frozenFrame;
    if (current) {
      error.hidden = !failed;
      if (failed) {
        error.textContent = request.view === "workspace"
          ? "Workspace render unavailable" : "Virtual sensor output unavailable";
      }
      if (request.view === "detection") {
        const info = failed ? null : request.info;
        renderDetectionOverlay(info);
        if (!request.frozen) {
          appState.perception = info || {};
          renderPerception();
        }
      }
      if (request.frozen && !dirty) return;
    }
    const period = failed ? 500 : workspaceFramePeriod();
    timer = window.setTimeout(refresh, dirty || !current ? 0 : Math.max(0, period - (performance.now() - request.started)));
  };
  const refresh = async () => {
    window.clearTimeout(timer);
    if (pending) { dirty = true; return; }
    dirty = false;
    const view = appState.cameraView;
    const frozen = appState.frozenFrame;
    const request = {view, frozen, started:performance.now()};
    pending = request;
    let url = `${cameraEndpoint()}?t=${Date.now()}`;
    if (view === "detection") {
      // The image and its geometry must come from the same observation.
      // Overlay switches never request a new frame or modify the detector.
      try {
        const sample = frozen || await api(url);
        if (view !== appState.cameraView || frozen !== appState.frozenFrame) return finished(false);
        request.info = sample.info;
        url = "data:image/jpeg;base64," + (frozen ? sample.frames.rgb : sample.rgb);
      } catch {
        return finished(true);
      }
    } else if (frozen?.frames[view]) {
      url = "data:image/" + (view === "mask" ? "png" : "jpeg") + ";base64," + frozen.frames[view];
    }
    if (image.src === url && image.complete && image.naturalWidth) return finished(false);
    image.src = url;
  };
  appState.refreshFrame = refresh;
  $("#trajectory-toggle").addEventListener("change", refresh);
  $("#base-axes-toggle").addEventListener("change", (event) => {
    appState.baseAxesEnabled = event.target.checked;
    updateBaseAxesControls();
    refresh();
  });
  for (const input of $$("#detection-controls input")) {
    const layer = document.getElementById(input.getAttribute("aria-controls"));
    const sync = () => layer.toggleAttribute("hidden", !input.checked);
    input.addEventListener("change", sync);
    sync();
  }
  image.addEventListener("load", () => finished(false));
  image.addEventListener("error", () => finished(true));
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
  const perception = appState.frozenFrame?.info || appState.perception || {};
  renderGraspPose();
  renderRobotMeasurements(perception);
  const detected = Boolean(perception.detected);
  const ready = Boolean(perception.ready);
  const status = $("#vision-status");
  status.hidden = !appState.robot.object?.enabled;
  const label = detected ? "Detected" : ready ? "Not detected" : "Unavailable";
  if (status.textContent !== label) {
    status.className = `vision-status ${detected ? "detected" : ready ? "missing" : "waiting"}`;
    status.innerHTML = `<span class="status-dot ${detected ? "running" : ready ? "paused" : "error"}" aria-hidden="true"></span>${label}`;
  }

  const pixel = perception.pixel || {};
  const cameraPoint = perception.camera_point_m || [];
  const intrinsics = perception.intrinsics || {};
  $("#vision-pixel-u").textContent = detected ? `${formatNumber(pixel.u, 0)} px` : "-- px";
  $("#vision-pixel-v").textContent = detected ? `${formatNumber(pixel.v, 0)} px` : "-- px";
  $("#vision-depth").textContent = detected ? `${formatNumber(perception.depth_m, 3)} m` : "-- m";
  ["x", "y", "z"].forEach((axis, index) => {
    $(`#vision-camera-${axis}`).textContent = detected ? `${formatNumber(cameraPoint[index], 3)} m` : "-- m";
  });
  ["fx", "fy", "cx", "cy"].forEach((key) => {
    $(`#vision-${key}`).textContent = formatNumber(intrinsics[key], 1);
  });
}

async function refreshPerception({ silent = true } = {}) {
  if (appState.frozenFrame || appState.mode === "s1" || appState.cameraView === "detection") return;
  try {
    const info = await api("/api/perception");
    if (appState.frozenFrame || appState.cameraView === "detection") return;
    appState.perception = info;
    renderPerception();
  } catch (error) {
    appState.perception = { ready: false, detected: false, error: error.message };
    renderPerception();
    if (!silent) toast(error.message || "Unable to load perception state", "error");
  }
}

function renderCalibration() {
  const state = appState.calibration || {};
  const route = state.route || {};
  const samples = Array.isArray(state.samples) ? state.samples : [];
  const candidate = route.candidate;
  const complete = samples.length >= route.target;
  const pending = !!candidate && !state.readiness?.already_captured && !complete;
  const detectionFailed = pending && state.status === "detection_failed";
  const captureReady = pending && !detectionFailed && state.readiness?.capture_ready === true;
  const busy = motionIsRunning() || appState.robot.motion_active || state.status === "moving";
  const returning = state.home === "returning";
  const homeProblem = ["blocked", "interrupted"].includes(state.home);
  const status = {candidate:"Target", captured:"Saved", detection_failed:"Not detected",
    ready_to_capture:"Ready to capture", validation_failed:"Check result", reference_restored:"Reference active"}[state.status]
    || String(state.status || "ready").replaceAll("_", " ");
  const badge = $("#calibration-status-badge");
  if (badge) badge.textContent = status.replace(/\b\w/g, (letter) => letter.toUpperCase());
  const count = $("#calibration-sample-count");
  if (count) count.textContent = `${samples.length} / ${route.target ?? "—"}`;
  $("#calibration-position").textContent = candidate ? `Pose ${candidate.number} / ${route.total}` : "";
  if (route.minimum) $("#calibration-requirements").textContent = samples.length < route.minimum
    ? `At least ${route.minimum} images needed.` : state.estimate ? "Check the result." : "Ready to compute.";
  renderCaptureReview(state, samples);
  $("#calibration-candidate-text").textContent = complete ? "All images saved." : route.exhausted
    ? "Revisit skipped poses." : detectionFailed ? "Try the next pose."
    : captureReady ? "Target reached." : pending ? "Align with the orange outline." : "Show the orange target.";
  const move = $("#calibration-move");
  const next = $("#calibration-next");
  const skip = $("#calibration-skip");
  const capture = $("#calibration-capture");
  const captureStatus = $("#calibration-capture-status");
  const compute = $("#calibration-compute");
  const validate = $("#calibration-validate");
  const apply = $("#calibration-apply");
  const reference = $("#calibration-restore");
  reference.hidden = state.active_source === "reference";
  reference.disabled = busy || returning || !!captureDemo || !route.target;
  move.disabled = busy || !pending || homeProblem;
  next.hidden = pending;
  next.textContent = route.exhausted ? "Revisit skipped poses" : "Show next pose";
  next.disabled = complete || busy || homeProblem;
  skip.hidden = !pending;
  skip.disabled = !pending || busy || homeProblem;
  if (capture) {
    capture.disabled = busy || homeProblem || !captureReady;
    capture.classList.toggle("ready", captureReady);
  }
  if (captureStatus) {
    captureStatus.textContent = returning ? "Returning home…"
      : complete || route.exhausted || state.readiness?.already_captured ? "Saved."
      : detectionFailed ? (captureDemo ? "Checking detection…" : "Not detected. Select Skip pose.")
      : captureReady ? "Green outline: ready."
      : "Wait for the green outline.";
  }
  if (compute) compute.disabled = !route.minimum || samples.length < route.minimum || busy || homeProblem;
  if (validate) validate.disabled = !state.estimate;
  if (apply) {
    apply.hidden = !state.validation || state.status === "applied";
    apply.disabled = state.validation?.accepted !== true;
  }
  for (const button of [move, next, skip, capture, compute, validate, apply]) {
    if (button && (captureDemo || returning || !route.target || button.dataset.pending)) button.disabled = true;
  }
  const suggested = detectionFailed ? skip : state.status === "computed" ? validate
    : complete && !state.estimate ? compute : captureReady ? capture : pending ? move : next;
  for (const button of [next, skip, move, capture, compute, validate]) {
    if (!button) continue;
    const active = button === suggested && !button.disabled;
    button.classList.toggle("primary", active);
    button.classList.toggle("secondary", !active);
  }
  const detectionStatus = $("#calibration-detection-status");
  if (detectionStatus) {
    const detection = state.detection || {};
    detectionStatus.className = `calibration-detection-status ${captureReady ? "ready" : "waiting"}`;
    $("strong", detectionStatus).textContent = captureReady ? "Ready to capture" : "Camera detection";
    $("span:last-child", detectionStatus).textContent = `${Number(detection.markers || 0)} markers · ${Number(detection.corners || 0)} corners detected`;
  }
  const rgbSummary = $("#rgb-charuco-summary");
  if (rgbSummary) {
    const detection = state.detection || {};
    rgbSummary.textContent = appState.charucoOverlay
      ? `${detection.ready === true ? "Ready" : "Waiting"} · ${Number(detection.markers || 0)} markers · ${Number(detection.corners || 0)} corners`
      : "Calibration markers are hidden.";
  }
  const validation = $("#calibration-validation");
  if (validation) {
    const result = state.validation;
    validation.hidden = !result;
    validation.textContent = result ? `Error: ${result.translation_error_mm} mm · ${result.rotation_error_deg}°` : "";
  }
  // The step cards cover normal progress. Reserve a separate message for
  // a decision or a problem that the student needs to act on.
  let message = "";
  let level = "warning";
  if (homeProblem) message = "Return home " + state.home + ". Check the workspace and retry.";
  else if (state.mode === "virtual" && !route.target) message = "Restart the simulator to load calibration poses.";
  else if (detectionFailed) {
    const corners = state.detection?.corners;
    const minimum = state.board?.minimum_corners;
    message = corners < minimum ? `${corners} corners detected. At least ${minimum} are needed.`
      : "The camera cannot locate the board. No image saved.";
  } else if (state.status === "route_exhausted") {
    message = samples.length >= route.minimum ? "Compute now or revisit skipped poses." : "Revisit skipped poses to collect more images.";
  } else if (state.status === "validation_failed") {
    level = "error";
    message = "Outside tolerance (2 mm, 0.5°). " + (complete ? "Review the images and reset the exercise." : "Collect more poses.");
  } else if (state.status === "validated") {
    level = "success";
    message = "Calibration accepted. Apply the result to use it in Vision.";
  } else if (state.status === "applied" || state.status === "reference_restored") {
    level = "success";
    message = state.status === "applied" ? "Calibration applied. Open Vision." : "Reference calibration active. Open Vision.";
  }
  const feedback = $("#calibration-feedback");
  feedback.hidden = !message;
  feedback.className = "calibration-feedback " + level;
  if (feedback.textContent !== message) feedback.textContent = message;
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
  setupReferenceCalibration();
  const actions = {
    "#calibration-reset": ["/api/calibration/reset", "Calibration exercise reset"],
    "#calibration-next": ["/api/calibration/next", "Next calibration pose selected"],
    "#calibration-skip": ["/api/calibration/skip", "Pose skipped"],
    "#calibration-move": ["/api/calibration/move", "Moving to calibration pose"],
    "#calibration-capture": ["/api/calibration/capture", "Observation captured"],
    "#calibration-compute": ["/api/calibration/compute", "Calibration computed"],
    "#calibration-validate": ["/api/calibration/validate", "Calibration validated"],
    "#calibration-apply": ["/api/calibration/apply", "Simulated calibration applied"],
  };
  Object.entries(actions).forEach(([selector, [endpoint, message]]) => {
    const button = $(selector);
    if (!button) return;
    button.addEventListener("click", () => withBusy(button, async () => {
      if (selector === "#calibration-next" || selector === "#calibration-skip") showCalibrationCamera();
      appState.calibration = await api(endpoint, calibrationRequest(endpoint.split("/").pop()));
      renderCalibration();
      appState.refreshFrame?.();
      await refreshState();
      if (selector === "#calibration-validate" && !appState.calibration.validation?.accepted) {
        toast("Calibration outside tolerance", "error");
      } else toast(message);
    }).catch(() => {}).finally(renderCalibration));
  });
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
  const { speed_scale: scale, full_scale_speed_estimate_mps: fullSpeed } = appState.robot;
  const available = appState.robot.backend !== "mc_rtc" && Number.isFinite(scale);
  slider.disabled = !available || motionIsRunning() || slider.dataset.pending === "true";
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

function setGripperPercent(percent) {
  $("#gripper-input").value = String(percent);
  $("#gripper-slider").value = String(percent);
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
    setGripperPercent(button.dataset.gripper);
  }));
  $("#gripper-input").addEventListener("input", (event) => {
    if (event.target.value !== "" && event.target.validity.valid) {
      $("#gripper-slider").value = event.target.value;
    }
  });
  $("#gripper-slider").addEventListener("input", (event) => {
    $("#gripper-input").value = event.target.value;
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

function pickPlaceIsAvailable() {
  return appState.robot.backend === "mc_rtc";
}

function visibleActions() {
  return appState.actions.filter(
    (action) => pickPlaceIsAvailable() || action.type !== "pick_place",
  );
}

function syncActionTypeAvailability() {
  const available = pickPlaceIsAvailable();
  $$('[data-mc-rtc-only]').forEach((element) => {
    element.hidden = !available;
    element.disabled = !available;
  });
  if (!available && appState.actionType === "pick_place") {
    appState.actionType = "all";
    const filter = $("#action-type-filter");
    if (filter) filter.value = "all";
  }
  const form = $("#action-form");
  if (!available && form && !form.hidden && form.elements.type.value === "pick_place") {
    closeActionEditor();
  }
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
  const disabled = motionDisabled || !compatibility.valid;
  return `<article class="action-card${disabled ? " motion-disabled" : ""}" data-action-type="${escapeHtml(action.type)}">
    <div class="action-card-icon" aria-hidden="true">${action.type === "cartesian" ? "XYZ" : action.type === "gripper" ? "EE" : action.type === "pick_place" ? "PP" : "∠"}</div>
    <div class="action-card-copy">
      <strong class="action-card-name">${escapeHtml(actionLabel(action))}</strong>
      <span class="action-card-type">${escapeHtml(actionTypeLabel(action))}</span>
      ${compatibility.valid ? "" : `<p class="action-card-detail">${escapeHtml(compatibility.detail)}</p>`}
    </div>
    <button class="action-card-control play" type="button" data-action-execute="${escapeHtml(action.id)}" data-motion-command aria-label="Execute ${escapeHtml(actionLabel(action))}" title="${compatibility.valid ? "Execute" : escapeHtml(compatibility.detail)}" ${disabled ? "disabled" : ""}>▶</button>
    <button class="action-card-control" type="button" data-action-menu="${escapeHtml(action.id)}" aria-label="Options for ${escapeHtml(actionLabel(action))}" title="More options" ${builtin || motionDisabled || appState.editingStep ? "disabled" : ""}>⋮</button>
    ${builtin ? "" : `<div class="action-card-menu" data-action-menu-panel="${escapeHtml(action.id)}" hidden>
      <button type="button" data-action-edit="${escapeHtml(action.id)}">Edit action</button>
      <button type="button" data-action-copy="${escapeHtml(action.id)}">Copy action</button>
      <button type="button" data-action-delete="${escapeHtml(action.id)}">Delete action</button>
    </div>`}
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
    const percent = draftValue(input);
    const saved = appState.editingAction?.gripper;
    payload.gripper = Number.isFinite(saved) && unchanged(input, percent) ? saved : percent / 100;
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
  syncActionTypeAvailability();
  const availableActions = visibleActions();
  const actions = [home, ...availableActions].filter((action) => {
    const typeMatch = appState.actionType === "all" || action.type === appState.actionType;
    const textMatch = !query || `${actionLabel(action)} ${actionTypeLabel(action)}`.toLowerCase().includes(query);
    return typeMatch && textMatch;
  });
  $("#actions-count").textContent = String(availableActions.length + 1);
  list.innerHTML = actions.length
    ? actions.map(actionCard).join("")
    : '<div class="empty-state">No actions match this filter</div>';
  renderActionPicker();
}

function openActionEditor(type) {
  if (type === "pick_place" && !pickPlaceIsAvailable()) {
    toast("Pick & Place is available only in mc_rtc QP mode", "error");
    return;
  }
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
    ? "New End Effector"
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
  $("#action-editor-kind").hidden = true;
  $("#action-editor-title").textContent = title;
  $("#action-joint-editor").hidden = type !== "joint";
  $("#action-pose-editor").hidden = !cartesian;
  $("#action-gripper-editor").hidden = !gripperOnly;
  $("#action-pick-place-editor").hidden = !pickPlace;
  $("#action-editor-preview").hidden = pickPlace;
  $("#actions-library").hidden = !appState.editingStep;
  $("#action-editor-save").textContent = "Save action";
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
  $("#action-editor-save").textContent = "Save changes";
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
    setGripperPercent(Math.round(readNumber(action.gripper, 0) * 100));
  }
  appState.actionEditBaseline = new Map(
    $$('input[type="number"]', form).map((input) => [input, input.valueAsNumber]),
  );
  window.setTimeout(() => form.elements.name.focus(), 0);
}

function closeActionEditor() {
  const form = $("#action-form");
  const step = appState.editingStep;
  form.hidden = true;
  $("#actions-library").hidden = false;
  form.elements.name.value = "";
  appState.editingActionId = null;
  appState.editingAction = null;
  appState.actionEditBaseline = null;
  $("#action-editor-save").textContent = "Save action";
  $("#action-editor-preview").hidden = false;
  if (step) {
    appState.editingStep = null;
    $("#panel-actions").append(form);
    $("#step-action-note").hidden = true;
    $("#action-editor-copy").hidden = true;
    $("#action-editor-cancel").setAttribute("aria-label", "Back to actions");
    $("#sequence-form").hidden = false;
    renderActions();
    syncProgramLocks();
    if ($("#panel-sequences").hidden) $("#tab-sequences").click();
    $(".tab-panels").scrollTop = step.panelTop;
    $("#sequence-step-list").scrollTop = step.listTop;
    const edit = $(`[data-edit-step="${CSS.escape(step.key)}"]`);
    edit?.focus({preventScroll: true});
    edit?.scrollIntoView({block: "nearest"});
  }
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
    ? visibleActions()
    : [HOME_ACTION, ...visibleActions()];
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

function sequenceSteps(sequence) {
  return sequence.steps || (sequence.action_ids || sequence.actions || []).map(
    action_id => ({type: "action", action_id}),
  );
}

function actionUseCount(actionId) {
  const count = steps => steps.filter(step => step.type === "action" && step.action_id === actionId).length;
  // Count this draft instead of counting both it and its saved version.
  return appState.sequences.reduce((uses, sequence) =>
    String(sequence.id) === appState.editingSequenceId ? uses : uses + count(sequenceSteps(sequence)),
    count(appState.sequenceSteps));
}

function editSequenceAction(step, index) {
  const action = findSequenceAction(step.action_id);
  if (!action || action === HOME_ACTION || !actionCompatibility(action).valid || motionIsRunning()) return;
  const form = $("#action-form");
  if (!form.hidden) {
    toast("Save or cancel the open draft in Actions first.", "error");
    return;
  }
  // Reuse the full editor (including Test motion) without resetting the
  // sequence form, its unsaved order, or the library's action filters.
  appState.editingStep = {
    key: step.key, listTop: $("#sequence-step-list").scrollTop,
    panelTop: $(".tab-panels").scrollTop,
  };
  $("#sequence-form").hidden = true;
  $("#panel-sequences").append(form);
  editAction(action.id);
  const uses = actionUseCount(action.id);
  const note = $("#step-action-note");
  note.hidden = false;
  note.textContent = (uses > 1 ? `Shared action · used in ${uses} steps. ` : "") +
    "“Update” changes the action everywhere it’s used. “Save as copy” changes only this step in your draft.";
  $("#action-editor-kind").hidden = false;
  $("#action-editor-kind").textContent = `Sequence · Step ${index + 1}`;
  $("#action-editor-cancel").setAttribute("aria-label", "Back to sequence");
  $("#action-editor-save").textContent = "Update";
  $("#action-editor-copy").hidden = false;
  $(".tab-panels").scrollTop = 0;
  renderActions();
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
    if (appState.editingDelay?.key === step.key) {
      return `<div class="sequence-step-item editing-delay">
        <span class="sequence-step-number">${index + 1}</span>
        <label><input type="number" data-delay-input min="0.1" max="300" step="any"
          value="${escapeHtml(appState.editingDelay.value)}" aria-label="Step ${index + 1} delay in seconds" required> s</label>
        <button class="button primary step-edit" type="button" data-delay-apply>Apply</button>
        <button class="button secondary step-edit" type="button" data-delay-cancel>Cancel</button>
      </div>`;
    }
    const action = step.type === "action"
      ? findSequenceAction(step.action_id)
      : null;
    const label = step.type === "delay"
      ? `Delay ${step.seconds} s`
      : action ? actionLabel(action) : "Missing action";
    const detail = step.type === "delay" ? "Wait" : action ? actionTypeLabel(action) : "Action";
    const editable = step.type === "delay" || (action && action !== HOME_ACTION && actionCompatibility(action).valid);
    return `<div class="sequence-step-item">
      <span class="sequence-step-number">${index + 1}</span>
      <div><strong>${escapeHtml(label)}</strong><span>${escapeHtml(detail)}</span></div>
      ${editable ? `<button class="button secondary step-edit" type="button" data-edit-step="${escapeHtml(step.key)}"
        aria-label="Edit step ${index + 1}: ${escapeHtml(label)}" ${motionIsRunning() || appState.editingDelay ? "disabled" : ""}>Edit</button>` : '<span aria-hidden="true"></span>'}
      <button class="button secondary picker-order" type="button" data-sequence-step="${escapeHtml(step.key)}" data-step-direction="-1" aria-label="Move step up" ${index === 0 ? "disabled" : ""}>↑</button>
      <button class="button secondary picker-order" type="button" data-sequence-step="${escapeHtml(step.key)}" data-step-direction="1" aria-label="Move step down" ${index === appState.sequenceSteps.length - 1 ? "disabled" : ""}>↓</button>
      <button class="button ghost-danger picker-order" type="button" data-remove-sequence-step="${escapeHtml(step.key)}" aria-label="Remove step">×</button>
    </div>`;
  }).join("");
  renderSequenceCompatibility();
}

function finishDelayEdit(apply) {
  const draft = appState.editingDelay;
  if (!draft) return true;
  if (apply) {
    const input = $("[data-delay-input]");
    if (!input.reportValidity()) return false;
    const step = appState.sequenceSteps.find(item => item.key === draft.key);
    step.seconds = input.valueAsNumber;
  }
  appState.editingDelay = null;
  renderSequenceSteps();
  $(`[data-edit-step="${CSS.escape(draft.key)}"]`)?.focus({preventScroll:true});
  return true;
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
  const status = appState.robot.sequence || {};
  const activeId = String(status.id ?? "");
  const sequenceRunning = motionIsRunning();
  if (sequenceRunning) $("#sequence-step-mode").checked = !!status.step_by_step;
  const current = appState.visionSequence?.id;
  const ordered = current ? [...appState.sequences].sort((a,b) => Number(b.id === current) - Number(a.id === current)) : appState.sequences;
  list.innerHTML = ordered.map((sequence) => {
    const steps = sequenceSteps(sequence);
    const delaySeconds = steps
      .filter((step) => step.type === "delay")
      .reduce((total, step) => total + Number(step.seconds || 0), 0);
    const delaySummary = delaySeconds > 0 ? ` · ${Number(delaySeconds.toFixed(3))} s delay` : "";
    const compatibility = sequenceCompatibility(steps);
    const running = sequenceRunning && String(sequence.id) === activeId;
    const waiting = running && status.status === "waiting" && status.step_token;
    const failed = !sequenceRunning && status.status === "failed" && String(sequence.id) === activeId;
    const id = escapeHtml(sequence.id);
    const progress = running ? (waiting ? "Next: " : "") + sequenceStepText(status) : "";
    const modeSummary = appState.robot.backend === "mc_rtc"
      ? ` · ${compatibility.valid ? "QP ready" : "Needs edit"}`
      : "";
    return `<article class="resource-item${running ? " running" : ""}">
      <div class="resource-heading">
        <div class="resource-title">
          <strong>${escapeHtml(sequence.name || `Sequence ${sequence.id}`)}</strong>
          <p class="resource-meta">${steps.length} step${steps.length === 1 ? "" : "s"}${delaySummary}${modeSummary}</p>
          ${running ? `<p class="resource-meta resource-status">${escapeHtml(progress)}</p>` : ""}
        </div>
        <div class="resource-actions">
          ${running ? `
            ${status.step_by_step ? `<button class="button primary" type="button" data-sequence-next="${id}" data-step-token="${escapeHtml(status.step_token || "")}" ${waiting ? "" : "disabled"}>Next step</button>` : ""}
            <button class="button secondary" type="button" data-sequence-cancel="${id}">Cancel</button>
          ` : `
            <button class="button primary" type="button" data-sequence-execute="${id}" data-motion-command ${sequenceRunning || !compatibility.valid ? "disabled" : ""} title="${compatibility.valid ? "Execute sequence" : escapeHtml(compatibility.detail)}">Execute</button>
            <button class="button secondary" type="button" data-sequence-edit="${id}" ${sequenceRunning ? "disabled" : ""}>Edit</button>
            <button class="button secondary" type="button" data-sequence-copy="${id}" title="Duplicate sequence and its actions" ${sequenceRunning ? "disabled" : ""}>Duplicate</button>
            <button class="button ghost-danger" type="button" data-sequence-delete="${id}" ${sequenceRunning ? "disabled" : ""}>Delete</button>
          `}
        </div>
      </div>
      ${failed ? `<p class="sequence-failure"><strong>${escapeHtml(sequenceStepText(status))} failed</strong>${escapeHtml(status.error || "The controller rejected the command")}</p>` : ""}
    </article>`;
  }).join("");
}

function closeSequenceEditor() {
  const form = $("#sequence-form");
  appState.editingDelay = null;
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
  const steps = sequenceSteps(sequence);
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
  const expanded = new Set($$("details[open]", list).map(item => item.dataset.zoneDetails));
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
    let slowdown = "";
    if (zone.envelope && appState.robot.backend !== "mc_rtc") {
      slowdown = `<p class="resource-meta">Slowdown: ${formatNumber(zone.envelope.thickness_m * 100, 1)} cm · ${formatNumber(zone.envelope.speed_mps * 100, 1)} cm/s</p>`;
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
          <p class="resource-meta">${shapeLabel}</p>
        </div>
        <div class="resource-actions">${actions}</div>
      </div>
      <details class="zone-details" data-zone-details="${escapeHtml(zone.id)}" ${expanded.has(String(zone.id)) ? "open" : ""}>
        <summary>Details</summary>
        <p class="resource-meta">Center (X, Y, Z): ${formatNumber(center.x, 3)}, ${formatNumber(center.y, 3)}, ${formatNumber(center.z, 3)} m</p>
        <p class="resource-meta">${dimensions}</p>
        ${slowdown}
      </details>
    </article>`;
  }).join("");
}

function syncZoneEnvelopeControls() {
  const supported = appState.robot.backend !== "mc_rtc";
  const coverage = $("#zone-coverage");
  const message = supported ? "Keep the entire gripper outside red zones. Place objects on flat tops."
    : "The controller checks the tool center point only.";
  if (coverage.textContent !== message) coverage.textContent = message;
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

async function saveProgramForm(form, button, save) {
  if (motionIsRunning() || form.dataset.saving) return;
  form.dataset.saving = "true";
  syncProgramLocks();
  try {
    await withBusy(button, save);
  } catch {
    // withBusy displays errors; leave the draft open for correction.
  } finally {
    delete form.dataset.saving;
    syncProgramLocks();
  }
}

async function saveActionEdit(asCopy) {
  const id = appState.editingActionId;
  const context = appState.editingStep;
  const step = context && appState.sequenceSteps.find(item => item.key === context.key);
  if ((context && step?.action_id !== id) || (asCopy && !step)) {
    throw new Error("The sequence step changed. Reopen it before saving.");
  }
  const body = actionEditorPayload();
  if (step && !asCopy && actionUseCount(id) > 1 &&
      !window.confirm("Update the original action everywhere it is used? To change only this step, cancel and choose Save as copy.")) return;
  const path = id ? `/api/actions/${encodeURIComponent(id)}` : "/api/actions";
  const saved = await api(asCopy ? path + "/copy" : path, {
    method: id && !asCopy ? "PUT" : "POST", body,
  });
  // Only the selected occurrence changes, even when the action is reused.
  // Saving the sequence remains explicit so unrelated draft edits stay local.
  if (asCopy) step.action_id = saved.id;
  const index = appState.actions.findIndex(action => action.id === saved.id);
  if (index < 0) appState.actions.push(saved);
  else appState.actions[index] = saved;
  closeActionEditor();
  if (!step) renderActions();
  renderSequences();
  toast(asCopy ? `${saved.name} created. Save the sequence to keep this step.`
    : id ? "Action updated" : "Action saved");
}

function setupResourceForms() {
  $("#action-form").addEventListener("submit", (event) => {
    event.preventDefault();
    const button = event.submitter || $("#action-editor-save");
    saveProgramForm(event.currentTarget, button, () => saveActionEdit(button.id === "action-editor-copy"));
  });

  $("#sequence-form").addEventListener("submit", (event) => {
    event.preventDefault();
    const form = event.currentTarget;
    if (motionIsRunning() || appState.editingStep || !finishDelayEdit(true)) return;
    const compatibility = sequenceCompatibility(appState.sequenceSteps);
    if (!compatibility.valid) {
      toast(compatibility.detail, "error");
      return;
    }
    const data = new FormData(form);
    saveProgramForm(form, $("#sequence-submit"), async () => {
      const steps = appState.sequenceSteps.map(({ key: _key, ...step }) => step);
      const editingId = appState.editingSequenceId;
      await api(editingId ? `/api/sequences/${encodeURIComponent(editingId)}` : "/api/sequences", {
        method: editingId ? "PUT" : "POST",
        body: { name: data.get("name").trim(), steps },
      });
      closeSequenceEditor();
      await loadSequences();
      toast(editingId ? "Sequence updated" : "Sequence created");
    });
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
    const copy = event.target.closest("[data-action-copy]");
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
    if (copy) withBusy(copy, async () => {
      const saved = await api(`/api/actions/${encodeURIComponent(copy.dataset.actionCopy)}/copy`, { method: "POST" });
      await loadActions();
      const button = $(`[data-action-menu="${CSS.escape(saved.id)}"]`);
      button?.focus({preventScroll:true});
      button?.closest(".action-card").scrollIntoView({block:"nearest"});
      toast(`Created ${saved.name}`);
    }).catch(() => {});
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

  const stepList = $("#sequence-step-list");
  stepList.addEventListener("input", event => {
    if (event.target.matches("[data-delay-input]")) appState.editingDelay.value = event.target.value;
  });
  stepList.addEventListener("keydown", event => {
    if (!event.target.matches("[data-delay-input]") || !["Enter", "Escape"].includes(event.key)) return;
    event.preventDefault();
    finishDelayEdit(event.key === "Enter");
  });
  stepList.addEventListener("click", (event) => {
    if (motionIsRunning()) return;
    if (event.target.closest("[data-delay-apply]")) return finishDelayEdit(true);
    if (event.target.closest("[data-delay-cancel]")) return finishDelayEdit(false);
    const edit = event.target.closest("[data-edit-step]");
    if (edit) {
      const index = appState.sequenceSteps.findIndex(step => step.key === edit.dataset.editStep);
      const step = appState.sequenceSteps[index];
      if (!step) return;
      if (step.type === "delay") {
        appState.editingDelay = {key: step.key, value: step.seconds};
        renderSequenceSteps();
        $("[data-delay-input]").focus();
        $("[data-delay-input]").select();
      } else {
        editSequenceAction(step, index);
      }
      return;
    }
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
    const next = event.target.closest("[data-sequence-next]");
    const copy = event.target.closest("[data-sequence-copy]");
    const edit = event.target.closest("[data-sequence-edit]");
    const cancel = event.target.closest("[data-sequence-cancel]");
    const remove = event.target.closest("[data-sequence-delete]");
    if (execute) withBusy(execute, async () => {
      await api(`/api/sequences/${encodeURIComponent(execute.dataset.sequenceExecute)}/execute`, {
        method: "POST", body: {step_by_step: $("#sequence-step-mode").checked},
      });
      await refreshState({ silent: false });
      renderSequences();
    }).catch(() => {});
    if (next) withBusy(next, async () => {
      try {
        await api(`/api/sequences/${encodeURIComponent(next.dataset.sequenceNext)}/next`, {
          method: "POST", body: {token: next.dataset.stepToken},
        });
      } finally {
        await refreshState({silent:false});
      }
    }).catch(() => {});
    if (copy) withBusy(copy, async () => {
      const saved = await api(`/api/sequences/${encodeURIComponent(copy.dataset.sequenceCopy)}/copy`, {method:"POST"});
      await Promise.all([loadActions(), loadSequences()]);
      const button = $(`[data-sequence-edit="${CSS.escape(saved.id)}"]`);
      button?.focus({preventScroll:true});
      button?.closest(".resource-item").scrollIntoView({block:"nearest"});
      toast(`Created ${saved.name}`);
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
  setupCamera();
  setupVision();
  setupCalibration();
  setupCaptureDemo();
  setupCodeLab();
  setupVisionLab();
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
  setupTabs();
  if (appState.mode === "s2" && appState.calibration.board?.attached && !$("#tab-calibration").classList.contains("active")) leaveCalibration();
  const pollState = async () => {
    await refreshState();
    appState.stateTimer = window.setTimeout(pollState, document.hidden ? 1000 : 150);
  };
  appState.stateTimer = window.setTimeout(pollState, 150);
  window.setInterval(() => { if (!document.hidden && appState.mode === "s2") refreshPerception(); }, 1000);
}

document.addEventListener("DOMContentLoaded", initialize);
