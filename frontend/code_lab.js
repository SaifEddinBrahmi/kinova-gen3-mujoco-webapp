"use strict";

// The browser stores source text and presents results. Python/OpenCV execution
// happens in a short-lived worker that has no access to robot commands.
const CODE_LAB_TASKS = [
  {
    id: "centroid",
    title: "Find the object centre",
    level: "OpenCV moments",
    brief: "Use image moments to locate the centre of the segmented object.",
    goal: "Complete two divisions.",
    inputs: "mask: an OpenCV binary image",
    edit: "Compute u from m10/m00 and v from m01/m00.",
    syntax: "int(value) converts the result to a pixel coordinate",
    starter: `import cv2

def find_object_centre(mask):
    moments = cv2.moments(mask, binaryImage=True)
    if moments["m00"] == 0:
        return None

    # TODO: divide each first-order moment by the mask area m00.
    u = 0
    v = 0
    return (u, v)`,
    hint: "u = int(moments[\"m10\"] / moments[\"m00\"]), and use m01 for v.",
  },
  {
    id: "robust-depth",
    title: "Choose a reliable depth",
    level: "NumPy depth filtering",
    brief: "Reject invalid depth values and return the median of the valid measurements.",
    goal: "Complete one NumPy line.",
    inputs: "samples: depth values in metres",
    edit: "Return the median of the filtered array.",
    syntax: "np.median(values) is robust to isolated extreme values",
    starter: `import numpy as np

def robust_depth(samples):
    values = np.asarray(samples, dtype=float)
    valid = values[np.isfinite(values) & (values > 0.0) & (values < 5.0)]
    if len(valid) == 0:
        return None

    # TODO: return one robust value from the valid samples.
    return 0.0`,
    hint: "Use: return float(np.median(valid))",
  },
  {
    id: "deproject",
    title: "Convert the pixel to 3D",
    level: "RGB-D geometry",
    brief: "Use the camera matrix and depth to express the detected point in the camera frame.",
    goal: "Complete the X and Y equations.",
    inputs: "pixel=(u,v), depth=Z, camera_matrix=K",
    edit: "Use X=(u-cx)Z/fx and Y=(v-cy)Z/fy.",
    syntax: "K[0,0]=fx, K[1,1]=fy, K[0,2]=cx, K[1,2]=cy",
    starter: `import numpy as np

def pixel_to_camera(pixel, depth, camera_matrix):
    u, v = pixel
    fx = camera_matrix[0, 0]
    fy = camera_matrix[1, 1]
    cx = camera_matrix[0, 2]
    cy = camera_matrix[1, 2]

    # TODO: deproject the pixel with its depth.
    x = 0.0
    y = 0.0
    return np.array([x, y, depth], dtype=float)`,
    hint: "Replace x and y with the two pinhole-camera formulas shown above.",
  },
  {
    id: "transform",
    title: "Transform into the robot base",
    level: "Homogeneous transform",
    brief: "Use the eye-to-hand calibration to express the camera point in robot coordinates.",
    goal: "Complete one matrix multiplication.",
    inputs: "camera_point=[X,Y,Z], camera_to_base=4x4 transform",
    edit: "Multiply the homogeneous transform by the homogeneous point.",
    syntax: "@ is NumPy matrix multiplication",
    starter: `import numpy as np

def camera_to_base(camera_point, camera_to_base_matrix):
    point = np.asarray(camera_point, dtype=float)
    point_h = np.append(point, 1.0)

    # TODO: apply the calibrated homogeneous transformation.
    base_h = np.zeros(4)
    return base_h[:3]`,
    hint: "Use: base_h = camera_to_base_matrix @ point_h",
  },
  {
    id: "visual-correction",
    title: "Take one safe step",
    level: "Visual servoing",
    brief: "Move toward the target with one small correction. Limit X, Y, and Z before the robot moves.",
    goal: "Complete one NumPy line.",
    inputs: "current, target, gain, limits",
    edit: "Scale the target error, then clip the correction between -limits and +limits.",
    syntax: "np.clip(values, minimum, maximum) limits each axis separately",
    starter: `import numpy as np

def compute_correction(current, target, gain, limits):
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    limits = np.asarray(limits, dtype=float)
    raw_correction = gain * (target - current)

    # TODO: limit each axis before returning the correction.
    correction = np.zeros(3)
    return correction`,
    hint: "Use: correction = np.clip(raw_correction, -limits, limits)",
  },
  {
    id: "safe-target",
    title: "Check if the target is safe",
    level: "Robot safety",
    brief: "Accept a gripper target only inside the workspace and clear of every enabled restricted zone.",
    goal: "Complete one distance calculation.",
    inputs: "point: gripper target, workspace: allowed area, zones: no-go areas",
    edit: "Measure the distance from the gripper target to each enabled no-go area.",
    syntax: "np.linalg.norm(point - centre) gives the distance",
    starter: `import numpy as np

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

        # TODO: measure the distance from the gripper target to the zone centre.
        distance = 0.0
        if distance <= zone["radius"]:
            return {"accepted": False, "reason": "inside restricted zone"}

    return {"accepted": True, "reason": "accepted"}`,
    hint: "Use: distance = np.linalg.norm(point - centre)",
  },
];

const CODE_LAB_GUIDES = {
  centroid: ["Where is the object in the image?", "The red cross should appear near the object centre."],
  "robust-depth": ["Which depth can the robot trust?", "The answer should remain close to the valid cluster."],
  deproject: ["Where is the detected pixel in 3D?", "Return a finite camera-frame point [X, Y, Z]."],
  transform: ["How does the robot understand that point?", "The student result should match the robot-base reference."],
  "visual-correction": ["How far should the robot move now?", "The next point is closer and no axis exceeds its limit."],
  "safe-target": ["Can the gripper move to this target?", "The TCP must be inside the workspace and outside every enabled zone."],
};

const CODE_LAB_STATE_KEY = "kinova-code-lab-state-v5-python";
let codeLabFinalStageSelected = false;
let codeLabVisualRequestId = 0;
let codeLabVisualRefreshTimer = null;

function codeLabReadState() {
  try { return JSON.parse(localStorage.getItem(CODE_LAB_STATE_KEY) || "{}"); }
  catch (_) { return {}; }
}

function codeLabWriteState(state) {
  localStorage.setItem(CODE_LAB_STATE_KEY, JSON.stringify(state));
}

function codeLabTaskState(task) {
  const saved = codeLabReadState()[task.id];
  return saved || { source: task.starter, passed: false, attempts: 0 };
}

function codeLabFormatNumber(value, digits = 3) {
  return Number.isFinite(Number(value)) ? Number(value).toFixed(digits) : "--";
}

function codeLabPoint(point, digits = 3) {
  return Array.isArray(point) ? `[${point.map((value) => codeLabFormatNumber(value, digits)).join(", ")}] m` : "--";
}

function codeLabPointMm(point, digits = 0) {
  return Array.isArray(point) ? `[${point.map((value) => codeLabFormatNumber(Number(value) * 1000, digits)).join(", ")}] mm` : "--";
}

function codeLabVectorNorm(vector) {
  return Array.isArray(vector) ? Math.sqrt(vector.reduce((sum, value) => sum + Number(value) ** 2, 0)) : NaN;
}

function codeLabValueText(value) {
  if (typeof value === "number") return codeLabFormatNumber(value, 4);
  if (value === null) return "None";
  if (typeof value === "string") return value;
  try { return JSON.stringify(value); }
  catch (_) { return String(value); }
}

function codeLabVisualCard(label, value, tone = "") {
  return `<div class="code-lab-metric ${tone}"><small>${escapeHtml(label)}</small><strong>${escapeHtml(String(value))}</strong></div>`;
}

const CODE_LAB_PYTHON_KEYWORDS = new Set([
  "and", "as", "assert", "break", "class", "continue", "def", "del", "elif", "else", "for", "from", "if", "import", "in", "is", "not", "or", "pass", "return", "try", "while", "with", "yield",
]);
const CODE_LAB_PYTHON_BUILTINS = new Set([
  "None", "True", "False", "int", "float", "len", "range", "str", "bool", "print", "list", "dict", "enumerate",
]);

// A small dependency-free highlighter keeps the TP portable on classroom PCs.
function codeLabHighlightPython(source) {
  let html = "";
  let index = 0;
  while (index < source.length) {
    const character = source[index];
    if (character === "#") {
      const end = source.indexOf("\n", index);
      const comment = end === -1 ? source.slice(index) : source.slice(index, end);
      html += `<span class="py-comment">${escapeHtml(comment)}</span>`;
      index = end === -1 ? source.length : end;
      continue;
    }
    if (character === "\"" || character === "'") {
      const quote = character;
      const triple = source.slice(index, index + 3) === quote.repeat(3);
      const delimiter = triple ? quote.repeat(3) : quote;
      let end = index + delimiter.length;
      while (end < source.length) {
        if (source[end] === "\\") { end += 2; continue; }
        if (source.slice(end, end + delimiter.length) === delimiter) { end += delimiter.length; break; }
        end += 1;
      }
      html += `<span class="py-string">${escapeHtml(source.slice(index, end))}</span>`;
      index = end;
      continue;
    }
    if (/\d/.test(character) && (index === 0 || /[^\w]/.test(source[index - 1]))) {
      const match = source.slice(index).match(/^\d+(?:\.\d+)?/);
      if (match) {
        html += `<span class="py-number">${match[0]}</span>`;
        index += match[0].length;
        continue;
      }
    }
    if (/[A-Za-z_]/.test(character)) {
      const match = source.slice(index).match(/^[A-Za-z_]\w*/);
      const word = match[0];
      const className = CODE_LAB_PYTHON_KEYWORDS.has(word)
        ? "py-keyword"
        : CODE_LAB_PYTHON_BUILTINS.has(word)
          ? "py-builtin"
          : word.startsWith("cv2") || word.startsWith("np")
            ? "py-library"
            : "";
      html += className ? `<span class="${className}">${word}</span>` : escapeHtml(word);
      index += word.length;
      continue;
    }
    html += escapeHtml(character);
    index += 1;
  }
  return html || " ";
}

function codeLabSyncHighlight(source) {
  const highlight = document.querySelector("#code-lab-highlight");
  if (!highlight) return;
  highlight.innerHTML = codeLabHighlightPython(source.value);
  highlight.scrollTop = source.scrollTop;
  highlight.scrollLeft = source.scrollLeft;
}

async function codeLabEvaluate(task, source, { includeTests = true, includeVisual = false } = {}) {
  const response = await fetch("/api/code-lab/run", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      task_id: task.id,
      source,
      include_tests: includeTests,
      include_visual: includeVisual,
    }),
  });
  const result = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(result.detail || result.error || `Python runner failed (${response.status})`);
  return result;
}

function codeLabTestResultHtml(result) {
  if (!Array.isArray(result.details)) return "";
  return `<div class="code-lab-test-results">${result.details.map((detail) => `
    <div class="code-lab-test-case ${detail.ok ? "passed" : "failed"}">
      <span class="test-status">${detail.ok ? "PASS" : "CHECK"}</span>
      <div><strong>${escapeHtml(detail.label)}</strong><small>Expected: <code>${escapeHtml(codeLabValueText(detail.expected))}</code></small><small>Your result: <code>${escapeHtml(codeLabValueText(detail.actual))}</code></small></div>
    </div>`).join("")}</div>`;
}

function codeLabOutputState(error, goodText = "Output ready") {
  return error
    ? `<div class="code-lab-output-state waiting"><small>Result</small><strong>Needs work</strong><span>${escapeHtml(error)}</span></div>`
    : `<div class="code-lab-output-state ready"><strong>${escapeHtml(goodText)}</strong></div>`;
}

function codeLabGuide(task) {
  const [question, success] = CODE_LAB_GUIDES[task.id];
  return `<div class="code-lab-success-criterion" title="${escapeHtml(question)}">${escapeHtml(success)}</div>`;
}

function codeLabVisualDiagram(task, evaluation) {
  const visual = evaluation?.visual || {};
  const error = evaluation?.visual_error || evaluation?.message || "";
  if (evaluation?.visual_error) return codeLabOutputState(error);
  if (task.id === "centroid") {
    const overlay = visual.overlay_png ? `data:image/png;base64,${visual.overlay_png}` : "";
    return `<div class="code-lab-image-workbench"><figure><img src="/api/perception/mask.png?t=${Date.now()}" alt="Binary object mask"><figcaption><b>Input</b><span>OpenCV binary mask</span></figcaption></figure><span class="code-lab-flow-arrow">&rarr;</span><figure>${overlay ? `<img src="${overlay}" alt="Object centre drawn over the mask">` : `<div class="code-lab-visual-loading">No centre yet</div>`}<figcaption><b>Your result</b><span>Red cross from <code>find_object_centre</code></span></figcaption></figure></div>
      <div class="code-lab-visual-row">${codeLabVisualCard("Mask pixels", visual.mask_pixels ?? 0, "accent")}${codeLabVisualCard("Centre (u, v)", visual.centre ? `(${visual.centre.join(", ")})` : "None", visual.valid ? "good" : "warn")}${codeLabVisualCard("Valid", String(Boolean(visual.valid)))}</div>${codeLabOutputState(error, visual.valid ? "Centre found" : "No centre")}`;
  }
  if (task.id === "robust-depth") {
    const samples = visual.samples || [];
    const output = Number(visual.output);
    return `<div class="code-lab-depth-experiment"><div class="depth-input"><small>Depth near (u, v)</small><div>${samples.map((value) => `<span class="depth-sample ${value > 0 && value < 5 ? "valid" : "invalid"}">${codeLabFormatNumber(value, 3)} m</span>`).join("")}</div></div><span class="code-lab-flow-arrow">&rarr;</span><div class="depth-output ${visual.expected != null && Math.abs(output - visual.expected) < 1e-6 ? "success" : "waiting"}"><small>Result</small><strong>${Number.isFinite(output) ? `${codeLabFormatNumber(output, 3)} m` : "Not ready"}</strong><span>Median of valid samples</span></div></div>${codeLabOutputState(error)}`;
  }
  if (task.id === "deproject") {
    return `<div class="code-lab-equation-flow"><div><small>Pixel</small><strong>${visual.pixel ? `(${visual.pixel.join(", ")})` : "--"}</strong></div><span>+</span><div><small>Depth</small><strong>${codeLabFormatNumber(visual.depth, 3)} m</strong></div><span>+</span><div><small>Camera matrix</small><strong>K</strong></div><span>&rarr;</span><div class="result ${Array.isArray(visual.output) ? "success" : "waiting"}"><small>Camera point</small><strong>${codeLabPoint(visual.output)}</strong></div></div>${codeLabOutputState(error)}`;
  }
  if (task.id === "transform") {
    const difference = Array.isArray(visual.output) && Array.isArray(visual.reference) ? codeLabVectorNorm(visual.output.map((value, index) => value - visual.reference[index])) : NaN;
    return `<div class="code-lab-coordinate-compare"><div class="coordinate-frame camera"><small>Camera frame</small><strong>${codeLabPoint(visual.input)}</strong><span>RGB-D measurement</span></div><div class="transform-operation"><b>T x p</b><span>eye-to-hand calibration</span></div><div class="coordinate-frame robot"><small>Robot base</small><strong>${codeLabPoint(visual.output)}</strong><span>Ready for planning</span></div></div><div class="code-lab-visual-row">${codeLabVisualCard("Reference", codeLabPoint(visual.reference), "accent")}${codeLabVisualCard("Your result", codeLabPoint(visual.output), "good")}${codeLabVisualCard("Difference", Number.isFinite(difference) ? `${codeLabFormatNumber(difference * 1000, 2)} mm` : "--")}</div>${codeLabOutputState(error)}`;
  }
  if (task.id === "visual-correction") {
    const before = Array.isArray(visual.target) ? codeLabVectorNorm(visual.target.map((value, index) => value - visual.current[index])) : NaN;
    const after = Array.isArray(visual.next) ? codeLabVectorNorm(visual.target.map((value, index) => value - visual.next[index])) : NaN;
    const current = visual.current || [0, 0, 0];
    const next = visual.next || [0, 0, 0];
    const target = visual.target || [0, 0, 0];
    const hasStep = Array.isArray(visual.output) && codeLabVectorNorm(visual.output) > 1e-6;
    const nextValue = hasStep ? codeLabPointMm(next) : "No move yet";
    const correctionValue = hasStep ? codeLabPointMm(visual.output) : "Not computed";
    const afterValue = hasStep && Number.isFinite(after) ? `${codeLabFormatNumber(after * 1000, 1)} mm` : "Not computed";
    return `<div class="code-lab-servo-rule"><strong>One control step</strong><code>correction = clip(gain &times; (target - current), -limits, limits)</code><span>Then: next point = current point + correction</span></div><div class="code-lab-servo-step-flow"><div class="code-lab-servo-step current"><span>1</span><small>Current point</small><strong>${codeLabPointMm(current)}</strong></div><div class="code-lab-servo-arrow"><small>one limited step</small><b>&rarr;</b></div><div class="code-lab-servo-step next"><span>2</span><small>Next point</small><strong>${nextValue}</strong><em>${hasStep ? "closer to target" : "complete the TODO line"}</em></div><div class="code-lab-servo-arrow"><small>repeat later</small><b>&rarr;</b></div><div class="code-lab-servo-step target"><span>3</span><small>Desired point</small><strong>${codeLabPointMm(target)}</strong></div></div><div class="code-lab-visual-row">${codeLabVisualCard("Error before", Number.isFinite(before) ? `${codeLabFormatNumber(before * 1000, 1)} mm` : "--", "warn")}${codeLabVisualCard("Correction", correctionValue, "accent")}${codeLabVisualCard("Error after", afterValue, hasStep && after < before ? "good" : "warn")}</div>${codeLabOutputState(error, hasStep && after < before ? "Safe step computed" : "Complete the correction")}`;
  }
  if (task.id === "safe-target") {
    const output = visual.output || {};
    const correct = output.accepted === false && output.reason === "inside restricted zone";
    const zone = visual.zones?.[0] || {};
    const distance = Number(visual.distance);
    const radius = Number(zone.radius);
    const distanceText = Number.isFinite(distance) ? `${codeLabFormatNumber(distance * 1000, 0)} mm` : "--";
    const radiusText = Number.isFinite(radius) ? `${codeLabFormatNumber(radius * 1000, 0)} mm` : "--";
    const decision = output.accepted === false ? "REJECTED" : output.accepted === true ? "ACCEPTED" : "NOT READY";
    const reason = output.reason === "inside restricted zone"
      ? "target is inside the no-go area"
      : output.reason === "outside workspace"
        ? "target is outside the workspace"
        : output.reason || error || "complete the distance calculation";
    const insideNoGo = Number.isFinite(distance) && Number.isFinite(radius) && distance <= radius;
    const comparison = Number.isFinite(distance) && Number.isFinite(radius)
      ? `${distanceText} ${insideNoGo ? "≤" : ">"} ${radiusText}`
      : "--";
    return `<div class="code-lab-safety-simple"><div class="workspace-box"><span class="workspace-label">Robot workspace</span><span class="workspace-boundary-note">target must stay inside</span><span class="zone-circle"><b>no-go</b><small>area</small></span><span class="workspace-distance-line" aria-hidden="true"></span><span class="workspace-tcp" aria-label="Gripper target"><i></i><b></b><small>gripper target</small></span></div><div class="safety-decision ${correct ? "success" : "danger"}"><small>Can the gripper move here?</small><strong>${decision}</strong><span>${escapeHtml(reason)}</span></div></div><div class="code-lab-safety-comparison"><strong>${comparison}</strong><span>${insideNoGo ? "The target is too close to the no-go area." : "The target is clear of the no-go area."}</span></div>`;
  }
  return codeLabOutputState(error || "Visual result unavailable");
}

function codeLabNeedsCalibration(task) {
  return task?.id === "transform" || task?.id === "visual-correction";
}

function refreshCodeLabCalibration() {
  if (!appState.advancedLab || $("#panel-code-lab").hidden || codeLabFinalStageSelected) return;
  const task = CODE_LAB_TASKS.find(t => t.id === $("#code-lab-editor").dataset.taskId);
  if (codeLabNeedsCalibration(task)) {
    codeLabRenderVisual(task, $("#code-lab-source").value).catch(error => toast(error.message, "error"));
  }
}

async function codeLabRenderVisual(task, source, suppliedEvaluation = null) {
  const panel = document.querySelector("#code-lab-visual");
  if (!panel) return;
  const requestId = ++codeLabVisualRequestId;
  if (codeLabNeedsCalibration(task) && visionCalibrationLocked()) {
    panel.innerHTML = '<div class="code-lab-visual-loading">Camera calibration is required to calculate robot coordinates.</div>';
    return;
  }
  panel.innerHTML = `<div class="code-lab-visual-loading">Updating the visual result...</div>`;
  let evaluation = suppliedEvaluation;
  if (!evaluation) evaluation = await codeLabEvaluate(task, source, { includeTests: false, includeVisual: true });
  if (requestId !== codeLabVisualRequestId || document.querySelector("#code-lab-editor")?.dataset.taskId !== task.id) return;
  panel.innerHTML = `${task.id === "safe-target" ? "" : codeLabGuide(task)}${codeLabVisualDiagram(task, evaluation)}`;
}

function codeLabRenderTaskList() {
  const state = codeLabReadState();
  const list = document.querySelector("#code-lab-task-list");
  if (!list) return;
  const count = CODE_LAB_TASKS.filter(t => state[t.id]?.passed).length;
  $("#code-lab-progress").textContent = count + " / " + CODE_LAB_TASKS.length + " passed";
  const selected = document.querySelector("#code-lab-editor")?.dataset.taskId || CODE_LAB_TASKS[0].id;
  list.innerHTML = CODE_LAB_TASKS.map((task, index) => `<button type="button" class="code-lab-task${task.id === selected && !codeLabFinalStageSelected ? " active" : ""}" data-code-task="${task.id}"><span class="code-lab-task-number">${state[task.id]?.passed ? "OK" : index + 1}</span><span><strong>${escapeHtml(task.title)}</strong></span></button>`).join("") + `<button type="button" class="code-lab-task code-lab-final-task${codeLabFinalStageSelected ? " active" : ""}" data-code-final="true"><span class="code-lab-task-number">&rarr;</span><span><strong>Final task</strong></span></button>`;
}

function codeLabRenderTask(task) {
  window.clearTimeout(codeLabVisualRefreshTimer);
  const saved = codeLabTaskState(task);
  const editor = document.querySelector("#code-lab-editor");
  if (!editor) return;
  editor.hidden = false;
  editor.dataset.taskId = task.id;
  editor.innerHTML = `<div class="code-lab-task-heading">
    <div>
    <h3>${escapeHtml(task.title)}</h3>
    <p>${escapeHtml(task.brief)}</p>
    </div></div>
    <div class="lab-work">
    <section id="code-lab-visual" class="code-lab-visual" aria-label="Visual result"></section>
    <div class="lab-code">
    <label class="code-lab-source-label">
    <span>Your code</span>
    <small>Complete only the line(s) marked TODO.</small>
    <div class="code-lab-editor-shell">
    <pre id="code-lab-highlight" aria-hidden="true"></pre><textarea id="code-lab-source" spellcheck="false">${escapeHtml(saved.source)}</textarea></div></label>
    <div class="code-lab-actions">
    <button id="code-lab-run" class="button primary" type="button">Check answer</button>
    <button id="code-lab-hint" class="button secondary" type="button">Hint 1</button>
    <button id="code-lab-reset" class="button secondary" type="button">Reset task</button>
    <button id="code-lab-next" class="button primary" type="button" hidden>Next exercise →</button>
    </div>
    <div id="code-lab-feedback" class="code-lab-feedback" aria-live="polite"></div>
    <div id="code-lab-hint-box" class="code-lab-hint" hidden></div>
    <details class="vision-details">
      <summary>Exercise details</summary>
      <p>${escapeHtml(task.goal)}</p>
      <p>Inputs: <code>${escapeHtml(task.inputs)}</code></p>
    </details></div></div>`;
  const source = document.querySelector("#code-lab-source");
  const feedback = document.querySelector("#code-lab-feedback");
  const next = $("#code-lab-next");
  const nextTask = CODE_LAB_TASKS[CODE_LAB_TASKS.indexOf(task) + 1];
  if (!nextTask) next.textContent = "Final task →";
  next.hidden = !saved.passed;
  next.onclick = () => $(nextTask ? "[data-code-task=" + nextTask.id + "]" : "[data-code-final]").click();
  if (saved.passed) feedback.textContent = "Passed · answer saved in this browser.";
  codeLabSyncHighlight(source);
  codeLabRenderVisual(task, source.value).catch((error) => {
    if (source.isConnected) $("#code-lab-visual").innerHTML = codeLabOutputState(error.message);
  });
  source.addEventListener("input", () => {
    codeLabVisualRequestId++;
    const state = codeLabReadState();
    state[task.id] = {source:source.value, passed:false, attempts:state[task.id]?.attempts || 0};
    codeLabWriteState(state);
    invalidateVision("Code changed. Check your answer again.");
    next.hidden = true;
    feedback.className = "code-lab-feedback";
    feedback.textContent = "Draft saved.";
    codeLabRenderTaskList();
    codeLabSyncHighlight(source);
    window.clearTimeout(codeLabVisualRefreshTimer);
    codeLabVisualRefreshTimer = window.setTimeout(() => codeLabRenderVisual(task, source.value).catch(() => {}), 650);
  });
  source.addEventListener("scroll", () => codeLabSyncHighlight(source));
  document.querySelector("#code-lab-run").addEventListener("click", async (event) => {
    const button = event.currentTarget;
    button.disabled = true;
    button.textContent = "Running...";
    try {
      window.clearTimeout(codeLabVisualRefreshTimer);
      const checkedSource = source.value;
      const result = await codeLabEvaluate(task, checkedSource, { includeTests: true, includeVisual: true });
      if (!source.isConnected || source.value !== checkedSource) return;
      next.hidden = !result.ok;
      const state = codeLabReadState();
      state[task.id] = { source: source.value, passed: Boolean(result.ok), attempts: (state[task.id]?.attempts || 0) + 1 };
      codeLabWriteState(state);
      codeLabRenderTaskList();
      feedback.className = `code-lab-feedback ${result.ok ? "success" : "error"}`;
      feedback.innerHTML = result.ok ? `<strong>Passed</strong><details><summary>Test results</summary>${codeLabTestResultHtml(result)}</details>` : `<strong>${result.passed || 0}/${result.total || 0} checks passed</strong><span>${escapeHtml(result.message || "Compare your output with the expected values.")}</span>${codeLabTestResultHtml(result)}`;
      await codeLabRenderVisual(task, source.value, result);
    } catch (error) {
      feedback.className = "code-lab-feedback error";
      feedback.innerHTML = `<strong>Python could not run</strong><span>${escapeHtml(error.message)}</span>`;
    } finally {
      button.disabled = false;
      button.textContent = "Check answer";
    }
  });
  let hints = 0;
  $("#code-lab-hint").onclick = event => {
    const box = $("#code-lab-hint-box");
    box.hidden = false;
    hints++;
    box.textContent = hints === 1 ? task.edit : task.syntax + " · " + task.hint;
    event.currentTarget.textContent = hints === 1 ? "Hint 2" : "Hide hints";
    if (hints === 3) {
      box.hidden = true;
      hints = 0;
      event.currentTarget.textContent = "Hint 1";
    }
  };
  document.querySelector("#code-lab-reset").addEventListener("click", () => {
    source.value = task.starter;
    next.hidden = true;
    invalidateVision();
    codeLabSyncHighlight(source);
    const state = codeLabReadState();
    delete state[task.id];
    codeLabWriteState(state);
    feedback.className = "code-lab-feedback";
    feedback.innerHTML = "<strong>Task reset</strong><span>Starter Python restored.</span>";
    codeLabRenderTaskList();
    codeLabRenderVisual(task, source.value).catch(() => {});
  });
}

function setupCodeLab() {
  if (!document.querySelector("#tab-code-lab")) return;
  codeLabRenderTaskList();
  document.querySelector("#code-lab-task-list")?.addEventListener("click", (event) => {
    const finalButton = event.target.closest("[data-code-final]");
    if (finalButton) {
      window.clearTimeout(codeLabVisualRefreshTimer);
      codeLabVisualRequestId += 1;
      codeLabFinalStageSelected = true;
      codeLabRenderTaskList();
      const editor = document.querySelector("#code-lab-editor");
      const challenge = document.querySelector("#vision-challenge");
      if (editor) editor.hidden = true;
      if (challenge) challenge.hidden = false;
      applyMode();
      setCameraView("workspace");
      updateVisionChallengeState();
      $(".tab-panels").scrollTop = 0;
      window.scrollTo(0, 0);
      return;
    }
    const button = event.target.closest("[data-code-task]");
    if (!button) return;
    codeLabFinalStageSelected = false;
    const challenge = document.querySelector("#vision-challenge");
    if (challenge) challenge.hidden = true;
    applyMode();
    const task = CODE_LAB_TASKS.find((item) => item.id === button.dataset.codeTask);
    if (task) { codeLabRenderTask(task); codeLabRenderTaskList(); }
  });
}

window.codeLabGetStudentSources = function codeLabGetStudentSources() {
  const state = codeLabReadState();
  const missing = CODE_LAB_TASKS.filter((task) => !state[task.id]?.passed).map((task) => task.title);
  if (missing.length) throw new Error(`Pass all Code Lab tasks first: ${missing.join(", ")}`);
  return CODE_LAB_TASKS.reduce((sources, task) => {
    sources[task.id] = state[task.id].source;
    return sources;
  }, {});
};

window.codeLabGetCompletion = function codeLabGetCompletion() {
  const state = codeLabReadState();
  return CODE_LAB_TASKS.reduce((result, task) => {
    result[task.id] = Boolean(state[task.id]?.passed);
    return result;
  }, {});
};
