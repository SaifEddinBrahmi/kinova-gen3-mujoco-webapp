"use strict";

// The Code Lab runs entirely in the browser. Student code is tested against
// small deterministic cases and is never sent to the web server.
const CODE_LAB_TASKS = [
  {
    id: "mask-quality",
    title: "1. Build a useful object mask",
    level: "Foundations",
    goal: "Convert one HSV pixel into a binary mask decision.",
    brief: "Return true when a pixel is inside the selected hue, saturation, and value ranges. Return false otherwise.",
    signature: "function isForeground(pixel, config) { ... }",
    starter: `function isForeground(pixel, config) {
  // pixel = { h, s, v }
  // Return true for pixels inside the HSV interval.
  return false;
}`,
    tests: [
      { args: [{ h: 8, s: 180, v: 170 }, { hMin: 0, hMax: 20, sMin: 100, vMin: 80 }], expected: true },
      { args: [{ h: 8, s: 40, v: 170 }, { hMin: 0, hMax: 20, sMin: 100, vMin: 80 }], expected: false },
      { args: [{ h: 30, s: 180, v: 170 }, { hMin: 0, hMax: 20, sMin: 100, vMin: 80 }], expected: false },
    ],
    hint: "Check h, s, and v independently, then combine the three conditions with &&.",
    solution: `function isForeground(pixel, config) {
  return pixel.h >= config.hMin && pixel.h <= config.hMax &&
    pixel.s >= config.sMin && pixel.v >= config.vMin;
}`,
  },
  {
    id: "centroid",
    title: "2. Find the object centre",
    level: "Image geometry",
    goal: "Compute a mask centroid and reject a tiny detection.",
    brief: "Given foreground pixels, return the average image point and a quality flag. A detection is valid only when it has at least 4 pixels.",
    signature: "function analyseMask(points) { ... }",
    starter: `function analyseMask(points) {
  // Return { u, v, valid }.
  return { u: 0, v: 0, valid: false };
}`,
    tests: [
      { args: [[{ u: 10, v: 20 }, { u: 14, v: 20 }, { u: 10, v: 24 }, { u: 14, v: 24 }]], expected: { u: 12, v: 22, valid: true } },
      { args: [[{ u: 10, v: 20 }, { u: 14, v: 20 }, { u: 10, v: 24 }]], expected: { u: 0, v: 0, valid: false } },
    ],
    hint: "Sum all u and v values, divide by points.length, and use points.length >= 4 for valid.",
    solution: `function analyseMask(points) {
  if (points.length < 4) return { u: 0, v: 0, valid: false };
  const u = points.reduce((sum, point) => sum + point.u, 0) / points.length;
  const v = points.reduce((sum, point) => sum + point.v, 0) / points.length;
  return { u, v, valid: true };
}`,
  },
  {
    id: "robust-depth",
    title: "3. Make depth robust",
    level: "RGB-D reasoning",
    goal: "Ignore invalid depth samples and use the median.",
    brief: "Return the median of positive finite depth values. Return null when too few valid samples remain.",
    signature: "function robustDepth(samples) { ... }",
    starter: `function robustDepth(samples) {
  // Depth is expressed in metres. Ignore 0, negative, and non-finite values.
  return null;
}`,
    tests: [
      { args: [[0.61, 0.60, 0, 0.62, 99]], expected: 0.61 },
      { args: [[0, -1, Infinity]], expected: null },
      { args: [[0.5, 0.7, 0.6, 0.9]], expected: 0.65 },
    ],
    hint: "Filter first, sort a copy, then select the middle value or the average of the two middle values.",
    solution: `function robustDepth(samples) {
  const valid = samples.filter(value => Number.isFinite(value) && value > 0).sort((a, b) => a - b);
  if (!valid.length) return null;
  const middle = Math.floor(valid.length / 2);
  return valid.length % 2 ? valid[middle] : (valid[middle - 1] + valid[middle]) / 2;
}`,
  },
  {
    id: "deproject",
    title: "4. Deproject the centre pixel",
    level: "3D perception",
    goal: "Move from image coordinates to a camera-frame point.",
    brief: "Use the pinhole camera model. Return [X, Y, Z] in metres.",
    signature: "function pixelToCamera(pixel, depth, intrinsics) { ... }",
    starter: `function pixelToCamera(pixel, depth, intrinsics) {
  // intrinsics = { fx, fy, cx, cy }
  return [0, 0, 0];
}`,
    tests: [
      { args: [{ u: 340, v: 250 }, 0.5, { fx: 500, fy: 500, cx: 320, cy: 240 }], expected: [0.02, 0.01, 0.5] },
      { args: [{ u: 320, v: 240 }, 0.8, { fx: 500, fy: 500, cx: 320, cy: 240 }], expected: [0, 0, 0.8] },
    ],
    hint: "X=(u-cx)Z/fx and Y=(v-cy)Z/fy. The camera depth is Z.",
    solution: `function pixelToCamera(pixel, depth, intrinsics) {
  const X = (pixel.u - intrinsics.cx) * depth / intrinsics.fx;
  const Y = (pixel.v - intrinsics.cy) * depth / intrinsics.fy;
  return [X, Y, depth];
}`,
  },
  {
    id: "transform",
    title: "5. Transform into the robot base",
    level: "Calibration",
    goal: "Apply a rigid camera-to-base transform.",
    brief: "Compute pBase = R * pCamera + t. The matrix is given row by row.",
    signature: "function cameraToBase(point, rotation, translation) { ... }",
    starter: `function cameraToBase(point, rotation, translation) {
  // rotation is a 3x3 array. translation is [tx, ty, tz].
  return [0, 0, 0];
}`,
    tests: [
      { args: [[0.1, 0.2, 0.3], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.4, -0.1, 0.2]], expected: [0.5, 0.1, 0.5] },
      { args: [[1, 0, 0], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], [0, 0, 0]], expected: [0, 1, 0] },
    ],
    hint: "Each output coordinate is one row of R dotted with p, plus the matching translation value.",
    solution: `function cameraToBase(point, rotation, translation) {
  return rotation.map((row, i) => row.reduce((sum, value, j) => sum + value * point[j], 0) + translation[i]);
}`,
  },
  {
    id: "safe-target",
    title: "6. Qualify a grasp target",
    level: "Robot safety",
    goal: "Reject targets that are outside the workspace or inside a forbidden zone.",
    brief: "Return { accepted, reason }. Accept only a target inside the workspace and outside every enabled spherical zone.",
    signature: "function qualifyTarget(point, workspace, zones) { ... }",
    starter: `function qualifyTarget(point, workspace, zones) {
  // workspace = { min: [x,y,z], max: [x,y,z] }
  // zone = { center: [x,y,z], radius, enabled }
  return { accepted: false, reason: "not implemented" };
}`,
    tests: [
      { args: [[0.5, 0, 0.3], { min: [0.3, -0.4, 0.05], max: [0.8, 0.4, 0.8] }, []], expected: { accepted: true, reason: "accepted" } },
      { args: [[0.9, 0, 0.3], { min: [0.3, -0.4, 0.05], max: [0.8, 0.4, 0.8] }, []], expected: { accepted: false, reason: "outside workspace" } },
      { args: [[0.5, 0, 0.3], { min: [0.3, -0.4, 0.05], max: [0.8, 0.4, 0.8] }, [{ center: [0.5, 0, 0.3], radius: 0.08, enabled: true }]], expected: { accepted: false, reason: "inside restricted zone" } },
    ],
    hint: "Check workspace first. Then compare squared distance to radius squared for enabled zones.",
    solution: `function qualifyTarget(point, workspace, zones) {
  const inside = point.every((value, i) => value >= workspace.min[i] && value <= workspace.max[i]);
  if (!inside) return { accepted: false, reason: "outside workspace" };
  for (const zone of zones) {
    if (!zone.enabled) continue;
    const distance2 = point.reduce((sum, value, i) => sum + (value - zone.center[i]) ** 2, 0);
    if (distance2 <= zone.radius ** 2) return { accepted: false, reason: "inside restricted zone" };
  }
  return { accepted: true, reason: "accepted" };
}`,
  },
];

const CODE_LAB_STATE_KEY = "kinova-code-lab-state-v1";
const CODE_LAB_SOLUTION_PIN = "2468";

function codeLabReadState() {
  try { return JSON.parse(localStorage.getItem(CODE_LAB_STATE_KEY) || "{}"); }
  catch (_) { return {}; }
}

function codeLabWriteState(state) {
  localStorage.setItem(CODE_LAB_STATE_KEY, JSON.stringify(state));
}

function codeLabValueEqual(actual, expected) {
  if (typeof actual === "number" && typeof expected === "number") return Math.abs(actual - expected) < 1e-6;
  if (Array.isArray(actual) && Array.isArray(expected)) return actual.length === expected.length && actual.every((value, i) => codeLabValueEqual(value, expected[i]));
  if (actual && expected && typeof actual === "object" && typeof expected === "object") {
    return Object.keys(expected).every(key => codeLabValueEqual(actual[key], expected[key]));
  }
  return actual === expected;
}

function codeLabCompile(source, task) {
  const factory = new Function(`${source}\nreturn ${task.signature.split("(")[0].replace("function ", "")};`);
  return factory();
}

function codeLabRunTask(task, source) {
  let fn;
  try { fn = codeLabCompile(source, task); }
  catch (error) { return { ok: false, message: `Code error: ${error.message}`, passed: 0, total: task.tests.length }; }
  let passed = 0;
  const details = task.tests.map((test, index) => {
    try {
      const actual = fn(...test.args);
      const ok = codeLabValueEqual(actual, test.expected);
      if (ok) passed += 1;
      return { ok, label: `Test ${index + 1}`, actual, expected: test.expected };
    } catch (error) {
      return { ok: false, label: `Test ${index + 1}`, actual: error.message, expected: test.expected };
    }
  });
  return { ok: passed === task.tests.length, passed, total: task.tests.length, details };
}

function codeLabTaskState(task) {
  const state = codeLabReadState();
  return state[task.id] || { source: task.starter, passed: false, attempts: 0, solution: false };
}

function codeLabRenderTaskList() {
  const state = codeLabReadState();
  const list = document.querySelector("#code-lab-task-list");
  if (!list) return;
  const selected = document.querySelector("#code-lab-editor")?.dataset.taskId || CODE_LAB_TASKS[0].id;
  list.innerHTML = CODE_LAB_TASKS.map((task, index) => {
    const done = Boolean(state[task.id]?.passed);
    return `<button type="button" class="code-lab-task${task.id === selected ? " active" : ""}" data-code-task="${task.id}">
      <span class="code-lab-task-number">${done ? "✓" : index + 1}</span><span><strong>${task.title}</strong><small>${task.level}</small></span>
    </button>`;
  }).join("");
}

function codeLabRenderTask(task) {
  const saved = codeLabTaskState(task);
  const editor = document.querySelector("#code-lab-editor");
  if (!editor) return;
  editor.dataset.taskId = task.id;
  editor.innerHTML = `<div class="code-lab-task-heading"><div><span class="action-kind">${task.level}</span><h3>${task.title}</h3><p>${task.brief}</p></div><span class="code-lab-goal">${task.goal}</span></div>
    <label class="code-lab-source-label">Your function<textarea id="code-lab-source" spellcheck="false">${escapeHtml(saved.source)}</textarea></label>
    <div class="code-lab-actions"><button id="code-lab-run" class="button primary" type="button">Run tests</button><button id="code-lab-hint" class="button secondary" type="button">Show hint</button><button id="code-lab-reset" class="button secondary" type="button">Reset task</button><button id="code-lab-solution" class="button ghost" type="button">Instructor solution</button></div>
    <div id="code-lab-feedback" class="code-lab-feedback" aria-live="polite"><strong>Ready</strong><span>Implement <code>${escapeHtml(task.signature)}</code>, then run the tests.</span></div>
    <div id="code-lab-hint-box" class="code-lab-hint" hidden>${escapeHtml(task.hint)}</div>`;
  const source = document.querySelector("#code-lab-source");
  const feedback = document.querySelector("#code-lab-feedback");
  document.querySelector("#code-lab-run").addEventListener("click", () => {
    const result = codeLabRunTask(task, source.value);
    const state = codeLabReadState();
    state[task.id] = { source: source.value, passed: result.ok, attempts: (state[task.id]?.attempts || 0) + 1, solution: false };
    codeLabWriteState(state);
    codeLabRenderTaskList();
    feedback.className = `code-lab-feedback ${result.ok ? "success" : "error"}`;
    feedback.innerHTML = result.ok
      ? `<strong>All tests passed</strong><span>${result.passed}/${result.total} tests passed. Explain why the function works before moving to the next task.</span>`
      : `<strong>${result.passed}/${result.total} tests passed</strong><span>${escapeHtml(result.message || "Check the failed cases and try again.")}</span>`;
  });
  document.querySelector("#code-lab-hint").addEventListener("click", () => { document.querySelector("#code-lab-hint-box").hidden = false; });
  document.querySelector("#code-lab-reset").addEventListener("click", () => { source.value = task.starter; const state = codeLabReadState(); delete state[task.id]; codeLabWriteState(state); feedback.className = "code-lab-feedback"; feedback.innerHTML = "<strong>Task reset</strong><span>Starter code restored.</span>"; codeLabRenderTaskList(); });
  document.querySelector("#code-lab-solution").addEventListener("click", () => {
    if (window.prompt("Instructor PIN") !== CODE_LAB_SOLUTION_PIN) { toast("Solution remains locked", "error"); return; }
    source.value = task.solution;
    document.querySelector("#code-lab-hint-box").hidden = false;
    document.querySelector("#code-lab-hint-box").innerHTML = `<strong>Reference solution</strong><pre>${escapeHtml(task.solution)}</pre>`;
  });
}

function setupCodeLab() {
  const tab = document.querySelector("#tab-code-lab");
  if (!tab) return;
  codeLabRenderTaskList();
  codeLabRenderTask(CODE_LAB_TASKS[0]);
  document.querySelector("#code-lab-task-list").addEventListener("click", (event) => {
    const button = event.target.closest("[data-code-task]");
    if (!button) return;
    $$(".code-lab-task").forEach(item => item.classList.toggle("active", item === button));
    const task = CODE_LAB_TASKS.find(item => item.id === button.dataset.codeTask);
    if (task) codeLabRenderTask(task);
  });
}
