"use strict";

// The Code Lab runs entirely in the browser. Student code is tested against
// small deterministic cases and is never sent to the web server.
const CODE_LAB_TASKS = [
  {
    id: "mask-quality",
    title: "1. Build a useful object mask",
    level: "Foundations",
    goal: "Convert one HSV pixel into a binary mask decision.",
    brief: "Return true when a pixel has an allowed hue and enough saturation and brightness. Return false otherwise.",
    inputs: "pixel = { h, s, v }; config = { hMin, hMax, sMin, vMin }",
    signature: "function isForeground(pixel, config) { ... }",
    starter: `function isForeground(pixel, config) {
  // pixel: { h, s, v }
  // config: { hMin, hMax, sMin, vMin }
  // Check each HSV component separately.
  const hueIsValid = false;
  const saturationIsValid = false;
  const valueIsValid = false;

  // Complete the three comparisons, then combine them.
  return hueIsValid && saturationIsValid && valueIsValid;
}`,
    tests: [
      { args: [{ h: 8, s: 180, v: 170 }, { hMin: 0, hMax: 20, sMin: 100, vMin: 80 }], expected: true },
      { args: [{ h: 8, s: 40, v: 170 }, { hMin: 0, hMax: 20, sMin: 100, vMin: 80 }], expected: false },
      { args: [{ h: 30, s: 180, v: 170 }, { hMin: 0, hMax: 20, sMin: 100, vMin: 80 }], expected: false },
    ],
    hint: "Check h, s, and v independently, then combine the three conditions with &&.",
    solution: `function isForeground(pixel, config) {
  // pixel: { h, s, v }
  // config: { hMin, hMax, sMin, vMin }
  // Check each HSV component separately.
  const hueIsValid = pixel.h >= config.hMin && pixel.h <= config.hMax;
  const saturationIsValid = pixel.s >= config.sMin;
  const valueIsValid = pixel.v >= config.vMin;

  // Complete the three comparisons, then combine them.
  return hueIsValid && saturationIsValid && valueIsValid;
}`,
  },
  {
    id: "centroid",
    title: "2. Find the object centre",
    level: "Image geometry",
    goal: "Compute a mask centroid and reject a tiny detection.",
    brief: "Given foreground pixels, return the average image point and a quality flag. A detection is valid only when it has at least 4 pixels.",
    inputs: "points = an array of { u, v } image pixels",
    signature: "function analyseMask(points) { ... }",
    starter: `function analyseMask(points) {
  // points: Array of image pixels { u, v }
  // Return: { u, v, valid }
  let sumU = 0;
  let sumV = 0;

  // Complete the sum of all pixel coordinates.

  return { u: 0, v: 0, valid: false };
}`,
    tests: [
      { args: [[{ u: 10, v: 20 }, { u: 14, v: 20 }, { u: 10, v: 24 }, { u: 14, v: 24 }]], expected: { u: 12, v: 22, valid: true } },
      { args: [[{ u: 10, v: 20 }, { u: 14, v: 20 }, { u: 10, v: 24 }]], expected: { u: 0, v: 0, valid: false } },
    ],
    hint: "Sum all u and v values, divide by points.length, and use points.length >= 4 for valid.",
    solution: `function analyseMask(points) {
  // points: Array of image pixels { u, v }
  // Return: { u, v, valid }
  if (points.length < 4) {
    return { u: 0, v: 0, valid: false };
  }

  let sumU = 0;
  let sumV = 0;

  // Complete the sum of all pixel coordinates.
  for (const point of points) {
    sumU += point.u;
    sumV += point.v;
  }

  return {
    u: sumU / points.length,
    v: sumV / points.length,
    valid: true,
  };
}`,
  },
  {
    id: "robust-depth",
    title: "3. Make depth robust",
    level: "RGB-D reasoning",
    goal: "Ignore invalid depth samples and use the median.",
    brief: "Keep realistic positive depth values below 5 m, then return their median. Return null when no valid samples remain.",
    inputs: "samples = an array of depth values in metres",
    signature: "function robustDepth(samples) { ... }",
    starter: `function robustDepth(samples) {
  // samples: number[] in metres
  // Ignore 0, negative, non-finite, and out-of-range values.
  const valid = [];

  // Complete: keep only valid depth samples.
  // Then sort valid and return its median.

  return null;
}`,
    tests: [
      { args: [[0.61, 0.60, 0, 0.62, 99]], expected: 0.61 },
      { args: [[0, -1, Infinity]], expected: null },
      { args: [[0.5, 0.7, 0.6, 0.9]], expected: 0.65 },
    ],
    hint: "Keep values greater than 0 and less than 5, sort them, then select the middle value or the average of the two middle values.",
    solution: `function robustDepth(samples) {
  // samples: number[] in metres
  // Ignore 0, negative, non-finite, and out-of-range values.
  const valid = [];

  // Complete: keep only valid depth samples.
  for (const value of samples) {
    if (Number.isFinite(value) && value > 0 && value < 5) {
      valid.push(value);
    }
  }

  if (valid.length === 0) {
    return null;
  }

  // Then sort valid and return its median.
  valid.sort((a, b) => a - b);

  const middle = Math.floor(valid.length / 2);
  if (valid.length % 2 === 1) {
    return valid[middle];
  }
  return (valid[middle - 1] + valid[middle]) / 2;
}`,
  },
  {
    id: "deproject",
    title: "4. Deproject the centre pixel",
    level: "3D perception",
    goal: "Move from image coordinates to a camera-frame point.",
    brief: "Use the pinhole camera model. Return [X, Y, Z] in metres.",
    inputs: "pixel = { u, v }; depth = Z in metres; intrinsics = { fx, fy, cx, cy }",
    signature: "function pixelToCamera(pixel, depth, intrinsics) { ... }",
    starter: `function pixelToCamera(pixel, depth, intrinsics) {
  // pixel: { u, v } in image pixels
  // depth: Z in metres
  // intrinsics: { fx, fy, cx, cy }
  const X = 0; // Complete: (u - cx) * Z / fx
  const Y = 0; // Complete: (v - cy) * Z / fy
  const Z = depth;

  return [X, Y, Z];
}`,
    tests: [
      { args: [{ u: 340, v: 250 }, 0.5, { fx: 500, fy: 500, cx: 320, cy: 240 }], expected: [0.02, 0.01, 0.5] },
      { args: [{ u: 320, v: 240 }, 0.8, { fx: 500, fy: 500, cx: 320, cy: 240 }], expected: [0, 0, 0.8] },
    ],
    hint: "X=(u-cx)Z/fx and Y=(v-cy)Z/fy. The camera depth is Z.",
    solution: `function pixelToCamera(pixel, depth, intrinsics) {
  // pixel: { u, v } in image pixels
  // depth: Z in metres
  // intrinsics: { fx, fy, cx, cy }
  const X = (pixel.u - intrinsics.cx) * depth / intrinsics.fx;
  const Y = (pixel.v - intrinsics.cy) * depth / intrinsics.fy;
  const Z = depth;

  // Complete: X and Y use the pixel offsets and the camera focal lengths.
  // Depth is the camera-frame Z coordinate.
  return [X, Y, Z];
}`,
  },
  {
    id: "transform",
    title: "5. Transform into the robot base",
    level: "Calibration",
    goal: "Apply a rigid camera-to-base transform.",
    brief: "Compute pBase = R * pCamera + t. The matrix is given row by row.",
    inputs: "point = [X, Y, Z]; rotation = 3x3 matrix; translation = [tx, ty, tz]",
    signature: "function cameraToBase(point, rotation, translation) { ... }",
    starter: `function cameraToBase(point, rotation, translation) {
  // point: [X, Y, Z] in the camera frame
  // rotation: a 3x3 matrix, given row by row
  // translation: [tx, ty, tz] in metres
  const result = [0, 0, 0];

  // Complete: result = rotation * point + translation.
  // Each output coordinate is one row of the matrix.

  return result;
}`,
    tests: [
      { args: [[0.1, 0.2, 0.3], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.4, -0.1, 0.2]], expected: [0.5, 0.1, 0.5] },
      { args: [[1, 0, 0], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], [0, 0, 0]], expected: [0, 1, 0] },
    ],
    hint: "Each output coordinate is one row of R dotted with p, plus the matching translation value.",
    solution: `function cameraToBase(point, rotation, translation) {
  // point: [X, Y, Z] in the camera frame
  // rotation: a 3x3 matrix, given row by row
  // translation: [tx, ty, tz] in metres
  const result = [0, 0, 0];

  // Complete: result = rotation * point + translation.
  // Each output coordinate is one row of the matrix.
  for (let row = 0; row < 3; row += 1) {
    let rotatedCoordinate = 0;
    for (let column = 0; column < 3; column += 1) {
      rotatedCoordinate += rotation[row][column] * point[column];
    }
    result[row] = rotatedCoordinate + translation[row];
  }

  return result;
}`,
  },
  {
    id: "safe-target",
    title: "6. Qualify a grasp target",
    level: "Robot safety",
    goal: "Reject targets that are outside the workspace or inside a forbidden zone.",
    brief: "Return { accepted, reason }. Accept only a target inside the workspace and outside every enabled spherical zone.",
    inputs: "point = [x, y, z]; workspace = { min, max }; zones = [{ center, radius, enabled }]",
    signature: "function qualifyTarget(point, workspace, zones) { ... }",
    starter: `function qualifyTarget(point, workspace, zones) {
  // point: [x, y, z] in the robot-base frame
  // workspace: { min: [x,y,z], max: [x,y,z] }
  // zone: { center: [x,y,z], radius, enabled }
  const insideWorkspace = true; // Complete the three coordinate checks.

  if (!insideWorkspace) {
    return { accepted: false, reason: "outside workspace" };
  }

  // Complete: inspect each enabled zone and compare squared distances.

  return { accepted: true, reason: "accepted" };
}`,
    tests: [
      { args: [[0.5, 0, 0.3], { min: [0.3, -0.4, 0.05], max: [0.8, 0.4, 0.8] }, []], expected: { accepted: true, reason: "accepted" } },
      { args: [[0.9, 0, 0.3], { min: [0.3, -0.4, 0.05], max: [0.8, 0.4, 0.8] }, []], expected: { accepted: false, reason: "outside workspace" } },
      { args: [[0.5, 0, 0.3], { min: [0.3, -0.4, 0.05], max: [0.8, 0.4, 0.8] }, [{ center: [0.5, 0, 0.3], radius: 0.08, enabled: true }]], expected: { accepted: false, reason: "inside restricted zone" } },
    ],
    hint: "Check workspace first. Then compare squared distance to radius squared for enabled zones.",
    solution: `function qualifyTarget(point, workspace, zones) {
  // point: [x, y, z] in the robot-base frame
  // workspace: { min: [x,y,z], max: [x,y,z] }
  // zone: { center: [x,y,z], radius, enabled }
  let insideWorkspace = true;

  // Complete the three coordinate checks.
  for (let index = 0; index < 3; index += 1) {
    const value = point[index];
    if (value < workspace.min[index] || value > workspace.max[index]) {
      insideWorkspace = false;
    }
  }

  if (!insideWorkspace) {
    return { accepted: false, reason: "outside workspace" };
  }

  for (const zone of zones) {
    if (!zone.enabled) {
      continue;
    }

    // Complete: inspect each enabled zone and compare squared distances.
    let distanceSquared = 0;
    for (let index = 0; index < 3; index += 1) {
      const difference = point[index] - zone.center[index];
      distanceSquared += difference * difference;
    }
    if (distanceSquared <= zone.radius * zone.radius) {
      return { accepted: false, reason: "inside restricted zone" };
    }
  }

  return { accepted: true, reason: "accepted" };
}`,
  },
];

// Bump the key when starter code changes so an old browser cache does not
// hide the updated beginner exercises.
const CODE_LAB_STATE_KEY = "kinova-code-lab-state-v2";
const CODE_LAB_SOLUTION_PIN = "2468";
let codeLabFinalStageSelected = false;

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
  }).join("") + `<button type="button" class="code-lab-task code-lab-final-task${codeLabFinalStageSelected ? " active" : ""}" data-code-final="true">
      <span class="code-lab-task-number">→</span><span><strong>Final challenge</strong><small>Vision-guided pick and place</small></span>
    </button>`;
}

function codeLabRenderTask(task) {
  const saved = codeLabTaskState(task);
  const editor = document.querySelector("#code-lab-editor");
  if (!editor) return;
  editor.dataset.taskId = task.id;
  editor.innerHTML = `<div class="code-lab-task-heading"><div><span class="action-kind">${task.level}</span><h3>${task.title}</h3><p>${task.brief}</p><div class="code-lab-data-shape"><strong>Data:</strong> <code>${escapeHtml(task.inputs)}</code></div></div><span class="code-lab-goal">${task.goal}</span></div>
    <label class="code-lab-source-label">Your function<textarea id="code-lab-source" spellcheck="false">${escapeHtml(saved.source)}</textarea></label>
    <div class="code-lab-actions"><button id="code-lab-run" class="button primary" type="button">Run tests</button><button id="code-lab-hint" class="button secondary" type="button">Show hint</button><button id="code-lab-reset" class="button secondary" type="button">Reset task</button><button id="code-lab-solution" class="button ghost" type="button">Instructor solution</button></div>
    <div id="code-lab-feedback" class="code-lab-feedback" aria-live="polite"><strong>Ready</strong><span>Implement <code>${escapeHtml(task.signature)}</code>, then run the tests.</span></div>
    <div id="code-lab-hint-box" class="code-lab-hint" hidden>${escapeHtml(task.hint)}</div>
    <div id="code-lab-solution-box" class="code-lab-solution" hidden></div>`;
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
    const solutionBox = document.querySelector("#code-lab-solution-box");
    solutionBox.hidden = false;
    solutionBox.innerHTML = `<strong>Instructor solution</strong><span>The student code above is unchanged. Use this complete version as the reference.</span><pre>${escapeHtml(task.solution)}</pre>`;
  });
}

function setupCodeLab() {
  const tab = document.querySelector("#tab-code-lab");
  if (!tab) return;
  codeLabRenderTaskList();
  codeLabRenderTask(CODE_LAB_TASKS[0]);
  document.querySelector("#code-lab-task-list").addEventListener("click", (event) => {
    const finalButton = event.target.closest("[data-code-final]");
    if (finalButton) {
      codeLabFinalStageSelected = true;
      $$(".code-lab-task").forEach((item) => item.classList.toggle("active", item === finalButton));
      const editor = document.querySelector("#code-lab-editor");
      const challenge = document.querySelector("#vision-challenge");
      if (editor) editor.hidden = true;
      if (challenge) {
        challenge.hidden = false;
        challenge.scrollIntoView({ behavior: "smooth", block: "start" });
      }
      return;
    }
    const button = event.target.closest("[data-code-task]");
    if (!button) return;
    codeLabFinalStageSelected = false;
    $$(".code-lab-task").forEach(item => item.classList.toggle("active", item === button));
    const editor = document.querySelector("#code-lab-editor");
    const challenge = document.querySelector("#vision-challenge");
    if (editor) editor.hidden = false;
    if (challenge) challenge.hidden = true;
    const task = CODE_LAB_TASKS.find(item => item.id === button.dataset.codeTask);
    if (task) codeLabRenderTask(task);
  });
}

// The final challenge reuses the student's tested functions without sending
// source code to the server. The server still remains authoritative for
// motion, workspace, and protection-zone checks.
window.codeLabGetStudentFunctions = function codeLabGetStudentFunctions() {
  const state = codeLabReadState();
  const functions = {};
  const missing = [];
  CODE_LAB_TASKS.forEach((task) => {
    const saved = state[task.id];
    if (!saved?.passed) {
      missing.push(task.title);
      return;
    }
    try {
      functions[task.id] = codeLabCompile(saved.source, task);
    } catch (error) {
      missing.push(`${task.title}: ${error.message}`);
    }
  });
  if (missing.length) {
    throw new Error(`Pass all Code Lab tasks first: ${missing.join(", ")}`);
  }
  return functions;
};

window.codeLabGetCompletion = function codeLabGetCompletion() {
  const state = codeLabReadState();
  return CODE_LAB_TASKS.reduce((result, task) => {
    result[task.id] = Boolean(state[task.id]?.passed);
    return result;
  }, {});
};
