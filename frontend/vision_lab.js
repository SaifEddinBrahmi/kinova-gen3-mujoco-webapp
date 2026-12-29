"use strict";

const labStages = [
  {
    id:"calibration", title:"Calibration", question:"How does the camera relate to the robot?",
    goal:"A hidden offset moved the orange dot. Adjust X, Y and Z until the 3D error is below 2 mm.",
    hint:"Adjust one axis until the error stops decreasing. Repeat for the other two. Use the arrow keys for 1 mm steps.",
    success:"The 3D error is below 2 mm. You corrected the position of this point in the robot frame.",
    code:"import numpy as np\n\n# T maps a camera point to the robot frame (metres).\npoint = (T @ np.append(camera_point, 1))[:3]\ncorrection_mm = np.array([dx, dy, dz])\nestimate = point + (hidden_offset_mm + correction_mm) / 1000\nerror_mm = 1000 * np.linalg.norm(estimate - true_point)"
  },
  {
    id:"detection", title:"Detection", question:"Where is the box in the image?",
    goal:"Find the centre of the pink rectangle. Enter its horizontal (u) and vertical (v) coordinates.",
    hint:"u = (left + right) / 2.  v = (top + bottom) / 2.  Half pixels are fine.",
    success:"Correct. The blue cross is the rectangle centre. The yellow dot is the contour centroid.",
    code:"u = (left + right) / 2\nv = (top + bottom) / 2\n\n# A contour uses the visible shape, not its rectangle.\nimport cv2\nm = cv2.moments(contour)\ncentroid = (m['m10'] / m['m00'], m['m01'] / m['m00'])"
  },
  {
    id:"localisation", title:"Localisation", question:"Where is that point in 3D?",
    goal:"Select a point on the box. Read its depth, then show the same point in the robot frame.",
    hint:"Depth gives Z in the camera frame. Calibration changes the coordinates, not the physical point.",
    success:"One surface point, two frames. The camera sees the outside of the box, not its centre.",
    code:"import numpy as np\n\n# 1. Pixel and depth → camera (metres)\nZ = depth_mm[v, u] / 1000\nX = (u - cx) * Z / fx\nY = (v - cy) * Z / fy\n\n# 2. Camera → robot\nP_camera = np.array([X, Y, Z, 1])\nP_robot = (T @ P_camera)[:3]"
  },
  {
    id:"manipulation", title:"Manipulation", question:"Can you pick up the box?",
    goal:"Place the blue gripper in the robot frame. Check each pose, then run the robot.",
    hint:"Follow the arrows. Use the keyboard arrow keys for 1 mm steps. The camera sets the gripper orientation.",
    success:"Box lifted. Next restores the scene for Exercise 5.",
    code:"import numpy as np\n\n# Positions in the robot frame, converted from mm to metres.\npregrasp = np.array([x1, y1, z1]) / 1000\ngrasp = np.array([x2, y2, z2]) / 1000\n# Close the fingers, then lift vertically.\nlift = grasp + [0, 0, height_mm / 1000]"
  },
  {
    id:"application", title:"Application", question:"Can the robot pick and place the box again?",
    code:"import numpy as np\n\n# Use a fresh measurement, not the old grasp.\ngrasp = np.array(new_grasp_pose['position'])\nplace = grasp + np.array([dx_mm, dy_mm, dz_mm]) / 1000\ntransfer = place.copy()\ntransfer[2] = lift[2]  # move across before lowering"
  }
];

const labPoses = ["pregrasp", "grasp", "lift"];
const labAxes = ["x", "y", "z"];
function newLabPick() {
  return {drafts:{lift:20}, checked:[], token:null, run:null};
}
const lab = {step:0, passed:[], sample:null, info:null, pixel:null, transformed:false,
  pose:"pregrasp", pick:newLabPick(), timer:null, request:0, busy:false, lastPreview:0};

function labMessage(text = "", kind = "") {
  const box = $("#lab-feedback");
  box.hidden = !text;
  box.className = "vision-challenge-status " + kind;
  box.textContent = text;
}

function leaveVisionLab() {
  $("#lab-instructor-dialog").close();
  clearTimeout(lab.timer);
  lab.request++;
  appState.labOverlay = false;
}

function openVisionLab() {
  leaveVisionLab();
  const advanced = appState.advancedLab;
  $("#lab-advanced").textContent = advanced ? "Guided exercises" : "Advanced Python";
  $("#lab-title").textContent = advanced ? "Advanced Python" : "Vision Lab";
  $("#code-lab-progress").hidden = !advanced;
  $(".code-lab-layout").hidden = !advanced;
  $("#vision-lab").hidden = advanced;
  $("#lab-resources").hidden = advanced;
  $("#advanced-challenge-heading").hidden = $("#advanced-grasp").hidden = !advanced;
  $("#lab-application").hidden = advanced;
  if (advanced) {
    $("#vision-challenge").hidden = !codeLabFinalStageSelected;
    if (codeLabFinalStageSelected) setCameraView("workspace");
    else codeLabRenderTask(CODE_LAB_TASKS.find(t => t.id === $("#code-lab-editor").dataset.taskId) || CODE_LAB_TASKS[0]);
  } else {
    showLabStep(lab.step);
  }
  updateVisionChallengeState();
}

function labNavigation() {
  const pick = lab.step === 3;
  const replay = pick && lab.pick.run;
  $$("#lab-steps button").forEach((button, i) => {
    const current = i === lab.step;
    button.disabled = i > lab.passed.length || lab.busy || Boolean(replay && i !== 4);
    button.setAttribute("aria-current", current ? "step" : "false");
    button.classList.toggle("passed", i < lab.passed.length);
    $("span", button).textContent = i < lab.passed.length ? "✓" : String(i + 1);
  });
  const passed = lab.step < lab.passed.length;
  $("#lab-next").hidden = !passed;
  $("#lab-next").disabled = lab.busy;
  $("#lab-check").hidden = passed;
  $("#lab-check").disabled = lab.busy;
  $("#lab-check").textContent = pick ? "Check pose" : "Check";
  $("#lab-reset-pick").hidden = !pick;
  $("#lab-run-pick").hidden = true;
  $("#lab-hint").hidden = Boolean(replay);
  if (pick) renderLabPick();
}

function syncVisionLab() {
  if ($("#panel-code-lab").hidden) return;
  const robot = appState.robot;
  const moving = robot.motion_active || robot.sequence?.running || robot.object_grasped;
  $("#lab-restart").disabled = $("#lab-advanced").disabled = Boolean(moving || lab.busy || appState.visionPending);
  if (appState.advancedLab) return;
  const locked = visionCalibrationLocked();
  const enabled = robot.object?.enabled;
  const unsupported = robot.backend !== "kinematic";
  const final = lab.step === 4;
  const stale = lab.info && (lab.info.calibration_source !== robot.calibration?.active_source ||
    (!final && (lab.info.scene_revision !== robot.scene_revision || lab.info.grasp_revision !== robot.grasp_revision)));
  const ready = lab.sample && !unsupported && !locked && enabled && !stale;
  $("#lab-start").hidden = Boolean(ready);
  $("#lab-exercise").hidden = !ready || final;
  $("#lab-resources").hidden = !ready;
  $("#vision-challenge").hidden = !ready || !final;
  if (ready) {
    if (lab.step === 3) renderLabPick();
    return;
  }
  appState.labOverlay = false;
  const button = $("#lab-begin");
  button.disabled = Boolean(lab.busy || unsupported || moving);
  button.textContent = locked ? "Open Calibration" : !enabled ? "Activate object" : "Take an image";
  $("#lab-prerequisite").textContent = unsupported ? "Use the kinematic S2 simulator for this lab." :
    moving ? "Wait for the arm to stop and release the box." :
    locked ? "Calibrate the camera and apply the result, then come back here." :
    !enabled ? "Activate the teaching box so the camera can see it." :
    stale ? "The scene changed. Take a new image to restart the exercises." :
    "Take one D435 image to use for the first four exercises.";
}

function showLabStep(index) {
  leaveVisionLab();
  lab.step = index;
  if (index === 3) selectLabPose(lab.pose);
  const stage = labStages[index];
  $("#lab-question").textContent = stage.question;
  $("#lab-goal").textContent = stage.goal || "";
  $("#lab-help").textContent = stage.hint || "";
  $("#lab-help").hidden = true;
  $("#lab-hint").setAttribute("aria-expanded", "false");
  $("#lab-python").open = false;
  $("#lab-python pre").textContent = stage.code;
  for (const item of labStages.slice(0, 4)) $("#lab-" + item.id).hidden = stage !== item;
  $("#lab-image").hidden = index !== 1 && index !== 2;
  if (lab.info && (index === 1 || index === 2)) setLabCrop(lab.info.bounding_box, index === 1);
  labMessage(index < lab.passed.length ? stage.success : "", "success");
  labNavigation();
  syncVisionLab();
  setCameraView("workspace");
  if (!$("#lab-exercise").hidden) {
    if (index === 1) {
      showLabAnswer();
      setCameraView("detection");
    }
    if (index === 2) {
      showLabCross(lab.pixel);
      if (lab.pixel) requestLabPreview();
    }
    if (index === 0 || (index === 3 && canPreviewPick())) requestLabPreview();
  }
  $(".tab-panels").scrollTop = 0;
}

function setLabCrop(box, detection) {
  const crop = $("#lab-crop");
  crop.classList.toggle("select-point", !detection);
  $("#lab-edges").hidden = !detection;
  $("#lab-bounds").style.display = $("#lab-centroid").style.display = detection ? "" : "none";
  if (detection) {
    // Fit the frame to the rectangle, not the full image. The photo extends
    // behind the labels; the numbers remain in original D435 pixels.
    crop.setAttribute("viewBox", [box.x, box.y, box.width, box.height].join(" "));
    $("#lab-photo-frame").style.setProperty("--box-ratio", box.width / box.height);
    const edges = {left:box.x, right:box.x + box.width, top:box.y, bottom:box.y + box.height};
    for (const [edge, value] of Object.entries(edges)) {
      $("#lab-edges .edge-" + edge + " strong").textContent = value + " px";
    }
  } else {
    const width = Math.max(box.width + 40, box.height + 28);
    crop.setAttribute("viewBox", [box.x + (box.width - width)/2, box.y - 12, width, box.height + 24].join(" "));
  }
}

function setLabImage(sample) {
  const {bounding_box:box, image_size:size, contour, pixel} = sample.info;
  $("#lab-rgb").setAttribute("href", "data:image/jpeg;base64," + sample.rgb);
  for (const k of ["width", "height"]) $("#lab-rgb").setAttribute(k, size[k]);
  $("#lab-outline").setAttribute("points", contour.map(p => p.join(",")).join(" "));
  for (const k of ["x", "y", "width", "height"]) $("#lab-bounds").setAttribute(k, box[k]);
  $("#lab-centroid").setAttribute("cx", pixel.u);
  $("#lab-centroid").setAttribute("cy", pixel.v);
}

function showLabCross(point) {
  const cross = $("#lab-cross");
  cross.style.display = point ? "" : "none";
  if (point) cross.setAttribute("transform", "translate(" + point.join(" ") + ")");
}

function showLabAnswer() {
  const u = $("#lab-u").valueAsNumber, v = $("#lab-v").valueAsNumber;
  const complete = Number.isFinite(u) && Number.isFinite(v);
  showLabCross(complete ? [u, v] : null);
  const {pixel} = lab.info;
  $("#lab-difference").textContent = complete ? "Distance to centroid: " +
    Math.hypot(u - pixel.u, v - pixel.v).toFixed(1) + " px" : "Your answer appears as a blue cross.";
}

function labBody() {
  switch (lab.step) {
    case 0: return {correction_mm:["x", "y", "z"].map(axis => $("#lab-correction-" + axis).valueAsNumber)};
    case 1: return {u:$("#lab-u").valueAsNumber, v:$("#lab-v").valueAsNumber};
    case 2: return {pixel:lab.pixel};
    case 3: return lab.pose === "lift" ? {pose:lab.pose, lift:$("#lab-lift").valueAsNumber} :
      {pose:lab.pose, position_mm:labAxes.map(axis => $("#lab-position-" + axis).valueAsNumber)};
  }
}

function showLabDistance(distance) {
  const output = $("#lab-error-mm");
  output.classList.toggle("aligned", Number.isFinite(distance) && distance < 2);
  // Don't round a passing distance up to the strict 2 mm boundary.
  output.textContent = !Number.isFinite(distance) ? "—" :
    distance < 2 && distance >= 1.995 ? "< 2 mm" : distance.toFixed(2) + " mm";
}

function showLabPoint(result) {
  const mm = point => point.map(x => Math.round(x * 1000)).join(", ") + " mm";
  $("#lab-depth").textContent = "Pixel (" + result.pixel.join(", ") + ") · Depth " + Math.round(result.camera[2] * 1000) + " mm";
  $("#lab-camera").textContent = mm(result.camera);
  $("#lab-base").textContent = mm(result.base);
  $("#lab-points").hidden = false;
  $("#lab-base-row").hidden = !lab.transformed;
  $("#lab-transform").hidden = lab.transformed;
}

async function sendLabExercise(check) {
  const stage = labStages[lab.step];
  const version = ++lab.request;
  if (check && lab.step === 2 && !lab.transformed) {
    labMessage(lab.pixel ? "Show your point in the robot frame first." : "Select a point on the box first.", "error");
    return;
  }
  if (check) {
    lab.busy = true;
    labNavigation();
  }
  try {
    const body = {sample:lab.sample, stage:stage.id, check, ...labBody()};
    const result = await api("/api/code-lab/exercise", {method:"POST", body});
    if (version !== lab.request) return;
    if (lab.step === 0) showLabDistance(result.error_mm);
    if (lab.step === 2) showLabPoint(result);
    if (lab.step === 3) showLabGuidance(result.guidance);
    appState.labOverlay = lab.step === 0 || lab.step === 3 || (lab.step === 2 && lab.transformed);
    if (appState.labOverlay) appState.refreshFrame?.();
    if (check) {
      lab.passed = result.passed.slice(0, lab.step + 1);
      if (lab.step === 3) {
        lab.pick.checked = result.checked;
        lab.pick.token = result.run_token;
        if (result.run_token) {
          labMessage("All three poses are ready. Run the manipulation to test your grasp.", "success");
        } else {
          selectLabPose(labPoses[result.checked.length]);
          requestLabPreview();
        }
      } else {
        labMessage(stage.success, "success");
      }
    }
  } catch (error) {
    if (version !== lab.request) return;
    labMessage(error.message, "error");
    // Check can interrupt the last slider update. Restore the current preview.
    if (check && (lab.step === 0 || (lab.step === 3 && canPreviewPick()))) requestLabPreview();
    if (lab.step === 2) $("#lab-points").hidden = true;
  } finally {
    if (check) {
      lab.busy = false;
      labNavigation();
    }
  }
}

function requestLabPreview(delay = 0) {
  clearTimeout(lab.timer);
  lab.request++;
  // Update continuously while a correction slider is dragged, not just on release.
  if (lab.step === 0 || lab.step === 3) delay = Math.max(0, lab.lastPreview + 60 - performance.now());
  lab.timer = setTimeout(() => {
    if (lab.step === 0 || lab.step === 3) lab.lastPreview = performance.now();
    sendLabExercise(false);
  }, delay);
}

function changeLabAnswer() {
  lab.request++;
  if (lab.passed.length > lab.step) {
    lab.passed = lab.passed.slice(0, lab.step);
    invalidateVision();
  }
  if (lab.step < 3) {
    lab.pick = newLabPick();
    lab.pose = "pregrasp";
  }
  labMessage();
  labNavigation();
}

function selectLabPixel(pixel, transformed = false) {
  changeLabAnswer();
  lab.pixel = pixel;
  lab.transformed = transformed;
  appState.labOverlay = false;
  if (transformed) setCameraView("workspace");
  $("#lab-points").hidden = true;
  $("#lab-depth").textContent = "Pixel (" + pixel.join(", ") + ")";
  showLabCross(pixel);
  requestLabPreview();
}

function canPreviewPick() {
  const robot = appState.robot;
  return !lab.pick.run && robot.at_home && robot.gripper <= .001 &&
    !robot.motion_active && !robot.sequence?.running && !robot.object_grasped;
}

function showLabGuidance(directions) {
  $$("#lab-position .lab-direction").forEach((label, index) => {
    const d = directions?.[index];
    label.textContent = d == null ? "" : d > 0 ? "Increase →" : d < 0 ? "← Decrease" : "✓ Aligned";
    label.classList.toggle("aligned", d === 0);
  });
}

function selectLabPose(pose) {
  lab.pose = pose;
  const drafts = lab.pick.drafts;
  if (!drafts[pose]) {
    drafts[pose] = pose === "grasp" ? [...drafts.pregrasp] :
      appState.robot.tcp.position.map(value => Math.round(value * 1000));
  }
  const values = pose === "lift" ? [drafts.lift] : drafts[pose];
  const sliders = pose === "lift" ? [$("#lab-lift")] : $$("#lab-position input");
  sliders.forEach((slider, index) => {
    slider.value = values[index];
    slider.previousElementSibling.textContent = slider.value + " mm";
  });
  showLabGuidance();
  const horizontal = lab.info?.grasp_pose?.pregrasp_offset[0] < 0;
  $("#lab-pose-note").textContent = {
    pregrasp:"Start with open fingers, 60–100 mm " + (horizontal ? "before the grasp along X." : "above the grasp along Z."),
    grasp:"Move the fingers around the box. Align the blue marker with the green ring.",
    lift:"Close the fingers and lift more than 40 mm. X and Y stay fixed."
  }[pose];
  renderLabPick();
}

function renderLabPick() {
  const pick = lab.pick, robot = appState.robot, sequence = robot.sequence || {};
  const current = pick.run && sequence.id === pick.run;
  const activePose = current && sequence.running ?
    ({ "Pre-grasp":"pregrasp", Grasp:"grasp", Close:"grasp", Lift:"lift" })[sequence.step_label] : lab.pose;
  const running = Boolean(sequence.running || robot.motion_active);
  const enabled = canPreviewPick();
  const locked = !enabled || lab.busy;
  const passed = lab.passed.length === 4;
  for (const [index, button] of $$("[data-lab-pose]").entries()) {
    const checked = index < pick.checked.length;
    button.disabled = locked || index > pick.checked.length;
    button.setAttribute("aria-pressed", String(button.dataset.labPose === activePose));
    button.classList.toggle("passed", checked);
    const title = (checked ? "✓ " : (index + 1) + ". ") + ["Pre-grasp", "Grasp", "Lift"][index];
    if (button.textContent !== title) button.textContent = title;
  }
  $("#lab-position").hidden = !enabled || lab.pose === "lift";
  $("#lab-height").hidden = !enabled || lab.pose !== "lift";
  $("#lab-pose-note").hidden = !enabled;
  for (const input of $$("#lab-manipulation input")) input.disabled = locked;
  $("#lab-check").hidden = !enabled || pick.checked.includes(lab.pose);
  $("#lab-run-pick").hidden = !enabled || !pick.token;
  $("#lab-run-pick").disabled = locked;
  $("#lab-reset-pick").disabled = lab.busy || running;
  $("#lab-next").disabled = lab.busy || running;
  $("#lab-hint").hidden = !enabled;
  const progress = $("#lab-run-steps");
  progress.hidden = Boolean(enabled);
  if (enabled) return;
  appState.labOverlay = Boolean(current && !$("#panel-code-lab").hidden);
  const text = current && sequence.running ? ("Step " + sequence.current_step + "/6 · " + (sequence.step_label || "Home")) :
    current && sequence.status === "completed" ? "Home → Open → Pre-grasp → Grasp → Close → Lift ✓" :
    current && sequence.error ? sequenceFailure(sequence) :
    running ? "Wait for the robot to stop." : pick.run ? "Run stopped. Reset to try again." :
    "Select Reset to return to Home with open fingers.";
  if (progress.textContent !== text) progress.textContent = text;
  if (current && !sequence.running && sequence.status === "completed" && !passed) {
    lab.passed = labStages.slice(0, 4).map(stage => stage.id);
    labMessage(labStages[3].success, "success");
    labNavigation();
  }
}

async function runLabPick() {
  if (lab.busy || !canPreviewPick() || !lab.pick.token) return;
  clearTimeout(lab.timer);
  lab.request++;
  lab.busy = true;
  $("#lab-help").hidden = true;
  $("#lab-hint").setAttribute("aria-expanded", "false");
  labMessage();
  labNavigation();
  try {
    const result = await api("/api/code-lab/manipulation/run", {method:"POST",
      body:{sample:lab.sample, run_token:lab.pick.token}});
    lab.pick.run = result.started;
    if (!$("#panel-code-lab").hidden) {
      appState.labOverlay = true;
      setCameraView("workspace");
    }
    await refreshState();
  } catch (error) {
    labMessage(error.message, "error");
  } finally {
    lab.busy = false;
    labNavigation();
  }
}

async function resetLabPick(next = false) {
  if (lab.busy || appState.robot.sequence?.running) return;
  clearTimeout(lab.timer);
  lab.request++;
  lab.busy = true;
  labNavigation();
  try {
    const result = await api("/api/code-lab/manipulation/reset", {method:"POST", body:{sample:lab.sample}});
    lab.info.scene_revision = result.scene_revision;
    lab.info.grasp_revision = result.grasp_revision;
    lab.pick.run = null;
    await refreshState();
    if (!lab.pick.token) {
      lab.pick = newLabPick();
      lab.pose = "pregrasp";
    }
    showLabStep(next && result.passed.includes("manipulation") ? 4 : 3);
    if (lab.step === 3) labMessage();
  } catch (error) {
    labMessage(error.message, "error");
  } finally {
    lab.busy = false;
    labNavigation();
  }
}

function navigateLabStep(index) {
  if (index === 4 && lab.pick.run) return resetLabPick(true);
  showLabStep(index);
}

function restartVisionLab() {
  leaveVisionLab();
  invalidateVision();
  Object.assign(lab, {sample:null, info:null, passed:[], pixel:null, transformed:false});
  showLabDistance(null);
  $("#lab-u").value = $("#lab-v").value = "";
  $("#lab-points").hidden = true;
  $("#lab-depth").textContent = "Click a pixel inside the white outline.";
  for (const slider of $$(".lab-slider input")) {
    slider.value = slider.defaultValue;
    slider.previousElementSibling.textContent = slider.value + " mm";
  }
  lab.pick = newLabPick();
  lab.pose = "pregrasp";
  showLabStep(0);
}

async function startLabSample() {
  if (visionCalibrationLocked()) return $("#tab-calibration").click();
  if (!appState.robot.object?.enabled) return $("#vision-enable").click();
  restartVisionLab();
  const version = ++lab.request;
  lab.busy = true;
  syncVisionLab();
  try {
    const sample = await api("/api/code-lab/exercise", {method:"POST", body:{stage:"capture"}});
    if (version !== lab.request) return;
    lab.sample = sample.sample;
    lab.info = sample.info;
    setLabImage(sample);
    showLabStep(0);
  } catch (error) {
    if (version === lab.request) toast(error.message, "error");
  } finally {
    lab.busy = false;
    labNavigation();
    syncVisionLab();
  }
}

function canFillLabAnswer(request) {
  if (lab.busy || appState.visionPending || appState.robot.sequence?.running) return false;
  if (request.task_id) {
    return appState.advancedLab && !codeLabFinalStageSelected &&
      $("#code-lab-editor").dataset.taskId === request.task_id &&
      !window.codeLabGetCompletion()[request.task_id];
  }
  if (request.stage === "application") return !$("#vision-challenge").hidden && !appState.visionTarget;
  if (request.stage === "manipulation" && request.pose !== lab.pose) return false;
  return !$("#lab-exercise").hidden && lab.sample === request.sample &&
    labStages[lab.step].id === request.stage && !$("#lab-check").hidden;
}

function fillLabAnswer(request, example) {
  // Follow the same preview, draft and validation paths as manual input.
  function write(selector, value) {
    const field = $(selector);
    if (field.value === String(value)) return;
    field.value = value;
    field.dispatchEvent(new Event("input", {bubbles:true}));
  }
  if (request.task_id) {
    const task = CODE_LAB_TASKS.find(t => t.id === request.task_id);
    const draft = $("#code-lab-source").value;
    if (draft.trim() && draft !== task.starter && draft !== example.reference &&
        !window.confirm("Replace your current Python draft with this example?")) return null;
    write("#code-lab-source", example.reference);
    return $("#code-lab-run");
  }
  const answer = example.answer;
  switch (request.stage) {
    case "calibration":
      ["x", "y", "z"].forEach((axis, i) => write("#lab-correction-" + axis, answer.correction_mm[i]));
      break;
    case "detection":
      write("#lab-u", answer.u);
      write("#lab-v", answer.v);
      break;
    case "localisation":
      selectLabPixel(answer.pixel, true);
      break;
    case "manipulation":
      if (request.pose === "lift") write("#lab-lift", answer.lift);
      else labAxes.forEach((axis, i) => write("#lab-position-" + axis, answer.position_mm[i]));
      break;
    case "application":
      write("#vision-place-x", answer.x);
      write("#vision-place-y", answer.y);
      if (appState.advancedLab) {
        for (const axis of ["x", "y", "z"]) write("#vision-offset-" + axis, 0);
      }
      appState.visionMessage = null;
      updateVisionChallengeState();
      return $("#vision-build-target");
  }
  return $("#lab-check");
}

function setupLabInstructor() {
  const dialog = $("#lab-instructor-dialog");
  const input = $("#lab-instructor-pin");
  const field = $("#lab-instructor-field");
  const error = $("#lab-instructor-error");
  const notes = $("#lab-instructor-notes");
  const submit = $("#lab-instructor-submit");
  const fill = $("#lab-instructor-fill");
  const close = $("#lab-instructor-close");
  let request;

  $("#lab-instructor").onclick = () => {
    const python = appState.advancedLab && !codeLabFinalStageSelected;
    const task = python
      ? CODE_LAB_TASKS.find(t => t.id === $("#code-lab-editor").dataset.taskId)
      : labStages[appState.advancedLab ? 4 : lab.step];
    $("#lab-instructor-title").textContent = "Instructor · " + task.title;
    notes.classList.toggle("python", python);
    request = python ? {task_id:task.id} : {stage:task.id, sample:lab.sample, pixel:lab.pixel, pose:lab.pose};
    dialog.showModal();
  };
  close.onclick = () => dialog.close();
  dialog.onclose = () => {
    request = null;
    fill.onclick = null;
    fill.hidden = true;
    input.value = notes.textContent = error.textContent = "";
    notes.hidden = error.hidden = true;
    field.hidden = submit.hidden = submit.disabled = false;
  };
  document.addEventListener("visibilitychange", () => {
    if (document.hidden && dialog.open) dialog.close();
  });
  $("#lab-instructor-form").onsubmit = async event => {
    event.preventDefault();
    if (submit.disabled || submit.hidden) return;
    const current = request;
    submit.disabled = true;
    error.hidden = true;
    try {
      const body = {...current, pin:input.value};
      input.value = "";
      const result = await api("/api/code-lab/instructor", {method:"POST", body});
      if (!dialog.open || request !== current) return;
      notes.textContent = result.reference;
      notes.hidden = false;
      field.hidden = submit.hidden = true;
      fill.hidden = !canFillLabAnswer(current);
      fill.onclick = () => {
        if (!dialog.open || request !== current || !canFillLabAnswer(current)) {
          dialog.close();
          return;
        }
        const next = fillLabAnswer(current, result);
        if (!next) return;
        dialog.close();
        next.focus();
      };
      close.focus();
    } catch (err) {
      if (!dialog.open || request !== current) return;
      error.textContent = err.message;
      error.hidden = false;
      input.focus();
    } finally {
      if (request === current) submit.disabled = false;
    }
  };
}

function setupVisionLab() {
  setupLabInstructor();
  for (const [i, stage] of labStages.entries()) {
    const button = document.createElement("button");
    button.type = "button";
    button.innerHTML = "<span></span>" + stage.title;
    button.onclick = () => navigateLabStep(i);
    $("#lab-steps").append(button);
  }
  $("#lab-advanced").onclick = () => {
    if (appState.visionTarget && !appState.visionSubmitted &&
        !window.confirm("Switch exercises and clear this preview? Saved sequences will stay in Sequences.")) return;
    appState.advancedLab = !appState.advancedLab;
    invalidateVision();
    codeLabFinalStageSelected = false;
    applyMode();
    openVisionLab();
  };
  $("#lab-begin").onclick = startLabSample;
  $("#lab-restart").onclick = () => {
    if (!lab.passed.length || window.confirm("Restart the five exercises? Your calibration and saved sequences will stay.")) {
      restartVisionLab();
    }
  };
  $("#lab-hint").onclick = event => {
    $("#lab-help").hidden = !$("#lab-help").hidden;
    event.currentTarget.setAttribute("aria-expanded", String(!$("#lab-help").hidden));
  };
  $("#lab-next").onclick = () => navigateLabStep(lab.step + 1);
  $("#lab-run-pick").onclick = runLabPick;
  $("#lab-reset-pick").onclick = () => resetLabPick();
  $("#lab-check").onclick = () => {
    clearTimeout(lab.timer);
    sendLabExercise(true);
  };
  for (const slider of $$(".lab-slider input")) {
    slider.previousElementSibling.textContent = slider.value + " mm";
    slider.oninput = () => {
      slider.previousElementSibling.textContent = slider.value + " mm";
      if (lab.step === 3) {
        const draft = labBody();
        lab.pick.drafts[lab.pose] = draft.position_mm ?? draft.lift;
        lab.pick.checked = lab.pick.checked.slice(0, labPoses.indexOf(lab.pose));
        lab.pick.token = null;
        if (lab.pose === "pregrasp") delete lab.pick.drafts.grasp;
        showLabGuidance();
      }
      changeLabAnswer();
      if (appState.cameraView !== "workspace") setCameraView("workspace");
      requestLabPreview(70);
    };
  }
  for (const button of $$("[data-lab-pose]")) {
    button.onclick = () => {
      labMessage();
      selectLabPose(button.dataset.labPose);
      setCameraView("workspace");
      requestLabPreview();
    };
  }
  $("#lab-u").oninput = $("#lab-v").oninput = () => {
    changeLabAnswer();
    showLabAnswer();
  };
  $("#lab-crop").onclick = event => {
    if (lab.step !== 2) return;
    const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(event.currentTarget.getScreenCTM().inverse());
    selectLabPixel([Math.round(point.x), Math.round(point.y)]);
  };
  $("#lab-centre-pixel").onclick = () => selectLabPixel([lab.info.pixel.u, lab.info.pixel.v]);
  $("#lab-transform").onclick = () => {
    lab.transformed = true;
    $("#lab-base-row").hidden = false;
    $("#lab-transform").hidden = true;
    appState.labOverlay = true;
    setCameraView("workspace");
  };
  $("#lab-random").onclick = event => withBusy(event.currentTarget, async () => {
    await randomVisionPose();
    appState.visionMessage = null;
    setCameraView("detection");
  }).catch(() => {});
}
