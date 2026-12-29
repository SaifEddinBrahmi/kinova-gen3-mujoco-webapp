"use strict";

function visionFormatPoint(point) {
  return point ? point.map(x => Number(x).toFixed(3)).join(", ") + " m" : "—";
}

function visionGraspPose(grasp) {
  if (![grasp?.position, grasp?.rpy_deg].every(v =>
    Array.isArray(v) && v.length === 3 && v.every(Number.isFinite))) return null;
  return [...grasp.position.map(x => Math.round(x * 1000)), ...grasp.rpy_deg];
}

function visionGraspInstructions(grasp) {
  const [dx, , dz] = grasp.pregrasp_offset;
  const [x, , z] = grasp.position;
  const mm = value => Math.round(value * 1000) + " mm";
  const front = dx < 0;
  const rows = [
    ["Open gripper", "0%"],
    ["Pre-grasp pose", front ? "X = " + mm(x + dx) : "Z = " + mm(z + dz)],
    ["Grasp pose", front ? "X = " + mm(x) : "Z = " + mm(z)],
    ["Close gripper", Math.round(grasp.closure * 100) + "%"],
    ["Lift", "Z = " + mm(z + grasp.lift_height)],
  ];
  return rows.map(([step, command]) =>
    `<tr><th scope="row">${step}</th><td>${command}</td></tr>`).join("");
}

function visionCalibrationLocked() {
  return appState.mode === "s2" && appState.robot.backend !== "mc_rtc" &&
    !["student", "reference"].includes(appState.robot.calibration?.active_source);
}

function renderRobotMeasurements(info) {
  const locked = visionCalibrationLocked();
  const current = !locked && (appState.robot.backend === "mc_rtc" ||
    info.scene_revision === appState.robot.scene_revision);
  $("#vision-calibration-lock").hidden = !locked;
  $("#vision-base-frame").hidden = locked;
  $("#vision-comparison").hidden = locked;
  const centre = current ? visionFormatPoint(info.object_center_m) : "—";
  if ($("#vision-centre").textContent !== centre) $("#vision-centre").textContent = centre;
  ["x", "y", "z"].forEach((axis, i) => {
    const cell = $("#vision-base-" + axis);
    const value = current && info.detected && info.base_point_m
      ? formatNumber(info.base_point_m[i], 3) + " m" : "-- m";
    if (cell.textContent !== value) cell.textContent = value;
  });
}

function renderGraspPose() {
  const robot = appState.robot;
  const info = appState.frozenFrame?.info || appState.perception;
  const card = $("#vision-grasp");
  const reference = $("#action-grasp");
  card.hidden = appState.mode !== "s2" || robot.backend !== "kinematic" || visionCalibrationLocked();
  const stale = info.scene_revision == null || info.scene_revision !== robot.scene_revision ||
    info.grasp_revision !== robot.grasp_revision;
  const busy = robot.motion_active || robot.sequence?.running || robot.object_grasped;
  const pose = !card.hidden && robot.object?.enabled && !busy && !stale &&
    !robot.calibration?.board?.attached && info.ready && info.detected && visionGraspPose(info.grasp_pose);

  // Only carry a measurement the student saw in Vision into the manual editor.
  // Never write to the action's inputs or change a saved pose.
  if (!pose || appState.graspScene !== robot.scene_revision) appState.graspScene = null;
  if (!$("#panel-vision").hidden && pose) {
    appState.graspScene = robot.scene_revision;
    const instructions = visionGraspInstructions(info.grasp_pose);
    for (const body of [$("#vision-approach-note"), $("#action-grasp-note")]) {
      if (body.innerHTML !== instructions) body.innerHTML = instructions;
    }
    for (const list of $$(".grasp-values")) {
      $$("dd", list).forEach((cell, i) => {
        const value = pose[i] + (i < 3 ? " mm" : "°");
        if (cell.textContent !== value) cell.textContent = value;
      });
    }
  }
  reference.hidden = appState.graspScene == null;
  $("#vision-grasp .grasp-values").hidden = !pose;
  const note = $("#vision-grasp-note");
  const message = !robot.object?.enabled ? "Activate the object to see the grasp pose." :
    busy ? "Wait for the robot to stop and release the object." :
    stale && appState.frozenFrame ? "The scene changed. Resume live to measure again." :
    stale || !info.ready ? "Waiting for a new camera image." :
    !info.detected ? "Object not detected. Check the mask or try Random pose." :
    !pose ? "Show the whole box in its default orientation. Use Object → Restore default or Random pose." :
    "Actions → + → Pose: enter these values for the grasp.";
  if (note.textContent !== message) note.textContent = message;
}

function resumeVision() {
  if (!appState.frozenFrame) return;
  appState.frozenFrame = null;
  $("#frame-status").textContent = "Live";
  $("#vision-freeze").textContent = "Freeze image";
  appState.refreshFrame?.();
  refreshPerception();
}

function visionPoseChoices([currentX, currentY]) {
  // Keep the 10 mm grid within reach for both the pick and the default -150 mm Y transfer.
  const choices = [];
  for (let x = 550; x <= 750; x += 10) {
    for (let y = -100; y <= 150; y += 10) {
      if (Math.hypot(x - currentX * 1000, y - currentY * 1000) < 9) continue;
      choices.push([x / 1000, y / 1000, 0.07175]);
    }
  }
  return choices;
}

async function randomVisionPose() {
  resumeVision();
  const choices = visionPoseChoices(appState.robot.object.position);
  const position = choices[Math.floor(Math.random() * choices.length)];
  await api("/api/object/pose", {method:"POST", body:{
    position, quaternion:[Math.SQRT1_2, 0, 0, Math.SQRT1_2], on_surface:true
  }});
  await refreshState();
  setTimeout(refreshPerception, 350);
}

function setupVision() {
  $("#vision-calibrate").onclick = () => $("#tab-calibration").click();
  $("#action-grasp details").before($("#vision-grasp .grasp-values").cloneNode(true));
  $("#action-grasp .grasp-values").hidden = false;
  const steps = $("#vision-approach .grasp-steps").cloneNode(true);
  steps.querySelector("tbody").id = "action-grasp-note";
  $("#action-grasp details").append(steps);
  $("#vision-enable").onclick = () => {
    resumeVision();
    $("#object-toggle").click();
    setTimeout(refreshPerception, 350);
  };
  $("#vision-random").onclick = event => withBusy(event.currentTarget, async () => {
    await randomVisionPose();
    setCameraView("detection");
  }).catch(() => {});
  $("#vision-freeze").onclick = event => withBusy(event.currentTarget, async () => {
    if (appState.frozenFrame) {
      resumeVision();
      setCameraView(appState.cameraView);
      return;
    }
    const frame = await api("/api/perception/snapshot");
    if ($("#panel-vision").hidden) return;
    appState.charucoOverlay = false;
    appState.frozenFrame = frame;
    $("#frame-status").textContent = "Frozen";
    $("#vision-freeze").textContent = "Resume live";
    setCameraView(appState.cameraView === "workspace" ? "detection" : appState.cameraView);
    renderPerception();
  }).catch(() => {});
}

let captureDemo = null;

function showCalibrationCamera() {
  if (!["workspace", "rgb"].includes(appState.cameraView)) setCameraView("rgb");
}

function calibrationRequest(step) {
  if (step === "capture") {
    return {method:"POST", body:{return_home:$("#calibration-home-each").checked}};
  }
  return step ? {method:"POST"} : {};
}

function setupReferenceCalibration() {
  const dialog = $("#reference-dialog");
  const input = $("#reference-pin");
  const submit = $("#reference-submit");
  const error = $("#reference-error");
  $("#calibration-restore").onclick = () => dialog.showModal();
  $("#reference-cancel").onclick = () => dialog.close();
  dialog.onclose = () => {
    input.value = "";
    error.hidden = true;
  };
  $("#reference-form").onsubmit = async event => {
    event.preventDefault();
    if (submit.disabled) return;
    submit.disabled = true;
    error.hidden = true;
    try {
      await api("/api/calibration/restore", {method:"POST", body:{pin:input.value}});
      dialog.close();
      await refreshState();
    } catch (reason) {
      error.textContent = reason.message;
      error.hidden = false;
      input.select();
    } finally {
      submit.disabled = false;
    }
  };
}

function canAutoCapture() {
  return appState.robot.role === "instructor" && appState.mode === "s2" && appState.robot.backend === "kinematic";
}

function renderCaptureReview(state, samples) {
  const progress = $("#capture-progress");
  progress.max = state.route?.target || 20;
  progress.value = samples.length;
  const auto = $("#capture-auto");
  auto.hidden = !canAutoCapture();
  auto.textContent = captureDemo ? "Stop auto capture" : "Auto capture";
  const homePending = ["returning", "blocked", "interrupted"].includes(state.home);
  const unavailable = !state.route?.target || homePending || samples.length >= progress.max;
  auto.disabled = auto.hidden || (!captureDemo && (unavailable || state.route?.exhausted || motionIsRunning() || appState.robot.motion_active));
  const option = $("#calibration-home-each");
  option.disabled = unavailable || !!captureDemo;
  const review = $("#capture-list");
  $("#capture-review").hidden = !samples.length;
  const key = samples.map(s => s.index).join(",");
  if (review.dataset.poses !== key) {
    review.dataset.poses = key;
    $("#capture-image").hidden = true;
    review.replaceChildren(...samples.map((sample, index) => {
      const button = document.createElement("button");
      button.type = "button";
      button.className = "button secondary";
      button.textContent = "Pose " + (sample.index + 1);
      button.onclick = () => {
        const image = $("#capture-image");
        image.src = "/api/calibration/samples/" + index + "?t=" + Date.now();
        image.alt = button.textContent + " · " + sample.corners + " detected corners";
        image.hidden = false;
      };
      return button;
    }));
    if (!samples.length) review.textContent = "Capture a pose to review its image.";
  }
  const format = transform => transform?.matrix?.map(row =>
    row.map(x => x.toFixed(5).padStart(10)).join(" ")).join("\n") || "Not computed";
  const text = [
    state.reference && "Reference\n" + format(state.reference),
    state.estimate && "Estimate\n" + format(state.estimate),
  ].filter(Boolean).join("\n\n");
  $("#calibration-matrices").hidden = !text;
  if ($("#capture-matrix").textContent !== text) $("#capture-matrix").textContent = text;
}

function stopDemo() {
  if (captureDemo) captureDemo.abort();
}

function leaveCalibration() {
  stopDemo();
  appState.charucoOverlay = false;
  setCameraView("workspace");
  api("/api/calibration/leave", {method:"POST"}).then(() => refreshState()).catch(error => toast(error.message, "error"));
}

function setupCaptureDemo() {
  $("#calibration-home-each").onchange = renderCalibration;
  for (const id of ["stop-button","cancel-motion-button","reset-button","calibration-reset"]) {
    $("#" + id).addEventListener("click", stopDemo);
  }
  $("#capture-auto").onclick = async () => {
    if (captureDemo) {
      stopDemo();
      await api("/api/cancel", {method:"POST"}).catch(error => toast(error.message, "error"));
      return;
    }
    if (!canAutoCapture() || motionIsRunning()) return;
    showCalibrationCamera();
    captureDemo = new AbortController();
    const {signal} = captureDemo;
    const pause = async ms => {
      await new Promise(resolve => setTimeout(resolve, ms));
      signal.throwIfAborted();
    };
    const step = async name => {
      signal.throwIfAborted();
      const state = await api("/api/calibration" + (name ? "/" + name : ""), calibrationRequest(name));
      signal.throwIfAborted();
      appState.calibration = state;
      renderCalibration();
      return state;
    };
    try {
      let state = await step();
      while (state.samples.length < state.route.target) {
        if (state.route.exhausted) break;
        if (!state.route.candidate || state.readiness.already_captured) state = await step("next");
        if (state.route.exhausted) break;
        if (!state.readiness.capture_ready && state.status !== "moving") {
          // Give students time to see the orange target before the robot moves.
          appState.refreshFrame?.();
          await pause(900);
          if (state.status !== "detection_failed") state = await step("move");
        }
        const deadline = performance.now() + 20000;
        let failedAt = null;
        while (!state.readiness.capture_ready) {
          // Skip only a persistent bad view at a stationary pose. Never skip
          // a blocked motion, stale camera, or interrupted return to Home.
          if (state.status === "detection_failed" && state.readiness.pose_reached && state.readiness.sensor_updated) {
            failedAt ??= performance.now();
            if (performance.now() - failedAt >= 1500) break;
          } else failedAt = null;
          if (performance.now() > deadline) throw new Error("Pose not ready. Check the arm and camera before retrying.");
          await pause(250);
          state = await step();
        }
        if (!state.readiness.capture_ready) {
          state = await step("skip");
          continue;
        }
        await pause(550);
        state = await step("capture");
        const homeDeadline = performance.now() + 30000;
        while (state.home === "returning") {
          if (performance.now() > homeDeadline) throw new Error("Still returning Home. Check the arm before continuing.");
          await pause(250);
          state = await step();
        }
        if (state.home === "blocked" || state.home === "interrupted") {
          throw new Error("Capture saved. Check the workspace and retry Return home.");
        }
      }
      toast(state.route.exhausted ? "No new poses left. Review the skipped poses." : "Observation target reached.");
    } catch (error) {
      if (!signal.aborted) toast(error.message, "error");
    } finally {
      captureDemo = null;
      await refreshState();
    }
  };
}

let visionRevision = 0;
function invalidateVision(reason = "Settings changed. Build a new preview.") {
  visionRevision++;
  if (!appState.visionTarget) return;
  appState.visionTarget = appState.visionSequence = null;
  appState.visionSubmitted = false;
  appState.visionMessage = reason;
  api("/api/code-lab/clear", {method:"POST"}).catch(error => toast(error.message, "error"));
  updateVisionChallengeState();
}

function updateVisionChallengeState() {
  if (appState.mode !== "s2") return;
  const robot = appState.robot;
  const enabled = Boolean(robot.object?.enabled);
  $("#vision-enable").hidden = enabled;
  $("#vision-freeze").hidden = !enabled && !appState.frozenFrame;
  $("#vision-random").hidden = !enabled || robot.backend === "mc_rtc";
  $("#vision-random").disabled = !!(robot.object_grasped || robot.motion_active || motionIsRunning() || $("#vision-random").dataset.pending);
  const target = appState.visionTarget;
  $("#vision-place-z").value = String(Math.round((target?.placement_dz || 0) * 10000) / 10);
  const sequence = appState.visionSequence;
  const status = robot.sequence || {};
  const matching = sequence && status.id === sequence.id;
  const result = matching && status.vision?.plan_id === target?.id ? status.vision : null;
  const moved = target && !matching && robot.tcp?.position &&
    Math.hypot(...target.start.map((x, i) => x - robot.tcp.position[i])) > .002;
  if (target && !status.running && (moved || robot.scene_revision !== target.scene || robot.zone_revision !== target.zones)) {
    invalidateVision("Scene changed. Detect the object again.");
    return;
  }
  const done = result?.verified && status.status === "completed" && !status.running;
  const busy = status.running || robot.motion_active || appState.visionPending;
  const guided = !appState.advancedLab;
  if (guided) {
    const last = $("#lab-steps button:last-child");
    last.classList.toggle("passed", Boolean(done));
    const glyph = $("span", last);
    const mark = done ? "✓" : "5";
    if (glyph.textContent !== mark) glyph.textContent = mark;
    const caption = done ? "Try another pose" : "Random pose";
    if ($("#lab-random").textContent !== caption) $("#lab-random").textContent = caption;
  }
  const passed = guided ? lab.passed.length : Object.values(window.codeLabGetCompletion()).filter(Boolean).length;
  const required = guided ? 4 : CODE_LAB_TASKS.length;
  const locked = visionCalibrationLocked();
  $("#lab-random").disabled = Boolean(locked || busy || !enabled || robot.object_grasped || $("#lab-random").dataset.pending);
  $("#vision-preview-key").hidden = $("#trajectory-control").hidden = !visionPreviewVisible();
  $("#vision-build-target").disabled = Boolean(locked || busy || !enabled || passed !== required || robot.backend === "mc_rtc" || $("#lab-random").dataset.pending);
  $("#vision-prepare-actions").disabled = Boolean(busy || !target || sequence);
  $("#vision-prepare-actions").hidden = !target || Boolean(sequence);
  for (const input of $$(".vision-challenge-grid input[type=number]")) input.disabled = Boolean(status.running);
  $("#vision-submission").hidden = !done || Boolean(appState.visionSubmitted);
  $("#vision-submit").disabled = Boolean(busy || !done || appState.visionSubmitted);
  const message = locked ? "Camera calibration is required to calculate robot coordinates." : appState.visionMessage || (
    !enabled ? "Activate the object in Vision first." :
    passed < required ? "Complete the exercises first (" + passed + "/" + required + " passed)." :
    !target ? "Keep the robot still. Preview the path before saving." :
    !sequence ? "Check the destination, then save the sequence." :
    matching && status.status === "waiting" ? "Next: " + sequenceStepText(status) :
    matching && status.running ? "Running " + sequence.name + " · step " + status.current_step + " of " + status.total_steps :
    result ? result.message + " Placement error: " + result.error_mm + " mm." :
    matching && status.error ? sequenceFailure(status) :
    "In Sequences, review and execute " + sequence.name + ".");
  const panel = $("#vision-challenge-status");
  if (panel.textContent !== message) panel.textContent = message;
  const failed = result || (matching && status.error) || (appState.visionMessage && !appState.visionSubmitted && !target);
  panel.className = "vision-challenge-status" + (done ? " success" : failed ? " error" : "");
  $("#trial-banner").hidden = !sequence;
  if (sequence) $("#trial-banner span").textContent = message;
  const summary = $("#vision-target-summary");
  $("#vision-path-details").hidden = !target;
  if (target && summary.dataset.id !== target.id) {
    summary.dataset.id = target.id;
    summary.replaceChildren(...[
      [target.depth_samples ? "Surface in base · " + target.depth_samples + " depths" : "Measured surface", target.surfaceBase],
      ["Pre-grasp", target.pregrasp], ["Gripper at pick", target.grasp], ["Lift", target.lift],
      ["Gripper at place", target.place], ["Object goal", target.objectGoal]
    ].map(([label, point]) => {
      const row = document.createElement("div");
      const title = document.createElement("small");
      title.textContent = label;
      const value = document.createElement("strong");
      value.textContent = visionFormatPoint(point);
      row.append(title, value);
      return row;
    }));
  }
}

function visionSettings() {
  function vector(prefix) {
    return ["x", "y", "z"].map(axis => {
      const input = $("#vision-" + prefix + "-" + axis);
      if (!Number.isFinite(input.valueAsNumber) || !input.reportValidity()) throw new Error("Enter whole millimetres for each axis.");
      return input.valueAsNumber / 1000;
    });
  }
  // The read-only Z field reports the preview's support-height change.
  return {offset:appState.advancedLab ? vector("offset") : [0, 0, 0], destination:[...vector("place").slice(0, 2), 0]};
}

function setupCodeLabIntegration() {
  for (const input of $$(".vision-challenge-grid input[type=number]")) {
    input.oninput = () => invalidateVision();
  }
  $("#vision-back").onclick = () => {
    const index = CODE_LAB_TASKS.findIndex(task => !codeLabTaskState(task).passed);
    $$("[data-code-task]")[index < 0 ? CODE_LAB_TASKS.length - 1 : index].click();
  };
  $("#trial-return").onclick = () => $("#tab-code-lab").click();
  const bind = (id, operation) => {
    $(id).onclick = async event => {
      appState.visionPending = true;
      appState.visionMessage = null;
      updateVisionChallengeState();
      try {
        await withBusy(event.currentTarget, operation);
      } catch (error) {
        appState.visionMessage = error.message;
      } finally {
        appState.visionPending = false;
        updateVisionChallengeState();
      }
    };
  };
  bind("#vision-build-target", async () => {
    const version = ++visionRevision;
    const source = appState.advancedLab ? {sources:window.codeLabGetStudentSources()} : {sample:lab.sample};
    const body = {...visionSettings(), ...source};
    appState.visionTarget = appState.visionSequence = null;
    appState.visionSubmitted = false;
    const target = await api("/api/code-lab/pipeline", {method:"POST", body});
    if (version !== visionRevision) {
      await api("/api/code-lab/clear", {method:"POST"});
      throw new Error("Settings changed. Detect again.");
    }
    await refreshState();
    appState.visionTarget = target;
    $("#trajectory-toggle").checked = false;
    setCameraView("workspace");
  });
  bind("#vision-prepare-actions", async () => {
    const version = visionRevision;
    const sequence = await api("/api/code-lab/prepare", {method:"POST", body:{id:appState.visionTarget.id, ...visionSettings()}});
    await Promise.all([loadActions(), loadSequences()]);
    if (version !== visionRevision) return;
    appState.visionSequence = sequence;
    closeSequenceEditor();
    $("#tab-sequences").click();
    setCameraView("workspace");
    renderSequences();
    toast("Saved " + sequence.name);
  });
  bind("#vision-submit", async () => {
    const student = $("#vision-student-name").value.trim();
    if (!student) throw new Error("Enter your name and group.");
    const result = await api("/api/submissions", {method:"POST", body:{
      student, challenge:"vision-guided-pick-place", sequence_completed:true,
      sequence_id:appState.visionSequence.id, plan_id:appState.visionTarget.id
    }});
    appState.visionSubmitted = true;
    appState.visionMessage = "Saved on this server · " + result.id;
    toast(result.message);
  });
}
