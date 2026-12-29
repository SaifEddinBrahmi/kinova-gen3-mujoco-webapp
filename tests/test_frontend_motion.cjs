"use strict";

const assert = require("node:assert/strict");
const { readFileSync } = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const source = readFileSync(path.join(__dirname, "../frontend/app.js"), "utf8");
const visionSource = readFileSync(path.join(__dirname, "../frontend/s2.js"), "utf8");
const labSource = readFileSync(path.join(__dirname, "../frontend/vision_lab.js"), "utf8");
const markup = readFileSync(path.join(__dirname, "../frontend/index.html"), "utf8");

function runFrontend(code) {
  const fields = {};
  const form = { elements: { type: {}, name: { value: "Renamed" } } };
  const field = (valueAsNumber, dataset = {}) => ({ valueAsNumber, dataset, validity: { valid: true } });
  const document = {
    addEventListener() {},
    querySelector(selector) {
      return selector === "#action-form" ? form : fields[selector];
    },
    querySelectorAll(selector) {
      return fields[selector] || [];
    },
  };
  const context = vm.createContext({ document, assert, fields, form, field });
  vm.runInContext(labSource, context);
  vm.runInContext(visionSource, context);
  vm.runInContext(source, context);
  return vm.runInContext(code, context);
}

test("the floating D435 is requested in every S2 workspace, never in S1 or sensor feeds", () => {
  runFrontend(`
    for (const tab of ["actions", "sequences", "vision", "calibration", "object", "zones", "code-lab"]) {
      fields[".tab.active"] = {dataset: {tab}};
      appState.mode = "s2";
      appState.cameraView = "workspace";
      appState.baseAxesEnabled = false;
      assert.equal(cameraEndpoint(), "/api/frame/camera.jpg");
      appState.baseAxesEnabled = true;
      assert.equal(cameraEndpoint(), "/api/frame/camera-axes.jpg");
      for (const view of ["rgb", "depth", "mask", "detection"]) {
        appState.cameraView = view;
        const format = view === "mask" ? ".png" : view === "detection" ? ".json" : ".jpg";
        assert.equal(cameraEndpoint(), "/api/perception/" + view + format);
      }
      appState.cameraView = "workspace";
      appState.mode = "s1";
      assert.equal(cameraEndpoint(), "/api/frame/axes.jpg");
      appState.baseAxesEnabled = false;
      assert.equal(cameraEndpoint(), "/api/frame.jpg");
    }
  `);
});

test("Vision Lab is guided by default and isolates the preview from all sensor views", () => {
  runFrontend(`
    assert.equal(appState.advancedLab, false);
    assert.equal(labStages.map(stage => stage.title).join("/"), "Calibration/Detection/Localisation/Manipulation/Application");
    assert.ok(labStages.every(stage => stage.code));
    appState.labOverlay = true;
    for (const [view, endpoint] of [["workspace", "/api/frame/lab.jpg"], ["rgb", "/api/perception/rgb.jpg"],
                                   ["detection", "/api/perception/detection.json"], ["depth", "/api/perception/depth.jpg"]]) {
      appState.cameraView = view;
      assert.equal(cameraEndpoint(), endpoint);
    }
    appState.cameraView = "workspace";
    appState.baseAxesEnabled = true;
    assert.equal(cameraEndpoint(), "/api/frame/lab-axes.jpg");
    appState.mode = "s1";
    assert.equal(cameraEndpoint(), "/api/frame/axes.jpg");
  `);
});

test("the application path toggles independently and stays out of normal and sensor views", () => {
  assert.match(markup, /id="trajectory-toggle" type="checkbox">/);
  runFrontend(`
    fields[".tab.active"] = {dataset:{tab:"code-lab"}};
    fields["#vision-challenge"] = {hidden:false};
    fields["#trajectory-toggle"] = {checked:false};
    appState.visionTarget = {id:"ex5"};
    appState.robot.vision_preview_id = "ex5";
    assert.ok(visionPreviewVisible());
    assert.equal(cameraEndpoint(), "/api/frame/poses.jpg");
    fields["#trajectory-toggle"].checked = true;
    assert.equal(cameraEndpoint(), "/api/frame/trajectory.jpg");
    fields["#trajectory-toggle"].checked = false;
    appState.baseAxesEnabled = true;
    assert.equal(cameraEndpoint(), "/api/frame/poses-axes.jpg");
    fields["#trajectory-toggle"].checked = true;
    assert.equal(cameraEndpoint(), "/api/frame/trajectory-axes.jpg");
    appState.cameraView = "rgb";
    assert.equal(visionPreviewVisible(), false);
    assert.equal(cameraEndpoint(), "/api/perception/rgb.jpg");
    appState.cameraView = "workspace";
    fields[".tab.active"].dataset.tab = "actions";
    assert.equal(cameraEndpoint(), "/api/frame/camera-axes.jpg");
    fields[".tab.active"].dataset.tab = "sequences";
    appState.visionSequence = {id:"seq"};
    assert.ok(visionPreviewVisible());
    appState.robot.sequence = {id:"seq",running:true};
    appState.robot.vision_preview_id = null;
    assert.equal(visionPreviewVisible(), false);
    assert.equal(cameraEndpoint(), "/api/frame/poses-axes.jpg");
  `);
});

test("Detection labels track all four D435 edges and disappear for pixel selection", () => {
  runFrontend(`
    const crop = fields["#lab-crop"] = {
      classList: {toggle() {}}, setAttribute(key, value) { this[key] = value; }
    };
    fields["#lab-photo-frame"] = {style:{setProperty() {}}};
    fields["#lab-edges"] = {};
    for (const id of ["lab-bounds", "lab-centroid"]) fields["#" + id] = {style:{}};
    const labels = ["left", "right", "top", "bottom"].map(edge =>
      fields["#lab-edges .edge-" + edge + " strong"] = {});
    for (const [box, expected] of [
      [{x:351, y:252, width:32, height:92}, [351,383,252,344]],
      [{x:75, y:109, width:51, height:77}, [75,126,109,186]]
    ]) {
      setLabCrop(box, true);
      assert.equal(crop.viewBox, [box.x,box.y,box.width,box.height].join(" "));
      assert.equal($("#lab-edges").hidden, false);
      assert.deepEqual(labels.map(el => el.textContent), expected.map(v => v + " px"));
      setLabCrop(box, false);
      assert.equal($("#lab-edges").hidden, true);
      assert.equal($("#lab-bounds").style.display, "none");
      assert.equal(Number(crop.viewBox.split(" ")[3]), box.height + 24);
    }
  `);
});

test("calibration starts at zero, fills all three corrections and shows the strict threshold", () => {
  for (const axis of ["x", "y", "z"]) {
    assert.match(markup, new RegExp('id="lab-correction-' + axis + '" min="-100" max="100" step="1" value="0"'));
  }
  runFrontend(`
    class Event { constructor(type) { this.type = type; } }
    const edits = [];
    for (const axis of ["x", "y", "z"]) {
      fields["#lab-correction-" + axis] = {value:"0", get valueAsNumber() {return Number(this.value);},
        dispatchEvent(event) { edits.push([axis, event.type]); }};
    }
    assert.deepEqual(labBody(), {correction_mm:[0,0,0]});
    const answer = {correction_mm:[-25,35,-40]};
    fillLabAnswer({stage:"calibration"}, {answer});
    assert.deepEqual(labBody(), answer);
    assert.equal(edits.length, 3);
    assert.deepEqual(lab.passed, []);
    let aligned;
    const output = fields["#lab-error-mm"] = {classList:{toggle(_, value) {aligned = value;}}};
    showLabDistance(2);
    assert.equal(aligned, false);
    showLabDistance(1.999);
    assert.equal(aligned, true);
    assert.equal(output.textContent, "< 2 mm");
  `);
});

test("instructor fill updates the detection draft through normal inputs without grading", () => {
  runFrontend(`
    lab.step = 1;
    lab.sample = "frozen";
    lab.passed = ["calibration"];
    fields["#lab-exercise"] = fields["#lab-check"] = {hidden:false};
    const request = {stage:"detection", sample:lab.sample};
    assert.ok(canFillLabAnswer(request));
    assert.equal(canFillLabAnswer({...request,sample:"old"}), false);
    const edits = [];
    class Event { constructor(type) { this.type = type; } }
    for (const id of ["#lab-u", "#lab-v"]) {
      fields[id] = {value:"", dispatchEvent(event) { edits.push([id, event.type]); }};
    }
    const next = fillLabAnswer(request, {answer:{u:367.5,v:298}});
    assert.equal(next, $("#lab-check"));
    assert.equal($("#lab-u").value, 367.5);
    assert.equal($("#lab-v").value, 298);
    assert.deepEqual(edits, [["#lab-u","input"],["#lab-v","input"]]);
    assert.deepEqual(lab.passed, ["calibration"]);
    $("#lab-check").hidden = true;
    assert.equal(canFillLabAnswer(request), false);
  `);
});

test("guided answers use millimetres and never reuse an advanced grasp correction", () => {
  runFrontend(`
    lab.step = 3;
    lab.pose = "lift";
    fields["#lab-lift"] = field(145);
    assert.deepEqual(labBody(), {pose:"lift", lift:145});
    lab.pose = "grasp";
    for (const [i, axis] of labAxes.entries()) fields["#lab-position-" + axis] = field([535,100,72][i]);
    assert.deepEqual(labBody(), {pose:"grasp", position_mm:[535,100,72]});
    for (const [index, axis] of ["x", "y", "z"].entries()) {
      fields["#vision-place-" + axis] = {valueAsNumber:[0,-150,0][index], reportValidity:()=>true};
      fields["#vision-offset-" + axis] = {valueAsNumber:33, reportValidity:()=>true};
    }
    assert.deepEqual(visionSettings(), {offset:[0,0,0], destination:[0,-.15,0]});
    appState.advancedLab = true;
    assert.deepEqual(visionSettings().offset, [.033,.033,.033]);
  `);
});

test("S2 random poses cover the tested XY grid and skip the current position", () => {
  runFrontend(`
    const choices = visionPoseChoices([.70, .10, .07175]);
    assert.equal(choices.length, 21 * 26 - 1);
    const positions = new Set(choices.map(point => point.join(",")));
    for (let x = 550; x <= 750; x += 10) {
      for (let y = -100; y <= 150; y += 10) {
        const key = [x / 1000, y / 1000, .07175].join(",");
        assert.equal(positions.has(key), x !== 700 || y !== 100);
      }
    }
    assert.equal(visionPoseChoices([.65, -.15, .07175]).length, 21 * 26);
  `);
});

test("manipulation keeps the selected draft and follows each live step during a run", () => {
  runFrontend(`
    lab.step = 3;
    lab.passed = ["calibration", "detection", "localisation"];
    lab.pose = "grasp";
    lab.pick.checked = ["pregrasp"];
    appState.robot = {at_home:true, gripper:0, sequence:{}};
    for (const id of ["lab-position", "lab-height", "lab-pose-note", "lab-check", "lab-run-pick",
                      "lab-reset-pick", "lab-next", "lab-hint", "lab-run-steps", "panel-code-lab"]) {
      fields["#" + id] = {};
    }
    const buttons = fields["[data-lab-pose]"] = labPoses.map(labPose => ({
      dataset:{labPose}, classList:{toggle() {}}, setAttribute(key, value) {this[key] = value;}
    }));
    renderLabPick();
    assert.equal(buttons[1]["aria-pressed"], "true");
    assert.equal(buttons[2].disabled, true);
    assert.equal($("#lab-height").hidden, true);
    assert.equal($("#lab-run-pick").hidden, true);
    lab.pick.checked = [...labPoses];
    lab.pick.token = "validated";
    renderLabPick();
    assert.equal($("#lab-run-pick").hidden, false);
    lab.pick.run = "test-run";
    appState.robot.sequence = {running:true, id:"test-run"};
    for (const [label, i] of [["Pre-grasp",0], ["Grasp",1], ["Close",1], ["Lift",2]]) {
      appState.robot.sequence.step_label = label;
      renderLabPick();
      assert.equal(buttons[i]["aria-pressed"], "true");
      assert.ok(buttons.every(button => button.disabled));
      assert.equal($("#lab-reset-pick").disabled, true);
      assert.equal($("#lab-run-pick").hidden, true);
      assert.equal(lab.pose, "grasp");
      assert.equal(lab.passed.length, 3);
    }
  `);
});

test("S2 defaults use the camera grasp unchanged and a -150 mm Y displacement", () => {
  for (const [prefix, values] of [["offset", [0, 0, 0]], ["place", [0, -150, 0]]]) {
    for (const [i, axis] of ["x", "y", "z"].entries()) {
      const input = markup.match(new RegExp('<input[^>]*id="vision-' + prefix + '-' + axis + '"[^>]*>'));
      assert.match(input[0], new RegExp('value="' + values[i] + '"'));
    }
  }
});

test("the student view keeps camera readings and path details closed and omits HSV controls", () => {
  assert.doesNotMatch(markup, /vision-thresholds|vision-form|Adjust detection|HSV/);
  for (const [section, firstField] of [
    ["vision-measurements", "vision-pixel-u"],
    ["vision-approach", "vision-approach-note"], ["vision-path-details", "vision-target-summary"]
  ]) {
    const start = markup.indexOf('id="' + section + '"');
    assert.ok(start > 0);
    const tag = markup.slice(markup.lastIndexOf("<", start), markup.indexOf(">", start));
    assert.ok(tag.startsWith("<details") && !tag.includes(" open"));
    const end = markup.indexOf("</details>", start);
    assert.ok(markup.slice(start, end).includes('id="' + firstField + '"'));
  }
  assert.ok(markup.indexOf('id="vision-grasp"') < markup.indexOf('id="vision-measurements"'));
});

test("camera measurements use one heading per frame, separate from the grasp pose", () => {
  const measurements = markup.slice(markup.indexOf('id="vision-measurements"'), markup.indexOf('id="panel-calibration"'));
  assert.deepEqual(Array.from(measurements.matchAll(/<h3>([^<]+)<\/h3>/g), m => m[1]),
    ["Image point", "Camera frame", "Robot base frame"]);
  assert.doesNotMatch(measurements, /vision-flow|grasp-values/);
  assert.match(measurements, /id="vision-pixel-u">-- px/);
  assert.match(measurements, /id="vision-base-x">-- m/);
});

test("Detection draws the actual contour, bounds and measured centroid in the same pixel frame", () => {
  for (const layer of ["box", "contour", "centroid"]) {
    assert.ok(markup.includes('aria-controls="detection-' + layer + '" checked'));
  }
  runFrontend(`
    for (const key of ["overlay", "box", "contour", "centroid"]) {
      fields["#detection-" + key] = {
        setAttribute(name, value) { this[name] = value; },
        toggleAttribute(name, value) { this[name] = value; }
      };
    }
    const overlay = $("#detection-overlay");
    renderDetectionOverlay({detected:true, image_size:{width:640,height:480},
      bounding_box:{x:10,y:15,width:30,height:21}, pixel:{u:19,v:22},
      contour:[[10,15],[10,35],[39,15]]});
    assert.equal(overlay.hidden, false);
    assert.equal(overlay.viewBox, "0 0 640 480");
    assert.equal($("#detection-box").width, 30);
    assert.equal($("#detection-box").height, 21);
    assert.equal($("#detection-contour").points, "10,15 10,35 39,15");
    assert.equal($("#detection-centroid").transform, "translate(19 22)");
    renderDetectionOverlay({detected:false});
    assert.equal(overlay.hidden, true);
  `);
});

test("manual grasp includes the measured approach orientation, independent of Code Lab edits", () => {
  runFrontend(`
    fields["#vision-offset-x"] = {valueAsNumber:123};
    const pose = visionGraspPose({position:[.485, 0, .072], rpy_deg:[90, 0, 90]});
    assert.deepEqual(pose, [485, 0, 72, 90, 0, 90]);
    const q = eulerDegreesToQuaternion(...pose.slice(3));
    assert.ok(q.every(component => Math.abs(component - .5) < 1e-12));
    const top = visionGraspPose({position:[.55, .1, .264], rpy_deg:[180, 0, 90]});
    assert.deepEqual(top, [550, 100, 264, 180, 0, 90]);
    assert.equal(visionGraspPose({position:[.5, .2, NaN], rpy_deg:[90, 0, 90]}), null);
    assert.equal(visionGraspPose([.5, .2]), null);
    assert.equal(visionGraspPose(null), null);
  `);
});

test("Vision distinguishes the front approach from a vertical approach", () => {
  runFrontend(`
    const front = {position:[.535, .1, .072], pregrasp_offset:[-.1, 0, 0], lift_height:.12, closure:.42};
    assert.match(visionGraspInstructions(front), /Open gripper.*0%.*Pre-grasp pose.*X = 435 mm.*Grasp pose.*X = 535 mm.*Close gripper.*42%.*Lift.*Z = 192 mm/);
    const top = {...front, position:[.55, .1, .264], pregrasp_offset:[0, 0, .12]};
    assert.match(visionGraspInstructions(top), /Pre-grasp pose.*Z = 384 mm.*Grasp pose.*Z = 264 mm.*Lift.*Z = 384 mm/);
  `);
});

test("Vision never shows a cached robot result while calibration is locked", () => {
  runFrontend(`
    for (const id of ["calibration-lock","base-frame","comparison","centre","base-x","base-y","base-z"]) {
      fields["#vision-" + id] = {};
    }
    const calibration = {status:"validated", active_source:"none"};
    appState.robot = {backend:"kinematic", scene_revision:3, calibration};
    const frame = {scene_revision:3, detected:true, base_point_m:[.746,.098,.118], object_center_m:[.7,.1,.072]};
    for (const source of ["none","student","none","reference","none"]) {
      calibration.active_source = source;
      renderRobotMeasurements(frame);
      const locked = source === "none";
      assert.equal($("#vision-calibration-lock").hidden, !locked);
      assert.equal($("#vision-base-frame").hidden, locked);
      assert.equal($("#vision-comparison").hidden, locked);
      assert.equal($("#vision-base-x").textContent, locked ? "-- m" : "0.746 m");
      assert.equal($("#vision-centre").textContent, locked ? "—" : "0.700, 0.100, 0.072 m");
    }
    appState.mode = "s1";
    assert.equal(visionCalibrationLocked(), false);
  `);
});

test("Vision shares a read-only measurement with Pose only while the scene is current", () => {
  runFrontend(`
    const vision = fields["#panel-vision"] = {hidden:true};
    const card = fields["#vision-grasp"] = {};
    const reference = fields["#action-grasp"] = {};
    const hint = fields["#action-grasp-note"] = {};
    const note = fields["#vision-grasp-note"] = {};
    const approach = fields["#vision-approach-note"] = {};
    const lists = fields[".grasp-values"] = [0, 1].map(() => ({
      cells:Array.from({length:6}, () => ({})),
      querySelectorAll() { return this.cells; }
    }));
    fields["#vision-grasp .grasp-values"] = lists[0];
    const draft = fields['[data-axis-input="x"]'] = field(612);
    const robot = appState.robot = {backend:"kinematic", scene_revision:5, object:{enabled:true},
      calibration:{active_source:"student"}};
    const info = appState.perception = {scene_revision:5, ready:true, detected:true,
      grasp_pose:{position:[.485, 0, .072], rpy_deg:[90,0,90], closure:.42,
        pregrasp_offset:[0, 0, .12], lift_height:.12},
      base_point_m:[.696, .001, .114], object_center_m:[.65, 0, .072]};
    renderGraspPose();
    assert.equal(reference.hidden, true);
    vision.hidden = false;
    appState.frozenFrame = {info:{...info, grasp_pose:{...info.grasp_pose, position:[.512, -.027, .072]}}};
    renderGraspPose();
    assert.ok(note.textContent.includes("Actions → + → Pose"));
    assert.match(approach.innerHTML, /42%/);
    assert.equal(hint.innerHTML, approach.innerHTML);
    assert.match(hint.innerHTML, /Z = 192 mm.*Z = 72 mm/);
    for (const list of lists) {
      assert.deepEqual(list.cells.map(c => c.textContent), ["512 mm", "-27 mm", "72 mm", "90°", "0°", "90°"]);
    }
    vision.hidden = true;
    appState.frozenFrame = null;
    renderGraspPose();
    assert.equal(reference.hidden, false);
    assert.equal(lists[1].cells[0].textContent, "512 mm");
    assert.equal(draft.valueAsNumber, 612);
    robot.scene_revision++;
    renderGraspPose();
    assert.equal(reference.hidden, true);
    assert.equal(lists[0].hidden, true);
    info.scene_revision++;
    renderGraspPose();
    assert.equal(reference.hidden, true);
    vision.hidden = false;
    for (const [target, key, value] of [[info,"detected",false], [info,"grasp_pose",null],
        [robot,"grasp_revision",1], [robot.object,"enabled",false], [robot.calibration,"active_source","none"],
        [robot,"object_grasped",true], [robot,"motion_active",true], [robot,"backend","mc_rtc"], [appState,"mode","s1"]]) {
      renderGraspPose();
      assert.equal(reference.hidden, false);
      const saved = target[key];
      target[key] = value;
      renderGraspPose();
      assert.equal(lists[0].hidden, true);
      assert.equal(reference.hidden, true);
      if (key === "backend" || key === "mode") assert.equal(card.hidden, true);
      target[key] = saved;
    }
  `);
});

test("calibration uses annotated RGB while the ordinary D435 feed remains raw", () => {
  runFrontend(`
    appState.calibration.target_preview = true;
    appState.cameraView = "rgb";
    fields[".tab.active"] = {dataset:{tab:"calibration"}};
    assert.equal(cameraEndpoint(), "/api/calibration/target.jpg");
    appState.charucoOverlay = true;
    assert.equal(cameraEndpoint(), "/api/calibration/overlay.jpg");
    appState.charucoOverlay = false;
    fields[".tab.active"].dataset.tab = "vision";
    assert.equal(cameraEndpoint(), "/api/perception/rgb.jpg");
  `);
  assert.match(markup, /id="calibration-home-each" type="checkbox" role="switch" aria-labelledby="calibration-home-label" autocomplete="off">/);
});

test("only S2 kinematic instructors can start auto capture", async () => {
  assert.match(markup, /id="capture-auto"[^>]*\bhidden\b[^>]*>/);
  await runFrontend(`
    (async () => {
      for (const id of ["capture-auto", "calibration-home-each", "capture-progress", "capture-list",
          "capture-review", "capture-matrix", "calibration-matrices", "stop-button", "cancel-motion-button",
          "reset-button", "calibration-reset"]) {
        fields["#" + id] = {dataset:{poses:""}, addEventListener(){}};
      }
      setupCaptureDemo();
      const auto = $("#capture-auto");
      const state = {route:{target:20}};
      for (const [role, mode, backend] of [[undefined, "s2", "kinematic"], ["student", "s2", "kinematic"],
          ["instructor", "s1", "kinematic"], ["instructor", "s2", "mc_rtc"]]) {
        appState.mode = mode;
        appState.robot = {role, backend, motion_active:false};
        renderCaptureReview(state, []);
        assert.equal(auto.hidden, true);
        assert.equal(auto.disabled, true);
        await auto.onclick();
        assert.equal(captureDemo, null);
      }
      appState.mode = "s2";
      appState.robot = {role:"instructor", backend:"kinematic", motion_active:false};
      renderCaptureReview(state, []);
      assert.equal(auto.hidden, false);
      assert.equal(auto.disabled, false);
      const samples = Array.from({length:20}, (_, index) => ({index}));
      $("#capture-list").dataset.poses = samples.map(s => s.index).join(",");
      renderCaptureReview(state, samples);
      assert.equal(auto.disabled, true);
    })()
  `);
});

test("calibration keeps capture locked on invalid views and enables it for a valid observation", () => {
  assert.match(markup, /id="calibration-capture"[^>]*disabled>Capture observation<\/button>/);
  runFrontend(`
    for (const id of ["calibration-position", "calibration-requirements", "calibration-sample-count",
        "capture-progress", "capture-auto", "calibration-home-each", "capture-list",
        "capture-matrix", "calibration-matrices", "calibration-restore", "capture-review", "calibration-move", "calibration-next", "calibration-skip",
        "calibration-capture", "calibration-capture-status", "calibration-compute", "calibration-feedback", "calibration-candidate-text"]) {
      fields["#" + id] = {dataset:{}, classList:{toggle(){}}};
    }
    const capture = $("#calibration-capture");
    capture.textContent = "Capture observation";
    appState.robot = {role:"student", backend:"kinematic", motion_active:false};
    const state = appState.calibration = {
      status:"detection_failed",
      route:{total:28, target:20, minimum:15, skipped:[4,8], candidate:{number:16, label:"16_yaw-77"}},
      detection:{corners:0}, board:{minimum_corners:4},
      readiness:{sensor_updated:true, pose_reached:true, capture_ready:false}
    };
    const show = n => {
      state.samples = Array.from({length:n}, (_,index) => ({index}));
      $("#capture-list").dataset.poses = state.samples.map(s => s.index).join(",");
      renderCalibration();
      assert.equal($("#capture-auto").hidden, true);
    };
    show(14);
    assert.equal($("#calibration-home-each").disabled, false);
    $("#calibration-home-each").checked = false;
    assert.equal(calibrationRequest("capture").body.return_home, false);
    $("#calibration-home-each").checked = true;
    show(14);
    assert.equal(calibrationRequest("capture").body.return_home, true);
    assert.equal($("#calibration-sample-count").textContent, "14 / 20");
    assert.equal($("#calibration-position").textContent, "Pose 16 / 28");
    assert.match($("#calibration-feedback").textContent, /At least 4 are needed/);
    assert.equal($("#calibration-feedback").hidden, false);
    assert.doesNotMatch($("#calibration-candidate-text").textContent, /yaw|J1|J2/);
    assert.equal($("#capture-progress").max, 20);
    assert.equal($("#calibration-compute").disabled, true);
    assert.equal($("#calibration-skip").hidden, false);
    assert.equal($("#calibration-skip").disabled, false);
    assert.match($("#calibration-capture-status").textContent, /Skip pose/);
    assert.equal(capture.textContent, "Capture observation");
    assert.equal(capture.disabled, true);
    state.readiness.sensor_updated = false;
    show(14);
    assert.equal(capture.disabled, true);
    state.status = "ready_to_capture";
    state.readiness.sensor_updated = true;
    state.readiness.capture_ready = true;
    show(14);
    assert.equal(capture.disabled, false);
    assert.equal($("#calibration-feedback").hidden, true);
    state.status = "detection_failed";
    show(14);
    assert.equal(capture.disabled, true);
    state.status = "captured";
    state.readiness.already_captured = true;
    show(15);
    assert.equal(capture.disabled, true);
    assert.equal($("#calibration-compute").disabled, false);
    assert.equal($("#calibration-next").hidden, false);
    show(20);
    assert.equal($("#calibration-next").disabled, true);
    assert.equal($("#calibration-skip").hidden, true);
  `);
});

test("saved actions offer Copy action while the built-in Home stays protected", () => {
  runFrontend(`
    for (const type of ["joint", "cartesian", "gripper", "pick_place"]) {
      const card = actionCard({id:"a1", name:"Grasp", type});
      assert.match(card, /data-action-copy="a1">Copy action/);
    }
    assert.doesNotMatch(actionCard(HOME_ACTION), /data-action-copy/);
  `);
});

test("compact summaries keep delays and warnings while hiding optional zone values", () => {
  runFrontend(`
    appState.robot = {backend:"kinematic"};
    fields["#sequences-count"] = {};
    const list = fields["#sequences-list"] = {};
    appState.actions = [{id:"p", type:"cartesian", name:"Prise"}];
    assert.doesNotMatch(actionCard(appState.actions[0]), /action-card-detail/);
    assert.match(actionCard({id:"qp", type:"pick_place"}), /Requires mc_rtc QP mode/);
    appState.sequences = [{id:"seq", steps:[{type:"action",action_id:"p"}, {type:"delay",seconds:.5}]}];
    renderSequences();
    assert.ok(list.innerHTML.includes("2 steps · 0.5 s delay"));
    assert.doesNotMatch(list.innerHTML, /1 action/);
    const zones = fields["#zones-list"] = {querySelectorAll:() => []};
    appState.zones = [{id:"c", name:"Cylinder 1", shape:"cylinder", center:[0,.5,.1],
      radius:.1, height:.2, envelope:{thickness_m:.1, speed_mps:.05}}];
    renderZones();
    const [summary, detail] = zones.innerHTML.split("<details");
    assert.ok(summary.includes("Cylinder 1") && summary.includes("Active"));
    assert.doesNotMatch(summary, /Radius|Center|Slowdown/);
    assert.doesNotMatch(detail.split(">")[0], /open/);
    assert.ok(detail.includes("Radius 0.100 m · Height 0.200 m"));
    assert.ok(detail.includes("Slowdown: 10.0 cm · 5.0 cm/s"));
    zones.querySelectorAll = () => [{dataset:{zoneDetails:"c"}}];
    renderZones();
    assert.ok(zones.innerHTML.includes('data-zone-details="c" open'));
  `);
});

test("step editing keeps Home read-only and preserves exact delay values on cancel or apply", () => {
  runFrontend(`
    globalThis.CSS = {escape: key => key};
    const list = fields["#sequence-step-list"] = {};
    appState.actions = [{id:"open", name:"Open", type:"gripper", gripper:0}];
    const delay = {key:"wait", type:"delay", seconds:0.35};
    appState.sequenceSteps = [
      {key:"home", type:"action", action_id:HOME_ACTION.id},
      {key:"first", type:"action", action_id:"open"}, delay,
    ];
    renderSequenceSteps();
    assert.doesNotMatch(list.innerHTML, /data-edit-step="home"/);
    assert.match(list.innerHTML, /data-edit-step="first"/);
    assert.match(list.innerHTML, /Delay 0[.]35 s/);
    appState.editingDelay = {key:"wait", value:"0"};
    fields["[data-delay-input]"] = {reportValidity:()=>false, valueAsNumber:0};
    assert.equal(finishDelayEdit(true), false);
    assert.equal(appState.editingDelay.key, "wait");
    assert.equal(finishDelayEdit(false), true);
    assert.equal(delay.seconds, 0.35);
    appState.editingDelay = {key:"wait", value:"0.47"};
    fields["[data-delay-input]"] = {reportValidity:()=>true, valueAsNumber:0.47};
    assert.equal(finishDelayEdit(true), true);
    assert.equal(delay.seconds, 0.47);
    appState.robot.sequence = {running:true};
    renderSequenceSteps();
    assert.match(list.innerHTML, /data-edit-step="first"[^>]*disabled/);
    assert.match(list.innerHTML, /data-edit-step="wait"[^>]*disabled/);
  `);
});

test("shared action edits require confirmation; a copy only relinks the selected draft step", () =>
  runFrontend(`(async () => {
    appState.actions = [{id:"open", name:"Open", type:"gripper", gripper:0}];
    appState.sequences = [
      {id:"current", action_ids:["open", "open"]},
      {id:"other", steps:[{type:"action", action_id:"open"}]},
    ];
    appState.editingSequenceId = "current";
    appState.sequenceSteps = [
      {key:"first", type:"action", action_id:"open"},
      {key:"wait", type:"delay", seconds:0.35},
      {key:"second", type:"action", action_id:"open"},
    ];
    appState.editingStep = {key:"second"};
    appState.editingActionId = "open";
    assert.equal(actionUseCount("open"), 3);
    const requests = [];
    globalThis.window = {confirm:()=>false};
    actionEditorPayload = () => ({name:"Open", type:"gripper", gripper:0.2});
    closeActionEditor = renderSequences = toast = () => {};
    api = async (path, {method, body}) => {
      requests.push([method, path, body.gripper]);
      return {...body, id:method === "PUT" ? "open" : "copy"};
    };
    await saveActionEdit(false);
    assert.equal(requests.length, 0);
    window.confirm = () => true;
    await saveActionEdit(false);
    assert.deepEqual(requests[0], ["PUT", "/api/actions/open", 0.2]);
    assert.equal(appState.actions[0].gripper, 0.2);
    assert.equal(appState.sequenceSteps[2].action_id, "open");
    await saveActionEdit(true);
    assert.deepEqual(requests[1], ["POST", "/api/actions/open/copy", 0.2]);
    assert.equal(appState.sequenceSteps[0].action_id, "open");
    assert.equal(appState.sequenceSteps[1].seconds, 0.35);
    assert.equal(appState.sequenceSteps[2].action_id, "copy");
    assert.deepEqual(appState.sequences[0].action_ids, ["open", "open"]);
    assert.equal(appState.sequences[1].steps[0].action_id, "open");
  })()`));

test("editing a displayed joint angle preserves the saved turn until the value changes", () => {
  runFrontend(`
    form.elements.type.value = "joint";
    const saved = 350 * Math.PI / 180;
    appState.robot.joint_targets = [-10 * Math.PI / 180];
    appState.editingAction = { joints: [saved] };
    const joint = field(350, {jointInput: "0"});
    fields["[data-joint-input]"] = [joint];
    appState.actionEditBaseline = new Map([[joint, 350]]);
    assert.equal(actionEditorPayload().joints[0], saved);
    joint.valueAsNumber = 351;
    assert.ok(Math.abs(actionEditorPayload().joints[0] * 180 / Math.PI - 351) < 1e-10);
  `);
});

test("editing position at vertical pitch preserves the exact saved orientation and untouched coordinates", () => {
  runFrontend(`
    form.elements.type.value = "cartesian";
    for (const pitch of [-90, 90]) {
      const saved = eulerDegreesToQuaternion(60, pitch, 25);
      const angles = quaternionToEulerDegrees(saved);
      const roundTrip = eulerDegreesToQuaternion(...angles);
      const dot = saved.reduce((sum, component, i) => sum + component * roundTrip[i], 0);
      assert.ok(Math.abs(1 - Math.abs(dot)) < 1e-12);
      const values = [450, 200, 320, ...angles];
      const draft = values.map(value => field(value));
      ["x", "y", "z", "roll", "pitch", "yaw"].forEach((axis, i) => {
        fields['[data-axis-input="' + axis + '"]'] = draft[i];
      });
      appState.editingAction = { position: [.45001, .20001, .32001], quaternion: saved };
      appState.actionEditBaseline = new Map(draft.map((input, i) => [input, values[i]]));
      draft[0].valueAsNumber = 470;
      const payload = actionEditorPayload();
      assert.equal(payload.position[0], .47);
      assert.equal(payload.position[1], .20001);
      assert.deepEqual(payload.quaternion, saved);
      draft[3].valueAsNumber += 5;
      assert.notDeepEqual(actionEditorPayload().quaternion, saved);
    }
  `);
});

test("speed stays in Actions without adding a workspace readout during motion", () => {
  assert.doesNotMatch(markup, /id="zone-motion-speed"/);
  runFrontend(`
    const slider = {dataset: {}, matches: () => false};
    const output = {};
    fields["#speed-slider"] = slider;
    fields["#speed-value"] = output;
    fields["#action-tcp-speed"] = {};
    appState.robot = {backend: "kinematic", speed_scale: .5, full_scale_speed_estimate_mps: .8, tcp_speed_mps: 0};
    syncMotionSpeed();
    assert.equal(slider.value, "50");
    assert.equal(output.textContent, "50%");
    assert.equal(fields["#action-tcp-speed"].textContent, "Estimated maximum: 40.0 cm/s");
    assert.equal(slider.disabled, false);
    slider.value = "30";
    syncMotionSpeed({draft: true});
    assert.equal(output.textContent, "30%");
    assert.equal(fields["#action-tcp-speed"].textContent, "Estimated maximum: 24.0 cm/s");
    slider.matches = () => true;
    appState.robot.tcp_speed_mps = .049;
    appState.robot.envelope_limit_mps = .05;
    syncMotionSpeed();
    assert.equal(slider.value, "30");
    assert.equal(fields["#action-tcp-speed"].textContent, "Estimated maximum: 24.0 cm/s");
    appState.robot.speed_scale = .3;
    syncMotionSpeed({force: true});
    assert.equal(output.textContent, "30%");
  `);
});

test("object angle fields allow fractional angles from the simulator", () => {
  for (const axis of ["roll", "pitch", "yaw"]) {
    const tag = markup.match(new RegExp('<input[^>]*data-object-input="' + axis + '"[^>]*>'));
    assert.ok(tag);
    assert.match(tag[0], /step="any"/);
  }
});

test("manual progress, persistent rejection and named sequence steps", () => {
  runFrontend(`
    for (const id of ["motion-statusbar", "motion-state-dot", "cancel-motion-button", "motion-state", "motion-detail"])
      fields["#"+id] = {};
    appState.robot = {motion_active:true, motion_label:"Pose A"};
    updateMotionStatus(); assert.equal(fields["#motion-state"].textContent, "Moving");
    appState.robot.motion_active = false;
    updateMotionStatus(); assert.equal(fields["#motion-state"].textContent, "Target reached");
    appState.robot.error = "path intersects protection zone: Left wall";
    updateMotionStatus(); updateMotionStatus(); assert.equal(fields["#motion-detail"].textContent, "Left wall");
    appState.robot.sequence = {running:true, total_steps:9, current_step:4, step_label:"Close gripper"};
    updateMotionStatus(); assert.equal(fields["#motion-detail"].textContent, "Step 4/9 · Close gripper");
    const seq = appState.robot.sequence;
    seq.status = "waiting";
    updateMotionStatus();
    assert.equal(fields["#motion-state"].textContent, "Waiting for Next step");
    Object.assign(seq, {running:false, status:"failed", error:"Table collision"});
    updateMotionStatus();
    assert.equal(fields["#motion-state"].textContent, "Step 4/9 · Close gripper failed");
    assert.equal(fields["#motion-detail"].textContent, "Table collision");
    assert.equal(sequenceFailure(seq), "Step 4/9 · Close gripper failed: Table collision");
  `);
});

test("gripper input and slider use percent but commands stay normalized", () => {
  for (const id of ["gripper-input", "gripper-slider"]) {
    const control = markup.split('id="' + id + '"')[1].split(">")[0];
    assert.match(control, /min="0" max="100" step="1"/);
  }
  runFrontend(`
    form.elements.type.value = "gripper";
    const input = fields["#gripper-input"] = field(0);
    const slider = fields["#gripper-slider"] = {};
    for (const percent of [0, 42, 100]) {
      setGripperPercent(percent);
      assert.equal(slider.value, String(percent));
      assert.equal(input.value, slider.value);
      input.valueAsNumber = Number(input.value);
      assert.equal(actionEditorPayload().gripper, percent / 100);
    }
    appState.editingAction = {gripper:.4201};
    appState.actionEditBaseline = new Map([[input,42]]);
    input.valueAsNumber = 42;
    assert.equal(actionEditorPayload().gripper, .4201);
    input.valueAsNumber = 41;
    assert.equal(actionEditorPayload().gripper, .41);
    input.validity.valid = false;
    input.getAttribute = () => "Gripper closure (0–100%)";
    assert.throws(() => actionEditorPayload(), /Gripper closure/);
  `);
});

test("workspace prioritizes visible movement and backs off when hidden or idle", () => {
  runFrontend(`
    appState.robot = {motion_active:false};
    assert.equal(workspaceFramePeriod(), 250);
    appState.robot.motion_active = true;
    assert.equal(workspaceFramePeriod(), 55);
    document.hidden = true;
    assert.equal(workspaceFramePeriod(), 1000);
  `);
});

test("slowdown fields and help are hidden until the envelope is enabled", () => {
  const toggle = markup.match(/<input[^>]*id="zone-envelope-toggle"[^>]*>/);
  assert.ok(toggle);
  assert.doesNotMatch(toggle[0], /\bchecked\b/);
  assert.match(markup, /<div[^>]*id="zone-envelope-options"[^>]*\bhidden\b/);
  runFrontend(`
    const toggle = {checked: false};
    const options = {};
    const inputs = [{}, {}];
    const coverage = fields["#zone-coverage"] = {};
    fields["#zone-envelope"] = {};
    fields["#zone-envelope-toggle"] = toggle;
    fields["#zone-envelope-options"] = options;
    fields["#zone-envelope-options input"] = inputs;
    for (const enabled of [false, true, false]) {
      toggle.checked = enabled;
      syncZoneEnvelopeControls();
      assert.match(coverage.textContent, /entire gripper/);
      assert.equal(options.hidden, !enabled);
      assert.ok(inputs.every(input => input.disabled === !enabled));
    }
    appState.robot.backend = "mc_rtc";
    syncZoneEnvelopeControls();
    assert.match(coverage.textContent, /center point only/);
  `);
});
