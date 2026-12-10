"use strict";

const assert = require("node:assert/strict");
const { readFileSync } = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const source = readFileSync(path.join(__dirname, "../frontend/app.js"), "utf8");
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
  vm.runInContext(source, context);
  vm.runInContext(code, context);
}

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

test("speed shows a nonzero setting at rest and updates during an active adjustment", () => {
  runFrontend(`
    const slider = {dataset: {}, matches: () => false};
    const output = {};
    fields["#speed-slider"] = slider;
    fields["#speed-value"] = output;
    fields["#action-tcp-speed"] = {};
    fields["#zone-motion-speed"] = {};
    appState.robot = {backend: "kinematic", speed_scale: .5, full_scale_speed_estimate_mps: .8, tcp_speed_mps: 0};
    syncMotionSpeed();
    assert.equal(slider.value, "50");
    assert.equal(output.textContent, "50%");
    assert.equal(fields["#action-tcp-speed"].textContent, "Estimated maximum: 40.0 cm/s");
    assert.equal(fields["#zone-motion-speed"].hidden, true);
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
    assert.equal(fields["#zone-motion-speed"].textContent, "Measured speed: 4.9 cm/s · Envelope limit: 5.0 cm/s");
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
    fields["#gripper-input"] = field(.7); fields["#gripper-percent"] = {};
    updateGripperPercent(); assert.equal(fields["#gripper-percent"].textContent, "Closure 70% · Opening 30%");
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
    fields["#zone-envelope"] = {};
    fields["#zone-envelope-toggle"] = toggle;
    fields["#zone-envelope-options"] = options;
    fields["#zone-envelope-options input"] = inputs;
    for (const enabled of [false, true, false]) {
      toggle.checked = enabled;
      syncZoneEnvelopeControls();
      assert.equal(options.hidden, !enabled);
      assert.ok(inputs.every(input => input.disabled === !enabled));
    }
  `);
});
