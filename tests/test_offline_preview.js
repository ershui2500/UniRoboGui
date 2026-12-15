const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');

const source = fs.readFileSync('web/robot-viewer.js', 'utf8');
const listeners = {};
const element = () => ({hidden: true, addEventListener() {}, querySelector: () => ({})});
class Quaternion {
  setFromEuler() { return this; }
  clone() { return this; }
  invert() { return this; }
}
const context = vm.createContext({
  THREE: {Quaternion, Euler: class {}, Box3: class {}},
  document: {getElementById: element, querySelectorAll: () => []},
  window: {uniroboPcMode: true, UiI18n: {language: 'en'},
    addEventListener(name, callback) { listeners[name] = callback; }},
  Map, Number,
});
vm.runInContext(source.replace(/^import .*;\n/gm, '')
  .replace(/if \(initializeScene\(\)/, 'if (false')
  .replace(/export \{[\s\S]*$/, ''), context);
const run = (code) => vm.runInContext(code, context);

for (const [product, count] of [['g1', 29], ['r1', 26], ['go2', 12], ['a2', 12]]) {
  const joints = Array.from({length: count}, (_, index) => ({
    name: `${product}_${index}`, name_zh: `关节${index}`,
    urdf_joint_name: `joint_${index}`, motor_slot: index, display_group: 'test',
  }));
  context.window.robotManifest = {
    pc_session_id: product, identity: {product_id: product}, joints,
    diagnostics: {mode_machine_raw: 255},
    model: {supported: false, asset_root: `/assets/${product}`, package: product,
      default_preview: {urdf_file: 'default.urdf', model_name: 'Default'}},
  };
  run('latestData = null; debugJointValues = null;');
  const selection = run('resolveModel(null)');
  assert.equal(selection?.file, 'default.urdf', `${product}: preview without telemetry`);
  const values = new Map();
  context.fakeRobot = {joints: Object.fromEntries(joints.map((joint, index) => [joint.urdf_joint_name, {
    jointType: index === count - 1 ? 'fixed' : 'revolute', limit: {lower: -1, upper: 1},
    setJointValue(value) { values.set(joint.name, value); },
  }]))};
  run('robot = fakeRobot;');
  const metadata = run('getRobotJointMetadata()');
  assert.equal(metadata.length, count);
  assert.ok(metadata.every((joint) => joint.controlModes.includes('full_body')));
  assert.equal(metadata[count - 1].movable, false);
  run('debugJointValues = new Map([[window.robotManifest.joints[0].name, 0.5]]); applyJointValues();');
  assert.equal(values.get(joints[0].name), 0.5, `${product}: draft updates URDF without LowState`);
  assert.match(run('modelState.textContent'), /Offline preview/);
  context.window.robotManifest.model.supported = true;
  context.window.robotManifest.model.urdf_file = 'live.urdf';
  context.liveJoints = joints.map((joint) => ({name: joint.name, q_rad: 0.25}));
  run('latestData = {sources: {low_state: {received: true, status: "online"}}, robot: {mode_machine_raw: 255}, joints: liveJoints}; debugJointValues = null;');
  assert.equal(run('resolveModel(latestData.robot).file'), 'live.urdf', 'received telemetry selects the real model');
  run('applyJointValues()');
  assert.equal(values.get(joints[0].name), 0.25, 'live pose synchronization still works');
  context.window.robotManifest.model.supported = false;
  run('latestData = {sources: {low_state: {received: true}}, robot: {mode_machine_raw: 255, model_supported: false}};');
  assert.equal(run('resolveModel(latestData.robot)'), null, 'unknown live model cannot use preview');
  run('latestData.sources.low_state.status = "offline";');
  assert.equal(run('resolveModel(latestData.robot)'), null, 'cached real telemetry cannot become default preview');
  run('latestData.sources.low_state.received = false;');
  context.window.uniroboPcMode = false;
  assert.equal(run('resolveModel(latestData.robot)'), null, 'robot runtime keeps existing model selection');
  context.window.uniroboPcMode = true;
}
context.window.robotManifest.model.default_preview.urdf_file = '../bad.urdf';
assert.throws(() => run('resolveModel(null)'), /invalid model metadata/);
run('robot = null; latestData = {pc_session_id: "old"}; debugJointValues = new Map([["old", 1]]);');
const generation = run('loadGeneration');
listeners['unirobo:manifest']({detail: context.window.robotManifest});
assert.ok(run('loadGeneration') > generation, 'session change invalidates pending model loads');
assert.equal(run('latestData'), null);
assert.equal(run('debugJointValues'), null);
listeners['g1:telemetry']({detail: {pc_session_id: 'old', joints: [{name: 'old'}]}});
assert.equal(run('latestData'), null, 'old session telemetry cannot restore old joints');
run('applyJointValues = () => { throw new Error("unchanged preview redrawn"); };');
listeners['g1:telemetry']({detail: {pc_session_id: context.window.robotManifest.pc_session_id,
  sources: {low_state: {received: false}}}});

const jointSource = fs.readFileSync('web/joint-debug.js', 'utf8');
const fields = new Map();
const metadata = [{index: 0, name: 'joint', displayGroup: 'leg', controlModes: ['full_body'],
  movable: true, lower: -1, upper: 1}];
const debug = vm.createContext({
  status: null, metadata, mode: 'upper_body', heartbeatTimer: null, groups: 0,
  selectedMode: () => debug.mode,
  getRobotJointMetadata: () => metadata,
  renderControlTopics: () => { debug.mode = 'full_body'; },
  groupControls: () => { debug.groups++; },
  updatePermission() {}, updateCurrentPose() {}, renderTeach() {},
  window: {}, uiText: (zh, en) => en,
  $: id => { if (!fields.has(id)) fields.set(id, {}); return fields.get(id); },
});
vm.runInContext(jointSource.slice(jointSource.indexOf('function renderStatus('),
  jointSource.indexOf('async function teachRequest(')), debug);
vm.runInContext('renderStatus({initialized: false, dds_state: "idle"})', debug);
assert.equal(debug.groups, 1, 'switching fallback from upper body to full body must rebuild sliders even with unchanged metadata');
console.log('Offline preview: four product schemas, draft pose, limits, and real model isolation passed');
