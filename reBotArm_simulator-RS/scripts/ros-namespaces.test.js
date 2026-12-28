const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

class BrowserCustomEvent extends Event {
  constructor(type, options = {}) {
    super(type);
    this.detail = options.detail;
  }
}

function consoleFixture(target, withPlacementHooks = false, search = '', withTeaching = false) {
  const elements = new Map();
  const listeners = new Map();
  function element(id) {
    if (!elements.has(id)) elements.set(id, {
      value: ({ 'ros-vlim': '1.20', 'ros-slider-damping': '30', 'ros-trajectory-duration': '2' })[id] || '',
      checked: false, open: false, style: {}, dataset: {}, children: [],
      classList: { add() {}, remove() {}, toggle() {}, contains() { return false; } },
      addEventListener(event, listener) { listeners.set(`${id}:${event}`, listener); },
      querySelectorAll() { return []; },
      querySelector() { return element(`${id}-child`); },
      get firstElementChild() { return this.children[0] || null; },
      append(child) { this.children.push(child); },
      replaceChildren(...children) { this.children = children; },
      showModal() { this.open = true; },
      prepend() {}, focus() {}, getAttribute() { return null; },
      setAttribute(name, value) { this[name] = value; },
      removeAttribute(name) { delete this[name]; }
    });
    return elements.get(id);
  }
  const radios = ['simulation', 'hardware'].map(value => ({ value, checked: false }));
  element('ros-target').querySelectorAll = () => radios;
  const storage = new Map([['rebotarm.rs.ros.target', target]]);
  const displayed = [];
  const presetFeedbackModes = [], gripperAnimations = [];
  let clock = 1000;
  let visualAngles = {};
  let nextFrame = 1;
  const frames = new Map();
  const sockets = [];
  const previewObservers = new Map();
  class TestSocket extends EventTarget {
    static OPEN = 1;
    static CONNECTING = 0;
    constructor(url) {
      super();
      this.url = url;
      this.readyState = 0;
      this.sent = [];
      sockets.push(this);
    }
    open() { this.readyState = 1; this.dispatchEvent(new Event('open')); }
    send(data) { this.sent.push(JSON.parse(data)); }
    receive(data) { this.dispatchEvent(Object.assign(new Event('message'), { data: JSON.stringify(data) })); }
    close() { this.readyState = 3; this.dispatchEvent(new Event('close')); }
  }
  const window = {
    location: { protocol: 'http:', hostname: 'ros-host', search, reload() { this.reloaded = true; } }, addEventListener() {},
    IntersectionObserver: class {
      constructor(callback) { this.callback = callback; }
      observe(canvas) { previewObservers.set(canvas, this.callback); }
    },
    setTimeout() {}, setInterval() {},
    requestAnimationFrame(callback) { const id = nextFrame++; frames.set(id, callback); return id; },
    cancelAnimationFrame(id) { frames.delete(id); },
    reBotSim: {
      onCommand() {}, setHardwareFeedbackDriven() {}, getAngles() { return { ...visualAngles }; },
      setRosMotionActive(active) { this.rosMotionActive = active; },
      setAngles(angles) { visualAngles = { ...visualAngles, ...angles }; displayed.push(angles); },
      setSimulationPresetFeedbackDriven(enabled) { presetFeedbackModes.push(enabled); },
      setGripperWidth(width, options) { gripperAnimations.push({ width, options }); }
    }
  };
  const context = vm.createContext({
    window, URL, EventTarget, Event, CustomEvent: BrowserCustomEvent, console,
    document: { getElementById: element, createElement: tag => element(tag + elements.size),
      querySelector() { return null; }, querySelectorAll() { return []; } },
    localStorage: { getItem: key => storage.get(key) ?? null, setItem: (key, value) => storage.set(key, value) },
    performance: { now() { return clock; } },
    setTimeout, clearTimeout, requestAnimationFrame() { return 1; }, cancelAnimationFrame() {},
    WebSocket: TestSocket
  });
  if (withTeaching) loadTeachingSimulator(context);
  for (const name of ['rebot-ros-client.js', 'rebot-ros-ui.js']) {
    const filename = path.join(__dirname, '../public/js/ros', name);
    let source = fs.readFileSync(filename, 'utf8');
    if (name === 'rebot-ros-ui.js' && withPlacementHooks) {
      source = source.replace(/\n\}\)\(\);\s*$/, `
        window.__placementTest = {
          handleVisionDetections, handleMujocoObjectStates, chooseVisionTarget, sameYoloObservation, runDiagnostics,
          runVisionPickDemo, runVisionPlaceDemo, handleSimAnimationEvent, confirmPlacedObject,
          stopWebPlayback, waitForPostGraspFeedback, verifyVisionLift,
          safelyPlaceVisionTarget, moveToPoseViaIkTrajectory, buildVisionCarryOffset, buildVisionPickPlan, buildVisionTransitRoute,
          getCurrentRosPositions, buildSmoothJointMovePoints, runTeachingReplayOnRos, runVisionMoveStep, publishTeachingReplayGripper, publishGripper, forwardJointBatch, forwardSimCommand,
          getVlim, getSliderDampingMs, getTrajectoryDuration, gripperJointFeedback, sendTrajectory, replayTrajectoryLowLevel,
          executeCurrentPoseCommand, buildZeroToCurrentPosePoints,
          setMocks(m) {
            if (m.move) runVisionMoveStep = m.move;
            if (m.detect) waitForPostGraspFeedback = m.detect;
            if (m.observe) waitForFreshVisionTarget = m.observe;
            if (m.tcp) getVisionGraspTcpPosition = m.tcp;
            if (m.support) waitForStableTableSupport = m.support;
            if (m.grip) commandGripperAndWait = m.grip;
            if (m.width) readGripperFeedbackPosition = m.width;
            if (m.release) releaseSimCarriedObject = m.release;
            if (m.call) guardedCall = m.call;
            if (m.trajectory) sendTrajectory = m.trajectory;
            if (m.goal) sendVisionMoveGoal = m.goal;
            if (m.settle) waitForArmMotionSettled = m.settle;
            if (m.allow) controlAllowed = m.allow;
            if (m.sleep) sleep = m.sleep;
          }
        };
      })();`);
    }
    vm.runInContext(source, context, { filename });
  }
  return { client: window.reBotRos, Client: window.ReBotRosClient, displayed, presetFeedbackModes, gripperAnimations,
    sockets, window, showPreview(isIntersecting, id = 'ros-camera-canvas') {
      previewObservers.get(element(id))([{ isIntersecting }]);
    },
    change(id, checked) {
      element(id).checked = checked;
      listeners.get(`${id}:change`)();
    },
    element, storage, radios, placement: window.__placementTest,
    selectTarget(value) {
      for (const radio of radios) radio.checked = radio.value === value;
      listeners.get('ros-target:change')({ target: radios.find(radio => radio.checked) });
    },
    click(id, detail = 1) { return listeners.get(`${id}:click`)({ detail }); },
    setVisual(angles) { visualAngles = { ...angles }; },
    frame(ms) { clock += ms; const queued = [...frames.values()]; frames.clear(); queued.forEach(callback => callback(clock)); },
    advance(ms) { clock += ms; } };
}

// Use the actual replay lifecycle and model setters. A setAngles spy alone
// cannot detect feedback rejected between the ROS callback and the model.
function loadTeachingSimulator(context) {
  context.THREE = require('../public/lib/three-r128.min.js');
  Object.assign(context.window, {
    THREE: context.THREE, createJointCallouts() {}, createTcpKinematics() {},
    createTcpGizmo() {}, RebotWristCamera() {}, dispatchEvent() {}
  });
  const filename = path.join(__dirname, '../public/js/rebot-sim.js');
  const source = fs.readFileSync(filename, 'utf8').replace('  init();', `
    scene = new THREE.Scene();
    robot = new THREE.Group();
    ghostRobot = new THREE.Group();
    targetGhost = new THREE.Group();
    jointControls = { update() {}, setTargets(q) { window.targets = q; } };
    syncGhostToRobot();
    setGhostDisplay(false);
    els.showGhost.checked = true;
    els.showGhost.addEventListener('change', updateGhostVisibility);
    els.teachReplay.addEventListener('click', replayTeaching);
    window.drawReplay = () => { updateTeachingPlayback(performance.now()); updateGhostVisibility(); };
    window.applyPreset = applyPreset;
    window.ghostAngles = ghostAngles;
    mujocoSceneGroup = new THREE.Group();
    mujocoSceneGroup.add(createTaskSpace());
    window.taskObjects = taskObjects;
    window.contactMarkers = contactMarkers;
    tableContactMarker = window.contactMarker = new THREE.Mesh(new THREE.SphereGeometry(.007), new THREE.MeshBasicMaterial());
    tableContactMarker.visible = false;
    setDragStatus('idle');
    // Exercise the production drag, feedback and release paths with known
    // IK increments, independently of the viewport projection.
    window.dragStep = (settle = false) => {
      if (!draggingTcp && !dragSettling) {
        emitCommand({ type: 'tcp-drag-start' });
        dragCommandAngles = { ...currentAngles };
        kinematics = { step: q => ({ angles: { ...q, joint1: q.joint1 + 0.25 } }) };
      }
      draggingTcp = !settle;
      dragSettling = settle;
      advanceDrag(0.016, settle ? 'drag-settle' : 'drag');
    };
    window.releaseTcp = () => {
      draggingTcp = dragSettling = false;
      commitTcpDragTarget();
    };
  `);
  vm.runInContext(source, context, { filename });
}

function simulationReplayFixture() {
  const f = consoleFixture('simulation', true, '', true);
  f.client.connect('ws://sim-host:9090');
  const socket = f.sockets[0];
  socket.open();
  socket.receive({ op: 'publish', topic: '/rebot_arm_rs_sim/arm_status',
    msg: { mode: 'fake_rs_pos_vel', enabled: true, state_machine: 'IDLE' } });
  const sim = f.window.reBotSim;
  sim.importTeachingText(JSON.stringify({
    format: 'rebotarm_rs_teach_v1',
    joint_names: ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'],
    waypoints: [0, 1].map(sec => ({
      time_from_start: { sec, nanosec: 0 }, positions: [sec * 0.6, 0, 0, 0, 0, 0],
      gripper_position: 0.04 * sec
    }))
  }));
  const feedback = (joint, finger, topic = 'mujoco/joint_states') => socket.receive({
    op: 'publish', topic: '/rebot_arm_rs_sim/' + topic,
    msg: { name: ['joint1', 'gripper_joint1'], position: [joint, finger] }
  });
  return { ...f, sim, socket, feedback };
}

test('mirrored teaching draws measured joints throughout replay, including after a feedback gap', async () => {
  const f = simulationReplayFixture();
  let progress, finish;
  f.placement.setMocks({ trajectory: (_, label, options) => {
    progress = options.onProgress;
    return new Promise(resolve => { finish = resolve; });
  } });
  f.feedback(0, 0);
  f.placement.forwardSimCommand({ type: 'joint', source: 'slider', name: 'joint1', value: 0.5 });
  f.click('teach-replay');
  progress(500);
  const sent = f.socket.sent.length;
  f.feedback(0.13, 0.009);
  f.feedback(0.48, 0.02, 'joint_states');
  f.window.drawReplay();
  assert.equal(f.sim.getAngles().joint1, 0.13);
  assert.ok(Math.abs(f.sim.getAngles().gripper - 0.018) < 1e-10);
  assert.equal(f.sim.isGhostVisible(), true);
  assert.equal(f.window.ghostAngles.joint1, 0.6);
  assert.equal(f.window.ghostAngles.gripper, 0.04);
  assert.equal(f.socket.sent.length, sent);
  f.advance(601);
  progress(800);
  f.feedback(0.3, 0.01, 'joint_states');
  assert.equal(f.sim.getAngles().joint1, 0.3);
  assert.equal(f.sim.isTeachingReplayActive(), true);
  f.feedback(0.25, 0.012);
  f.window.drawReplay();
  assert.equal(f.sim.getAngles().joint1, 0.25);
  finish(true);
  await new Promise(resolve => setImmediate(resolve));
  f.window.drawReplay();
  assert.equal(f.sim.isTeachingReplayActive(), false);
  assert.equal(f.sim.getAngles().joint1, 0.25);
  assert.equal(f.sim.isGhostVisible(), true);
  f.feedback(0.6, 0.02);
  assert.equal(f.sim.isGhostVisible(), false);
  assert.equal(f.window.targets, null);
});

test('low-level teaching keeps its clock when mirroring is toggled and stops cleanly', async () => {
  const f = simulationReplayFixture();
  let tick;
  f.window.setTimeout = callback => { tick = callback; };
  f.window.clearTimeout = () => {};
  f.feedback(0, 0);
  f.click('teach-replay');
  f.feedback(0.09, 0.007);
  assert.equal(f.sim.getAngles().joint1, 0.09);
  f.change('ros-mirror', false);
  assert.equal(f.sim.isGhostVisible(), false);
  f.advance(650);
  tick();
  await new Promise(resolve => setImmediate(resolve));
  f.window.drawReplay();
  assert.equal(f.sim.isTeachingReplayActive(), true);
  assert.ok(Math.abs(f.sim.getAngles().joint1 - 0.3) < 0.025);
  f.change('ros-mirror', true);
  f.feedback(0.22, 0.01);
  f.window.drawReplay();
  assert.equal(f.sim.getAngles().joint1, 0.22);
  assert.equal(f.sim.isGhostVisible(), true);
  assert.equal(f.window.ghostAngles.joint1, 0.6);
  f.click('stop-path');
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(f.sim.isTeachingReplayActive(), false);
  assert.equal(f.sim.isGhostVisible(), false);
  f.feedback(0.23, 0.01);
  assert.equal(f.sim.getAngles().joint1, 0.23);
});

test('replaying from the endpoint restores the target when the arm moves away, until disconnect', async () => {
  const f = simulationReplayFixture();
  let finish;
  f.placement.setMocks({ trajectory: () => new Promise(resolve => { finish = resolve; }) });
  f.feedback(0.6, 0.02);
  f.click('teach-replay');
  assert.equal(f.sim.isGhostVisible(), false);
  f.feedback(0.3, 0.01);
  assert.equal(f.sim.isGhostVisible(), true);
  f.change('toggle-ghost', false);
  f.feedback(0.2, 0.008);
  assert.equal(f.sim.isGhostVisible(), false);
  f.change('toggle-ghost', true);
  assert.equal(f.sim.isGhostVisible(), true);
  assert.equal(f.window.ghostAngles.joint1, 0.6);
  f.feedback(0.59, 0.019);
  assert.equal(f.sim.isGhostVisible(), false);
  f.feedback(0.6, 0.01);
  assert.equal(f.sim.isGhostVisible(), true);
  f.client.disconnect();
  assert.equal(f.sim.isGhostVisible(), false);
  finish(false);
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(f.sim.isTeachingReplayActive(), false);
});

test('a preset keeps its accepted endpoint through feedback, a second click and the settling timeout', async () => {
  const f = simulationReplayFixture();
  let finish, expire;
  f.window.setTimeout = callback => { expire = callback; return 1; };
  f.window.clearTimeout = () => {};
  f.placement.setMocks({ trajectory: () => new Promise(resolve => { finish = resolve; }) });
  f.feedback(0, 0);
  f.window.applyPreset('left');
  f.feedback(-0.1, 0.01);
  f.window.applyPreset('right');
  f.feedback(-0.2, 0.02);
  assert.equal(f.sim.isGhostVisible(), true);
  assert.equal(f.sim.getAngles().joint1, -0.2);
  assert.equal(f.window.ghostAngles.joint1, -Math.PI / 6);
  assert.equal(f.window.ghostAngles.gripper, 0.09);
  finish(true);
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(f.sim.isGhostVisible(), true);
  expire();
  assert.equal(f.sim.isGhostVisible(), false);
  assert.equal(f.window.targets, null);
});

test('offline teaching draws the endpoint and keeps ownership of the local animation', () => {
  const f = simulationReplayFixture();
  f.client.disconnect();
  const count = f.socket.sent.length;
  f.click('teach-replay');
  f.advance(650);
  f.window.drawReplay();
  const current = f.sim.getAngles().joint1;
  assert.ok(Math.abs(current - 0.3) < 1e-10);
  assert.equal(f.sim.isGhostVisible(), true);
  assert.equal(f.window.ghostAngles.joint1, 0.6);
  f.sim.setAngles({ joint1: 0.45 }, { source: 'ros' });
  assert.equal(f.sim.getAngles().joint1, current);
  f.advance(600);
  f.window.drawReplay();
  assert.equal(f.sim.getAngles().joint1, 0.6);
  assert.equal(f.sim.isGhostVisible(), false);
  assert.equal(f.sim.isTeachingReplayActive(), false);
  assert.equal(f.socket.sent.length, count);
});

test('an invalid address never reuses an earlier endpoint or locks the form', () => {
  const ui = consoleFixture('simulation');
  const address = ui.element('ros-url');
  for (const url of ['', '  ', 'ws://localhost:99999', 'ws://host/#fragment']) {
    address.value = url;
    ui.click('ros-connect');
    assert.equal(ui.element('ros-url-error').hidden, false);
    assert.equal(address['aria-invalid'], 'true');
    assert.ok(!address.readOnly);
    assert.equal(ui.sockets.length, 0);
  }
  address.value = 'ws://robot:9090';
  ui.client.connect = () => {
    ui.client._emitStatus('connecting', 'connecting');
    throw new Error('WebSocket unavailable');
  };
  ui.click('ros-connect');
  assert.equal(ui.element('ros-connect').disabled, false);
  assert.equal(ui.element('ros-target').disabled, false);
  assert.equal(address.readOnly, false);
  assert.equal(ui.element('ros-url-error').textContent, 'msg.wsOpenFailed');
});

test('a double-click on the shared connection button never triggers the opposite action', async () => {
  const ui = consoleFixture('simulation');
  ui.click('ros-connect');
  ui.sockets[0].open();
  await ui.click('ros-disconnect', 2);
  assert.equal(ui.client.connected, true);
  await ui.click('ros-disconnect', 1);
  ui.click('ros-connect', 2);
  assert.equal(ui.client.connected, false);
  assert.equal(ui.sockets.length, 1);
});

test('target selection persists only the chosen namespace and never opens a socket', () => {
  const ui = consoleFixture('simulation');
  assert.deepEqual(ui.radios.map(r => r.checked), [true, false]);
  ui.selectTarget('hardware');
  assert.equal(ui.storage.get('rebotarm.rs.ros.target'), 'hardware');
  assert.equal(ui.window.location.reloaded, true);
  assert.equal(ui.element('ros-connect').disabled, true);
  assert.equal(ui.sockets.length, 0);
});

test('ROS target and address stay locked until disconnected, even during a pending connection', () => {
  const ui = consoleFixture('hardware');
  const { element, client, sockets } = ui;
  client.connect('ws://ros-host:9090');
  for (const online of [false, true]) {
    if (online) sockets[0].open();
    assert.equal(element('ros-target').disabled, true);
    assert.equal(element('ros-url').readOnly, true);
    assert.equal(element('ros-connect').hidden, online);
    assert.equal(element('ros-disconnect').hidden, !online);
    ui.selectTarget('simulation');
    assert.deepEqual(ui.radios.map(r => r.checked), [false, true]);
    assert.equal(ui.storage.get('rebotarm.rs.ros.target'), 'hardware');
    assert.equal(client.namespace, 'rebot_arm_rs');
    assert.ok(!ui.window.location.reloaded);
  }
  client.disconnect();
  assert.equal(element('ros-target').disabled, false);
  assert.equal(element('ros-url').readOnly, false);
  assert.equal(element('ros-connect').hidden, false);
  assert.equal(element('ros-disconnect').hidden, true);
});

test('simulation enable and feedback stay on the control socket while preview is stalled', async () => {
  const { client, sockets, showPreview, window } = consoleFixture('simulation');
  const url = 'ws://sim-host:9090';
  const image = '/rebot_arm_rs_sim/mujoco/overhead_rgb/image_raw';
  client.connect(url);
  const [control] = sockets;
  control.open();
  assert.equal(sockets.length, 1);
  assert(!control.sent.some(m => m.topic === image));
  assert(control.sent.some(m => m.topic === '/rebot_arm_rs_sim/vision/color_blocks/detections'));
  showPreview(true);
  const preview = sockets[1];
  assert.equal(preview.url, url);
  preview.open();
  assert.deepEqual(preview.sent.map(m => m.topic), [image]);
  const pending = client.enable();
  const request = control.sent.at(-1);
  assert.equal(request.service, '/rebot_arm_rs_sim/enable');
  control.receive({ op: 'service_response', id: request.id, result: true, values: { success: true } });
  assert.equal((await pending).success, true);

  let reconnect;
  window.setTimeout = callback => { reconnect = callback; };
  preview.close();
  showPreview(false);
  reconnect();
  assert.equal(sockets.length, 2);
  assert.equal(client.connected, true);
  showPreview(true);
  sockets[2].open();
  client.disconnect();
  assert.equal(sockets[2].readyState, 3);
});

test('camera deep link uses the ordinary ROS bridge with control locked and no arm commands', () => {
  const { client, sockets, element } = consoleFixture('simulation', false, '?view=cameras');
  assert.equal(client.namespace, 'rebot_arm_rs');
  assert.equal(sockets[0].url, 'ws://ros-host:9090');
  assert.equal(element('camera-dialog').open, true);
  assert.equal(element('ros-control-enable').checked, false);
  sockets[0].open();
  assert(sockets[0].sent.every(m => m.op === 'subscribe'));
  client.disconnect();
});

test('simulation streams overhead and wrist independently, preferring JPEG when available', async () => {
  const f = consoleFixture('simulation', true);
  const { client, sockets, element, change, showPreview } = f;
  const wrist = '/rebot_arm_rs_sim/mujoco/wrist_rgb/image_raw';
  const compressed = wrist + '/compressed';
  client.getRosTopics = async () => ({ topics: [compressed], types: ['sensor_msgs/msg/CompressedImage'] });
  client.getRosServices = async () => ({ services: [] });
  client.connect('ws://sim-host:9090');
  sockets[0].open();
  showPreview(true);
  showPreview(true, 'ros-camera2-canvas');
  const [, overhead, raw] = sockets;
  overhead.open();
  raw.open();
  assert.equal(overhead.sent[0].topic, '/rebot_arm_rs_sim/mujoco/overhead_rgb/image_raw');
  assert.equal(raw.sent[0].topic, wrist);
  assert.equal(raw.sent[0].type, 'sensor_msgs/msg/Image');
  await f.placement.runDiagnostics();
  assert.equal(raw.readyState, 3);
  const jpeg = sockets.at(-1);
  jpeg.open();
  assert.equal(jpeg.sent[0].topic, compressed);
  assert.equal(jpeg.sent[0].type, 'sensor_msgs/msg/CompressedImage');
  assert.equal(jpeg.sent[0].queue_length, 1);
  f.placement.handleMujocoObjectStates({ data: JSON.stringify({ objects: [], wrist_camera_model: 'd435i' }) });
  assert.match(element('ros-camera2-name').textContent, /D435i/);
  assert.equal(overhead.readyState, 1);
  element('ros-vision-overlay').disabled = false;
  change('ros-vision-overlay', true);
  const annotated = sockets.at(-1);
  annotated.open();
  assert.equal(annotated.sent[0].topic, '/rebot_arm_rs_sim/vision/color_blocks/image/compressed');
  assert.equal(jpeg.readyState, 1);
  change('ros-wrist-visible', false);
  assert.equal(jpeg.readyState, 3);
  assert.equal(element('camera-secondary').hidden, true);
  assert.equal(annotated.readyState, 1);
  change('ros-wrist-visible', true);
  sockets.at(-1).open();
  assert.equal(sockets.at(-1).sent[0].topic, compressed);
  change('camera-window-visible', false);
  assert(sockets.slice(1).every(socket => socket.readyState === 3));
  client.disconnect();
});

test('ROS topic discovery and raw BGR display work without camera device metadata', async () => {
  const { client, sockets, element, showPreview, click, change } = consoleFixture('hardware');
  const topic = '/wrist/image_raw';
  client.getRosTopics = async () => ({
    topics: ['/overhead/image_raw/compressed', topic, '/wrist/camera_info', '/rebot_arm_rs_sim/image_raw'],
    types: ['sensor_msgs/msg/CompressedImage', 'sensor_msgs/msg/Image', 'sensor_msgs/msg/CameraInfo', 'sensor_msgs/msg/Image']
  });
  client.getRosServices = async () => ({ services: [] });
  client.connect('ws://ros-host:9090');
  sockets[0].open();
  await click('camera-refresh');
  assert.equal(element('camera-secondary').hidden, false);
  const selector = element('ros-camera2-source');
  assert.deepEqual(selector.children.map(o => o.value), [
    '/rebot_arm_rs/camera2/image_raw/compressed', '/overhead/image_raw/compressed', topic
  ]);
  selector.value = topic;
  selector.selectedOptions = [selector.children.at(-1)];
  change('ros-camera2-source', true);
  showPreview(true, 'ros-camera2-canvas');
  sockets[1].open();
  assert.equal(sockets[1].sent[0].type, 'sensor_msgs/msg/Image');
  assert.equal(sockets[1].sent[0].topic, topic);
  let pixels;
  element('ros-camera2-canvas').getContext = () => ({
    createImageData: () => ({ data: new Uint8Array(4) }),
    putImageData: frame => { pixels = [...frame.data]; }, clearRect() {}
  });
  sockets[1].receive({ op: 'publish', topic, msg: { width: 1, height: 1, encoding: 'bgr8', data: [10, 20, 30] } });
  assert.deepEqual(pixels, [30, 20, 10, 255]);
  client.disconnect();
});

test('hardware preview uses a dedicated JPEG stream and ignores late decodes after disconnect', async () => {
  const { client, sockets, showPreview, window, element } = consoleFixture('hardware');
  const topic = '/rebot_arm_rs/camera/image_raw/compressed';
  const draws = [];
  const canvas = element('ros-camera-canvas');
  canvas.getContext = () => ({ drawImage: () => draws.push('frame'), clearRect: () => draws.push('clear') });
  let finish;
  window.Image = class {
    naturalWidth = 640;
    naturalHeight = 360;
    decode() { return new Promise(resolve => { finish = resolve; }); }
  };
  client.connect('ws://robot:9090');
  sockets[0].open();
  showPreview(true);
  const preview = sockets[1];
  preview.open();
  assert.equal(preview.sent[0].topic, topic);
  assert.equal(preview.sent[0].type, 'sensor_msgs/msg/CompressedImage');
  assert(!sockets[0].sent.some(m => m.topic?.includes('image_raw')));
  const frame = () => preview.receive({ op: 'publish', topic, msg: { data: 'jpeg' } });
  frame();
  finish();
  await new Promise(setImmediate);
  assert.equal(element('ros-camera-status').textContent, '640x360');
  frame();
  client.disconnect();
  finish();
  await new Promise(setImmediate);
  assert.deepEqual(draws, ['frame', 'clear']);
  assert.equal(element('ros-camera-status').textContent, 'st.cameraOffline');
});

test('hardware cameras are discovered, decoded and paused independently', async () => {
  const { client, sockets, showPreview, window, element, change } = consoleFixture('hardware');
  const draws = [[], []];
  for (const [index, id] of ['ros-camera-canvas', 'ros-camera2-canvas'].entries()) {
    element(id).getContext = () => ({
      drawImage: img => draws[index].push(img.src.split(',')[1]),
      clearRect: () => draws[index].push('clear')
    });
    showPreview(true, id);
  }
  window.Image = class {
    naturalWidth = 640;
    naturalHeight = 480;
    async decode() {}
  };
  client.connect('ws://robot:9090');
  const [control] = sockets;
  control.open();
  sockets[1].open();
  assert.equal(sockets.length, 2);
  assert.equal(element('camera-secondary').hidden, true);
  control.receive({ op: 'publish', topic: '/rebot_arm_rs/camera2/device', msg: { data: 'Integrated RGB Camera' } });
  assert.equal(element('camera-secondary').hidden, false);
  assert.equal(element('ros-camera2-name').textContent, 'Integrated RGB Camera');
  const second = sockets[2];
  second.open();
  assert.equal(second.sent[0].topic, '/rebot_arm_rs/camera2/image_raw/compressed');
  const deliver = (socket, data) => socket.receive({ op: 'publish', topic: socket.sent[0].topic, msg: { data } });
  deliver(sockets[1], 'first');
  deliver(second, 'second');
  await new Promise(setImmediate);
  change('ros-camera2-enabled', false);
  assert.equal(second.readyState, 3);
  deliver(sockets[1], 'next');
  await new Promise(setImmediate);
  assert.deepEqual(draws, [['first', 'next'], ['second', 'clear']]);
  assert.equal(client.connected, true);
  change('ros-camera2-enabled', true);
  sockets[3].open();
  client.disconnect();
  assert.equal(sockets[3].readyState, 3);
  assert.equal(element('camera-secondary').hidden, true);
});

test('slow camera delivery drops the preview backlog and throttles only the new camera socket', () => {
  const { client, sockets, showPreview, advance } = consoleFixture('simulation');
  client.connect('ws://sim-host:9090');
  sockets[0].open();
  showPreview(true);
  const preview = sockets[1];
  preview.open();
  const frame = sec => preview.receive({ op: 'publish', topic: preview.sent[0].topic,
    msg: { header: { stamp: { sec, nanosec: 0 } } } });
  frame(100);
  advance(1000);
  frame(101);
  assert.equal(sockets.length, 2);
  advance(2200);
  frame(102);
  assert.equal(preview.readyState, 3);
  sockets[2].open();
  assert(sockets[2].sent[0].throttle_rate > preview.sent[0].throttle_rate);
  assert.equal(client.socket, sockets[0]);
  showPreview(false);
  assert.equal(sockets[2].readyState, 3);
});

function safeHomeFixture({ closeFirst, stopGravitySuccess = true } = {}) {
  const { client, click, element, placement, advance } = consoleFixture('hardware', true);
  const messages = [];
  const sleepers = [];
  placement.setMocks({ sleep: () => new Promise((resolve) => sleepers.push(resolve)) });
  element('ros-control-enable').checked = true;
  element('ros-safe-home-close-first').checked = Boolean(closeFirst);
  client.connected = true;
  client.socket = { readyState: 1, send(data) {
    const message = JSON.parse(data);
    messages.push(message);
    if (message.op === 'call_service') {
      const success = !message.service.endsWith('/gravity_compensation/stop') || stopGravitySuccess;
      queueMicrotask(() => client._handleMessage({
        data: JSON.stringify({ op: 'service_response', id: message.id, result: true, values: { success } })
      }));
    }
  } };
  function publishFeedback(suffix, msg) {
    client._handleMessage({ data: JSON.stringify({ op: 'publish', topic: `/rebot_arm_rs/${suffix}`, msg }) });
  }
  publishFeedback('joint_states', { name: ['joint1'], position: [0.1] });
  publishFeedback('arm_status', { enabled: true, state_machine: 'IDLE' });
  return {
    client, element, click,
    services: () => messages.filter((message) => message.op === 'call_service').map((message) => message.service),
    gripper: () => messages.filter((message) => message.op === 'publish'),
    tick(ms, position) {
      advance(ms);
      if (position !== undefined) {
        publishFeedback('gripper/state', { position, velocity: 0 });
      }
      sleepers.splice(0).forEach((resolve) => resolve());
    }
  };
}

test('RS ROS finger feedback maps the full 50 mm model travel to the web command scale', () => {
  for (const [target, namespace] of [['hardware', 'rebot_arm_rs'], ['simulation', 'rebot_arm_rs_sim']]) {
    const { client, placement } = consoleFixture(target, true);
    const deliver = client._subscriptions.get(`/${namespace}/joint_states`).callback;
    for (const [travel, commandWidth] of [[0, 0], [0.025, 0.05], [0.05, 0.10]]) {
      deliver({ name: ['gripper_joint1', 'gripper_joint2'], position: [travel, travel] });
      assert.equal(placement.gripperJointFeedback().widthCommand, commandWidth);
    }
  }
});

test('RS hardware safe home preserves the gripper opening by default', async () => {
  const ui = safeHomeFixture();
  await ui.click('ros-safe-home');
  assert.deepEqual(ui.services(), ['/rebot_arm_rs/safe_home']);
  assert.deepEqual(ui.gripper(), []);
});

test('RS hardware safe home with close-first waits for fresh J7 closure at 3 rad/s', async () => {
  const ui = safeHomeFixture({ closeFirst: true });
  ui.tick(10, 0); // A cached closed sample cannot advance the sequence.
  const finished = ui.click('ros-safe-home');
  await ui.click('ros-safe-home');
  await new Promise(setImmediate);
  assert.deepEqual(ui.services(), ['/rebot_arm_rs/gravity_compensation/stop']);
  assert.equal(ui.gripper().length, 1);
  ui.tick(600, 2);
  await new Promise(setImmediate);
  assert.deepEqual(ui.services(), ['/rebot_arm_rs/gravity_compensation/stop']);
  ui.tick(250, 0.07);
  await finished;
  assert.deepEqual(ui.services(), ['/rebot_arm_rs/gravity_compensation/stop', '/rebot_arm_rs/safe_home']);
  assert.equal(ui.gripper().length, 2);
  for (const command of ui.gripper()) {
    assert.equal(command.topic, '/rebot_arm_rs/gripper/cmd/mit');
    assert.deepEqual([command.msg.pos, command.msg.vel], [0, 3]);
  }
});

for (const scenario of ['no closure feedback', 'reconnected', 'control locked', 'gravity stop failed']) {
  test(`RS hardware safe home with close-first aborts before arm motion (${scenario})`, async () => {
    const ui = safeHomeFixture({ closeFirst: true, stopGravitySuccess: scenario !== 'gravity stop failed' });
    const finished = ui.click('ros-safe-home');
    await new Promise(setImmediate);
    if (scenario === 'reconnected') ui.client.socket = { ...ui.client.socket };
    if (scenario === 'control locked') ui.element('ros-control-enable').checked = false;
    if (scenario === 'no closure feedback') ui.tick(3100);
    else ui.tick(600, 0);
    await finished;
    assert.deepEqual(ui.services(), ['/rebot_arm_rs/gravity_compensation/stop']);
    assert.equal(ui.gripper().length, scenario === 'gravity stop failed' ? 0 : 1);
    assert.equal(ui.element('ros-safe-home').disabled, false);
  });
}

for (const [target, namespace] of [['hardware', 'rebot_arm_rs'], ['simulation', 'rebot_arm_rs_sim']]) {
  test(`${target}: feedback and all command types stay in /${namespace}`, async () => {
    const { client } = consoleFixture(target);
    assert.equal(client.namespace, namespace);
    const subscriptions = [...client._subscriptions.keys()];
    assert(subscriptions.includes(`/${namespace}/joint_states`));
    assert.equal(subscriptions.includes(`/${namespace}/mujoco/joint_states`), target === 'simulation');
    assert(subscriptions.every(topic => topic.startsWith(`/${namespace}/`)));

    const messages = [];
    client.connected = true;
    client.socket = { readyState: 1, send(data) {
      const message = JSON.parse(data);
      messages.push(message);
      if (message.op === 'call_service') queueMicrotask(() => client._handleMessage({
        data: JSON.stringify({ op: 'service_response', id: message.id, result: true, values: { success: true } })
      }));
    } };
    await client.enable();
    await client.disable();
    await client.safeHome();
    await client.setGripper(0.02);
    const actions = [];
    client.sendActionGoal = async (name) => { actions.push(name); return { success: true }; };
    await client.moveToPose({ position: { x: 0.3, y: 0, z: 0.2 } }, 2);
    await client.followJointTrajectory(['joint1'], [{ positions: [0.1], time_from_start: { sec: 1, nanosec: 0 } }]);
    assert.deepEqual(actions, [`/${namespace}/move_to_pose`, `/${namespace}/follow_joint_trajectory`]);
    client.publishJointCommand('joint1', 0.1, { vlim: 0.2 });
    assert.deepEqual(messages.filter(m => m.op === 'call_service').map(m => m.service), [
      `/${namespace}/enable`, `/${namespace}/disable`, `/${namespace}/safe_home`, `/${namespace}/gripper/set`
    ]);
    assert(messages.some(m => m.op === 'publish' && m.topic === `/${namespace}/joints/joint1/cmd/mit`));
    assert(messages.every(m => (m.service || m.topic || '').startsWith(`/${namespace}/`)));
  });
}

test('simulation mirrors MuJoCo actual state, ignores driver targets while fresh, then falls back', () => {
  const { client, displayed, advance } = consoleFixture('simulation');
  const deliver = (suffix, position) => client._subscriptions.get(`/rebot_arm_rs_sim/${suffix}`).callback({
    name: ['joint1'], position: [position]
  });
  deliver('joint_states', 0.1);
  assert.equal(displayed.at(-1).joint1, 0.1);
  deliver('mujoco/joint_states', 0.2);
  assert.equal(displayed.at(-1).joint1, 0.2);
  const count = displayed.length;
  deliver('joint_states', 0.8);
  assert.equal(displayed.length, count);
  advance(601);
  deliver('joint_states', 0.3);
  assert.equal(displayed.at(-1).joint1, 0.3);
});

test('fresh browser preferences select simulation; a standalone client defaults to hardware', () => {
  const { client, Client } = consoleFixture(null);
  assert.equal(client.namespace, 'rebot_arm_rs_sim');
  assert.equal(new Client().namespace, 'rebot_arm_rs');
});

for (const target of ['hardware', 'simulation']) {
  test(`${target}: safety panel visibility and command defaults`, () => {
    const { client, placement, element } = consoleFixture(target, true);
    assert.equal(element('ros-safety-section').hidden, target === 'simulation');
    client.connected = true;
    placement.setMocks({ allow: () => true });
    const commands = [];
    client.publishJointCommand = (name, position, options) => commands.push({ name, position, options });
    placement.forwardSimCommand({ type: 'joint', name: 'joint1', value: 0.1, source: 'drag', phase: 'commit' });
    assert.equal(commands.length, 1);
    assert.equal(commands[0].options.vlim, 1.2);
    assert.equal(placement.getVlim(), 1.2);
    assert.equal(placement.getSliderDampingMs(), 30);
    assert.equal(placement.getTrajectoryDuration(), 2);
    if (target === 'hardware') {
      element('ros-vlim').value = '0.3';
      placement.forwardSimCommand({ type: 'joint', name: 'joint1', value: 0.2, source: 'drag', phase: 'commit' });
      assert.equal(commands.at(-1).options.vlim, 0.3);
      element('ros-slider-damping').value = '60';
      element('ros-trajectory-duration').value = '3';
      assert.equal(placement.getSliderDampingMs(), 60);
      assert.equal(placement.getTrajectoryDuration(), 3);
    }
  });
}

test('simulation presets use connected feedback and gripper replay does not mask it', () => {
  const { client, element, presetFeedbackModes, gripperAnimations, placement, displayed } = consoleFixture('simulation', true);
  assert.equal(element('ros-mirror').checked, true);
  client.connected = true;
  client.dispatchEvent(new BrowserCustomEvent('status', { detail: { state: 'open' } }));
  assert.equal(presetFeedbackModes.at(-1), true);
  client.publishGripperCommand = () => {};
  const deliver = client._subscriptions.get('/rebot_arm_rs_sim/mujoco/joint_states').callback;
  deliver({ name: ['joint1', 'gripper_joint1'], position: [0.4, 0.02] });
  gripperAnimations.length = 0;
  placement.publishTeachingReplayGripper(0.01);
  assert.equal(gripperAnimations.length, 0);
  deliver({ name: ['joint1', 'gripper_joint1'], position: [0.2, 0.015] });
  assert.equal(displayed.at(-1).joint1, 0.2);
  assert.equal(gripperAnimations.length, 1);
  assert.equal(gripperAnimations[0].options.source, 'ros');
  client.connected = false;
  client.dispatchEvent(new BrowserCustomEvent('status', { detail: { state: 'closed' } }));
  assert.equal(presetFeedbackModes.at(-1), false);
});

test('simulation gripper follows each actual opening and closing sample while a target is pending', () => {
  const { client, placement, gripperAnimations, advance } = consoleFixture('simulation', true);
  client.connected = true;
  client.publishGripperCommand = () => {};
  const deliver = client._subscriptions.get('/rebot_arm_rs_sim/mujoco/joint_states').callback;
  const sample = (position) => deliver({ name: ['gripper_joint1'], position: [position] });
  sample(0);
  placement.publishGripper(0.10);
  gripperAnimations.length = 0;
  sample(0.01);
  sample(0.02);
  assert.equal(gripperAnimations.length, 2);
  assert(Math.abs(gripperAnimations[0].width - 0.02) < 1e-9);
  assert(Math.abs(gripperAnimations[1].width - 0.04) < 1e-9);
  assert(gripperAnimations.every(item => item.options.source === 'ros' && item.options.forceFeedback));

  placement.publishGripper(0);
  sample(0.015);
  assert(Math.abs(gripperAnimations.at(-1).width - 0.03) < 1e-9);

  advance(601);
  client._subscriptions.get('/rebot_arm_rs_sim/gripper/state').callback({ position: 1.0 });
  assert(Math.abs(gripperAnimations.at(-1).width - 0.02) < 1e-9);
});

const yoloRed = {
  source: 'yolo-rgbd', color: 'red', name: 'red_cube', x: .24, y: -.30, z: .1225,
  width_m: .045, height_m: .045, confidence: .85, grasp_yaw_rad: 0
};

function visionFrame(target = yoloRed, overrides = {}) {
  return { data: JSON.stringify({
    source: 'yolo-rgbd', status: 'ok', age_sec: 0.2, stamp_ms: 100000,
    detections: target ? [target] : [], ...overrides
  }) };
}

test('a held part outside the detection list is explained without inventing a target', () => {
  const f = simulationReplayFixture();
  f.element('ros-vision-color').value = 'red';
  f.placement.handleMujocoObjectStates({ data: JSON.stringify({
    simulation_mode: 'physics', objects: [{ name: 'red_cube', position: [.24, -.3, .21], grasped: true }]
  }) });
  f.placement.handleVisionDetections(visionFrame(null));
  assert.equal(f.element('ros-vision-status').textContent, 'camera.heldMissing');
  assert.equal(f.placement.chooseVisionTarget('red'), null);
  f.placement.handleVisionDetections(visionFrame(null, { status: 'stale_frame' }));
  assert.equal(f.element('ros-vision-status').textContent, 'camera.yoloStale');
  f.client.disconnect();
});

test('simulation requires fresh RGB-D measurements, even when physics knows where the part is', async () => {
  const { placement: p, element, advance } = consoleFixture('simulation', true);
  p.handleMujocoObjectStates({data: JSON.stringify({objects: [{name: 'red_cube', position: [.24, -.3, .1225]}]})});
  assert.equal(p.chooseVisionTarget('red'), null);
  p.handleVisionDetections(visionFrame(yoloRed, {source: 'rs_mujoco_object_states'}));
  assert.equal(p.chooseVisionTarget('red'), null);
  assert.equal(element('ros-vision-status').textContent, 'camera.yoloOld');
  for (const invalid of [{source: 'ground-truth'}, {x: NaN}, {confidence: 0}, {grasp_yaw_rad: null}]) {
    p.handleVisionDetections(visionFrame({...yoloRed, ...invalid}));
    assert.equal(p.chooseVisionTarget('red'), null);
  }
  p.handleVisionDetections(visionFrame());
  assert.equal(p.chooseVisionTarget('red').x, .24);
  assert.equal(p.chooseVisionTarget('yellow'), null);
  advance(1310);
  p.handleVisionDetections(visionFrame()); // same capture, replayed
  assert.equal(p.chooseVisionTarget('red'), null);
  assert.equal(element('ros-vision-target').textContent, '--');
  p.handleVisionDetections(visionFrame(null, {status: 'model_error'}));
  assert.equal(element('ros-vision-overlay').disabled, true);
  assert.equal(element('ros-vision-status').textContent, 'camera.yoloModelError');
  assert.equal(p.chooseVisionTarget('red'), null);
});

test('YOLO annotated and raw previews switch sockets without reconnecting control', () => {
  const f = consoleFixture('simulation', true);
  f.client.connect('ws://sim-host:9090');
  const [control] = f.sockets;
  control.open();
  f.element('ros-vision-overlay').checked = true;
  f.showPreview(true);
  f.sockets[1].open();
  f.placement.handleVisionDetections(visionFrame());
  const annotated = f.sockets[2];
  annotated.open();
  assert.equal(annotated.sent[0].topic, '/rebot_arm_rs_sim/vision/color_blocks/image/compressed');
  f.placement.handleVisionDetections(visionFrame(null, {status: 'stale_frame'}));
  assert.equal(f.sockets.length, 3);
  f.change('ros-vision-overlay', false);
  f.sockets[3].open();
  assert.equal(f.sockets[3].sent[0].topic, '/rebot_arm_rs_sim/mujoco/overhead_rgb/image_raw');
  assert.equal(f.client.socket, control);
  f.client.disconnect();
});

test('a lifted object must be held by both fingers and clear of the table', () => {
  const {verifyVisionLift: verify} = consoleFixture('simulation', true).placement;
  const feedback = {...yoloRed, z: .23, source: 'mujoco_feedback', table_contact: false, grasped: true};
  assert(verify(yoloRed, feedback).ok);
  for (const change of [{grasped: false}, {table_contact: true}, {grasped: null}, {source: 'yolo-rgbd'}, {z: .125}, {x: .28}]) {
    assert(!verify(yoloRed, {...feedback, ...change}).ok);
  }
});

test('YOLO reobservations enforce position, height and symmetry limits', () => {
  const {sameYoloObservation: same} = consoleFixture('simulation', true).placement;
  const red = yoloRed;
  assert(same(red, {...red, x:.26, grasp_yaw_rad: Math.PI / 2}));
  for (const bad of [{color:'blue'}, {x:.266}, {z:.129}, {grasp_yaw_rad:.36}]) {
    assert(!same(red, {...red, ...bad}));
  }
  const blue = {...red, color:'blue'};
  assert(same(blue, {...blue, grasp_yaw_rad:Math.PI}));
  assert(!same(blue, {...blue, grasp_yaw_rad:Math.PI / 2}));
  const yellow = {...red, color:'yellow'};
  assert(same(yellow, {...yellow, grasp_yaw_rad:.73}));
});

for (const condition of ['occlusion', 'moved', 'expired', 'cancelled', 'missing']) {
  test('YOLO pick stops before descent on ' + condition, async () => {
    const f = consoleFixture('simulation', true);
    const p = f.placement;
    const moves = [], gripper = [];
    if (condition !== 'missing') p.handleVisionDetections(visionFrame());
    let updated = false;
    p.setMocks({
      allow: () => true,
      grip: async width => gripper.push(width),
      move: async (pose, duration, label, options) => {
        moves.push(pose.position);
        assert.equal(options.strictIk, true);
        f.advance(moves.length === 2 ? 4000 : 1200);
      },
      sleep: async ms => {
        f.advance(ms);
        if (!updated && !['occlusion', 'missing'].includes(condition)) {
          updated = true;
          if (condition === 'cancelled') return p.stopWebPlayback();
          f.advance(300);
          const x = condition === 'moved' ? .30 : .246;
          p.handleVisionDetections(visionFrame({...yoloRed, x}, {stamp_ms:101550}));
        }
      }
    });
    await p.runVisionPickDemo('red');
    assert.equal(moves.length, condition === 'missing' ? 0 : condition === 'expired' ? 2 : 1);
    if (moves.length) assert.equal(moves[0].z, .30);
    if (moves[1]) assert.equal(moves[1].x, .246);
    assert.deepEqual(gripper, condition === 'missing' ? [] : [.1]);
    const errors = { missing:'yoloLost', cancelled:'yoloStopped', moved:'yoloMoved', expired:'yoloExpired', occlusion:'yoloOccluded' };
    assert.equal(f.element('ros-vision-message').textContent, 'msg.' + errors[condition]);
    assert.equal(f.window.reBotSim.rosMotionActive, false);
  });
}

test('an Agent hold blocks a second pick and places at the measured origin before reobserving', async () => {
  const { placement: p, element } = consoleFixture('simulation', true);
  const moves = [], widths = [];
  p.setMocks({
    allow: () => true,
    move: async (pose, duration, label, options) => {
      assert.equal(options.strictIk, true);
      moves.push(pose.position);
    },
    grip: async width => widths.push(width),
    observe: async () => yoloRed,
    support: async () => true
  });
  p.handleSimAnimationEvent({ data: JSON.stringify({event: 'attach_object', target: yoloRed}) });
  await p.runVisionPickDemo('blue');
  assert.equal(element('ros-vision-message').textContent, 'msg.yoloHolding');
  assert.deepEqual(widths, []);
  assert.deepEqual(moves, []);
  await p.runVisionPlaceDemo();
  assert.deepEqual(widths, [.1]);
  assert.equal(moves[1].x, yoloRed.x);
  assert.equal(moves[1].y, yoloRed.y);
  assert.equal(moves.at(-1).z, .3);
  assert.equal(element('ros-vision-message').textContent, 'msg.yoloPlaced');
  await p.runVisionPlaceDemo();
  assert.deepEqual(widths, [.1]);
});

test('storage needs a new view of the upright part near its destination', async () => {
  const { placement: p } = consoleFixture('simulation', true);
  const cylinder = { ...yoloRed, name: 'yellow_cylinder', color: 'yellow', x: .33, y: -.20, z: .126 };
  const plan = p.buildVisionPickPlan(cylinder);
  assert.equal(plan.storagePick, false);
  assert.equal(plan.tiltedGrasp, true);
  assert(Math.abs(plan.graspPose.orientation.y - Math.sin(32.5 * Math.PI / 180)) < 1e-9);
  const zone = { x: .49, y: .16, z: .126 };
  const stored = { ...cylinder, ...zone };
  for (const result of [null, { ...stored, x: .52 }, { ...stored, z: .120 }]) {
    p.setMocks({ move: async () => {}, observe: async () => result });
    await assert.rejects(p.confirmPlacedObject('yellow', zone, 2), /yoloPlaceLost/);
  }
  p.setMocks({ observe: async () => stored });
  await p.confirmPlacedObject('yellow', zone, 2);
});

test('post-grasp feedback cannot provide a target for a new pick', async () => {
  const f = consoleFixture('simulation', true);
  const p = f.placement;
  p.setMocks({ sleep: async ms => {
    f.advance(ms);
    p.handleMujocoObjectStates({data: JSON.stringify({objects: [{name: 'red_cube', position: [.24, -.3, .2]}]})});
  } });
  const lifted = await p.waitForPostGraspFeedback('red', 400);
  assert.equal(lifted.z, .2);
  assert.equal(lifted.source, 'mujoco_feedback');
  assert.equal(p.chooseVisionTarget('red'), null);
});

test('lift verification waits through a delayed render and rejects old scene samples', async () => {
  const f = consoleFixture('simulation', true);
  const p = f.placement;
  const publish = z => p.handleMujocoObjectStates({ data: JSON.stringify({
    simulation_mode: 'physics', objects: [{ name: 'yellow_cylinder', position: [.33, -.2, z],
      grasped: true, table_contact: false }]
  }) });
  publish(.126);
  p.setMocks({ sleep: async () => { f.advance(650); publish(.23); } });
  const lifted = await p.waitForPostGraspFeedback('yellow', 1200);
  assert.equal(lifted.z, .23);
  p.setMocks({ sleep: async () => { f.advance(10); publish(.24); f.advance(600); } });
  assert.equal(await p.waitForPostGraspFeedback('yellow', 1200), null);
});

test('vision motion steps do not publish target markers', async () => {
  const { client, placement } = consoleFixture('simulation', true);
  let markers = 0, motions = 0;
  client.publishTargetPose = () => { markers += 1; };
  placement.setMocks({ goal: async () => { motions += 1; return { success: true, localPlayback: true }; }, settle: async () => {} });
  await placement.runVisionMoveStep({ position: { x: 0.3, y: 0, z: 0.2 } }, 1, 'test');
  assert.equal(motions, 1);
  assert.equal(markers, 0);
});

test('stored simulation objects use reachable approach, grasp and lift poses', () => {
  for (const [color, y, z] of [['red', -0.16, 0.1225], ['yellow', 0.16, 0.126], ['blue', 0, 0.119]]) {
    const { placement } = consoleFixture('simulation', true);
    const target = { color, x: 0.498, y, z, width_m: 0.04, height_m: 0.04, grasp_yaw_rad: 0 };
    const plan = placement.buildVisionPickPlan(target);
    assert.equal(plan.storagePick, true);
    const pitch = pose => 2 * Math.atan2(pose.orientation.y, pose.orientation.w) * 180 / Math.PI;
    assert(Math.abs(pitch(plan.approachPose) - 50) < 1e-9);
    assert(Math.abs(pitch(plan.graspPose) - 65) < 1e-9);
    assert(Math.abs(pitch(plan.firstLiftPose) - 50) < 1e-9);
    assert.equal(placement.buildVisionTransitRoute(target, plan)[0].pose.orientation.y, plan.approachPose.orientation.y);
  }
  const target = { color: 'yellow', x: 0.33, y: -0.2, z: 0.126 };
  assert.equal(consoleFixture('simulation', true).placement.buildVisionPickPlan(target).storagePick, false);
  target.x = 0.49; target.y = 0.16;
  assert.equal(consoleFixture('hardware', true).placement.buildVisionPickPlan(target).storagePick, false);
});

test('mirrored TCP input, settling and release never replace contact feedback with an IK pose', () => {
  const f = simulationReplayFixture();
  const commands = [];
  f.client.publishJointCommand = (name, value) => commands.push({ name, value });
  f.feedback(0, 0.01);
  f.window.dragStep();
  assert.equal(f.sim.getAngles().joint1, 0);
  f.feedback(0.12, 0.02);
  assert.equal(f.sim.getAngles().joint1, 0.12);
  assert.equal(f.sim.getAngles().gripper, 0.04);
  f.advance(40);
  f.window.dragStep(true);
  f.feedback(0.09, 0.02); // a contact has pushed the real simulation back
  assert.equal(f.sim.getAngles().joint1, 0.09);
  f.window.releaseTcp();
  f.frame(175);
  assert.equal(f.sim.getAngles().joint1, 0.09);
  f.feedback(0.16, 0.02);
  f.frame(175);
  assert.equal(f.sim.getAngles().joint1, 0.16);
  assert.deepEqual(commands.filter(c => c.name === 'joint1').map(c => c.value), [0.25, 0.5, 0.5]);
  assert.deepEqual(commands.slice(-6).map(c => c.name), ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']);
  assert.equal(commands.length, 18); // no echoed feedback or gripper command
  f.window.dragStep();
  assert.equal(commands.at(-6).value, 0.16 + 0.25);
});

test('the drag rate limit keeps each six-joint pose together even if writes take time', () => {
  const f = simulationReplayFixture();
  f.feedback(0, 0);
  const names = [];
  f.client.publishJointCommand = name => {
    names.push(name);
    if (names.length <= 6) f.advance(1);
  };
  f.window.dragStep();
  f.advance(8);
  f.window.dragStep(); // 14 ms after the beginning of the first step
  assert.equal(names.length, 6);
  f.advance(3);
  f.window.dragStep(); // 17 ms after the beginning but only 12 ms after J6
  assert.equal(names.length, 12);
  assert.deepEqual(names.slice(6), names.slice(0, 6));
});

test('a mirrored drag can fall back to the driver, and unmirrored dragging retains local IK', () => {
  const f = simulationReplayFixture();
  f.feedback(0, 0);
  f.window.dragStep();
  f.advance(601);
  f.feedback(0.14, 0.01, 'joint_states');
  assert.equal(f.sim.getAngles().joint1, 0.14);
  f.window.releaseTcp();
  f.change('ros-mirror', false);
  f.window.dragStep();
  f.feedback(0.1, 0.02);
  assert.equal(f.sim.getAngles().joint1, 0.14 + 0.25);
  // Re-enabling the mirror during a drag must immediately retire local holds.
  f.change('ros-mirror', true);
  f.feedback(0.13, 0.02);
  assert.equal(f.sim.getAngles().joint1, 0.13);
});

test('automatically suspending the mirror for a local slider restores local drag control', () => {
  const f = simulationReplayFixture();
  f.feedback(0, 0);
  f.change('ros-control-enable', false);
  f.placement.forwardSimCommand({ type: 'joint', source: 'slider', name: 'joint1', value: 0.5 });
  assert.equal(f.element('ros-mirror').checked, false);
  f.window.dragStep();
  assert.equal(f.sim.getAngles().joint1, 0.25);
});

test('MuJoCo contact markers follow the measured point and clear on separation or mirror off', () => {
  const f = simulationReplayFixture();
  const marker = f.window.contactMarker;
  const contact = { position: [0.35, -0.14, 0.1], normal_force_n: 7.5 };
  const sample = (arm_table_contact, simulation_mode = 'physics') => f.socket.receive({
    op: 'publish', topic: '/rebot_arm_rs_sim/mujoco/object_states',
    msg: { data: JSON.stringify({ objects: [], arm_table_contact, simulation_mode }) }
  });
  sample(contact, 'kinematic');
  assert.equal(marker.visible, false);
  sample(contact);
  assert.equal(marker.visible, true);
  assert.deepEqual(marker.position.toArray(), [0.35, 0.1, 0.14]);
  assert.equal(f.element('drag-action').textContent, 'sim.tableContact');
  sample({ ...contact, position: [0.38, -0.14, 0.1] });
  assert.equal(marker.position.x, 0.38);
  sample(null);
  assert.equal(marker.visible, false);
  assert.equal(f.element('drag-status').textContent, 'idle');
  sample(contact);
  f.change('ros-mirror', false);
  assert.equal(marker.visible, false);
  sample(contact);
  assert.equal(marker.visible, false);
});

test('scene feedback distinguishes a push, bilateral grip, lift, release and block collisions', () => {
  const { sim, socket, window, element, advance, change, client } = simulationReplayFixture();
  const topic = '/rebot_arm_rs_sim/mujoco/object_states';
  const subscription = socket.sent.find(item => item.op === 'subscribe' && item.topic === topic);
  assert.equal(subscription.throttle_rate, 0);
  assert.equal(subscription.queue_length, 1);
  const red = window.taskObjects.get('red');
  const left = { object: 'red_cube', link: 'gripper_left', position: [.3, -.18, .12], normal_force_n: 1.55 };
  const right = { ...left, link: 'gripper_right', position: [.3, -.14, .12] };
  const sample = (z, grasped, table_contact, object_contacts) => socket.receive({
    op: 'publish', topic, msg: { data: JSON.stringify({
      objects: [{ name: 'red_cube', position: [.3, -.16, z], quaternion: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
        grasped, table_contact }], simulation_mode: 'physics', object_contacts
    }) }
  });
  const action = () => element('drag-action').textContent;
  sample(.1225, false, true, [left]);
  const [marker] = window.contactMarkers;
  assert.deepEqual(red.position.toArray(), [.3, .1225, .16]);
  assert(Math.abs(red.quaternion.y - Math.SQRT1_2) < 1e-8);
  assert.deepEqual(marker.position.toArray(), [.3, .12, .18]);
  assert.equal(marker.material.color.getHex(), 0xff6b35);
  assert.equal(action(), 'sim.touching · camera.red');
  assert.equal(sim.attachObject('red'), false);
  assert.equal(sim.getCarriedObject(), null);
  sample(.1225, true, true, [left, right]);
  assert.equal(action(), 'sim.gripping · camera.red');
  assert.equal(marker.material.color.getHex(), 0x00ce86);
  assert.equal(window.contactMarkers.filter(m => m.visible).length, 2);
  assert.equal(sim.getCarriedObject(), 'red');
  sample(.1228, true, false, [left, right]);
  assert.equal(action(), 'sim.gripping · camera.red');
  sample(.235, true, false, [left, right]);
  assert.equal(action(), 'sim.lifted · camera.red');
  assert.equal(red.position.y, .235);
  advance(501);
  assert.equal(sim.getCarriedObject(), null);
  assert.equal(sim.attachObject('red'), false);
  sample(.18, false, false, []);
  assert.equal(red.position.y, .18);
  assert.equal(sim.getCarriedObject(), null);
  assert(window.contactMarkers.every(m => !m.visible));
  sample(.126, false, false, [{ ...left, link: 'task_table', position: [.3, -.16, .1] }]);
  assert.equal(action(), 'sim.landing · camera.red');
  advance(90);
  sample(.124, false, false, []);
  assert.equal(red.position.y, .124);
  assert.equal(action(), 'sim.landing · camera.red');
  assert.equal(marker.position.y, .1);
  advance(170);
  sample(.1225, false, true, []);
  assert(window.contactMarkers.every(m => !m.visible));
  sample(.1225, false, true, [{ ...left, link: 'blue_block' }]);
  assert.equal(action(), 'camera.red ↔ camera.blue');
  assert.equal(window.contactMarkers.filter(m => m.visible).length, 1);
  change('ros-mirror', false);
  assert(window.contactMarkers.every(m => !m.visible));
  change('ros-mirror', true);
  sample(.23, true, false, [left, right]);
  client.disconnect();
  assert.equal(sim.getCarriedObject(), null);
  assert(window.contactMarkers.every(m => !m.visible));
});

test('storage release opens in small steps and first lifts straight from the measured position', async () => {
  const { placement } = consoleFixture('simulation', true);
  const moves = [], openings = [];
  const object = { color: 'yellow', x: 0.49, y: 0.16, z: 0.126, width_m: 0.04, height_m: 0.04 };
  const readings = [ { ...object, z: 0.25 }, object, object, object, object ];
  let released = false;
  placement.setMocks({
    move: async (pose, duration, label, options) => moves.push({ pose, label, options }),
    detect: async () => readings.shift(),
    tcp: () => ({ x: 0.482, y: 0.158, z: moves.length < 2 ? 0.25 : 0.14 }),
    support: async () => true,
    width: () => 0.03,
    grip: async (width) => openings.push(width),
    release: () => { released = true; }
  });
  const transfer = { position: { x: 0.49, y: 0.16, z: 0.25 }, orientation: { w: 1 } };
  await placement.safelyPlaceVisionTarget(object, 2, 'test', {
    storageZone: { x: 0.49, y: 0.16, z: 0.126 }, transferPose: transfer, retreatPose: transfer
  });
  assert.equal(released, true);
  assert.deepEqual(openings.map(v => Math.round(v * 1000)), [34, 38, 42, 100]);
  const clear = moves.find(move => move.label.includes('竖直抬起夹爪'));
  assert(clear);
  assert.equal(clear.pose.position.x, 0.482);
  assert.equal(clear.pose.position.y, 0.158);
  assert(Math.abs(clear.pose.position.z - 0.19) < 1e-9);
  assert.equal(clear.options.strictIk, true);
});

test('repeat placement keeps the reachable pitch and avoids nudging an already aligned object', async () => {
  const { placement } = consoleFixture('simulation', true);
  const moves = [];
  const object = { color: 'yellow', x: 0.49, y: 0.16, z: 0.126, width_m: 0.04, height_m: 0.04 };
  const settled = { ...object, x: 0.482 };
  const readings = [{ ...object, z: 0.25 }, settled, settled, settled, settled];
  placement.setMocks({
    move: async (pose, duration, label) => moves.push({ pose, label }),
    detect: async () => readings.shift(),
    tcp: () => ({ x: 0.49, y: 0.16, z: moves.length < 2 ? 0.25 : 0.14 }),
    support: async () => true, width: () => 0.03, grip: async () => {}, release: () => {}
  });
  const transfer = { position: { x: 0.49, y: 0.16, z: 0.25 }, orientation: { w: 1 } };
  await placement.safelyPlaceVisionTarget(object, 2, 'test', {
    storageZone: { x: 0.49, y: 0.16, z: 0.126 }, transferPose: transfer, retreatPose: transfer,
    placePitch: 65 * Math.PI / 180, placementTolerance: 0.012
  });
  const descent = moves.find(move => move.label.includes('下探'));
  assert(Math.abs(2 * Math.atan2(descent.pose.orientation.y, descent.pose.orientation.w) * 180 / Math.PI - 65) < 1e-9);
  assert(!moves.some(move => move.label.includes('下探后微调')));
});

test('storage does not open the gripper without stable table support', async () => {
  const { placement } = consoleFixture('simulation', true);
  const openings = [], moves = [];
  const object = { color: 'yellow', x: 0.49, y: 0.16, z: 0.126, width_m: 0.04, height_m: 0.04 };
  const readings = [{ ...object, z: 0.25 }, object];
  placement.setMocks({
    move: async (pose, duration, label) => moves.push(label),
    detect: async () => readings.shift(),
    tcp: () => ({ x: 0.49, y: 0.16, z: 0.14 }),
    support: async () => false,
    grip: async (width) => openings.push(width)
  });
  const transfer = { position: { x: 0.49, y: 0.16, z: 0.25 }, orientation: { w: 1 } };
  await assert.rejects(placement.safelyPlaceVisionTarget(object, 2, 'test', {
    storageZone: { x: 0.49, y: 0.16, z: 0.126 }, transferPose: transfer, retreatPose: transfer
  }), /未确认物体接触桌面/);
  assert.equal(moves.filter(label => label.includes('缓慢落到桌面')).length, 4);
  assert.equal(openings.length, 0);
});

test('an inaccurate storage IK solution is not executed', async () => {
  const { placement } = consoleFixture('simulation', true);
  let trajectories = 0;
  placement.setMocks({
    call: async () => ({ success: false, message: 'IK error 50mm', q_solution: [0, 0, 0, 0, 0, 0] }),
    trajectory: async () => { trajectories += 1; }
  });
  const result = await placement.moveToPoseViaIkTrajectory({ position: { x: 0.49, y: 0, z: 0.15 } }, 2, 'test', { strictIk: true });
  assert.equal(result.success, false);
  assert.equal(trajectories, 0);
});

test('a pinned wrist USB selection follows its device, keeps automatic feeds distinct and stays host-local', () => {
  const { client, sockets, element, storage, showPreview, change } = consoleFixture('hardware');
  const camera = (slot, key, number) => ({
    name: key, internal: false, device: '/dev/video' + number, slot,
    topic: '/rebot_arm_rs/cameras/usb_' + key + '/image_raw/compressed'
  });
  const front = camera('camera', 'a', 8);
  const wrist = camera('camera2', 'b', 9);
  const builtIn = { ...camera('', 'internal', 0), internal: true };
  const report = devices => client.socket.receive({ op: 'publish', topic: '/rebot_arm_rs/cameras',
    msg: { data: JSON.stringify(devices) } });
  const choose = (id, path) => {
    const selector = element(id);
    selector.selectedOptions = [selector.children.find(o => o.value === path)];
    selector.value = path;
    change(id, true);
  };
  const activeTopics = () => {
    for (const socket of sockets) if (socket.readyState === 0) socket.open();
    return sockets.filter(s => s.readyState === 1 && s !== client.socket).map(s => s.sent[0].topic).sort();
  };
  const host = 'ws://ros-host:9090';
  client.connect(host);
  client.socket.open();
  report([front, wrist, builtIn]);
  showPreview(true);
  showPreview(true, 'ros-camera2-canvas');
  choose('wrist-source', wrist.topic);
  assert.equal(element('ros-camera-source').value, wrist.topic);
  assert.equal(element('ros-camera2-name').textContent, front.name);
  assert.deepEqual(activeTopics(), [front.topic, wrist.topic]);
  const key = 'rebotarm.rs.wristUsb.' + host;
  assert.equal(storage.get(key), wrist.topic);
  report([front, camera('camera2', 'replacement', 9)]);
  assert.equal(element('ros-camera-status').textContent, 'camera.removed');
  assert.equal(element('wrist-source').value, wrist.topic);
  report([front, camera('camera2', 'b', 17)]);
  assert.deepEqual(activeTopics(), [front.topic, wrist.topic]);
  assert(element('wrist-source').children.some(o => o.textContent.includes('/dev/video17')));
  client.disconnect();
  client.connect('ws://other-host:9090');
  client.socket.open();
  report([front]);
  assert.equal(element('wrist-source').value, '/rebot_arm_rs/camera/image_raw/compressed');
  client.disconnect();
  client.connect(host);
  client.socket.open();
  report([front, wrist, builtIn]);
  assert.equal(element('wrist-source').value, wrist.topic);
  choose('ros-camera-source', builtIn.topic);
  assert.equal(element('wrist-source').value, builtIn.topic);
  assert.equal(storage.get(key), '');
  assert(client.socket.sent.every(m => m.op !== 'publish'));
  client.disconnect();
});

test('USB picker follows hotplug without opening built-in cameras or changing the other stream', () => {
  const { client, sockets, element, showPreview, change } = consoleFixture('hardware');
  // Only browsers with customizable selects retain the nested button in the DOM.
  const primary = element('ros-camera-source');
  const trigger = { localName: 'button' };
  primary.append(trigger);
  client.connect('ws://ros-host:9090');
  const [control] = sockets;
  control.open();
  const external = { name: 'RGB', device: '/dev/video8', slot: 'camera',
    topic: '/rebot_arm_rs/cameras/usb_ext/image_raw/compressed' };
  const internal = { name: 'RGB', device: '/dev/video0', slot: '',
    topic: '/rebot_arm_rs/cameras/usb_int/image_raw/compressed' };
  const report = devices => control.receive({ op: 'publish', topic: '/rebot_arm_rs/cameras',
    msg: { data: JSON.stringify(devices) } });
  report([]);
  showPreview(true);
  assert.equal(sockets.length, 1);
  report([external, internal]);
  showPreview(true, 'ros-camera2-canvas');
  assert.equal(element('camera-secondary').hidden, false);
  const selector = element('ros-camera2-source');
  assert.deepEqual(selector.children.map(o => o.textContent),
    ['camera.choose', 'RGB · /dev/video8', 'RGB · /dev/video0']);
  assert.equal(sockets.length, 2);
  sockets[1].open();
  selector.value = internal.topic;
  selector.selectedOptions = [selector.children[2]];
  change('ros-camera2-source', true);
  sockets[2].open();
  assert.equal(sockets[2].sent[0].topic, internal.topic);
  report([external, internal]);
  assert.equal(sockets.length, 3);
  report([external]);
  assert.equal(element('ros-camera2-status').textContent, 'camera.removed');
  assert.equal(sockets[2].readyState, 3);
  report([external, internal]);
  sockets[3].open();
  assert.equal(primary.firstElementChild, trigger);
  assert.deepEqual(primary.children.slice(1).map(o => o.value),
    ['/rebot_arm_rs/camera/image_raw/compressed', external.topic, internal.topic]);
  assert.equal(sockets[3].sent[0].topic, internal.topic);
  assert.equal(sockets[1].readyState, 1);
  assert(control.sent.every(m => m.op !== 'publish'));
  client.disconnect();
});

test('late hardware connection requests one status refresh and waits for real feedback', async () => {
  const { client, sockets, element, click } = consoleFixture('hardware');
  const ns = '/rebot_arm_rs';
  const service = ns + '/gravity_compensation/status';
  client.getRosTopics = async () => ({ topics: [] });
  client.getRosServices = async () => ({ services: [service] });
  const calls = [];
  client.callService = async name => { calls.push(name); return { success: false }; };
  const feedback = (suffix, msg) => sockets.at(-1).receive({ op: 'publish', topic: ns + suffix, msg });
  const joints = () => feedback('/joint_states', { name: ['joint1'], position: [0.02] });
  const status = () => feedback('/arm_status', { mode: 'mit', enabled: false, state_machine: 'IDLE' });
  client.connect('ws://ros-host:9090');
  sockets[0].open();
  joints();
  await click('camera-refresh');
  joints();
  await click('camera-refresh');
  assert.deepEqual(calls, [service]);
  assert.equal(element('ros-status').textContent, 'st.bridgeOnline');
  status();
  assert.equal(element('ros-status').textContent, 'st.online');
  assert.equal(element('ros-control-enable').checked, false);
  client.disconnect();
  client.connect();
  sockets[1].open();
  await click('camera-refresh');
  status();
  assert.equal(element('ros-status').textContent, 'st.bridgeOnline');
  joints();
  assert.equal(element('ros-status').textContent, 'st.online');
  assert.deepEqual(calls, [service]);
  client.disconnect();
});

test('camera recovers from TCP backlog in steps without touching control or creating more sockets', () => {
  const { client, sockets, showPreview, advance } = consoleFixture('hardware');
  client.connect('ws://ros-host:9090');
  const control = sockets[0];
  control.open();
  const original = control.sent.slice();
  showPreview(true);
  const first = sockets[1];
  first.open();
  const topic = first.sent[0].topic;
  const frame = (socket, ms) => socket.receive({ op: 'publish', topic,
    msg: { header: { stamp: { sec: Math.floor(ms / 1000), nanosec: ms % 1000 * 1e6 } } } });
  frame(first, 0);
  advance(1200);
  frame(first, 0);
  assert.equal(sockets.length, 2); // Unset ROS time cannot measure network delay.
  frame(first, 1000);
  advance(1200);
  frame(first, 1125);
  const next = sockets[2];
  next.open();
  let stamp = 2000;
  frame(next, stamp);
  for (const interval of [1000, 500, 250, 125]) {
    const subscription = next.sent.at(-1);
    assert.equal(subscription.throttle_rate, interval);
    assert.equal(subscription.queue_length, 1);
    for (let elapsed = 0; elapsed < 3500; elapsed += interval) {
      advance(interval);
      stamp += interval;
      frame(next, stamp);
    }
  }
  assert.equal(next.sent.at(-1).throttle_rate, 120);
  assert.equal(next.sent.filter(m => m.op === 'unsubscribe').length, 4);
  assert.equal(sockets.length, 3);
  assert.deepEqual(control.sent, original);
  showPreview(false);
});

test('LAN preview uses discovered compressed transport and can switch back to the original', async () => {
  const { client, sockets, element, showPreview, click, change } = consoleFixture('hardware');
  const full = '/rebot_arm_rs/camera/image_raw/compressed';
  const small = '/rebot_arm_rs/camera/image_preview/compressed';
  client.getRosTopics = async () => ({
    topics: [full, small], types: [full, small].map(() => 'sensor_msgs/msg/CompressedImage')
  });
  client.getRosServices = async () => ({ services: [] });
  client.connect('ws://ros-host:9090');
  sockets[0].open();
  await click('camera-refresh');
  assert.equal(element('camera-window').hidden, false);
  assert.equal(element('camera-secondary').hidden, true);
  assert.deepEqual(element('ros-camera-source').children.map(o => o.value), [full]);
  showPreview(true);
  sockets[1].open();
  assert.equal(sockets[1].sent[0].topic, small);
  change('ros-camera-full', true);
  assert.equal(sockets[1].readyState, 3);
  sockets[2].open();
  assert.equal(sockets[2].sent[0].topic, full);
  click('camera-popout');
  assert.equal(element('camera-dialog').open, true);
  assert.equal(element('camera-window').hidden, true);
  assert.equal(sockets.length, 3);
  client.disconnect();
  assert.equal(sockets[2].readyState, 3);
});

test('camera window stays hidden through reconnect until explicitly shown', () => {
  const { client, sockets, element, change } = consoleFixture('simulation');
  const panel = element('camera-window');
  client.connect('ws://sim-host:9090');
  sockets[0].open();
  assert.equal(panel.hidden, false);
  change('camera-window-visible', false);
  assert.equal(panel.hidden, true);
  assert.equal(client.connected, true);
  client.disconnect();
  client.connect('ws://sim-host:9090');
  sockets.at(-1).open();
  assert.equal(panel.hidden, true);
  change('camera-window-visible', true);
  assert.equal(panel.hidden, false);
  client.disconnect();
  assert.equal(panel.hidden, true);
});

test('from-zero plans skip stationary legs and keep the captured goal and increasing timestamps', () => {
  const { buildZeroToCurrentPosePoints: plan } = consoleFixture('simulation', true).placement;
  const zero = [0, 0, 0, 0, 0, 0];
  const start = [0, 0.6, 0.8, -0.5, 0, 0];
  const goal = [0.4, 0.2, 0.5, -0.3, 0.2, 0.1];
  const time = p => p.time_from_start.sec + p.time_from_start.nanosec * 1e-9;
  assert.equal(plan(zero, zero, 2).length, 0);
  for (const [a, b] of [[zero, goal], [start, zero], [start, goal]]) {
    const points = plan(a, b, 2.5);
    const roundTrip = a === start && b === goal;
    assert.equal(time(points[0]), 0);
    assert.equal(time(points.at(-1)), roundTrip ? 5 : 2.5);
    assert.deepEqual([...points[0].positions], a);
    assert.deepEqual([...points.at(-1).positions], b);
    assert.notDeepEqual([...points[1].positions], a);
    assert(points.every((point, i) => i === 0 || time(point) > time(points[i - 1])));
    if (roundTrip) assert.deepEqual([...points.find(p => time(p) === 2.5).positions], zero);
  }
});

test('offline simulation previews the round trip locally and keeps the gripper untouched', async () => {
  const f = consoleFixture('simulation', true);
  const joints = { joint1: 0.3, joint2: 0.8, joint3: 1, joint4: -0.7, joint5: 0, joint6: 0.1 };
  const frames = [];
  f.window.reBotSim.setAngles = (q, options) => frames.push({ q, options });
  f.window.setTimeout = (resume, ms) => { f.advance(ms); resume(); };
  const sent = [];
  f.client.publishJointCommand = (...args) => sent.push(args);
  const run = f.placement.executeCurrentPoseCommand({ joints: { ...joints, gripper: 0.05 } });
  assert.equal(f.window.reBotSim.rosMotionActive, true);
  await run;
  assert.equal(f.window.reBotSim.rosMotionActive, false);
  assert.equal(f.element('plan-status').dataset.i18n, 'adv.previewDone');
  assert(frames.some(({ q }) => Object.values(q).every(value => value === 0)));
  assert.deepEqual({ ...frames.at(-1).q }, joints);
  assert(frames.every(({ q, options }) => !('gripper' in q) && options.emit === false));
  assert.deepEqual(sent, []);
  assert.deepEqual(f.sockets, []);
});

test('an all-zero preview, disconnected hardware and locked control explain why no motion starts', async () => {
  const command = { joints: Object.fromEntries([1, 2, 3, 4, 5, 6].map(i => ['joint' + i, 0])) };
  for (const target of ['simulation', 'hardware']) {
    const f = consoleFixture(target, true);
    const run = () => f.placement.executeCurrentPoseCommand(command);
    const status = f.element('plan-status');
    await run();
    assert.equal(status.dataset.i18n, target === 'simulation' ? 'adv.atZero' : 'msg.rosNotConnected');
    if (target === 'hardware') {
      f.client.connected = true;
      const publish = (topic, msg) => f.client._handleMessage({ data: JSON.stringify({
        op: 'publish', topic: '/rebot_arm_rs/' + topic, msg
      }) });
      publish('joint_states', { name: ['joint1'], position: [0.1] });
      publish('arm_status', { enabled: true, mode: 'mit', state_machine: 'IDLE' });
      await run();
      assert.equal(status.dataset.i18n, 'msg.controlLockClosed');
      f.element('ros-control-enable').checked = true;
      await run();
      assert.equal(status.dataset.i18n, 'adv.planFeedback');
    }
    assert.equal(f.window.reBotSim.rosMotionActive, false);
    assert.deepEqual(f.displayed, []);
  }
});

test('stopping low-level playback wakes a pending sleep without sending the next waypoint', async () => {
  const f = consoleFixture('simulation', true);
  f.placement.setMocks({ allow: () => true });
  const sent = [];
  f.client.publishJointCommand = (name, value) => sent.push([name, value]);
  f.window.setTimeout = setTimeout;
  f.window.clearTimeout = clearTimeout;
  const replay = f.placement.sendTrajectory([
    { positions: [0.1], time_from_start: { sec: 0, nanosec: 0 } },
    { positions: [0.3], time_from_start: { sec: 1, nanosec: 0 } }
  ], 'test path');
  assert.equal(f.window.reBotSim.rosMotionActive, true);
  f.click('stop-path');
  assert.equal(f.window.reBotSim.rosMotionActive, false);
  assert.equal(await replay, false);
  assert.deepEqual(sent, [['joint1', 0.1]]);
});

test('Stop stays available until the last current ROS motion finishes', async () => {
  const f = consoleFixture('hardware', true);
  const sim = f.window.reBotSim;
  const pending = [];
  f.placement.setMocks({ call: () => new Promise(resolve => pending.push(resolve)) });
  const start = () => f.placement.sendTrajectory([{ positions: [0.1] }], 'test path');
  assert.equal(sim.rosMotionActive, false);
  const old = start();
  assert.equal(sim.rosMotionActive, true);
  f.click('stop-path');
  assert.equal(sim.rosMotionActive, false);

  const first = start();
  const second = start();
  pending[0]({ success: false });
  await old;
  assert.equal(sim.rosMotionActive, true);
  pending[1]({ success: true });
  await first;
  assert.equal(sim.rosMotionActive, true);
  pending[2]({ success: false });
  await second;
  assert.equal(sim.rosMotionActive, false);
});

test('delayed low-level playback skips obsolete points and keeps the true endpoint', async () => {
  const f = consoleFixture('simulation', true);
  f.placement.setMocks({ allow: () => true });
  const sent = [];
  f.client.publishJointCommand = (name, value) => sent.push(value);
  f.window.setTimeout = fn => { f.advance(4000); fn(); };
  const replay = f.placement.replayTrajectoryLowLevel([0, 1, 2, 3].map(sec => ({
    positions: [0.1 * sec], time_from_start: { sec, nanosec: 0 }
  })));
  assert.equal(await replay, true);
  assert.deepEqual(sent, [0, 0.1 * 3]);
});

test('Stop cancels only this client trajectory and does not mistake cancellation for success', async () => {
  const f = consoleFixture('hardware');
  f.client.connect('ws://host:9090');
  const socket = f.sockets[0];
  socket.open();
  const pending = f.client.followJointTrajectory(['joint1'], []);
  const motion = f.client.moveToPose({ position: { x: 0.2, y: 0, z: 0.3 } }, 2);
  const [trajectory, pose] = socket.sent.filter(m => m.op === 'send_action_goal');
  f.click('stop-path');
  f.click('stop-path');
  assert.deepEqual(socket.sent.filter(m => m.op === 'cancel_action_goal'), [
    { op: 'cancel_action_goal', id: trajectory.id, action: trajectory.action }
  ]);
  socket.receive({ op: 'action_result', id: trajectory.id, result: true, status: 5, values: { error_code: 0 } });
  socket.receive({ op: 'action_result', id: pose.id, result: true, status: 4, values: { success: true } });
  assert.equal((await pending).success, false);
  assert.equal((await motion).success, true);
});

test('an action timeout reported as a trajectory error stays visible to the caller', async () => {
  const f = consoleFixture('hardware');
  f.client.connect('ws://host:9090');
  const socket = f.sockets[0];
  socket.open();
  const result = f.client.followJointTrajectory(['joint1'], []);
  socket.receive({ op: 'action_result', id: socket.sent.at(-1).id, result: true, status: 4,
    values: { error_code: -5, error_string: 'position did not settle' } });
  assert.equal((await result).success, false);
  assert.equal((await result).message, 'position did not settle');
});

test('a stopped discovery retry cannot start a new trajectory', async () => {
  const f = consoleFixture('simulation');
  f.client.connect('ws://host:9090');
  const socket = f.sockets[0];
  socket.open();
  const result = f.client.followJointTrajectory(['joint1'], []);
  socket.receive({ op: 'action_result', id: socket.sent.at(-1).id, result: false, values: 'No action server available' });
  f.click('stop-path');
  assert.equal((await result).success, false);
  assert.equal(f.client._pendingActions.size, 0);
  assert.equal(socket.sent.filter(m => m.op === 'send_action_goal').length, 1);
});

test('a late IK result cannot start motion after Stop', async () => {
  const f = consoleFixture('simulation', true);
  let finish;
  let sent = 0;
  f.placement.setMocks({
    call: () => new Promise(resolve => { finish = resolve; }),
    trajectory: async () => { sent += 1; return true; }
  });
  const pending = f.placement.moveToPoseViaIkTrajectory({ position: { x: 0.49, y: 0, z: 0.15 } }, 2, 'test');
  assert.equal(f.window.reBotSim.rosMotionActive, true);
  f.click('stop-path');
  assert.equal(f.window.reBotSim.rosMotionActive, false);
  finish({ success: true, q_solution: [0, 0, 0, 0, 0, 0] });
  assert.equal((await pending).success, false);
  assert.equal(sent, 0);
});

test('vision IK fallback propagates failed and cancelled trajectories', async () => {
  const { placement } = consoleFixture('simulation', true);
  for (const outcome of [false, null, { success: false }, { accepted: false }, true]) {
    placement.setMocks({
      call: async () => ({ success: true, q_solution: [0, 0, 0, 0, 0, 0] }),
      trajectory: async () => outcome
    });
    const result = await placement.moveToPoseViaIkTrajectory({ position: { x: 0.49, y: 0, z: 0.15 } }, 2, 'test');
    assert.equal(result.success, outcome === true);
  }
});

test('short smooth moves have evenly spaced, strictly increasing timestamps', () => {
  const { placement } = consoleFixture('simulation', true);
  for (const duration of [0.35, 0.5, 2]) {
    const points = placement.buildSmoothJointMovePoints([0], [0.1], duration);
    points.forEach(({ time_from_start: stamp }, i) => {
      const expected = Math.round(1e9 * duration * i / (points.length - 1));
      assert.equal(stamp.sec * 1e9 + stamp.nanosec, expected);
    });
    assert.equal(points.at(-1).positions[0], 0.1);
  }
});

test('an old replay result cannot hide the new target or report success', async () => {
  const f = consoleFixture('hardware', true);
  const results = [], pending = [];
  let hidden = 0;
  f.window.reBotSim.setGhostVisible = () => { hidden += 1; };
  f.placement.setMocks({ trajectory: () => new Promise(resolve => pending.push(resolve)) });
  const replay = () => f.placement.runTeachingReplayOnRos(
    { complete: success => results.push(success) },
    [{ t: 200, joints: { joint1: 0 } }, { t: 600, joints: { joint1: 0.1 } }]
  );
  const first = replay();
  const second = replay();
  pending[0](true);
  await first;
  assert.equal(hidden, 0);
  pending[1](true);
  await second;
  assert.deepEqual(results, [false, true]);
  assert.equal(hidden, 1);
});

test('disconnect clears an action discovery retry before reconnect', async () => {
  const f = consoleFixture('hardware');
  f.client.connect('ws://host:9090');
  const socket = f.sockets[0];
  socket.open();
  const result = f.client.followJointTrajectory(['joint1'], []);
  socket.receive({ op: 'action_result', id: socket.sent.at(-1).id, result: false, values: 'No action server available' });
  f.client.disconnect();
  f.client.connect('ws://host:9090');
  f.sockets.at(-1).open();
  await assert.rejects(result);
  assert.equal(f.client._pendingActions.size, 0);
  assert.equal(f.sockets.at(-1).sent.some(m => m.op === 'send_action_goal'), false);
});

function recordingFixture() {
  const f = consoleFixture('hardware', true);
  f.client.connect('ws://host:9090');
  const socket = f.sockets[0];
  socket.open();
  f.placement.setMocks({ allow: () => true, call: async fn => fn() });
  const complete = [];
  const progress = [];
  const pending = f.placement.runTeachingReplayOnRos({
    progress: ms => progress.push(ms), complete: ok => complete.push(ok)
  }, [0, 250, 500, 1000].map((t, index) => ({
    t, joints: { joint1: Math.min(1.2, t * 0.0024), gripper: [0.1, 0.06, 0, 0.04][index] }
  })));
  const { id } = socket.sent.find(m => m.op === 'send_action_goal');
  const stamp = ms => ({ sec: Math.floor(ms / 1000), nanosec: ms % 1000 * 1e6 });
  return {
    ...f, complete, progress, pending,
    gripper: () => socket.sent.filter(m => m.op === 'publish' && m.topic.endsWith('/gripper/cmd/mit'))
      .map(m => Number(m.msg.pos.toFixed(4))),
    sample: (source, actual, goal = id) => socket.receive({
      op: 'action_feedback', id: goal, values: {
        desired: { time_from_start: stamp(source) }, actual: { time_from_start: stamp(actual) }
      }
    }),
    finish: status => socket.receive({ op: 'action_result', id, result: true, status, values: { error_code: 0 } })
  };
}

test('gripper follows the recording clock even when the controller retimes the arm', async () => {
  const f = recordingFixture();
  f.advance(2000);
  f.sample(500, 1500, 'another-goal');
  assert.deepEqual(f.gripper(), []);
  f.sample(0, 0);
  f.advance(750);
  f.sample(250, 750);
  assert.deepEqual(f.gripper(), [5, 3]);
  f.sample(0, 0);
  f.sample(100, 300);
  assert.deepEqual(f.progress, [0, 250]);
  f.sample(500, 1500);
  assert.deepEqual(f.gripper(), [5, 3, 0]);
  f.finish(4);
  await f.pending;
  assert.deepEqual(f.gripper(), [5, 3, 0, 2]);
  assert.deepEqual(f.complete, [true]);
});

test('skipped feedback coalesces finger commands and Stop ignores late feedback', async () => {
  const f = recordingFixture();
  f.sample(500, 1500);
  assert.deepEqual(f.gripper(), [0]);
  f.click('stop-path');
  f.sample(1000, 2000);
  f.finish(5);
  await f.pending;
  assert.deepEqual(f.gripper(), [0]);
  assert.deepEqual(f.complete, [false]);
});

test('a rejected trajectory never opens or closes the gripper', async () => {
  const f = recordingFixture();
  f.finish(6);
  await f.pending;
  assert.deepEqual(f.gripper(), []);
  assert.deepEqual(f.complete, [false]);
});

test('a new connection advertises again and discards the old robot positions', () => {
  const f = consoleFixture('hardware', true);
  f.client.connect('ws://host:9090');
  f.sockets[0].open();
  const topic = '/rebot_arm_rs/joint_states';
  f.client._subscriptions.get(topic).callback({ name: ['joint1'], position: [0.7] });
  assert.equal(f.placement.getCurrentRosPositions()[0], 0.7);
  f.client.publishJointCommand('joint1', 0.2);
  f.client.disconnect();
  f.setVisual({ joint1: 0.1 });
  f.client.connect('ws://other:9090');
  const socket = f.sockets.at(-1);
  socket.open();
  assert.equal(f.placement.getCurrentRosPositions()[0], 0.1);
  f.client.publishJointCommand('joint1', 0.1);
  assert.deepEqual(socket.sent.filter(m => m.topic === '/rebot_arm_rs/joints/joint1/cmd/mit')
    .map(m => m.op), ['advertise', 'publish']);
});
