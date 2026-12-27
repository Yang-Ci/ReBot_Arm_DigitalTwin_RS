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

function consoleFixture(target, withPlacementHooks = false, search = '') {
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
  for (const name of ['rebot-ros-client.js', 'rebot-ros-ui.js']) {
    const filename = path.join(__dirname, '../public/js/ros', name);
    let source = fs.readFileSync(filename, 'utf8');
    if (name === 'rebot-ros-ui.js' && withPlacementHooks) {
      source = source.replace(/\n\}\)\(\);\s*$/, `
        window.__placementTest = {
          safelyPlaceVisionTarget, moveToPoseViaIkTrajectory, buildVisionCarryOffset, buildVisionPickPlan, buildVisionTransitRoute,
          getCurrentRosPositions, buildSmoothJointMovePoints, runTeachingReplayOnRos, runVisionMoveStep, publishTeachingReplayGripper, publishGripper, forwardJointBatch, forwardSimCommand,
          getVlim, getSliderDampingMs, getTrajectoryDuration, gripperJointFeedback, sendTrajectory, replayTrajectoryLowLevel,
          executeCurrentPoseCommand, buildZeroToCurrentPosePoints,
          setMocks(m) {
            if (m.move) runVisionMoveStep = m.move;
            if (m.detect) waitForNewVisionTarget = m.detect;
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

test('simulation drag release blends all joints into live feedback and can be interrupted', () => {
  const { client, placement, displayed, setVisual, frame } = consoleFixture('simulation', true);
  client.connected = true;
  const commands = [];
  client.publishJointCommand = (name, value) => commands.push({ name, value });
  placement.setMocks({ allow: () => true });
  const names = Array.from({ length: 6 }, (_, i) => `joint${i + 1}`);
  const positions = (value) => names.map(() => value);
  const joints = (value) => Object.fromEntries(names.map(name => [name, value]));
  const deliver = client._subscriptions.get('/rebot_arm_rs_sim/mujoco/joint_states').callback;
  deliver({ name: names, position: positions(0.2) });
  setVisual(joints(1));
  placement.forwardJointBatch({ joints: joints(1), source: 'tcp-drag-commit', handoffToFeedback: true });
  assert.deepEqual(commands.map(command => command.name), names);
  assert(commands.every(command => command.value === 1));
  const count = displayed.length;
  deliver({ name: names, position: positions(0.3) });
  assert.equal(displayed.length, count);
  frame(175);
  assert(Math.abs(displayed.at(-1).joint1 - 0.65) < 1e-9);
  deliver({ name: names, position: positions(0.4) });
  frame(175);
  assert(Math.abs(displayed.at(-1).joint1 - 0.4) < 1e-9);
  deliver({ name: names, position: positions(0.5) });
  assert.equal(displayed.at(-1).joint1, 0.5);

  setVisual(joints(1));
  placement.forwardJointBatch({ joints: joints(1), source: 'tcp-drag-commit', handoffToFeedback: true });
  placement.forwardSimCommand({ type: 'tcp-drag-start' });
  const beforeFrame = displayed.length;
  frame(175);
  assert.equal(displayed.length, beforeFrame);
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
