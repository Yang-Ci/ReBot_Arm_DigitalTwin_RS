const test = require('node:test');
const assert = require('node:assert/strict');
const { stableGate, trajectorySucceeded } = require('../public/js/teaching-capture');
const { createCameraBridge } = require('../k19-camera-bridge');
const fs = require('fs');
const vm = require('vm');

const pose = Object.fromEntries(Array.from({ length: 6 }, (_, i) => [`joint${i + 1}`, i * 0.1]));

test('only a succeeded ROS action is eligible for capture', () => {
  assert.equal(trajectorySucceeded({ completed: true, status: 4, error_code: 0 }), true);
  for (const result of [null, {}, { completed: true, status: 5, error_code: 0 },
    { completed: true, status: 6, error_code: -4 }, { completed: true, status: 4 }]) {
    assert.equal(trajectorySucceeded(result), false);
  }
});

test('six fresh, on-target joints must stay stable for two seconds', () => {
  const gate = stableGate(pose);
  for (let t = 0; t < 2000; t += 100) assert.equal(gate.add(pose, t), false);
  assert.equal(gate.add(pose, 2000), true);
  assert.equal(gate.isFresh(2501), false);
  assert.equal(gate.add({ ...pose, joint2: pose.joint2 + 0.04 }, 2600), false);
  assert.equal(gate.add({ ...pose, joint2: undefined }, 2700), false);
  for (let t = 2800; t < 4800; t += 100) assert.equal(gate.add(pose, t), false);
  assert.equal(gate.add(pose, 4800), true);
});

test('missing or discontinuous feedback resets stability', () => {
  const gate = stableGate(pose);
  for (let t = 0; t < 1900; t += 100) gate.add(pose, t);
  assert.equal(gate.add(pose, 2500), false);
  assert.equal(gate.add({ ...pose, joint3: pose.joint3 + 0.015 }, 2600), false);
  assert.equal(gate.add(pose, 2700), false);
});

test('capture is serialized, deduplicated and never retried after unknown outcome', async () => {
  let release, calls = 0;
  const bridge = createCameraBridge({ run: action => {
    calls++;
    return new Promise((resolve, reject) => { release = () => {
      const error = new Error('结果未知'); error.unknown = true; reject(error);
    }; });
  } });
  const id = 'sample-request-12345678';
  const first = bridge.request('capture', id);
  const duplicate = bridge.request('capture', id);
  assert.equal((await bridge.request('capture', 'other-request-12345678')).status, 409);
  release();
  assert.deepEqual(await first, await duplicate);
  assert.equal((await first).body.unknown, true);
  assert.equal((await bridge.request('capture', id)).body.unknown, true);
  assert.equal(calls, 1);
  assert.equal((await bridge.request('capture', 'bad')).status, 400);
});

async function runCaptureScenario(cancelAt) {
  const source = fs.readFileSync(require.resolve('../public/js/ros/rebot-ros-ui.js'), 'utf8');
  const start = source.indexOf('  async function captureAfterTeaching(');
  const end = source.indexOf('  async function replayTeachingGripper(', start);
  assert.ok(start >= 0 && end > start);
  let now = 0, calls = 0;
  const capture = { cancelled: false, gate: null, stable: false };
  const ctx = {
    performance: { now: () => now }, client: { connected: true },
    els: { control: { checked: true }, teachK19Auto: { checked: true } },
    latestArmEnabled: true, latestArmMachine: 'IDLE', latestArmStatusAt: 0,
    window: { RebotTeachingCapture: { stableGate }, crypto: { getRandomValues: bytes => bytes.fill(1) } },
    setK19Status: message => { ctx.message = message; },
    fetch: async () => { calls++; return { ok: true, json: async () => ({ ok: true, result: { photos_after: 14 } }) }; },
    sleep: async ms => {
      now += ms;
      if (cancelAt != null && now >= cancelAt) capture.cancelled = true;
      capture.stable = capture.gate.add(pose, now);
    }, Uint8Array
  };
  const run = vm.runInNewContext(`(${source.slice(start, end).trim()})`, ctx);
  await run(capture, pose);
  return { calls, message: ctx.message, now };
}

test('actual callback permits event-driven arm status and sends one shutter after stability', async () => {
  const result = await runCaptureScenario();
  assert.equal(result.calls, 1);
  assert.ok(result.now >= 2000);
  assert.match(result.message, /新增照片/);
});

test('cancellation during stability wait never sends a shutter', async () => {
  const result = await runCaptureScenario(1000);
  assert.equal(result.calls, 0);
  assert.match(result.message, /取消/);
});

test('hardware replay invokes the capture flow only for a succeeded action, never J7', async () => {
  const source = fs.readFileSync(require.resolve('../public/js/ros/rebot-ros-ui.js'), 'utf8');
  const start = source.indexOf('  async function runTeachingReplayOnRos(');
  const end = source.indexOf('  function cancelTeachingCapture(', start);
  assert.ok(start >= 0 && end > start);
  let captureCalls = 0, gripperCalls = 0, finished;
  const ctx = {
    TARGET_KEY: 'hardware', JOINT_NAMES: Object.keys(pose), TEACH_ENDPOINT_DURATION_S: 3,
    window: { RebotTeachingCapture: { trajectorySucceeded } },
    els: { teachK19Auto: { checked: true } },
    cancelLowLevelPlayback() {}, cancelPendingWebMotionCommands() {},
    getCurrentRosPositions: () => Object.values(pose),
    buildSmoothJointMovePoints: () => [1],
    sendTrajectory: async () => ctx.result,
    replayTeachingGripper: async () => { gripperCalls++; return true; },
    captureAfterTeaching: async () => { captureCalls++; },
    resetFeedbackRenderer() {}, writeLog() {}, activeTeachingGripperReplay: null,
    activeTeachingCapture: null, hardwareBatchFeedbackActive: false, hardwareBatchFinishTimer: 0
  };
  const run = vm.runInNewContext(`(${source.slice(start, end).trim()})`, ctx);
  for (const result of [{ completed: true, status: 5, error_code: 0 }, null,
    { completed: true, status: 4, error_code: -4 }]) {
    ctx.result = result;
    await run({ mode: 'endpoint', complete: ok => { finished = ok; } }, [{ t: 0, joints: { ...pose, gripper: .05 } }]);
    assert.equal(finished, false);
  }
  ctx.result = { completed: true, status: 4, error_code: 0 };
  await run({ mode: 'endpoint', complete: ok => { finished = ok; } }, [{ t: 0, joints: { ...pose, gripper: .05 } }]);
  assert.equal(finished, true);
  assert.equal(captureCalls, 1);
  assert.equal(gripperCalls, 0);
});
