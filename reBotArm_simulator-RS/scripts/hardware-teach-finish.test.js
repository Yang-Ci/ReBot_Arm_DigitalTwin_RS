'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const root = path.join(__dirname, '..', 'public', 'js');
const simSource = fs.readFileSync(path.join(root, 'rebot-sim.js'), 'utf8');
const rosSource = fs.readFileSync(path.join(root, 'ros', 'rebot-ros-ui.js'), 'utf8');

function section(source, start, end) {
  const first = source.indexOf(start);
  const last = source.indexOf(end, first + start.length);
  assert.ok(first >= 0 && last > first, `missing section: ${start}`);
  return source.slice(first, last);
}

async function finishFromRecordButton(mode, stopResult) {
  const calls = [];
  const listeners = new Map();
  const window = {
    addEventListener: (name, listener) => listeners.set(name, listener),
    dispatchEvent: (event) => listeners.get(event.type)?.(event),
    reBotSim: { endHardwareTeaching: () => calls.push('end recording') }
  };
  const context = vm.createContext({
    window, CustomEvent: class { constructor(type) { this.type = type; } },
    teachingRecording: true, teachingSource: 'hardware', teachingMode: mode,
    teachingPlayback: null, hardwareTeachActive: true, hardwareTeachBusy: false,
    hardwareTeachModeConfirmed: true, hardwareTeachGravityStarted: true,
    client: { connected: true, stopGravityCompensation: () => { calls.push('stop gravity'); return stopResult; },
      safeHome: () => { calls.push('home'); return { success: true }; } },
    els: { teachHomeGripperMode: { value: 'hold' } },
    guardedCall: async (call) => call(), updateHardwareTeachUi: () => {},
    writeLog: () => {}, cancelLowLevelPlayback: () => {}, resetWebControlState: () => {},
    t: (key) => key
  });
  vm.runInContext(section(simSource, '  function toggleTeachingRecord()', '  function recordTeachingWaypoint('), context);
  vm.runInContext(section(rosSource, '  async function toggleHardwareTeaching()', '  function finishHardwareTeachLocal('), context);
  vm.runInContext(section(rosSource, " window.addEventListener('rebot-hardware-teach-finish'", " els.enable.addEventListener("), context);
  vm.runInContext('toggleTeachingRecord()', context);
  // The event listener invokes the async stop without awaiting it.
  await new Promise((resolve) => setImmediate(resolve));
  return calls;
}

for (const mode of ['endpoint', 'path']) {
  test(`record button ends hardware ${mode} teaching and homes`, async () => {
    assert.deepEqual(await finishFromRecordButton(mode, { success: true }),
      ['end recording', 'stop gravity', 'home']);
  });
}

test('failed gravity stop does not command home', async () => {
  assert.deepEqual(await finishFromRecordButton('endpoint', { success: false }),
    ['end recording', 'stop gravity']);
});

for (const source of ['web', 'hardware']) {
  test(source + ' replay samples both endpoints once and preserves the recording', () => {
    const context = vm.createContext({
      teachingMode: 'path', armNames: ['joint1'], jointDefs: [{ name: 'joint1' }],
      currentAngles: { joint1: 0 }, TEACH_REPLAY_RETURN_SPEED_RAD_S: 1.2,
      TEACH_REPLAY_SAMPLE_HZ: 30, TEACH_REPLAY_MAX_POINTS: 1500,
      clamp: (v, lo, hi) => Math.min(hi, Math.max(lo, v))
    });
    vm.runInContext(section(simSource, '  function prepareTeachingReplay(', '  function updateTeachingPlayback('), context);
    for (const [duration, count] of [[2000, 61], [60000, 1500]]) {
      const points = [
        { t: 1000, joints: { joint1: 0, gripper: 0.01 }, source },
        { t: 1300, joints: { joint1: 0.1 }, source },
        { t: 1000 + duration, joints: { joint1: 0.5, gripper: 0.03 }, source }
      ];
      const original = JSON.stringify(points);
      const replay = context.prepareTeachingReplay(points);
      assert.equal(JSON.stringify(points), original);
      assert.equal(replay.length, count);
      assert.equal(replay[0].t, 150);
      assert.equal(replay.at(-1).t, 150 + duration);
      assert.equal(replay.at(-1).joints.gripper, 0.03);
      assert.equal(replay.at(-1).joints.joint1, 0.5);
      replay.forEach((point, i) => assert.ok(Math.abs(point.t - 150 - i * duration / (count - 1)) < 1e-8));
    }
  });
}
