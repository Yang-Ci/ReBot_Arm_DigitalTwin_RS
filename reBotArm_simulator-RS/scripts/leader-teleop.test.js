'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const root = path.join(__dirname, '../public');
const html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
const script = fs.readFileSync(path.join(root, 'js/ros/rebot-leader-ui.js'), 'utf8');

function fixture(rejectStart = false, sessionStorage, { legacyHtml = false, initialStatus, simulation = false,
                                                       startMessage = 'ok' } = {}) {
  const namespace = simulation ? 'rebot_arm_rs_sim' : 'rebot_arm_rs';
  const prefix = '/' + namespace + '/';
  const subscriptions = new Map();
  const elements = new Map();
  function get(id) {
    if (legacyHtml && id === 'leader-last-fault') return null;
    if (elements.has(id)) return elements.get(id);
    const tag = html.match(new RegExp('<[^>]*id="' + id + '"[^>]*>'))?.[0];
    assert.ok(tag, 'missing control ' + id);
    const element = Object.assign(new EventTarget(), {
      checked: /\bchecked\b/.test(tag), value: tag.match(/value="([^"]+)"/)?.[1] || '',
      options: [{}], selectedOptions: [], querySelectorAll: () => [], querySelector: () => null
    });
    elements.set(id, element);
    return element;
  }
  const control = name => get('leader-' + name);
  const calls = [];
  const window = Object.assign(new EventTarget(), {
    sessionStorage,
    reBotRos: Object.assign(new EventTarget(), {
      connected: true, namespace,
      subscribe(topic, type, cb, options) {
        assert.equal(topic, prefix + 'leader/status');
        assert.equal(type, 'rebotarm_msgs/msg/LeaderStatus');
        assert.equal(options.throttleRate, 0);
        assert.equal(options.queueLength, 1);
        assert.equal(subscriptions.has(topic), false);
        subscriptions.set(topic, cb);
      },
      async callService(service, type, args, options) {
        assert.equal(service, prefix + 'leader/control');
        assert.equal(type, 'rebotarm_msgs/srv/LeaderControl');
        assert.equal(options.retryOnTimeout, false);
        calls.push(args);
        if (rejectStart) return { success: false, message: 'unsupported leader operation: ' + args.operation };
        return { success: true, session_id: 'ours', message: args.operation.startsWith('start') ? startMessage : 'ok' };
      }
    })
  });
  vm.runInNewContext(script, {
    window, document: { getElementById: get }, CustomEvent: Event, URL, setInterval() {}
  });
  const status = (overrides = {}) => subscriptions.get(prefix + 'leader/status')({
    port: 'mock', calibrated: true, sample_age: .005, sample_hz: 100,
    state: 'READY', session_id: '', message: 'Ready', ...overrides
  });
  const toggle = (el, checked) => {
    el.checked = checked;
    el.dispatchEvent(new Event('change'));
  };
  const click = async name => {
    assert.equal(control(name).disabled, false, name + ' is disabled');
    control(name).dispatchEvent(new Event('click'));
    await new Promise(resolve => setImmediate(resolve));
  };
  status(initialStatus);
  assert.equal(control('start').disabled, true);
  toggle(get('ros-control-enable'), true);
  return { window, calls, control, status, toggle, click };
}

test('the hardware page exposes only the current direct follow and has no comparison telemetry', async () => {
  assert.doesNotMatch(html, /id="leader-(?:enhanced|comparison|peaks|lag-comparison|lags)/);
  assert.doesNotMatch(script, /control_target|control_reference|observeJoints/);
  const { window, calls, click, status, control, toggle } = fixture();
  assert.equal(calls.length, 0);
  assert.equal(window.reBotLeader.observeJoints, undefined);
  toggle(control('gripper'), false);
  toggle(control('absolute'), true);
  for (let i = 0; i < 2; i++) {
    await click('start');
    const request = calls.at(-1);
    assert.equal(request.operation, 'start_direct_enhanced');
    assert.equal(request.absolute, true);
    assert.equal(request.follow_gripper, false);
    assert.equal(request.speed, 0);
    status({ state: 'FOLLOWING', session_id: 'ours', following: true });
    await click('stop');
    status();
  }
  assert.deepEqual(calls.map(c => c.operation), ['start_direct_enhanced', 'stop', 'start_direct_enhanced', 'stop']);
});

test('a connected simulator still requires a manual start and uses its direct position command', async () => {
  const { calls, click, status } = fixture(false, undefined, { simulation: true });
  assert.equal(calls.length, 0);
  await click('start');
  status({ state: 'FOLLOWING', session_id: 'ours', following: true });
  await click('stop');
  assert.deepEqual(calls.map(c => c.operation), ['start_direct', 'stop']);
});

test('direct follow messages have no mode selector or revision in either language', async () => {
  for (const name of ['Enhanced 1:1 joint follow v2', 'Enhanced 1:1 joint follow', 'Direct 1:1 joint follow']) {
    const startMessage = name + '; pause to hold, stop to release control';
    const ui = fixture(false, undefined, { startMessage });
    await ui.click('start');
    const running = { state: 'FOLLOWING', session_id: 'ours', following: true, message: startMessage };
    ui.status(running);
    assert.match(ui.control('message').textContent, /^六轴跟随中/);
    ui.window.rebotI18n = { getLang: () => 'en' };
    ui.status(running);
    assert.match(ui.control('message').textContent, /^Following 1:1/);
    assert.doesNotMatch(ui.control('message').textContent, /v2|[Ee]nhanced/);
    await ui.click('stop');
  }
});

test('direct follow requires a fresh, explicit start and keeps its mode through pause and resume', async () => {
  const { window, calls, control, status, click } = fixture();
  assert.doesNotMatch(html, /id="leader-(?:speed(?:-row)?|direct)"/);
  assert.match(html, /id="leader-start"[^>]*>跟随模式<\/button>/);
  assert.equal(calls.length, 0);
  status({ sample_age: .05 });
  assert.equal(control('start').disabled, true);
  status();
  await click('start');
  assert.equal(calls[0].operation, 'start_direct_enhanced');
  assert.equal(calls[0].speed, 0);
  assert.equal(calls[0].absolute, false);
  status(); // READY from just before acquisition, delivered after the service response.
  assert.equal(window.reBotLeaderActive, true);
  assert.equal(control('absolute').disabled, true);
  status({ session_id: 'ours', state: 'FOLLOWING', following: true });
  await click('pause');
  status({ session_id: 'ours', state: 'PAUSED', paused: true });
  await click('resume');
  assert.deepEqual(calls.slice(1).map(c => [c.operation, c.session_id]), [['pause', 'ours'], ['resume', 'ours']]);
  assert.ok(calls.every(c => c.speed === 0));
  status({ state: 'FAULT', message: 'leader sample timed out', calibrated: false });
  assert.match(control('message').textContent, /采样超时/);
  assert.equal(control('start').disabled, true);
  assert.equal(window.reBotLeaderActive, false);
});

test('connected, unlocked and calibrated are distinct stages without an automatic start', async () => {
  const { status, control, calls, toggle, click } = fixture();
  status({ state: 'PREVIEW', calibrated: false, message: 'Read-only preview; confirm zero to unlock/calibrate leader before following' });
  assert.equal(control('status').textContent, '已连接 · 预览');
  assert.equal(control('connect').disabled, true);
  assert.equal(control('unlock').disabled, false);
  status({ state: 'PREVIEW', calibrated: false, message: 'Leader unlocked; position it at reference zero, close gripper, then confirm zero' });
  assert.equal(control('status').textContent, '已解锁 · 待校准');
  assert.match(control('tip').textContent, /勾选确认/);
  assert.equal(control('start').disabled, true);
  assert.equal(control('calibrate').disabled, true);
  toggle(control('zero'), true);
  await click('calibrate');
  assert.equal(control('zero').checked, false);
  status();
  assert.equal(control('status').textContent, '已就绪');
  assert.equal(control('calibrate').disabled, true);
  assert.equal(control('start').disabled, false);
  assert.deepEqual(calls.map(c => c.operation), ['calibrate']);
});

test('a stopped stream never shows a stale sample rate as live', () => {
  const { status, control } = fixture();
  assert.equal(control('rate').textContent, '100.0 Hz · 5 ms');
  status({ sample_age: .1, sample_hz: 3.31 });
  assert.equal(control('rate').textContent, '采样中断 · 100 ms');
  assert.equal(control('start').disabled, true);
  status({ state: 'FAULT', calibrated: false, sample_age: 8.764, sample_hz: 3.31,
    message: 'leader angle jumped >25 degrees; recheck zero and reconnect' });
  assert.equal(control('rate').textContent, '采样中断 · 8764 ms');
  assert.match(control('message').textContent, /25°/);
  status({ state: 'PREVIEW', calibrated: false, sample_age: .0096, sample_hz: 99.37 });
  assert.equal(control('rate').textContent, '99.4 Hz · 10 ms');
  assert.equal(control('start').disabled, true);
  status({ state: 'DISCONNECTED', sample_age: -1, sample_hz: 99.37 });
  assert.equal(control('rate').textContent, '—');
});

test('command discontinuity reports the axis and both commands, including older controllers', () => {
  const { status, control, window } = fixture();
  const fault = { state: 'FAULT', calibrated: false, message: 'direct leader target jumped; check alignment' };
  status(fault);
  assert.match(control('message').textContent, /旧版控制器.*8\.59°/);
  fault.message += ' (J4: -6.30 to 5.10 deg, limit 8.59 deg)';
  status(fault);
  assert.match(control('message').textContent, /J4 指令跳变.*-6\.30°.*5\.10°.*8\.59°/);
  assert.equal(control('start').disabled, true);
  window.rebotI18n = { getLang: () => 'en' };
  status(fault);
  assert.equal(control('message').textContent, fault.message);
});

test('the first failure stays visible after disconnect and reload, without saving a control session', async () => {
  const storage = new Map();
  const sessionStorage = {
    getItem: key => storage.get(key) ?? null, setItem: (key, text) => storage.set(key, text)
  };
  const { status, click, control, window } = fixture(false, sessionStorage);
  assert.equal(control('last-fault').hidden, true);
  await click('start');
  status({ session_id: 'ours', state: 'FOLLOWING', following: true });
  status({ state: 'FAULT', calibrated: false, message: 'servo 2 lost 1 consecutive responses',
    targets_rad: [12345], angles_deg: [54321], session_id: '' });
  assert.match(control('message').textContent, /ID 2 未回包/);
  assert.equal(control('last-fault').hidden, true);
  status({ state: 'FAULT', calibrated: false, message: 'UART worker exited' });
  await click('disconnect');
  status({ state: 'DISCONNECTED', port: '', calibrated: false, message: 'Leader disconnected' });
  assert.equal(control('last-fault').hidden, false);
  assert.match(control('last-fault').textContent, /上次故障.*ID 2 未回包/);
  assert.equal(storage.size, 1);
  assert.deepEqual(Object.keys(JSON.parse([...storage.values()][0])).sort(), ['reason', 'time']);
  assert.doesNotMatch([...storage.values()][0], /12345|54321|ours/);
  const reload = fixture(false, sessionStorage);
  assert.equal(reload.control('last-fault').textContent, control('last-fault').textContent);
  assert.equal(reload.window.reBotLeaderActive, false);
  assert.equal(reload.calls.length, 0);
  const whileFaulted = fixture(false, sessionStorage, { initialStatus: {
    state: 'FAULT', calibrated: false, message: 'servo 2 lost 1 consecutive responses'
  } });
  whileFaulted.status({ state: 'DISCONNECTED', port: '', calibrated: false, message: 'Leader disconnected' });
  assert.equal(whileFaulted.control('last-fault').textContent, control('last-fault').textContent);
  reload.window.rebotI18n = { getLang: () => 'en' };
  reload.status();
  assert.match(reload.control('last-fault').textContent, /Last fault.*servo 2 lost/);
  window.reBotRos.url = 'ws://second.test:9090';
  window.reBotRos.dispatchEvent(new Event('status'));
  assert.equal(control('last-fault').hidden, true);
});

test('an older page without a history row can still stop a live follow session', async () => {
  const { calls, status, click } = fixture(false, undefined, { legacyHtml: true });
  await click('start');
  status({ state: 'FOLLOWING', following: true, session_id: 'ours' });
  await click('stop');
  assert.deepEqual(calls.map(c => c.operation), ['start_direct_enhanced', 'stop']);
});

test('an old controller cannot silently start in a different mode', async () => {
  const { window, calls, control, click } = fixture(true);
  await click('start');
  assert.deepEqual(calls.map(c => c.operation), ['start_direct_enhanced']);
  assert.match(control('message').textContent, /不支持直跟/);
  assert.doesNotMatch(control('message').textContent, /待确认/);
  assert.equal(window.reBotLeaderActive, false);
});
