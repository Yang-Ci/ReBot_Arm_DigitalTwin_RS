'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const root = path.join(__dirname, '../public');
const html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
const modeSource = fs.readFileSync(path.join(root, 'js/control-mode.js'), 'utf8');

// Run the navigation controller without loading a renderer or either bridge.
function openConsole(hidden) {
  const element = dataset => ({
    dataset, classList: { toggle() {} }, addEventListener() {}, setAttribute() {},
    querySelectorAll() { return []; }
  });
  const modes = ['ros', 'motorbridge'];
  const tabs = modes.map(controlMode => element({ controlMode }));
  const panels = modes.map(controlModePanel => element({ controlModePanel }));
  const document = {
    documentElement: element({}),
    querySelector: () => ({ hidden }),
    querySelectorAll: selector => selector === '[data-control-mode]' ? tabs : panels,
    getElementById: () => element({}),
    addEventListener() {}
  };
  const storage = new Map([['rebot-rs-control-mode-v2', 'motorbridge']]);
  const window = {
    localStorage: {
      getItem: key => storage.get(key),
      setItem: (key, value) => storage.set(key, value)
    },
    dispatchEvent() {}
  };
  vm.runInNewContext(modeSource, { document, window, CustomEvent: class {} });
  return { mode: window.reBotControlMode, panels, storage, root: document.documentElement };
}

test('the hidden mode switch cannot restore a previous MotorBridge session', () => {
  assert.match(html, /<div class="control-mode-tabs"[^>]*\bhidden\b/);
  const { mode, panels, root, storage } = openConsole(true);
  assert.equal(mode.get(), 'ros');
  assert.equal(root.dataset.controlMode, 'ros');
  assert.deepEqual(panels.map(panel => panel.hidden), [false, true]);
  mode.set('motorbridge');
  assert.equal(mode.get(), 'ros');
  assert.equal(storage.get('rebot-rs-control-mode-v2'), 'motorbridge');
});

test('the direct-control implementation remains available when its switch is restored', () => {
  const { mode, panels, storage } = openConsole(false);
  assert.equal(mode.get(), 'motorbridge');
  assert.deepEqual(panels.map(panel => panel.hidden), [true, false]);
  mode.set('ros');
  assert.equal(storage.get('rebot-rs-control-mode-v2'), 'ros');
  assert.deepEqual(panels.map(panel => panel.hidden), [false, true]);
});

test('bottom motion controls wait for the model independently of the sidebar', () => {
  const deck = html.slice(html.indexOf('<div class="control-deck">'), html.indexOf('<aside id="camera-window"'));
  for (const id of ['preset-buttons', 'custom-poses', 'toggle-drag']) {
    const tag = deck.match(new RegExp('<[^>]*id="' + id + '"[^>]*>'))?.[0];
    assert.ok(tag, id + ' missing from the bottom controls');
    for (const attr of ['data-model-control', 'inert', 'data-ros-only']) {
      assert.ok(tag.includes(attr), id + ' missing ' + attr);
    }
  }
});
