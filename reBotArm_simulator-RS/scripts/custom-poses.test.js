'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../public/js/pose-library.js'), 'utf8');
const joints = [
  { name: 'joint1', min: -2.8, max: 2.8 },
  { name: 'joint2', min: 0, max: 3.14 },
  { name: 'gripper', min: 0, max: 0.1, unit: 'm' }
];
const current = { joint1: -0.235781, joint2: 1.643214, gripper: 0.05939 };
const pose = name => ({ name, joints: { ...current } });

// Exercise the actual browser event handlers without WebGL, ROS or a DOM dependency.
function library(saved = []) {
  function node() {
    const handlers = {};
    return {
      children: [], dataset: {}, style: {}, classList: { toggle() {} }, validity: { valid: true },
      addEventListener(type, fn) { handlers[type] = fn; },
      fire(type = 'click', event = { preventDefault() {} }) { handlers[type](event); },
      append(...children) { this.children.push(...children); },
      replaceChildren(...children) { this.children = children; },
      setAttribute() {}, focus() {}, select() {},
      showModal() { this.open = true; }, close() { this.open = false; },
      get valueAsNumber() { return Number(this.value); }
    };
  }
  const nodes = new Map();
  const get = id => {
    if (!nodes.has(id)) nodes.set(id, node());
    return nodes.get(id);
  };
  let raw = JSON.stringify(saved);
  const motions = [];
  const window = Object.assign(node(), { rebotI18n: { t: key => key } });
  vm.runInNewContext(source, {
    window, document: { getElementById: get, createElement: node },
    localStorage: { getItem: () => raw, setItem(key, value) { raw = value; } }
  });
  window.createPoseLibrary(get('open'), joints, () => ({ ...current }), (values, name) => {
    motions.push({ name, joints: { ...values } });
  });
  get('open').fire();
  return {
    get, motions, saved: () => JSON.parse(raw),
    save() { get('pose-editor').fire('submit'); },
    row: i => get('saved-poses').children[i].children,
    input: i => get('pose-values').children[i].children.find(item => item.type === 'number'),
    remote(data) {
      raw = JSON.stringify(data);
      window.fire('storage', { key: 'rebotarm.rs.customPoses.v1' });
    }
  };
}

test('saving a captured pose preserves unrounded positions and only Apply requests motion', () => {
  const ui = library();
  assert.equal(ui.input(0).valueAsNumber, -13.5);
  assert.equal(ui.input(2).valueAsNumber, 59.4);
  ui.get('pose-name').value = '  取料  ';
  ui.save();
  assert.deepEqual(ui.saved(), [pose('取料')]);
  assert.deepEqual(ui.motions, []);
  ui.row(0)[1].fire();
  assert.deepEqual(ui.motions, [pose('取料')]);
  assert.equal(ui.get('pose-library').open, false);
});

test('manual edits convert degrees and mm, rejecting duplicates and values outside model limits', () => {
  const ui = library([pose('One')]);
  ui.get('pose-add').fire();
  ui.get('pose-name').value = ' ＯＮＥ ';
  ui.save();
  assert.equal(ui.get('pose-message').textContent, 'poses.duplicate');
  ui.get('pose-name').value = 'Two';
  ui.input(0).value = 180;
  ui.save();
  assert.deepEqual(ui.saved(), [pose('One')]);
  ui.input(0).value = -90;
  ui.input(2).value = 35;
  ui.save();
  assert.deepEqual(ui.saved()[1].joints, { ...current, joint1: -Math.PI / 2, gripper: 0.035 });
  assert.deepEqual(ui.motions, []);
});

test('incomplete and out-of-range entries are skipped, and other properties never reach motion', () => {
  const ui = library([
    null, { name: 'Missing', joints: {} },
    { name: 'Bad', joints: { ...current, gripper: -1 } },
    { name: 'Valid', joints: { ...current, unrelated: 3 } }
  ]);
  assert.equal(ui.get('saved-poses').children.length, 1);
  ui.row(0)[1].fire();
  assert.deepEqual(ui.motions, [pose('Valid')]);
});

test('another tab cannot redirect an edit or delete to a different pose', () => {
  const ui = library([pose('A'), pose('B')]);
  ui.row(1)[0].fire();
  ui.get('pose-name').value = 'Draft';
  ui.remote([pose('B')]);
  ui.save();
  assert.deepEqual(ui.saved(), [pose('Draft')]);
  ui.row(0)[0].fire();
  ui.get('pose-delete').fire();
  ui.remote([pose('New')]);
  assert.equal(ui.get('pose-confirm').hidden, true);
  assert.equal(ui.get('pose-name').value, 'Draft');
  assert.equal(ui.get('pose-delete').hidden, true);
  ui.save();
  assert.deepEqual(ui.saved(), [pose('New'), pose('Draft')]);
  assert.deepEqual(ui.motions, []);
});
