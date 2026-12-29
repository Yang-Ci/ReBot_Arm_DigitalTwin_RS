'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const root = path.join(__dirname, '../public');
const source = fs.readFileSync(path.join(root, 'js/rebot-sim.js'), 'utf8');

// Exercise the toolbar without loading the WebGL scene.
function toolbar() {
  const document = { activeElement: null };
  const els = {
    stopPath: { hidden: true },
    customPoses: { disabled: false },
    tcpFrame: { hidden: true },
    toggleDrag: { focus() { document.activeElement = this; } }
  };
  const state = {
    document, els, window: {}, rosMotionActive: false, animation: null, teachingPlayback: null,
    teachingRecording: false, hardwareFeedbackDriven: false, simulationFeedbackDriven: false, emitCommand() {},
    moveStart: 0, moveSource: undefined, gripperMotion: null, dragMode: false,
    cancelTcpDrag() {}, setGhostDisplay() {}, updateTeachingStatus() {}
  };
  vm.runInNewContext(source.slice(source.indexOf('  function playPath()'),
    source.indexOf('  function updatePath(')), state);
  return state;
}

test('TCP drag keeps its label and exposes the on/off state to the toolbar', () => {
  const html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
  const button = html.match(/<button\b[^>]*id="toggle-drag"[^>]*>[\s\S]*?<\/button>/)[0];
  assert.match(button, /aria-pressed="false"/);
  assert.match(button, /data-i18n="sim\.tcpDrag">TCP 拖拽<\/span>/);

  const s = toolbar();
  const attributes = new Map();
  s.els.toggleDrag.setAttribute = (name, value) => attributes.set(name, value);
  Object.assign(s, {
    robot: null, getTcpPosition: () => null, t: key => key,
    setDragStatus() {}, invalidateScene() {}
  });
  vm.runInNewContext(source.slice(source.indexOf('  function toggleDragMode()'),
    source.indexOf('  function startTcpDrag(')), s);
  for (const enabled of [true, false]) {
    s.toggleDragMode();
    s.updateStopButton();
    assert.equal(s.dragMode, enabled);
    assert.equal(attributes.get('aria-pressed'), String(enabled));
    assert.equal(s.els.tcpFrame.hidden, !enabled);
    assert.equal(s.els.stopPath.hidden, true);
  }
});

test('releasing a raised TCP preserves the view until the next automatic motion', () => {
  const THREE = require('../public/lib/three-r128.min.js');
  const surface = { addEventListener() {} };
  const camera = new THREE.PerspectiveCamera(46, 1.5, 0.01, 20);
  camera.position.set(1.30, 0.635, -0.524);
  const target = new THREE.Vector3(0.2, 0.15, 0);
  const s = {
    THREE, els: { dragMarker: surface }, viewSize: new THREE.Vector2(),
    renderer: { getSize: size => size.set(900, 600) },
    tcpGizmo: { extent: () => 120 }, tcpMarker: { position: target.clone() },
    dragMode: true, draggingTcp: true, dragMoved: true, dragSettling: false,
    holdDragView: false, rosMotionActive: false, teachingPlayback: null, moveStart: 0,
    dragPointerId: 1, dragCommandAngles: {}, dragTarget: {}, dragConstraint: null, simulationFeedbackDriven: true,
    kinematics: { step: () => ({ reached: true }) }, dragReached: r => r.reached,
    releaseDragPointer() { s.draggingTcp = false; }, invalidateScene() {}, finishDrag() {}
  };
  vm.runInNewContext(source.slice(source.indexOf('  function createOrbit('), source.lastIndexOf('})();')) +
    source.slice(source.indexOf('  function endTcpDrag('), source.indexOf('  function updateDragMarker(')), s);
  const orbit = s.createOrbit(camera, surface, target);
  orbit.update();
  camera.updateMatrixWorld();
  const before = camera.position.clone();
  s.tcpMarker.position.y = 0.54;
  s.endTcpDrag({ pointerId: 1 });
  orbit.update();
  assert.ok(camera.position.distanceTo(before) < 1e-10);
  s.rosMotionActive = true;
  orbit.update();
  assert.ok(camera.position.distanceTo(before) > 0.01);
});

test('Stop is hidden on load, during manual TCP drag, teaching capture and feedback', () => {
  const html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
  assert.match(html, /<button\b[^>]*id="stop-path"[^>]*\bhidden\b/);
  const s = toolbar();
  for (const state of [
    {}, { dragMode: true }, { draggingTcp: true, teachingRecording: true },
    { moveStart: 1, moveSource: 'ros', gripperMotion: { source: 'ros' } },
    { moveSource: 'motorbridge' }
  ]) {
    Object.assign(s, state);
    s.updateStopButton();
    assert.equal(s.els.stopPath.hidden, true);
  }
});

test('Stop follows each local task and stays visible through overlapping ROS motion', () => {
  const s = toolbar();
  for (const [key, value] of [['moveStart', 1], ['teachingPlayback', {}], ['gripperMotion', { source: 'ui' }]]) {
    s[key] = value;
    s.updateStopButton();
    assert.equal(s.els.stopPath.hidden, false, key);
    assert.equal(s.els.customPoses.disabled, true, key);
    s[key] = null;
    s.updateStopButton();
    assert.equal(s.els.stopPath.hidden, true, key);
    assert.equal(s.els.customPoses.disabled, false, key);
  }
  s.playPath();
  s.updateStopButton();
  assert.equal(s.els.stopPath.hidden, false);
  s.rosMotionActive = true;
  s.stopPath();
  s.updateStopButton();
  assert.equal(s.els.stopPath.hidden, false);
  s.rosMotionActive = false;
  s.document.activeElement = s.els.stopPath;
  s.updateStopButton();
  assert.equal(s.els.stopPath.hidden, true);
  assert.equal(s.document.activeElement, s.els.toggleDrag);
});
