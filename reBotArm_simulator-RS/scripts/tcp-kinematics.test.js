'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const THREE = require('../public/lib/three-r128.min.js');
const window = {};
vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../public/js/tcp-kinematics.js'), 'utf8'), { THREE, window });

// Two links and a fixed tool, in a rotated and translated world frame.
function fixture() {
  const frame = new THREE.Group();
  frame.rotation.x = -Math.PI / 2;
  const root = new THREE.Group();
  frame.add(root);
  root.position.set(0.1, 0.2, 0.3);
  const shoulder = new THREE.Group();
  const elbow = new THREE.Group();
  const tool = new THREE.Group();
  root.add(shoulder);
  shoulder.add(elbow);
  elbow.add(tool);
  shoulder.name = 'a';
  shoulder.axis = new THREE.Vector3(0, 0, 1);
  elbow.name = 'b';
  elbow.axis = new THREE.Vector3(0, 0, -1);
  elbow.position.x = 0.3;
  tool.position.x = 0.2;
  tool.rotation.y = Math.PI / 2;
  const arm = [{ name: 'a', min: -2, max: 2 }, { name: 'b', min: 0, max: 3 }];
  return { solver: window.createTcpKinematics(root, tool, arm), shoulder, elbow, tool };
}

test('trial poses and tool offsets match scene FK without changing the displayed robot', () => {
  const { solver, shoulder, elbow, tool } = fixture();
  shoulder.rotation.z = 0.7;
  elbow.rotation.z = -1.2;
  const offset = new THREE.Vector3(-0.04, 0, 0);
  tool.updateWorldMatrix(true, false);
  const expected = tool.localToWorld(offset.clone());
  const current = { a: 0.7, b: 1.2 };
  assert.ok(solver.forward(current, offset).distanceTo(expected) < 1e-12);
  solver.forward({ a: 1.5, b: 0 });
  tool.updateWorldMatrix(true, false);
  assert.ok(tool.localToWorld(offset.clone()).distanceTo(expected) < 1e-12);
});

test('analytic columns agree with central differences and one-sided limits', () => {
  const { solver } = fixture();
  const h = 1e-6;
  const samples = [
    [{ a: 0.4, b: 0.8 }, 2 * h],
    [{ a: -2, b: 0 }, h],
    [{ a: 2, b: 3 }, h]
  ];
  for (const [q, width] of samples) {
    const columns = solver.jacobian(q);
    for (const [i, name] of ['a', 'b'].entries()) {
      const plus = solver.forward({ ...q, [name]: q[name] + h });
      const minus = solver.forward({ ...q, [name]: q[name] - h });
      const difference = plus.sub(minus).divideScalar(width);
      assert.ok(columns[i].distanceTo(difference) < 3e-7);
    }
  }
});

test('a slow frame integrates the same steps and reports the final pose only', () => {
  const { solver } = fixture();
  const q = Object.freeze({ a: 0.1, b: 1 });
  const target = solver.forward({ a: 0.4, b: 1.2 });
  const batch = solver.step(q, target, 0.048);
  let pose = q;
  for (let i = 0; i < 3; i++) pose = solver.step(pose, target, 0.016).angles;
  assert.deepEqual(batch.angles, pose);
  assert.equal(batch.error, solver.forward(pose).distanceTo(target));
  for (let i = 0; i < 80; i++) {
    const result = solver.step(pose, target, 0.016);
    if (result.reached) return;
    pose = result.angles;
  }
  assert.fail('reachable point did not converge');
});

test('a stretched arm at a joint limit stays finite and respects the existing speed', () => {
  const { solver } = fixture();
  const q = { a: 2, b: 0 };
  const tip = solver.forward(q);
  assert.equal(solver.step(q, tip, 0.016).angles, null);
  const { angles, error } = solver.step(q, tip.addScalar(3), 0.016);
  assert.ok(Number.isFinite(error));
  assert.ok(angles.a <= 2 && angles.a >= 2 - 2.8 * 0.016);
  assert.ok(angles.b >= 0 && angles.b <= 2.8 * 0.016);
});

test('drag publishes one final value per arm joint and leaves the gripper alone', () => {
  const source = fs.readFileSync(path.join(__dirname, '../public/js/rebot-sim.js'), 'utf8');
  const { solver } = fixture();
  const currentAngles = { a: 0.1, b: 1, gripper: 0.06 };
  const dragTarget = solver.forward({ a: 0.4, b: 1.2 });
  const expected = solver.step(currentAngles, dragTarget, 0.048);
  const sent = [];
  const context = {
    kinematics: solver, currentAngles, dragTarget, armNames: ['a', 'b'],
    setJoint(name, value, fromUser, options) {
      sent.push([name, value, options.source, options.phase]);
      currentAngles[name] = value;
    },
    syncGhostToRobot() {}, recordTeachingWaypoint() {}
  };
  const fn = source.slice(source.indexOf('  function advanceDrag('), source.indexOf('  function moveTcpDrag('));
  vm.runInNewContext(fn + "advanceDrag(0.048, 'drag')", context);
  assert.deepEqual(sent, [
    ['a', expected.angles.a, 'drag', 'input'],
    ['b', expected.angles.b, 'drag', 'input']
  ]);
  assert.equal(currentAngles.gripper, 0.06);
});
