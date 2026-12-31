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
  assert.ok(solver.pose(current).orientation.angleTo(tool.getWorldQuaternion(new THREE.Quaternion())) < 1e-7);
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
    kinematics: solver, currentAngles, dragTarget, armNames: ['a', 'b'], simulationFeedbackDriven: false,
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

// Use the production RS chain, including the fixed tool rotation, without
// requiring a browser, a mesh download or a ROS connection.
function rsFixture() {
  const file = path.join(__dirname, '../../reBot_Arm_description/RS/urdf/reBot_Arm_RS.urdf');
  const xml = fs.readFileSync(file, 'utf8');
  const base = new THREE.Group();
  base.rotation.x = -Math.PI / 2;
  const root = new THREE.Group();
  base.add(root);
  let tool = root;
  const arm = [];
  for (const name of ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'j_gripper_end']) {
    const data = xml.split('<joint name="' + name + '"')[1].split('</joint>')[0];
    const attr = (tag, key) => data.split('<' + tag + ' ')[1].split(key + '="')[1].split('"')[0].split(/\s+/).map(Number);
    const node = new THREE.Group();
    node.name = name;
    node.position.fromArray(attr('origin', 'xyz'));
    node.rotation.set(...attr('origin', 'rpy'), 'ZYX');
    if (name !== 'j_gripper_end') {
      node.axis = new THREE.Vector3().fromArray(attr('axis', 'xyz'));
      arm.push({ name, min: attr('limit', 'lower')[0], max: attr('limit', 'upper')[0] });
    }
    tool.add(node);
    tool = node;
  }
  const solver = window.createTcpKinematics(root, tool, arm);
  function track(q, target, pivot) {
    let result;
    for (let frame = 0; frame < 88; frame++) {
      result = solver.step(q, target.position, 0.016, target.orientation, pivot);
      const next = result.angles || q;
      for (const { name, min, max } of arm) {
        assert.ok(next[name] >= min && next[name] <= max);
        assert.ok(Math.abs(next[name] - q[name]) <= 2.8 * 0.016 + 1e-10);
      }
      q = next;
      if (pivot) assert.ok(solver.forward(q).distanceTo(target.position) <= 0.001);
      if (result.reached || result.blocked) break;
    }
    const actual = solver.pose(q);
    assert.ok(Math.abs(actual.orientation.angleTo(target.orientation) - result.angleError) < 1e-7);
    assert.ok(Math.abs(actual.position.distanceTo(target.position) - result.error) < 1e-10);
    return result;
  }
  return { solver, base, track, arm };
}

test('RS pose presets reach the intended side and face the work surface in base_link', () => {
  const { solver, base, arm } = rsFixture();
  const source = fs.readFileSync(path.join(__dirname, '../public/js/rebot-sim.js'), 'utf8');
  const block = source.slice(source.indexOf('  const presets ='), source.indexOf('  const PRESET_MIN_DURATION_MS'));
  const presets = vm.runInNewContext(block + '\npresets');
  const widths = { ready: 0, forward: 90, left: 90, right: 20, inspect: 45, fold: 0 };
  const toBase = base.quaternion.clone().invert();
  const poses = {};
  for (const [key, width] of Object.entries(widths)) {
    const { angles, label } = presets[key];
    assert.equal(label, 'preset.' + key);
    assert.equal(angles[6], width);
    const joints = {};
    arm.forEach(({ name, min, max }, i) => {
      const rad = angles[i] * Math.PI / 180;
      assert.ok(rad >= min && rad <= max, key + ' ' + name);
      joints[name] = rad;
    });
    const { position, orientation } = solver.pose(joints);
    const tip = position.applyQuaternion(toBase);
    const approach = new THREE.Vector3(1, 0, 0).applyQuaternion(orientation).applyQuaternion(toBase);
    poses[key] = { tip, approach };
  }
  const { ready, forward, left, right, inspect, fold } = poses;
  assert.ok(ready.tip.z > fold.tip.z + 0.08 && Math.abs(ready.tip.y) < 0.005);
  assert.ok(forward.tip.x > ready.tip.x + 0.08 && forward.approach.z < -0.6);
  assert.ok(left.tip.y > 0.15 && right.tip.y < -0.15);
  assert.ok(left.tip.distanceTo(new THREE.Vector3(right.tip.x, -right.tip.y, right.tip.z)) < 0.005);
  for (const { tip, approach } of [left, right]) {
    assert.ok(tip.x > 0.25 && tip.z > 0.18 && tip.z < forward.tip.z);
    assert.ok(approach.z < -0.9);
  }
  assert.ok(inspect.tip.z > ready.tip.z && Math.abs(inspect.tip.y) < 0.005 && inspect.approach.z < -0.6);
  assert.ok(presets.fold.angles.slice(0, 6).every(angle => angle === 0));
});

test('each base and tool handle moves one coordinate or rotates about the stationary TCP', () => {
  const { solver, base, track } = rsFixture();
  const q = { joint1: .24, joint2: .96, joint3: 1.06, joint4: -.92, joint5: .17, joint6: .38 };
  for (const frame of [base.quaternion, solver.pose(q).orientation]) {
    for (let i = 0; i < 3; i++) {
      const axis = new THREE.Vector3().setComponent(i, 1).applyQuaternion(frame);
      for (const sign of [-1, 1]) {
        const shift = solver.pose(q);
        shift.position.addScaledVector(axis, sign * 0.015);
        assert.ok(track(q, shift, false).reached);
        const turn = solver.pose(q);
        turn.orientation.premultiply(new THREE.Quaternion().setFromAxisAngle(axis, sign * 0.2));
        assert.ok(track(q, turn, true).reached);
      }
    }
  }
});

test('rotation follows the short arc across the quaternion sign boundary', () => {
  const { solver, base } = rsFixture();
  const q = { joint1: 0, joint2: 0, joint3: 0, joint4: 0, joint5: 0, joint6: 0 };
  const pose = solver.pose(q);
  const axis = new THREE.Vector3(1, 0, 0).applyQuaternion(base.quaternion);
  const target = pose.orientation.clone().premultiply(new THREE.Quaternion().setFromAxisAngle(axis, 0.2));
  const opposite = new THREE.Quaternion(...target.toArray().map(x => -x));
  const step = rot => solver.step(q, pose.position, 0.016, rot, true);
  assert.deepEqual(step(target), step(opposite));
  assert.ok(step(target).angleError < 0.2);
  assert.equal(step(pose.orientation).angles, null);
});

test('an unreachable rotation reports its angle error even with the TCP already at the target', () => {
  const { solver, base, track } = rsFixture();
  const home = { joint1: 0, joint2: 0, joint3: 0, joint4: 0, joint5: 0, joint6: 0 };
  const target = solver.pose(home);
  const y = new THREE.Vector3(0, 1, 0).applyQuaternion(base.quaternion);
  target.orientation.premultiply(new THREE.Quaternion().setFromAxisAngle(y, -0.3));
  const result = track(home, target, true);
  assert.equal(result.reached, false);
  assert.ok(result.angleError > 0.1);
});

test('a large tool rotation at a joint limit stops before moving its pivot by 1 mm', () => {
  const { solver, track } = rsFixture();
  const rad = Math.PI / 180;
  const q = { joint1: 0, joint2: 50 * rad, joint3: 0, joint4: -40 * rad, joint5: -75 * rad, joint6: 0 };
  const target = solver.pose(q);
  target.orientation.multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -100 * rad));
  const result = track(q, target, true);
  assert.equal(result.blocked, true);
  assert.equal(result.reached, false);
  assert.ok(result.error <= 0.001);
});

test('teaching captures a stationary TCP turning and returning, but skips duplicate samples', () => {
  const source = fs.readFileSync(path.join(__dirname, '../public/js/rebot-sim.js'), 'utf8');
  let time = 0;
  const state = {
    THREE, robot: {}, currentAngles: { joint6: 0 }, armNames: ['joint6'],
    teachingRecording: true, teachingSource: 'web', teachingMode: 'path',
    teachingWaypoints: [], teachingLastSample: 0, teachingStart: 0,
    TEACH_SAMPLE_INTERVAL_MS: 90, TEACH_MIN_TCP_STEP: 0.004, DEG: Math.PI / 180,
    performance: { now: () => time }, getTcpPosition: () => new THREE.Vector3(0.3, 0.2, 0),
    threeToRos: v => v, updateTeachingStatus() {}
  };
  vm.runInNewContext(source.slice(source.indexOf('  function recordTeachingWaypoint('),
    source.indexOf('  function replayTeaching(')), state);
  state.recordTeachingWaypoint(true);
  for (const rotation of [0, 0.15, 0.15, 0.3, 0.15, 0]) {
    time += 100;
    state.currentAngles.joint6 = rotation;
    state.recordTeachingWaypoint(false);
  }
  assert.deepEqual(state.teachingWaypoints.map(p => p.joints.joint6), [0, 0.15, 0.3, 0.15, 0]);
});

function assistantFixture() {
  const { solver, base, arm } = rsFixture();
  for (const name of ['rebot-arm-commands', 'rebot-arm-plan']) {
    vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../public/js/' + name + '.js'), 'utf8'), { THREE, window });
  }
  const model = {
    kinematics: solver, base: base.quaternion, joints: [...arm, { name:'gripper', min:0, max:.1 }],
    presets: {}, library: {list: () => []}
  };
  const source = fs.readFileSync(path.join(__dirname, '../public/js/rebot-sim.js'), 'utf8');
  const presets = vm.runInNewContext(source.slice(source.indexOf('  const presets ='),
    source.indexOf('  const PRESET_MIN_DURATION_MS')) + '\npresets');
  for (const [id, { angles }] of Object.entries(presets)) {
    model.presets[id] = Object.fromEntries(model.joints.map(({ name }, index) =>
      [name, angles[index] * (index === 6 ? .001 : Math.PI / 180)]));
  }
  const start = Object.freeze({ ...model.presets.ready, gripper: .05 });
  const planner = window.reBotArmPlan;
  const plan = (text, q=start, vlim=1.2) => planner.plan(model, q, window.reBotArmCommands.read(text), vlim);
  return { model, planner, start, plan };
}

test('assistant RS plans never move a second axis for a joint or gripper-only request', () => {
  const { plan, start, model } = assistantFixture();
  const j = plan('第二关节旋转 15°');
  assert.ok(Math.abs(j.goal.joint2 - Math.PI/3) < 1e-9);
  assert.equal(j.grip, false);
  for (const name of Object.keys(start)) if (name !== 'joint2') assert.equal(j.goal[name], start[name]);
  const grip = plan('夹爪再闭合10毫米');
  assert.equal(grip.goal.gripper, .04);
  assert.equal(grip.arm, false);
  assert.equal(grip.grip, true);
  for (const id of Object.keys(model.presets)) {
    const p = plan(window.reBotArmCommands.presets[id][0]);
    const target = { ...model.presets[id] };
    if (id === 'fold') target.gripper = start.gripper;
    assert.deepEqual({ ...p.goal }, target);
    assert.ok(p.speed <= .25 && p.duration >= .6);
    assert.equal(p.grip, id !== 'fold');
  }
  assert.equal(plan('回零').goal.gripper, .05);
  assert.equal(plan('夹爪再打开3厘米', {...start,gripper:.07}).goal.gripper, .1);
  assert.equal(plan('回到中位就绪', {...start,joint2:-.0002}).start.joint2, 0);
  assert.throws(() => plan('回到中位就绪',{...start,joint2:-.02}), /limits/);
  assert.throws(() => plan('J2转到-0.01度'), /limits/);
  assert.ok(plan('J1转到10度', start, .05).duration > plan('J1转到10度').duration);
});

test('assistant Cartesian commands are preflighted along the path in the ROS base frame', () => {
  const { plan, model, start } = assistantFixture();
  const initial = model.kinematics.pose(start);
  for (const [text, index, amount] of [
    ['末端向左移动 3 厘米，保持当前朝向',1,.03], ['末端抬高 5 厘米',2,.05],
    ['TCP X+10mm',0,.01], ['TCP right 1 cm',1,-.01], ['末端向后移动1厘米',0,-.01],
    ['末端向下移动1厘米',2,-.01]
  ]) {
    const p = plan(text);
    assert.equal(p.grip, false);
    assert.ok(p.path.length >= 3);
    p.path.forEach((q,i) => {
      assert.equal(q.gripper,start.gripper);
      const pose = window.reBotArmPlan.pose(model,q);
      const xyz = p.from.xyz.slice();
      xyz[index] += amount*i/(p.path.length-1);
      assert.ok(Math.hypot(...pose.xyz.map((v,k) => v - xyz[k])) < .00051,text);
      assert.ok(initial.orientation.angleTo(model.kinematics.pose(q).orientation) < .0044);
      if (i) assert.ok(p.times[i] > p.times[i-1]);
    });
  }
  const turn = plan('末端绕 Z 轴旋转 5 度');
  assert.ok(Math.abs(turn.to.rpy[2] - 5*Math.PI/180) < .0044);
  assert.ok(initial.position.distanceTo(model.kinematics.forward(turn.goal)) < .00051);
  const absolute = plan('TCP 到 320,0,300 mm RPY 0,25,0度');
  assert.ok(Math.hypot(...absolute.to.xyz.map((v,i) => v - [.32,0,.3][i])) < .00051);
});

test('assistant rejects invalid feedback, unreachable paths, no-ops and limit violations without clamping', () => {
  const { plan, start } = assistantFixture();
  for (const [text, code] of [
    ['J2转到-1度','limits'], ['J4转到90度','limits'], ['夹爪张开101毫米','width'],
    ['夹爪再闭合8厘米','width'], ['末端向上移动11厘米','shiftRange'],
    ['末端绕z轴旋转100度','turnRange'],['TCP 到 900,0,0 mm','unreachable'],
    ['J1转到0度','same'],['夹爪开度50mm','same']
  ]) assert.throws(() => plan(text), new RegExp(code), text);
  assert.throws(() => plan('回零',{...start,joint1:NaN}), /limits/);
  assert.throws(() => plan('回零',{...start,gripper:undefined}), /width/);
});
