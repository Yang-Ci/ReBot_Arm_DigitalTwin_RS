/* Pure planning against the viewer's RS URDF. All lengths are metres, all
 * angles radians. Only the ROS adapter converts J7 width to motor radians. */
(function () {
  'use strict';
  const DEG = Math.PI / 180;
  const ARM = Array.from({ length: 6 }, (_, i) => 'joint' + (i + 1));
  const maxDelta = (a, b) => Math.max(...ARM.map(name => Math.abs(a[name] - b[name])));
  const fail = (reason, params) => { throw Object.assign(new Error(reason), { params }); };

  function pose(model, q) {
    const { position, orientation } = model.kinematics.pose(q);
    const inverse = model.base.clone().invert();
    const xyz = position.applyQuaternion(inverse).toArray();
    const rpy = new THREE.Euler().setFromQuaternion(inverse.multiply(orientation), 'ZYX').toArray().slice(0, 3);
    if (![...xyz, ...rpy].every(Number.isFinite)) fail('unreachable');
    return { xyz, rpy };
  }

  function checkJoints(model, row) {
    for (const [i, joint] of model.joints.entries()) {
      const { name, min, max } = joint;
      if (!Number.isFinite(row?.[name]) || row[name] < min || row[name] > max) {
        if (name === 'gripper') fail('width');
        fail('limits', { joint: 'J' + (i + 1), min: Math.ceil(min / DEG * 10) / 10, max: Math.floor(max / DEG * 10) / 10 });
      }
    }
  }

  function measured(model, feedback) {
    // A zeroed encoder can read just below the URDF lower limit. Only
    // compensate for this in the measured start, never in a requested goal.
    const start = { ...feedback };
    for (const { name, min, max } of model.joints) {
      if (name === 'gripper') continue;
      const v = start[name];
      if (v < min && v >= min - .005) start[name] = min;
      if (v > max && v <= max + .005) start[name] = max;
    }
    checkJoints(model, start);
    return start;
  }

  // Follow a straight line and the shortest quaternion arc. Reject the
  // whole path on the first infeasible waypoint, including at singularities.
  function tcpPath(model, start, command) {
    const { base, kinematics } = model;
    const initial = kinematics.pose(start);
    const target = initial.position.clone(), attitude = initial.orientation.clone();
    if (command.type === 'tcp') {
      target.fromArray(command.xyz).applyQuaternion(base);
      if (command.rpy) {
        if (command.rpy.some(v => Math.abs(v) > Math.PI)) fail('unreachable');
        attitude.setFromEuler(new THREE.Euler(...command.rpy, 'ZYX')).premultiply(base);
      }
    } else {
      const axis = new THREE.Vector3().setComponent(command.axis, 1).applyQuaternion(base);
      if (command.type === 'shift') {
        if (Math.abs(command.value) > .1) fail('shiftRange');
        target.addScaledVector(axis, command.value);
      } else {
        if (Math.abs(command.value) > Math.PI / 2) fail('turnRange');
        attitude.premultiply(new THREE.Quaternion().setFromAxisAngle(axis, command.value));
      }
    }
    const distance = initial.position.distanceTo(target);
    const angle = initial.orientation.angleTo(attitude);
    const count = Math.max(1, Math.ceil(distance / .004), Math.ceil(angle / (2 * DEG)));
    if (!Number.isFinite(count) || count > 128) fail('unreachable');
    const path = [start];
    for (let i = 1; i <= count; i++) {
      const point = initial.position.clone().lerp(target, i / count);
      const rotation = initial.orientation.clone().slerp(attitude, i / count);
      const prev = path.at(-1);
      const result = kinematics.step(prev, point, .6, rotation, command.type === 'turn');
      if (result.blocked || !result.reached) fail('unreachable');
      const q = { ...prev, ...result.angles };
      if (maxDelta(prev, q) > .12) fail('unreachable');
      checkJoints(model, q);
      path.push(q);
    }
    return path;
  }

  function plan(model, feedback, command, vlim) {
    const start = measured(model, feedback);
    const goal = { ...start };
    let path = [start, goal];
    switch (command.type) {
      case 'joint': {
        const name = ARM[command.index];
        if (!name) fail('limits');
        goal[name] = (command.relative ? start[name] : 0) + command.value;
        break;
      }
      case 'joints':
        ARM.forEach((name, i) => { goal[name] = command.values[i]; });
        break;
      case 'preset':
      case 'custom': {
        const pose = command.type === 'preset' ? model.presets[command.id] :
          model.library.list().find(p => p.name === command.name)?.joints;
        if (!pose) fail('changed');
        checkJoints(model, pose);
        Object.assign(goal, pose);
        // Match the hardware home convention. A zero command must never
        // implicitly drop or squeeze an object the gripper might be holding.
        if (command.type === 'preset' && command.id === 'fold') goal.gripper = start.gripper;
        break;
      }
      case 'grip':
        goal.gripper = (command.relative ? start.gripper : 0) + command.value;
        if (Math.abs(goal.gripper) < 1e-12) goal.gripper = 0;
        if (Math.abs(goal.gripper - .1) < 1e-12) goal.gripper = .1;
        break;
      case 'turn':
      case 'shift':
      case 'tcp':
        path = tcpPath(model, start, command);
        break;
      default: fail('unknown');
    }
    const final = path.at(-1);
    checkJoints(model, final);
    const arm = command.type !== 'grip' && maxDelta(final, start) > 1e-6;
    const grip = Math.abs(start.gripper - final.gripper) > 1e-6;
    if (!arm && !grip) fail('same');
    const speed = Math.min(vlim, .25);
    if (!Number.isFinite(speed) || speed <= 0) fail('limits');
    const times = [0];
    for (let i = 1; i < path.length; i++) {
      const before = path[i - 1], after = path[i];
      const delta = maxDelta(before, after);
      if (arm) {
        // Reject paths that would sweep the TCP below the base plane. This
        // cannot certify clearance of the links, payload or surrounding scene.
        const n = Math.max(1, Math.ceil(delta / .025));
        for (let j = 0; j <= n; j++) {
          const sample = Object.fromEntries(ARM.map(k => [k, before[k] + (after[k] - before[k]) * j / n]));
          if (!(pose(model, sample).xyz[2] >= 0)) fail('floor');
        }
      }
      const dt = Math.max(.08, 1.6 * delta / speed, 1.6 * Math.abs(after.gripper - before.gripper) / .02);
      times.push(times.at(-1) + dt);
    }
    if (times.at(-1) > 90) fail('tooLong');
    if (times.at(-1) < .6) {
      const scale = .6 / times.at(-1);
      for (let i = 1; i < times.length; i++) times[i] *= scale;
    }
    return { command, start, goal: final, path, times, arm, grip, speed, duration: times.at(-1),
      from: pose(model, start), to: pose(model, final) };
  }

  window.ReBotArmPlan = { plan, pose, measured, maxDelta };
})();
