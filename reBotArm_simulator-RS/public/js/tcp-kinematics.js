(function () {
  'use strict';

  const { Matrix4, Vector3, MathUtils: { clamp } } = THREE;
  const REACHED = 0.0015;
  const MAX_JOINT_SPEED = 2.8;

  // Compile the fixed URDF transforms once. Evaluating a trial pose then
  // touches only the arm chain, never the rendered meshes or control state.
  function createTcpKinematics(root, tcp, arm) {
    const path = [];
    for (let node = tcp; node !== root; node = node.parent) path.push(node);
    const joints = [];
    const fixed = new Matrix4();
    for (const node of path.reverse()) {
      const def = arm[joints.length];
      if (def && node.name === def.name) {
        const rest = new Matrix4().compose(node.position, node.origQuaternion || node.quaternion, node.scale);
        joints.push({ ...def, axis: node.axis.clone(), base: fixed.clone().multiply(rest), world: new Matrix4() });
        fixed.identity();
      } else {
        node.updateMatrix();
        fixed.multiply(node.matrix);
      }
    }
    if (joints.length !== arm.length) throw new Error('Incomplete RS arm chain');

    const transform = new Matrix4();
    const rotation = new Matrix4();
    function forward(angles, offset) {
      root.updateWorldMatrix(true, false);
      transform.copy(root.matrixWorld);
      for (const joint of joints) {
        const angle = clamp(angles[joint.name], joint.min, joint.max);
        joint.world.multiplyMatrices(transform, joint.base);
        rotation.makeRotationAxis(joint.axis, angle);
        transform.multiplyMatrices(joint.world, rotation);
      }
      transform.multiply(fixed);
      return offset ? offset.clone().applyMatrix4(transform) : new Vector3().setFromMatrixPosition(transform);
    }

    // For revolute joints, d(TCP)/dq = world axis x (TCP - joint origin).
    function jacobianAt(tip) {
      const radius = new Vector3();
      return joints.map(({ axis, world }) => {
        radius.setFromMatrixPosition(world).sub(tip).negate();
        return axis.clone().transformDirection(world).cross(radius);
      });
    }

    function step(angles, target, dt) {
      const count = Math.max(1, Math.ceil(dt / 0.016));
      const interval = dt / count;
      const maxStep = MAX_JOINT_SPEED * interval;
      let pose = angles;
      let tip = forward(pose);
      let distance = tip.distanceTo(target);
      for (let i = 0; i < count && distance >= REACHED && interval > 0; i += 1) {
        const error = target.clone().sub(tip).multiplyScalar(clamp(12 * interval, 0.08, 0.65));
        const delta = dampedStep(jacobianAt(tip), error);
        const next = {};
        joints.forEach(({ name, min, max }, index) => {
          const change = clamp(delta[index], -maxStep, maxStep);
          next[name] = clamp(pose[name] + change, min, max);
        });
        pose = next;
        tip = forward(pose);
        distance = tip.distanceTo(target);
      }
      return { angles: pose === angles ? null : pose, error: distance, reached: distance < REACHED };
    }

    return { forward, jacobian: angles => jacobianAt(forward(angles)), step };
  }

  function dampedStep(columns, error) {
    // Only six entries of the symmetric Gram matrix J J^T are distinct.
    let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (const { x, y, z } of columns) {
      xx += x * x; xy += x * y; xz += x * z;
      yy += y * y; yz += y * z; zz += z * z;
    }
    const det = xx * (yy * zz - yz * yz) - xy * (xy * zz - yz * xz) + xz * (xy * yz - yy * xz);
    const scale = (xx + yy + zz) / 3;
    const normalized = Math.max(0, det) / Math.max(scale ** 3, 1e-12);
    const singularity = clamp(1 - normalized / 0.08, 0, 1);
    const lambda2 = (0.018 + (0.075 - 0.018) * singularity ** 2) ** 2;

    // Cholesky solve (J J^T + lambda^2 I) y = error. Positive damping
    // keeps this positive definite even when an axis loses leverage.
    const l11 = Math.sqrt(xx + lambda2);
    const l21 = xy / l11, l31 = xz / l11;
    const l22 = Math.sqrt(yy + lambda2 - l21 * l21);
    const l32 = (yz - l31 * l21) / l22;
    const l33 = Math.sqrt(zz + lambda2 - l31 * l31 - l32 * l32);
    const a = error.x / l11;
    const b = (error.y - l21 * a) / l22;
    const z = (error.z - l31 * a - l32 * b) / (l33 * l33);
    const y = (b - l32 * z) / l22;
    const x = (a - l21 * y - l31 * z) / l11;
    const solution = new Vector3(x, y, z);
    return columns.map(column => column.dot(solution));
  }

  window.createTcpKinematics = createTcpKinematics;
})();
