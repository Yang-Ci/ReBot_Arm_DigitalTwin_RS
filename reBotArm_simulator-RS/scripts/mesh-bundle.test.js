'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const { gunzipSync } = require('node:zlib');
const { createBundle } = require('../mesh-bundle');

const root = path.resolve(__dirname, '../../rebotarm_ros2_RS/src/rebotarm_bringup/description');
const dir = path.join(root, 'meshes_rs');
const urdf = path.join(root, 'urdf/ReBot_Arm_RS.urdf');
const source = fs.readFileSync(path.resolve(__dirname, '../public/js/rebot-sim.js'), 'utf8');
const unpack = vm.runInNewContext(
  '(' + source.slice(source.indexOf('function unpackVisuals('), source.indexOf('  async function loadRobot()')) + ')',
  { TextDecoder, THREE: require('../public/lib/three-r128.min.js') }
);

test('browser bundle preserves every visual triangle and shares the build across concurrent clients', async () => {
  const getBundle = createBundle(urdf, dir);
  const [first, second] = await Promise.all([getBundle(), getBundle()]);
  assert.equal(first, second);
  assert.equal(first, await getBundle());
  const decoded = gunzipSync(first.data);
  const parts = unpack(decoded.buffer.slice(decoded.byteOffset, decoded.byteOffset + decoded.byteLength));
  const xml = fs.readFileSync(urdf, 'utf8').replace(/<!--[\s\S]*?-->/g, '');
  const files = new Set([...xml.replace(/<collision\b[\s\S]*?<\/collision>/g, '')
    .matchAll(/filename="[^"]*\/([^"/]+\.stl)"/ig)].map(match => match[1]));
  assert.deepEqual(new Set(parts.keys()), files);
  let total = 0;
  for (const file of files) {
    const stl = fs.readFileSync(path.join(dir, file));
    total += stl.length;
    const geo = parts.get(file);
    const points = geo.getAttribute('position');
    const normals = geo.getAttribute('normal');
    const count = stl.readUInt32LE(80);
    assert.equal(points.count, count * 3);
    assert.equal(points.count, normals.count);
    const data = Buffer.from(points.array.buffer);
    for (let i = 0; i < count; i++) {
      const start = 84 + 50 * i + 12;
      if (data.compare(stl, start, start + 36, i * 36, i * 36 + 36) !== 0) {
        assert.fail(`${file}: triangle ${i} changed`);
      }
    }
  }
  assert.ok(first.data.length < total / 4);
});
