'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const window = {};
const source = fs.readFileSync(path.join(__dirname, '../public/js/ros/rebot-table-view.js'), 'utf8');
vm.runInNewContext(source, { window, atob });
const combine = window.combineTableClouds;

function pack(points) {
  const buffer = Buffer.alloc(9*points.length);
  points.forEach(([x, y, z, r, g, b], i) => {
    buffer.writeInt16LE(x, 9*i);
    buffer.writeInt16LE(y, 9*i+2);
    buffer.writeInt16LE(z, 9*i+4);
    buffer.set([r, g, b], 9*i+6);
  });
  return { format: 'xyz16le-rgb8-mm', count: points.length, data: buffer.toString('base64') };
}

test('merging keeps measured colours and signed coordinates without image topology', () => {
  const a = [250, -1, -3, 255, 40, 2];
  const b = [252, -1, -3, 6, 1, 80];
  const c = [250, 0, -3, 20, 30, 40];
  const d = [250, -1, 0, 80, 40, 20];
  const duplicate = [249, -4, -1, 8, 80, 150];
  const first = Object.freeze({ ...pack([a, duplicate, b]), grid: [2, 2], mask: 'Bw==', solids: 'AA==' });
  assert.deepEqual({ ...combine([first]) }, pack([a, b]));
  assert.deepEqual({ ...combine([first, pack([duplicate, c, d, a])]) }, pack([a, b, c, d]));
});

test('the preview budget is shared across all five views after deduplication', () => {
  const views = Array.from({ length: 5 }, (_, view) =>
    pack(Array.from({ length: 19200 }, (_, i) => [i%120*4, Math.floor(i/120)*4, view*4, view, 5, 6])));
  const result = combine(views);
  assert.equal(result.count, 76800);
  const buffer = Buffer.from(result.data, 'base64');
  assert.equal(buffer.length, result.count*9);
  const counts = [0, 0, 0, 0, 0];
  for (let i = 0; i < buffer.length; i += 9) counts[buffer[i+6]]++;
  assert.deepEqual(counts, [15360, 15360, 15360, 15360, 15360]);
  assert.deepEqual({ ...combine(Array(5).fill(views[0])) }, views[0]);
});

test('a missing, malformed or oversized input rejects the entire preview', () => {
  const ok = pack([[5, 6, 7, 8, 9, 10]]);
  for (const input of [undefined, {}, [], Array(6).fill(ok), [ok, null], [ok, {}],
    [{ ...ok, format: 'unknown' }], [{ ...ok, data: null }], [{ ...ok, count: 1.5 }],
    [{ ...ok, count: 0, data: '' }], [{ ...ok, count: 2 }], [{ ...ok, count: 19201, data: ok.data.repeat(19201) }],
    [ok, { ...ok, data: '!'.repeat(12) }], [{ ...ok, data: 'AAAAAAAAAAA=' }]]) {
    assert.throws(() => combine(input), { name: 'Error', message: 'depth_frame' });
  }
});
