import assert from 'node:assert/strict';
import test from 'node:test';
import { flipWindow, rank, tally, unpack } from './rules.js';

test('unpacks things one after the other', () => {
  const thing = (corners, triangles) => [...Array(18).fill(0.5), corners, triangles, ...Array(6 * corners).fill(1), ...Array(3 * triangles).fill(2)];
  const items = unpack(new Float32Array([...thing(4, 2), ...thing(3, 1)]));
  assert.deepEqual(items.map((item) => [item.positions.length, item.normals.length, item.indices.length]), [[12, 12, 6], [9, 9, 3]]);
});

test('calls for the flip only before the second jump, and in time', () => {
  const seen = (x, lip, speed = 13) => ({ finish_ahead: 320 - x, lip_ahead: lip, speed });
  assert.equal(flipWindow(seen(140, 21)), null);
  assert.equal(flipWindow(seen(195, 44.5)), 44.5 / 13 - 1.25);
  assert.equal(flipWindow(seen(230, 9)), null);
  assert.equal(flipWindow(seen(250, 60)), null);
});

test('ranks and counts', () => {
  assert.equal(rank(155, true), 'S');
  assert.equal(rank(155, false), 'D');
  assert.deepEqual(tally([{ text: 'Coin' }, { text: 'Gate!' }, { text: 'Coin' }]), { gates: 1, coins: 2, flips: 0 });
});
