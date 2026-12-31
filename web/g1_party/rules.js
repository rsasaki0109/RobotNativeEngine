// What of the page can be tested without a browser: unpacking, ranks, and the moment for the flip.

/** Things packed by sim/src/lib.rs. */
export function unpack(packed) {
  const items = [];
  for (let at = 0; at < packed.length;) {
    const [corners, triangles] = [packed[at + 18], packed[at + 19]];
    const positions = at + 20;
    const normals = positions + 3 * corners;
    const indices = normals + 3 * corners;
    items.push({
      place: packed.subarray(at, at + 10),
      color: packed.subarray(at + 10, at + 13),
      roughness: packed[at + 13],
      metallic: packed[at + 14],
      glow: packed.subarray(at + 15, at + 18),
      positions: packed.subarray(positions, normals),
      normals: packed.subarray(normals, indices),
      indices: packed.subarray(indices, indices + 3 * triangles),
    });
    at = indices + 3 * triangles;
  }
  return items;
}

/** Seconds that are left to call for the flip, or null while there is nothing to call for. */
export function flipWindow(seen) {
  const x = 320 - seen.finish_ahead;
  if (x < 190 || seen.lip_ahead >= 60 || seen.speed < 1) return null;
  const left = seen.lip_ahead / seen.speed - 1.25;
  return left > 0 && left < 2.2 ? left : null;
}

/** The rank of a snowboard run. */
export function rank(score, won) {
  if (!won) return 'D';
  return score >= 145 ? 'S' : score >= 120 ? 'A' : score >= 90 ? 'B' : 'C';
}

/** Counts what the events of a run were for. */
export function tally(events) {
  const count = (test) => events.filter((event) => test(event.text)).length;
  return { gates: count((text) => text === 'Gate!'), coins: count((text) => text === 'Coin'), flips: count((text) => text === 'BACKFLIP!') };
}
