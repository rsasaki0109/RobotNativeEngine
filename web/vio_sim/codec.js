// What a phone's video pipeline does to a frame before an app sees it:
// JPEG-style compression of the grey image (8 × 8 DCT, quantised with the
// JPEG luminance table at a given quality, then decoded). Pure JS, so a run
// stays deterministic.

/** JPEG's luminance quantisation table (ITU T.81, Annex K). */
const LUMA_Q = [
  16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55,
  14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
  18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92,
  49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];

/** cos((2x + 1) u π / 16) · c(u) / 2, as [u * 8 + x]. */
const BASIS = new Float64Array(64);
for (let u = 0; u < 8; u++)
  for (let x = 0; x < 8; x++) BASIS[u * 8 + x] = (u === 0 ? Math.SQRT1_2 : 1) * 0.5 * Math.cos(((2 * x + 1) * u * Math.PI) / 16);

const tables = new Map();
/** The quantiser steps for a quality (1-100), as libjpeg scales them. */
function table(quality) {
  let t = tables.get(quality);
  if (!t) {
    const q = Math.min(100, Math.max(1, quality));
    const scale = q < 50 ? 5000 / q : 200 - 2 * q;
    t = Float64Array.from(LUMA_Q, (v) => Math.min(255, Math.max(1, Math.floor((v * scale + 50) / 100))));
    tables.set(quality, t);
  }
  return t;
}

/** Compresses and decodes `gray` (width × height, in place) at `quality`;
 * returns it. Partial blocks at the right and bottom edges repeat their last
 * pixel, as an encoder pads them. */
export function jpegRoundTrip(gray, width, height, quality) {
  const Q = table(quality);
  const blk = new Float64Array(64), tmp = new Float64Array(64), co = new Float64Array(64);
  for (let by = 0; by < height; by += 8) {
    for (let bx = 0; bx < width; bx += 8) {
      for (let y = 0; y < 8; y++) {
        const row = Math.min(by + y, height - 1) * width;
        for (let x = 0; x < 8; x++) blk[y * 8 + x] = gray[row + Math.min(bx + x, width - 1)] - 128;
      }
      // Forward DCT (rows, then columns), quantise.
      for (let y = 0; y < 8; y++)
        for (let u = 0; u < 8; u++) {
          let s = 0;
          for (let x = 0; x < 8; x++) s += BASIS[u * 8 + x] * blk[y * 8 + x];
          tmp[y * 8 + u] = s;
        }
      for (let v = 0; v < 8; v++)
        for (let u = 0; u < 8; u++) {
          let s = 0;
          for (let y = 0; y < 8; y++) s += BASIS[v * 8 + y] * tmp[y * 8 + u];
          const k = v * 8 + u;
          co[k] = Math.round(s / Q[k]) * Q[k];
        }
      // Inverse DCT (columns, then rows).
      for (let y = 0; y < 8; y++)
        for (let u = 0; u < 8; u++) {
          let s = 0;
          for (let v = 0; v < 8; v++) s += BASIS[v * 8 + y] * co[v * 8 + u];
          tmp[y * 8 + u] = s;
        }
      for (let y = 0; y < 8 && by + y < height; y++) {
        const row = (by + y) * width;
        for (let x = 0; x < 8 && bx + x < width; x++) {
          let s = 128;
          for (let u = 0; u < 8; u++) s += BASIS[u * 8 + x] * tmp[y * 8 + u];
          gray[row + bx + x] = s < 0 ? 0 : s > 255 ? 255 : s + 0.5;
        }
      }
    }
  }
  return gray;
}
