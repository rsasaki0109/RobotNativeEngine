// Converts an RNE Gaussian-splat environment (.rne.splat.toml and its 3DGS
// .ply: position, DC colour, opacity, log scale, rotation) into the
// simulator's .splat: 32 bytes per gaussian (position f32 x3, linear scale
// f32 x3, RGBA u8 x4, rotation u8 x4 as (w, x, y, z) * 128 + 128), in the
// simulator's z-up world (the manifest's transform applied, then RNE's
// y-up turned to z-up), the most visible gaussians first.
//
//   node web/vio_sim/tools/make_splat.mjs MANIFEST.rne.splat.toml OUT.splat
//     [--max N] [--yaw DEG] [--shift X,Y,Z]
//
// --yaw turns the scene about the vertical and --shift moves it after that
// (simulator metres), to line a room up with the axes the camera paths use.
import { readFile, writeFile } from "node:fs/promises";
import { dirname, join } from "node:path";

const [manifestPath, outPath, ...rest] = process.argv.slice(2);
if (!manifestPath || !outPath) {
  console.error("usage: make_splat.mjs MANIFEST.rne.splat.toml OUT.splat [--max N]");
  process.exit(2);
}
const maxAt = rest.indexOf("--max");
const maxCount = maxAt >= 0 ? +rest[maxAt + 1] : Infinity;
const yawAt = rest.indexOf("--yaw"), shiftAt = rest.indexOf("--shift");
const yaw = yawAt >= 0 ? (+rest[yawAt + 1] * Math.PI) / 180 : 0;
const shift = shiftAt >= 0 ? rest[shiftAt + 1].split(",").map(Number) : [0, 0, 0];

// The few manifest keys used here: plain `key = value` lines.
const manifest = {};
for (const line of (await readFile(manifestPath, "utf8")).split("\n")) {
  const m = line.match(/^\s*([a-z_]+)\s*=\s*(.+?)\s*$/);
  if (m) manifest[m[1]] = JSON.parse(m[2]);
}
const t = manifest.translation_m ?? [0, 0, 0];
const scale = manifest.scale ?? 1;
const [qx, qy, qz, qw] = manifest.rotation_xyzw ?? (() => {
  const a = (manifest.rotation_y_rad ?? 0) / 2;
  return [0, Math.sin(a), 0, Math.cos(a)];
})();

const ply = await readFile(join(dirname(manifestPath), manifest.ply_path));
const end = ply.indexOf("end_header\n") + "end_header\n".length;
const header = ply.subarray(0, end).toString("latin1").split("\n");
if (!header.some((l) => l.startsWith("format binary_little_endian"))) throw new Error("need a binary little-endian PLY");
const n = +header.find((l) => l.startsWith("element vertex")).split(" ")[2];
const props = header.filter((l) => l.startsWith("property float")).map((l) => l.split(" ")[2]);
if (header.some((l) => l.startsWith("property") && !l.startsWith("property float"))) throw new Error("need float properties only");
const stride = props.length;
const col = (name) => {
  const i = props.indexOf(name);
  if (i < 0) throw new Error(`no ${name} in the PLY`);
  return i;
};
const [X, Y, Z, D0, D1, D2, OP, S0, S1, S2, R0, R1, R2, R3] =
  ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"].map(col);
const f = new Float32Array(ply.buffer.slice(ply.byteOffset + end, ply.byteOffset + end + n * stride * 4));

// Quaternion helpers, (w, x, y, z).
const qmul = (a, b) => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];
const qrot = (q, v) => {
  const p = qmul(qmul(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]);
  return [p[1], p[2], p[3]];
};
// Manifest rotation (source to RNE y-up), then y-up to z-up: +90 degrees
// about x, so (x, y, z) -> (x, -z, y).
const toYup = [qw, qx, qy, qz];
const toZup = [Math.SQRT1_2, Math.SQRT1_2, 0, 0];
const turn = [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)];
const world = qmul(turn, qmul(toZup, toYup));

const SH_C0 = 0.28209479177387814;
const sigmoid = (v) => 1 / (1 + Math.exp(-v));
const u8 = (v) => Math.max(0, Math.min(255, Math.round(v)));
const order = [];
for (let i = 0; i < n; i++) {
  const o = f.subarray(i * stride, (i + 1) * stride);
  const a = sigmoid(o[OP]);
  if (a < 1 / 255) continue;
  // Visibility: opacity times the gaussian's area, roughly.
  const s = [Math.exp(o[S0]), Math.exp(o[S1]), Math.exp(o[S2])].sort((p, q) => q - p);
  order.push([i, a * s[0] * s[1]]);
}
order.sort((p, q) => q[1] - p[1]);
const count = Math.min(order.length, maxCount);
const out = Buffer.alloc(count * 32);
const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
for (let k = 0; k < count; k++) {
  const o = f.subarray(order[k][0] * stride, (order[k][0] + 1) * stride);
  const yup = qrot(toYup, [o[X], o[Y], o[Z]]).map((v, j) => (v + t[j]) * scale);
  const c = Math.cos(yaw), sn = Math.sin(yaw);
  const zup = [yup[0], -yup[2], yup[1]];
  const p = [c * zup[0] - sn * zup[1] + shift[0], sn * zup[0] + c * zup[1] + shift[1], zup[2] + shift[2]];
  for (let j = 0; j < 3; j++) { lo[j] = Math.min(lo[j], p[j]); hi[j] = Math.max(hi[j], p[j]); }
  let q = [o[R0], o[R1], o[R2], o[R3]];
  const ql = Math.hypot(...q) || 1;
  q = qmul(world, q.map((v) => v / ql));
  if (q[0] < 0) q = q.map((v) => -v);
  const b = k * 32;
  out.writeFloatLE(p[0], b); out.writeFloatLE(p[1], b + 4); out.writeFloatLE(p[2], b + 8);
  out.writeFloatLE(Math.exp(o[S0]) * scale, b + 12);
  out.writeFloatLE(Math.exp(o[S1]) * scale, b + 16);
  out.writeFloatLE(Math.exp(o[S2]) * scale, b + 20);
  out[b + 24] = u8((0.5 + SH_C0 * o[D0]) * 255);
  out[b + 25] = u8((0.5 + SH_C0 * o[D1]) * 255);
  out[b + 26] = u8((0.5 + SH_C0 * o[D2]) * 255);
  out[b + 27] = u8(sigmoid(o[OP]) * 255);
  for (let j = 0; j < 4; j++) out[b + 28 + j] = u8(q[j] * 128 + 128);
}
await writeFile(outPath, out);
console.log(`${manifest.environment_id ?? manifestPath}: ${count} of ${n} gaussians, ${(out.length / 1e6).toFixed(1)} MB, ` +
  `bounds ${lo.map((v) => v.toFixed(2))} .. ${hi.map((v) => v.toFixed(2))}`);
