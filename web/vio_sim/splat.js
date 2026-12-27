// A 3D Gaussian Splatting renderer for the simulated camera (WebGL2): the
// same interface and pixel conventions as SceneRenderer, for scenes that
// are a captured splat (the .splat from tools/make_splat.mjs) instead of
// built geometry. Each gaussian is projected through the pinhole intrinsics
// (its 3D covariance through the projection's Jacobian, EWA splatting),
// drawn as a quad and blended back to front after a depth sort on the CPU.
// Lighting is baked into a capture, so the lights only scale its brightness.

import { mat } from "./world.js";

const TEX_WIDTH = 2048; // texels per row; two per gaussian

const VS = `#version 300 es
precision highp float;
precision highp int;
uniform highp usampler2D u_data;
uniform mat3 u_R;   // camera from world
uniform vec3 u_t;
uniform vec4 u_k;   // fx, fy, cx, cy
uniform vec2 u_size;
in vec2 a_corner;   // (+-2, +-2)
in uint a_index;
out vec4 v_col;
out vec2 v_pos;
void main() {
  uint i = a_index * 2u;
  ivec2 at = ivec2(int(i % ${TEX_WIDTH}u), int(i / ${TEX_WIDTH}u));
  uvec4 t0 = texelFetch(u_data, at, 0);
  uvec4 t1 = texelFetch(u_data, at + ivec2(1, 0), 0);
  vec3 c = u_R * uintBitsToFloat(t0.xyz) + u_t;
  if (c.z < 0.05) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }
  vec2 a = unpackHalf2x16(t1.x), b = unpackHalf2x16(t1.y), d = unpackHalf2x16(t1.z);
  mat3 V = mat3(a.x, a.y, b.x, a.y, b.y, d.x, b.x, d.x, d.y) * 0.25;
  float iz = 1.0 / c.z;
  mat3 J = mat3(u_k.x * iz, 0.0, 0.0, 0.0, u_k.y * iz, 0.0, -u_k.x * c.x * iz * iz, -u_k.y * c.y * iz * iz, 0.0);
  mat3 T = J * u_R;
  mat3 S = T * V * transpose(T);
  // 0.3 px^2 low-pass, as in 3DGS.
  float s00 = S[0][0] + 0.3, s11 = S[1][1] + 0.3, s01 = S[0][1];
  float mid = 0.5 * (s00 + s11), r = length(vec2(0.5 * (s00 - s11), s01));
  float l1 = mid + r, l2 = max(mid - r, 0.1);
  vec2 dir = (abs(s01) > 1e-9 || l1 != s00) ? normalize(vec2(s01, l1 - s00)) : vec2(1.0, 0.0);
  vec2 ax1 = min(sqrt(2.0 * l1), 2048.0) * dir;
  vec2 ax2 = min(sqrt(2.0 * l2), 2048.0) * vec2(dir.y, -dir.x);
  vec2 uv = vec2(u_k.x * c.x * iz + u_k.z, u_k.y * c.y * iz + u_k.w) + a_corner.x * ax1 + a_corner.y * ax2;
  // Pixel (u, v) centres at integers, row v = 0 first in readPixels' order.
  gl_Position = vec4(2.0 * (uv + 0.5) / u_size - 1.0, 0.0, 1.0);
  v_col = vec4(t0.w & 255u, (t0.w >> 8) & 255u, (t0.w >> 16) & 255u, t0.w >> 24) / 255.0;
  v_pos = a_corner;
}`;

const FS = `#version 300 es
precision highp float;
uniform float u_gain;
in vec4 v_col;
in vec2 v_pos;
out vec4 o;
void main() {
  float e = -dot(v_pos, v_pos);
  if (e < -4.0) discard;
  float a = exp(e) * v_col.a;
  if (a < 1.0 / 255.0) discard;
  o = vec4(v_col.rgb * u_gain * a, a);
}`;

/** Float to IEEE half bits. */
const f32 = new Float32Array(1), u32 = new Uint32Array(f32.buffer);
function half(v) {
  f32[0] = v;
  const x = u32[0], sign = (x >>> 16) & 0x8000;
  let e = ((x >>> 23) & 0xff) - 127 + 15;
  const m = x & 0x7fffff;
  if (e >= 31) return sign | 0x7c00;
  if (e <= 0) {
    if (e < -10) return sign;
    return sign | ((m | 0x800000) >>> (14 - e));
  }
  return sign | (e << 10) | (m >>> 13);
}

/** Parses a .splat (32 bytes per gaussian: position f32 x3, scale f32 x3,
 * RGBA u8 x4, rotation u8 x4 as (w, x, y, z)) into positions, colours and
 * the texture the shader reads. */
export function parseSplat(buffer, maxCount = Infinity) {
  const n = Math.min(Math.floor(buffer.byteLength / 32), maxCount);
  const f = new Float32Array(buffer, 0, n * 8);
  const u = new Uint8Array(buffer, 0, n * 32);
  const rows = Math.ceil((2 * n) / TEX_WIDTH);
  const data = new Uint32Array(TEX_WIDTH * rows * 4);
  const fbits = new Uint32Array(buffer, 0, n * 8);
  const pos = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) {
    const x = f[8 * i], y = f[8 * i + 1], z = f[8 * i + 2];
    pos[3 * i] = x; pos[3 * i + 1] = y; pos[3 * i + 2] = z;
    const sx = f[8 * i + 3], sy = f[8 * i + 4], sz = f[8 * i + 5];
    let qw = (u[32 * i + 28] - 128) / 128, qx = (u[32 * i + 29] - 128) / 128, qy = (u[32 * i + 30] - 128) / 128, qz = (u[32 * i + 31] - 128) / 128;
    const ql = Math.hypot(qw, qx, qy, qz) || 1;
    qw /= ql; qx /= ql; qy /= ql; qz /= ql;
    // M = R S; covariance = M M^T.
    const R = [
      1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy),
      2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx),
      2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy),
    ];
    const M = [R[0] * sx, R[1] * sy, R[2] * sz, R[3] * sx, R[4] * sy, R[5] * sz, R[6] * sx, R[7] * sy, R[8] * sz];
    const c00 = M[0] * M[0] + M[1] * M[1] + M[2] * M[2];
    const c01 = M[0] * M[3] + M[1] * M[4] + M[2] * M[5];
    const c02 = M[0] * M[6] + M[1] * M[7] + M[2] * M[8];
    const c11 = M[3] * M[3] + M[4] * M[4] + M[5] * M[5];
    const c12 = M[3] * M[6] + M[4] * M[7] + M[5] * M[8];
    const c22 = M[6] * M[6] + M[7] * M[7] + M[8] * M[8];
    const o = 8 * i;
    data[o] = fbits[8 * i];
    data[o + 1] = fbits[8 * i + 1];
    data[o + 2] = fbits[8 * i + 2];
    data[o + 3] = u[32 * i + 24] | (u[32 * i + 25] << 8) | (u[32 * i + 26] << 16) | (u[32 * i + 27] << 24);
    data[o + 4] = half(4 * c00) | (half(4 * c01) << 16);
    data[o + 5] = half(4 * c02) | (half(4 * c11) << 16);
    data[o + 6] = half(4 * c12) | (half(4 * c22) << 16);
  }
  const rgba = new Uint8Array(n * 4);
  for (let i = 0; i < n; i++) rgba.set(u.subarray(32 * i + 24, 32 * i + 28), 4 * i);
  return { count: n, pos, rgba, data, rows };
}

export class SplatRenderer {
  /** `width` x `height` pinhole buffer with intrinsics `k`; `splat` from
   * parseSplat. */
  constructor(width, height, k, scene, splat) {
    this.width = width;
    this.height = height;
    this.k = k;
    this.scene = scene;
    this.splat = splat;
    this.outlines = [];
    const canvas = document.createElement("canvas");
    canvas.width = width;
    canvas.height = height;
    const gl = canvas.getContext("webgl2", { antialias: false, premultipliedAlpha: true, preserveDrawingBuffer: false });
    if (!gl) throw new Error("this browser has no WebGL2");
    this.gl = gl;
    const prog = gl.createProgram();
    for (const [type, src] of [[gl.VERTEX_SHADER, VS], [gl.FRAGMENT_SHADER, FS]]) {
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      gl.attachShader(prog, s);
    }
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog));
    this.prog = prog;
    gl.useProgram(prog);
    this.u = Object.fromEntries(["u_data", "u_R", "u_t", "u_k", "u_size", "u_gain"].map((n) => [n, gl.getUniformLocation(prog, n)]));

    const tex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA32UI, TEX_WIDTH, splat.rows, 0, gl.RGBA_INTEGER, gl.UNSIGNED_INT, splat.data);
    this.tex = tex;

    this.vao = gl.createVertexArray();
    gl.bindVertexArray(this.vao);
    const corners = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, corners);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-2, -2, 2, -2, -2, 2, 2, 2]), gl.STATIC_DRAW);
    const ac = gl.getAttribLocation(prog, "a_corner");
    gl.enableVertexAttribArray(ac);
    gl.vertexAttribPointer(ac, 2, gl.FLOAT, false, 0, 0);
    this.indexBuf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, this.indexBuf);
    gl.bufferData(gl.ARRAY_BUFFER, splat.count * 4, gl.DYNAMIC_DRAW);
    const ai = gl.getAttribLocation(prog, "a_index");
    gl.enableVertexAttribArray(ai);
    gl.vertexAttribIPointer(ai, 1, gl.UNSIGNED_INT, 0, 0);
    gl.vertexAttribDivisor(ai, 1);
    gl.bindVertexArray(null);

    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.CULL_FACE);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    gl.viewport(0, 0, width, height);
    this.rgba = new Uint8Array(width * height * 4);
    this.order = new Uint32Array(splat.count);
    this.depth = new Float32Array(splat.count);
    this.counts = new Uint32Array(65536);
    this.keys = new Uint16Array(splat.count);
  }

  /** Back-to-front order for a camera at `p` looking along `fwd`: a 16-bit
   * counting sort of depth; gaussians behind the camera go first (the
   * shader drops them). Returns how many are in front. */
  sort(p, fwd) {
    const { pos, count } = this.splat;
    const d = this.depth;
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < count; i++) {
      const z = (pos[3 * i] - p[0]) * fwd[0] + (pos[3 * i + 1] - p[1]) * fwd[1] + (pos[3 * i + 2] - p[2]) * fwd[2];
      d[i] = z;
      if (z > hi) hi = z;
      if (z < lo) lo = z;
    }
    const scale = hi > lo ? 65535 / (hi - lo) : 0;
    const c = this.counts, keys = this.keys;
    c.fill(0);
    for (let i = 0; i < count; i++) {
      const k = 65535 - Math.floor((d[i] - lo) * scale); // far first
      keys[i] = k;
      c[k]++;
    }
    for (let k = 0, s = 0; k < 65536; k++) {
      const v = c[k];
      c[k] = s;
      s += v;
    }
    for (let i = 0; i < count; i++) this.order[c[keys[i]]++] = i;
    return count;
  }

  /** As SceneRenderer.renderInto: draws the bands and adds the image into
   * `acc` with weight `w`. The order is sorted once, for the middle band. */
  renderInto(acc, bands, light, w) {
    const gl = this.gl, u = this.u;
    gl.useProgram(this.prog);
    const mid = bands[Math.floor(bands.length / 2)];
    this.sort(mid.p, [mid.R[2], mid.R[5], mid.R[8]]);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.indexBuf);
    gl.bufferSubData(gl.ARRAY_BUFFER, 0, this.order);
    gl.uniform4f(u.u_k, this.k.fx, this.k.fy, this.k.cx, this.k.cy);
    gl.uniform2f(u.u_size, this.width, this.height);
    gl.uniform1i(u.u_data, 0);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, this.tex);
    // Baked light: the lamps going off dims the capture.
    const dim = this.scene.sun ? light.daylight : 0.2 + 0.8 * light.lamps;
    gl.uniform1f(u.u_gain, light.gain * dim);
    const bg = (this.scene.background ?? 0.3) * light.gain * dim;
    gl.disable(gl.SCISSOR_TEST);
    gl.clearColor(bg, bg, bg, 1);
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.enable(gl.SCISSOR_TEST);
    gl.bindVertexArray(this.vao);
    for (const b of bands) {
      gl.scissor(0, b.y0, this.width, b.y1 - b.y0);
      // u_R is camera-from-world: R's rows given column-major is R^T.
      gl.uniformMatrix3fv(u.u_R, false, new Float32Array(b.R));
      const t = mat.apply(mat.t(b.R), b.p).map((v) => -v);
      gl.uniform3f(u.u_t, t[0], t[1], t[2]);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, this.splat.count);
    }
    gl.bindVertexArray(null);
    gl.readPixels(0, 0, this.width, this.height, gl.RGBA, gl.UNSIGNED_BYTE, this.rgba);
    const px = this.rgba;
    for (let i = 0, j = 0; i < acc.length; i += 3, j += 4) {
      acc[i] += w * px[j];
      acc[i + 1] += w * px[j + 1];
      acc[i + 2] += w * px[j + 2];
    }
  }

  dispose() {
    this.gl.getExtension("WEBGL_lose_context")?.loseContext();
  }
}
