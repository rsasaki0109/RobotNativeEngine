// A minimal glTF 2.0 binary (.glb) reader and writer for the simulator's world models: triangles and
// materials only, no textures, skins or animation. The page, the worker and the node tests share it.
//
// readGlb(arrayBuffer) walks the default scene's node hierarchy (translation, rotation, scale or
// matrix), takes every TRIANGLES primitive's POSITION (float32) and indices (u8, u16, u32, or none),
// and returns the triangles in the simulator's z-up frame: glTF is +Y up, so (x, y, z) becomes
// (x, -z, y). One material entry per glTF material (plus a default one for primitives without), for
// the LiDAR:
//
//   reflectivity          material.extras.lidar.reflectivity, else from the base colour's luminance
//   roughness             extras.lidar.roughness, else pbrMetallicRoughness.roughnessFactor (1)
//   transmissivity        extras.lidar.transmissivity, else 0.9 when alphaMode is BLEND with base
//                         alpha under 0.5 (glass), else 0
//   retroreflective_gain  extras.lidar.retroreflective_gain, else 1
//
// writeGlb({ positions (z-up), indices, materials, materialTable }) makes a GLB of one mesh, one
// primitive per material: tools/scene_to_glb.mjs and the tests use it.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimGltf = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const GLB_MAGIC = 0x46546c67;  // 'glTF'
  const CHUNK_JSON = 0x4e4f534a;
  const CHUNK_BIN = 0x004e4942;
  const COMPONENTS = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4, MAT4: 16 };
  const BYTES = { 5121: 1, 5123: 2, 5125: 4, 5126: 4 };
  const MAX_TRIANGLES = 2000000;

  const clamp01 = (v) => Math.min(1, Math.max(0, v));
  const finite = (v, fallback) => (typeof v === 'number' && Number.isFinite(v) ? v : fallback);

  /** The LiDAR material of a glTF material (see the header). */
  function lidarMaterial(m, index) {
    const pbr = m.pbrMetallicRoughness || {};
    const base = Array.isArray(pbr.baseColorFactor) ? pbr.baseColorFactor : [1, 1, 1, 1];
    const lidar = (m.extras && m.extras.lidar) || {};
    // Linear-light luminance, kept in [0.05, 0.95]: nothing in a building is a perfect absorber.
    const luminance = 0.2126 * base[0] + 0.7152 * base[1] + 0.0722 * base[2];
    const glass = m.alphaMode === 'BLEND' && finite(base[3], 1) < 0.5;
    return {
      name: typeof m.name === 'string' && m.name ? m.name : `material${index}`,
      reflectivity: clamp01(finite(lidar.reflectivity, 0.05 + 0.9 * clamp01(luminance))),
      roughness: clamp01(finite(lidar.roughness, finite(pbr.roughnessFactor, 1))),
      transmissivity: clamp01(finite(lidar.transmissivity, glass ? 0.9 : 0)),
      retroreflective_gain: Math.max(0, finite(lidar.retroreflective_gain, 1)),
      color: [clamp01(finite(base[0], 1)), clamp01(finite(base[1], 1)), clamp01(finite(base[2], 1)), clamp01(finite(base[3], 1))],
    };
  }

  // 4x4 column-major matrices, as glTF stores them.
  function multiply(a, b) {
    const out = new Array(16);
    for (let c = 0; c < 4; c++) {
      for (let r = 0; r < 4; r++) {
        let s = 0;
        for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
        out[c * 4 + r] = s;
      }
    }
    return out;
  }

  function localMatrix(node) {
    if (Array.isArray(node.matrix) && node.matrix.length === 16) return node.matrix.slice();
    const [tx, ty, tz] = node.translation || [0, 0, 0];
    const [x, y, z, w] = node.rotation || [0, 0, 0, 1];
    const [sx, sy, sz] = node.scale || [1, 1, 1];
    const xx = x * x, yy = y * y, zz = z * z, xy = x * y, xz = x * z, yz = y * z, wx = w * x, wy = w * y, wz = w * z;
    return [
      (1 - 2 * (yy + zz)) * sx, 2 * (xy + wz) * sx, 2 * (xz - wy) * sx, 0,
      2 * (xy - wz) * sy, (1 - 2 * (xx + zz)) * sy, 2 * (yz + wx) * sy, 0,
      2 * (xz + wy) * sz, 2 * (yz - wx) * sz, (1 - 2 * (xx + yy)) * sz, 0,
      tx, ty, tz, 1,
    ];
  }

  function readChunks(buffer) {
    const view = new DataView(buffer);
    if (buffer.byteLength < 20 || view.getUint32(0, true) !== GLB_MAGIC) throw new Error('not a GLB file (glTF binary)');
    if (view.getUint32(4, true) !== 2) throw new Error(`glTF version ${view.getUint32(4, true)}: only 2 is read`);
    const length = Math.min(view.getUint32(8, true), buffer.byteLength);
    let json = null;
    let bin = null;
    for (let at = 12; at + 8 <= length;) {
      const size = view.getUint32(at, true);
      const type = view.getUint32(at + 4, true);
      if (at + 8 + size > length) throw new Error('GLB: a chunk runs past the end of the file');
      if (type === CHUNK_JSON && !json) json = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, at + 8, size)));
      else if (type === CHUNK_BIN && !bin) bin = new Uint8Array(buffer, at + 8, size);
      at += 8 + size + ((4 - (size % 4)) % 4);
    }
    if (!json) throw new Error('GLB: no JSON chunk');
    return { json, bin };
  }

  /** An accessor's values as numbers (normalized integers are not used for these attributes). */
  function accessorValues(json, bin, index, wantType) {
    const acc = json.accessors && json.accessors[index];
    if (!acc) throw new Error(`glTF: accessor ${index} is missing`);
    if (wantType && acc.type !== wantType) throw new Error(`glTF: accessor ${index} is ${acc.type}, not ${wantType}`);
    if (acc.sparse) throw new Error('glTF: sparse accessors are not read');
    const components = COMPONENTS[acc.type];
    const size = BYTES[acc.componentType];
    if (!components || !size) throw new Error(`glTF: accessor ${index} has component type ${acc.componentType}`);
    const out = acc.componentType === 5126 ? new Float32Array(acc.count * components) : new Uint32Array(acc.count * components);
    if (acc.bufferView === undefined) return out;  // all zeros, per the spec
    const bv = json.bufferViews[acc.bufferView];
    if (!bv || (bv.buffer || 0) !== 0 || !bin) throw new Error('glTF: only the GLB\'s own binary chunk is read (no external .bin files)');
    const stride = bv.byteStride || components * size;
    const start = (bv.byteOffset || 0) + (acc.byteOffset || 0);
    if (acc.count > 0 && start + stride * (acc.count - 1) + components * size > (bv.byteOffset || 0) + bv.byteLength) {
      throw new Error(`glTF: accessor ${index} runs past its buffer view`);
    }
    const view = new DataView(bin.buffer, bin.byteOffset, bin.byteLength);
    for (let i = 0; i < acc.count; i++) {
      for (let c = 0; c < components; c++) {
        const at = start + i * stride + c * size;
        let v;
        if (acc.componentType === 5126) v = view.getFloat32(at, true);
        else if (acc.componentType === 5125) v = view.getUint32(at, true);
        else if (acc.componentType === 5123) v = view.getUint16(at, true);
        else v = view.getUint8(at);
        out[i * components + c] = v;
      }
    }
    return out;
  }

  /**
   * The triangles of a GLB, z-up: { positions: Float32Array, indices: Uint32Array, materials:
   * Uint16Array (per triangle), materialTable: [{ name, reflectivity, roughness, transmissivity,
   * retroreflective_gain, color }], triangles, bounds: [xmin, ymin, zmin, xmax, ymax, zmax] }.
   */
  function readGlb(buffer) {
    const { json, bin } = readChunks(buffer);
    const gltfMaterials = json.materials || [];
    const materialTable = gltfMaterials.map(lidarMaterial);
    const defaultMaterial = materialTable.length;
    let usesDefault = false;
    const positions = [];
    const indices = [];
    const materials = [];
    let triangles = 0;
    const addPrimitive = (prim, world) => {
      const mode = prim.mode === undefined ? 4 : prim.mode;
      if (mode !== 4 || !prim.attributes || prim.attributes.POSITION === undefined) return;
      const local = accessorValues(json, bin, prim.attributes.POSITION, 'VEC3');
      const vertices = local.length / 3;
      const idx = prim.indices === undefined ? null : accessorValues(json, bin, prim.indices, 'SCALAR');
      const count = idx ? idx.length : vertices;
      if (count % 3 !== 0) throw new Error('glTF: a TRIANGLES primitive\'s index count is not a multiple of 3');
      triangles += count / 3;
      if (triangles > MAX_TRIANGLES) throw new Error(`glTF: more than ${MAX_TRIANGLES} triangles`);
      const base = positions.length / 3;
      for (let i = 0; i < vertices; i++) {
        const x = local[3 * i], y = local[3 * i + 1], z = local[3 * i + 2];
        const wx = world[0] * x + world[4] * y + world[8] * z + world[12];
        const wy = world[1] * x + world[5] * y + world[9] * z + world[13];
        const wz = world[2] * x + world[6] * y + world[10] * z + world[14];
        positions.push(wx, -wz, wy);  // glTF +Y up to z-up
      }
      let material = prim.material;
      if (material === undefined || material >= materialTable.length) {
        material = defaultMaterial;
        usesDefault = true;
      }
      for (let i = 0; i < count; i++) {
        const v = idx ? idx[i] : i;
        if (v >= vertices) throw new Error(`glTF: index ${v} is past the primitive's ${vertices} vertices`);
        indices.push(base + v);
      }
      for (let t = 0; t < count / 3; t++) materials.push(material);
    };
    const visit = (nodeIndex, parent, depth) => {
      const node = json.nodes && json.nodes[nodeIndex];
      if (!node || depth > 64) return;
      const world = multiply(parent, localMatrix(node));
      if (node.mesh !== undefined) {
        const mesh = json.meshes && json.meshes[node.mesh];
        for (const prim of (mesh && mesh.primitives) || []) addPrimitive(prim, world);
      }
      for (const child of node.children || []) visit(child, world, depth + 1);
    };
    const identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
    const scenes = json.scenes || [];
    const sceneIndex = json.scene || 0;
    if (scenes[sceneIndex]) {
      for (const n of scenes[sceneIndex].nodes || []) visit(n, identity, 0);
    } else {
      // No scene: every root node.
      const children = new Set((json.nodes || []).flatMap((n) => n.children || []));
      (json.nodes || []).forEach((_, i) => { if (!children.has(i)) visit(i, identity, 0); });
    }
    if (usesDefault) materialTable.push(lidarMaterial({ name: 'default' }, defaultMaterial));
    if (materialTable.length > 65535) throw new Error('glTF: more than 65535 materials');
    const bounds = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
    for (let i = 0; i < positions.length; i += 3) {
      for (let k = 0; k < 3; k++) {
        bounds[k] = Math.min(bounds[k], positions[i + k]);
        bounds[k + 3] = Math.max(bounds[k + 3], positions[i + k]);
      }
    }
    return {
      positions: Float32Array.from(positions),
      indices: Uint32Array.from(indices),
      materials: Uint16Array.from(materials),
      materialTable,
      triangles,
      bounds,
    };
  }

  /** A GLB of one mesh, one primitive per material, from z-up triangles (see the header). */
  function writeGlb({ positions, indices, materials, materialTable }) {
    const table = materialTable && materialTable.length ? materialTable : [{ name: 'default', reflectivity: 0.5 }];
    const groups = table.map(() => []);
    for (let t = 0; t < indices.length / 3; t++) {
      const m = materials && materials.length ? materials[t] : 0;
      groups[m].push(indices[3 * t], indices[3 * t + 1], indices[3 * t + 2]);
    }
    const vertices = positions.length / 3;
    const yUp = new Float32Array(positions.length);
    const min = [Infinity, Infinity, Infinity];
    const max = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < vertices; i++) {
      const p = [positions[3 * i], positions[3 * i + 2], -positions[3 * i + 1]];
      for (let k = 0; k < 3; k++) {
        yUp[3 * i + k] = p[k];
        min[k] = Math.min(min[k], yUp[3 * i + k]);
        max[k] = Math.max(max[k], yUp[3 * i + k]);
      }
    }
    const parts = [new Uint8Array(yUp.buffer)];
    let offset = yUp.byteLength;
    const bufferViews = [{ buffer: 0, byteOffset: 0, byteLength: yUp.byteLength, target: 34962 }];
    const accessors = [{ bufferView: 0, componentType: 5126, count: vertices, type: 'VEC3', min, max }];
    const primitives = [];
    groups.forEach((g, m) => {
      if (!g.length) return;
      const data = Uint32Array.from(g);
      bufferViews.push({ buffer: 0, byteOffset: offset, byteLength: data.byteLength, target: 34963 });
      accessors.push({ bufferView: bufferViews.length - 1, componentType: 5125, count: data.length, type: 'SCALAR' });
      primitives.push({ attributes: { POSITION: 0 }, indices: accessors.length - 1, material: m, mode: 4 });
      parts.push(new Uint8Array(data.buffer));
      offset += data.byteLength;
    });
    const gltfMaterials = table.map((m) => {
      const c = m.color || [m.reflectivity ?? 0.5, m.reflectivity ?? 0.5, m.reflectivity ?? 0.5, 1];
      const lidar = {};
      for (const k of ['reflectivity', 'roughness', 'transmissivity', 'retroreflective_gain']) {
        if (m[k] !== undefined) lidar[k] = m[k];
      }
      return {
        name: m.name,
        pbrMetallicRoughness: { baseColorFactor: c, metallicFactor: 0, roughnessFactor: m.roughness ?? 0.8 },
        ...(m.emissive && { emissiveFactor: m.emissive }),
        extras: { lidar },
      };
    });
    const json = {
      asset: { version: '2.0', generator: 'RNE lidar_sim gltf.js' },
      scene: 0,
      scenes: [{ nodes: [0] }],
      nodes: [{ mesh: 0, name: 'world' }],
      meshes: [{ name: 'world', primitives }],
      materials: gltfMaterials,
      accessors,
      bufferViews,
      buffers: [{ byteLength: offset }],
    };
    const jsonBytes = new TextEncoder().encode(JSON.stringify(json));
    const jsonPad = (4 - (jsonBytes.length % 4)) % 4;
    const binPad = (4 - (offset % 4)) % 4;
    const total = 12 + 8 + jsonBytes.length + jsonPad + 8 + offset + binPad;
    const out = new Uint8Array(total);
    const view = new DataView(out.buffer);
    view.setUint32(0, GLB_MAGIC, true);
    view.setUint32(4, 2, true);
    view.setUint32(8, total, true);
    view.setUint32(12, jsonBytes.length + jsonPad, true);
    view.setUint32(16, CHUNK_JSON, true);
    out.set(jsonBytes, 20);
    out.fill(0x20, 20 + jsonBytes.length, 20 + jsonBytes.length + jsonPad);
    let at = 20 + jsonBytes.length + jsonPad;
    view.setUint32(at, offset + binPad, true);
    view.setUint32(at + 4, CHUNK_BIN, true);
    at += 8;
    for (const p of parts) {
      out.set(p, at);
      at += p.byteLength;
    }
    return out.buffer;
  }

  // A box's faces, outward, by corner: bit 0 is +x, bit 1 +y, bit 2 +z.
  const BOX_FACES = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];

  /** A simulation (sensor crate's LidarSim) of a scene's own primitives, its ramps as a mesh. */
  function sceneSim(LidarSim, scene, sceneJson, options) {
    if (!scene.ramps?.length) return new LidarSim(sceneJson, options);
    const m = triangulateScene({ ramps: scene.ramps });
    return LidarSim.withMesh(sceneJson, options, m.positions, m.indices, m.materials,
      JSON.stringify(m.materialTable.map(({ color, ...lidar }) => lidar)));
  }

  /** A scene's boxes, cylinders and ramps (scenes.js) as z-up triangles, one material per `kind`. */
  function triangulateScene(scene, { segments = 24, reflectivity = {} } = {}) {
    const positions = [];
    const indices = [];
    const materials = [];
    const table = [];
    const kinds = new Map();
    const materialOf = (kind) => {
      const name = kind || 'default';
      if (!kinds.has(name)) {
        kinds.set(name, table.length);
        const r = reflectivity[name] ?? 0.5;
        table.push({ name, reflectivity: r, roughness: 0.8, color: [r, r, r, 1] });
      }
      return kinds.get(name);
    };
    const quad = (v, m) => {
      const base = positions.length / 3;
      for (const p of v) positions.push(p[0], p[1], p[2]);
      indices.push(base, base + 1, base + 2, base, base + 2, base + 3);
      materials.push(m, m);
    };
    for (const b of scene.boxes || []) {
      const m = materialOf(b.kind);
      const c = Math.cos(b.yaw_rad || 0);
      const s = Math.sin(b.yaw_rad || 0);
      const h = [b.size[0] / 2, b.size[1] / 2, b.size[2] / 2];
      const corner = (i) => {
        const x = i & 1 ? h[0] : -h[0];
        const y = i & 2 ? h[1] : -h[1];
        const z = i & 4 ? h[2] : -h[2];
        return [b.center[0] + c * x - s * y, b.center[1] + s * x + c * y, b.center[2] + z];
      };
      for (const f of BOX_FACES) quad(f.map(corner), m);
    }
    for (const cyl of scene.cylinders || []) {
      const m = materialOf(cyl.kind);
      const at = (k, z) => {
        const a = (2 * Math.PI * k) / segments;
        return [cyl.center[0] + cyl.radius_m * Math.cos(a), cyl.center[1] + cyl.radius_m * Math.sin(a), z];
      };
      const [z0, z1] = cyl.z_m;
      for (let k = 0; k < segments; k++) {
        quad([at(k, z0), at(k + 1, z0), at(k + 1, z1), at(k, z1)], m);
        const base = positions.length / 3;
        for (const p of [[cyl.center[0], cyl.center[1], z1], at(k, z1), at(k + 1, z1)]) positions.push(...p);
        indices.push(base, base + 1, base + 2);
        materials.push(m);
      }
    }
    for (const r of scene.ramps || []) {
      const m = materialOf(r.kind);
      const corner = (i) => [r.x[i & 1], r.y[(i >> 1) & 1], r.top[i & 1] - (i & 4 ? 0 : r.thickness_m)];
      for (const f of BOX_FACES) quad(f.map(corner), m);
    }
    return {
      positions: Float32Array.from(positions),
      indices: Uint32Array.from(indices),
      materials: Uint16Array.from(materials),
      materialTable: table,
    };
  }

  return { readGlb, writeGlb, triangulateScene, sceneSim, lidarMaterial };
});
