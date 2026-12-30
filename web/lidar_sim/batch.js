// Fewer draw calls for the same picture: a model's many small meshes, put together by material.
// Every mesh costs the browser a call per frame, whatever its size, and the models have up to
// 1700. Only drawing: the LiDAR sees the model file as it is (gltf.js).
import { BufferAttribute, BufferGeometry, Mesh } from './vendor/three.js';

const ATTRIBUTES = { position: 3, normal: 3, uv: 2, color: 3 };

/** Whether an object can be put together with others: see-through ones are drawn in order. */
function plain(o) {
  return o.isMesh && !o.children.length && !o.isSkinnedMesh && !o.isInstancedMesh && !Array.isArray(o.material) && !o.material.transparent
    && o.geometry.attributes.normal && !Object.keys(o.geometry.morphAttributes).length;
}

/**
 * Replaces the visible, opaque meshes under `root` by one per material and square of `cell_m`
 * (near ones are drawn first and those out of view left out, so not one for the whole model).
 * Returns the number of meshes before and after.
 */
export function batch(root, cell_m = 40) {
  root.updateMatrixWorld(true);
  const toRoot = root.matrixWorld.clone().invert();
  const groups = new Map();
  let before = 0;
  root.traverseVisible((o) => {
    if (!o.isMesh) return;
    before += 1;
    if (!plain(o)) return;
    const matrix = toRoot.clone().multiply(o.matrixWorld);
    o.geometry.computeBoundingSphere();
    const at = o.geometry.boundingSphere.center.clone().applyMatrix4(matrix);
    const names = Object.keys(ATTRIBUTES).filter((a) => o.geometry.attributes[a]);
    // glTF is y up: the ground is x and z.
    const key = [o.material.uuid, o.castShadow, o.receiveShadow, names, Math.floor(at.x / cell_m), Math.floor(at.z / cell_m)].join(' ');
    if (!groups.has(key)) groups.set(key, { names, parts: [] });
    groups.get(key).parts.push({ o, matrix });
  });
  let after = before;
  for (const { names, parts } of groups.values()) {
    if (parts.length < 2) continue;
    const count = parts.reduce((n, { o }) => n + o.geometry.attributes.position.count, 0);
    const size = parts.reduce((n, { o }) => n + (o.geometry.index ?? o.geometry.attributes.position).count, 0);
    const data = Object.fromEntries(names.map((a) => [a, new Float32Array(count * ATTRIBUTES[a])]));
    const index = new Uint32Array(size);
    let vertex = 0;
    let corner = 0;
    for (const { o, matrix } of parts) {
      const g = o.geometry;
      const n = g.attributes.position.count;
      // Copies, as the geometry may be shared, and floats, as colours may be bytes.
      const part = new BufferGeometry();
      for (const a of names) {
        const from = g.attributes[a];
        const to = new BufferAttribute(new Float32Array(n * ATTRIBUTES[a]), ATTRIBUTES[a]);
        for (let i = 0; i < n; i++) {
          to.setX(i, from.getX(i));
          to.setY(i, from.getY(i));
          if (ATTRIBUTES[a] === 3) to.setZ(i, from.getZ(i));
        }
        part.setAttribute(a, to);
      }
      part.applyMatrix4(matrix);
      for (const a of names) data[a].set(part.attributes[a].array, vertex * ATTRIBUTES[a]);
      const corners = (g.index ?? g.attributes.position).count;
      const flip = matrix.determinant() < 0;  // mirrored: turn the triangles' order back
      for (let i = 0; i < corners; i++) {
        const j = flip ? i - (i % 3) + 2 - (i % 3) : i;
        index[corner + i] = vertex + (g.index ? g.index.getX(j) : j);
      }
      vertex += n;
      corner += corners;
    }
    const geometry = new BufferGeometry();
    for (const a of names) geometry.setAttribute(a, new BufferAttribute(data[a], ATTRIBUTES[a]));
    geometry.setIndex(new BufferAttribute(index, 1));
    const first = parts[0].o;
    const mesh = new Mesh(geometry, first.material);
    mesh.name = first.material.name;
    mesh.castShadow = first.castShadow;
    mesh.receiveShadow = first.receiveShadow;
    for (const { o } of parts) o.removeFromParent();
    root.add(mesh);
    after += 1 - parts.length;
  }
  return { before, after };
}
