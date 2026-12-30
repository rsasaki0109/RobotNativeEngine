// How the page draws the household things. Shapes and markings are computed here, no files: the
// sizes are those of the things' colliders, and the colours are where the robot's camera sees
// them (sim/src/look.rs).
import {
  BoxGeometry, BufferAttribute, BufferGeometry, CanvasTexture, Group, Mesh, MeshStandardMaterial, SRGBColorSpace,
} from './vendor/three.js';

const css = (rgb) => `#${rgb.toString(16).padStart(6, '0')}`;

// ---- Shapes -----------------------------------------------------------------------------------
/** A surface from `point(u, v)`, both from 0 to 1, in `nu` by `nv` steps; its texture is (u, v). */
export function sheet(nu, nv, point) {
  const at = [];
  const uv = [];
  const index = [];
  for (let j = 0; j <= nv; j++) {
    for (let i = 0; i <= nu; i++) {
      const p = point(i / nu, j / nv);
      at.push(p[0], p[1], p[2]);
      uv.push(p[3] ?? i / nu, p[4] ?? j / nv);
      if (i === nu || j === nv) continue;
      const k = j * (nu + 1) + i;
      index.push(k, k + 1, k + nu + 2, k, k + nu + 2, k + nu + 1);
    }
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(new Float32Array(at), 3));
  geometry.setAttribute('uv', new BufferAttribute(new Float32Array(uv), 2));
  geometry.setIndex(index);
  geometry.computeVertexNormals();
  // The first and the last column are the same line: no edge there.
  const normal = geometry.getAttribute('normal');
  for (let j = 0; j <= nv; j++) {
    const a = j * (nu + 1);
    const b = a + nu;
    if (Math.hypot(at[3 * a] - at[3 * b], at[3 * a + 1] - at[3 * b + 1], at[3 * a + 2] - at[3 * b + 2]) > 1e-6) continue;
    const sum = [normal.getX(a) + normal.getX(b), normal.getY(a) + normal.getY(b), normal.getZ(a) + normal.getZ(b)];
    const n = Math.hypot(...sum) || 1;
    for (const k of [a, b]) normal.setXYZ(k, sum[0] / n, sum[1] / n, sum[2] / n);
  }
  return geometry;
}

/** Turned about z: `profile` is [radius, z] from below to above, for a texture from -half to half. */
export function turned(profile, half, around = 32) {
  return sheet(around, profile.length - 1, (u, v) => {
    const [r, z] = profile[Math.round(v * (profile.length - 1))];
    const a = 2 * Math.PI * u;
    return [r * Math.cos(a), r * Math.sin(a), z, u, (z + half) / (2 * half)];
  });
}

/** The bent tube of a banana: `r` thick, its ends `x` from the middle and `y` to one side. */
export function bent(r, x, y) {
  const long = x + r;
  return sheet(12, 24, (u, v) => {
    const t = 2 * v - 1;
    // Thick in the middle, a stalk at one end and a blunt tip at the other.
    const wide = r * Math.min(1, 1.9 * Math.sqrt(1 - Math.abs(t) ** 3) + 0.02) * (t > 0.86 ? 0.62 : 1);
    const a = 2 * Math.PI * u;
    // Slightly five-sided, as they are.
    const ring = wide * (1 + 0.05 * Math.cos(5 * a)) / 1.05;
    return [t * long, y * (2 * Math.abs(t) ** 1.7 - 1) + ring * Math.cos(a), -ring * Math.sin(a), u, v];
  });
}

// ---- Markings ---------------------------------------------------------------------------------
/** The band around the middle, as shares of the height from below: look.rs has -0.35 .. 0.25. */
export const BAND = [(1 - 0.35) / 2, (1 + 0.25) / 2];

/** Whether the seam of a tennis ball is at this direction. */
export const seam = (x, y, z) => Math.abs(z - 0.45 * Math.sin(2 * Math.atan2(y, x))) < 0.09;

const textures = new Map();
/** The picture `draw(context, width, height)` paints, made once for each `name`. */
function painted(name, width, height, draw) {
  if (!textures.has(name)) {
    const canvas = document.createElement('canvas');
    [canvas.width, canvas.height] = [width, height];
    draw(canvas.getContext('2d'), width, height);
    const texture = new CanvasTexture(canvas);
    texture.colorSpace = SRGBColorSpace;
    texture.anisotropy = 4;
    textures.set(name, texture);
  }
  return textures.get(name);
}

/** The same specks every time. */
function specks(c, w, h, n, color, size) {
  let s = 7;
  const next = () => (s = (s * 16807) % 2147483647) / 2147483647;
  c.fillStyle = color;
  for (let i = 0; i < n; i++) {
    c.beginPath();
    c.arc(next() * w, next() * h, size * (0.4 + next()), 0, 7);
    c.fill();
  }
}

/** All around `rgb` with a band of `mark`, on which `more` is drawn. */
const banded = (rgb, mark, more) => (c, w, h) => {
  c.fillStyle = css(rgb);
  c.fillRect(0, 0, w, h);
  const [top, high] = [h * (1 - BAND[1]), h * (BAND[1] - BAND[0])];
  c.fillStyle = css(mark);
  c.fillRect(0, top, w, high);
  more?.(c, w, top, high);
};

/** A word twice around. */
const word = (text, color, size) => (c, w, top, high) => {
  c.fillStyle = css(color);
  c.font = `bold ${Math.round(high * size)}px sans-serif`;
  c.textAlign = 'center';
  c.textBaseline = 'middle';
  for (const at of [0.25, 0.75]) c.fillText(text, w * at, top + high * 0.52, w * 0.42);
};

const material = (map, roughness, more) => new MeshStandardMaterial({ map, roughness, ...more });
const plain = (color, roughness, more) => new MeshStandardMaterial({ color, roughness, ...more });

// ---- Things -----------------------------------------------------------------------------------
const RED = 0xc8453b;
const CREAM = 0xf2ece0;
const TIN = 0xb9bdc2;

/** An open vessel with a wall `wall` thick: the outside, over the rim, and down inside. */
function vessel(r, half, wall, foot) {
  const floor = -half + 3 * wall;
  return [
    [0, -half], [foot * r, -half], [foot * r, -half], [r, half - wall], [r, half - wall],
    [r - 0.3 * wall, half], [r - wall, half], [r - wall, half], [foot * r - wall, floor], [foot * r - wall, floor], [0, floor],
  ];
}

const DRAW = {
  can: ([{ size: [r, half] }]) => {
    const neck = 0.9 * r;
    return [
      [turned([[r * 0.92, -half * 0.96], [r, -half * 0.92], [r, half * 0.92], [neck, half * 0.985]], half),
        material(painted('can', 512, 256, banded(RED, CREAM, word('TOMATO', RED, 0.6))), 0.35, { metalness: 0.25 })],
      [turned([[0, -half * 0.97], [r * 0.86, -half * 0.97], [r * 0.86, -half * 0.97], [r * 0.9, -half], [r * 0.93, -half * 0.955]], half),
        plain(TIN, 0.3, { metalness: 0.7 })],
      [turned([[neck, half * 0.98], [neck, half], [neck * 0.95, half], [neck * 0.93, half * 0.96], [neck * 0.93, half * 0.96], [0, half * 0.96]], half),
        plain(TIN, 0.3, { metalness: 0.7 })],
    ];
  },
  bottle: ([{ size: [r, low] }, { size: [neck, high] }]) => {
    const half = low + high;
    const top = 2 * low - half;
    const ribs = [0.12, 0.2, 0.28].flatMap((s) => [-0.02, 0, 0.02].map((d) => [d ? r : r * 0.95, -half + (s + d) * 2 * low]));
    return [
      [turned([
        [0, -half + 0.004], [r * 0.7, -half], [r * 0.95, -half + 0.003], [r, -half + 0.01], ...ribs,
        [r, top - 0.034], [r * 0.95, top - 0.022], [r * 0.78, top - 0.01], [neck * 1.25, top - 0.002], [neck * 0.95, top + 0.003], [neck * 0.95, half - 0.02],
      ], half), material(painted('bottle', 512, 512, banded(0x3f9fc4, 0xf2f2ee, word('WATER', 0x1f4f9a, 0.42))), 0.12, { transparent: true, opacity: 0.88 })],
      [turned([[neck, half - 0.022], [neck, half - 0.022], [neck, half - 0.002], [neck * 0.92, half], [neck * 0.92, half], [0, half]], half), plain(0x1f4f9a, 0.5)],
    ];
  },
  cup: ([{ size: [r, half] }]) => [
    [turned(vessel(r, half, 0.0035, 0.94), half), material(painted('cup', 64, 256, banded(0x2b6f77, 0xe9e4d4)), 0.25)],
  ],
  'paper cup': ([{ size: [r, half] }]) => [
    [turned(vessel(r, half, 0.0018, 0.9), half), material(painted('paper cup', 512, 256, banded(0xf4efe2, 0x2f6b4a, word('coffee', 0xf4efe2, 0.6))), 0.85)],
  ],
  ball: ([{ size: [r] }]) => [
    [sheet(32, 16, (u, v) => {
      const [a, b] = [2 * Math.PI * u, Math.PI * (v - 0.5)];
      return [r * Math.cos(a) * Math.cos(b), r * Math.sin(a) * Math.cos(b), r * Math.sin(b)];
    }), material(painted('ball', 256, 128, (c, w, h) => {
      c.fillStyle = css(0xb9d432);
      c.fillRect(0, 0, w, h);
      specks(c, w, h, 900, 'rgba(90,110,10,0.18)', 1.2);
      c.fillStyle = css(0xf2f2ea);
      for (let i = 0; i < w; i++) {
        for (let j = 0; j < h; j++) {
          const [a, b] = [2 * Math.PI * (i + 0.5) / w, Math.PI * (0.5 - (j + 0.5) / h)];
          if (seam(Math.cos(a), Math.sin(a), Math.sin(b))) c.fillRect(i, j, 1, 1);
        }
      }
    }), 1)],
  ],
  banana: ([{ size: [r, quarter], pos }]) => [
    [bent(r, 2 * Math.abs(pos[0]), Math.sqrt(Math.max(quarter ** 2 - pos[0] ** 2, 0))), material(painted('banana', 128, 256, (c, w, h) => {
      c.fillStyle = css(0xf0c419);
      c.fillRect(0, 0, w, h);
      specks(c, w, h, 45, 'rgba(90,64,32,0.45)', 1.6);
      c.fillStyle = css(0x5a4020);
      c.fillRect(0, 0, w, h * 0.05);
      c.fillRect(0, h * 0.95, w, h * 0.05);
    }), 0.6)],
  ],
  sponge: ([{ size: [a, b, c] }]) => {
    const split = 0.6 * c; // the top 40 % of the upper half is the scourer
    return [
      [new BoxGeometry(2 * a, 2 * b, c + split), material(painted('sponge', 128, 64, (g, w, h) => {
        g.fillStyle = css(0xe6d04a);
        g.fillRect(0, 0, w, h);
        specks(g, w, h, 90, 'rgba(130,105,20,0.5)', 1.6);
      }), 0.95), (split - c) / 2],
      [new BoxGeometry(1.99 * a, 1.99 * b, c - split), material(painted('scourer', 64, 64, (g, w, h) => {
        g.fillStyle = css(0x3f8a55);
        g.fillRect(0, 0, w, h);
        specks(g, w, h, 300, 'rgba(15,50,28,0.4)', 0.9);
      }), 1), (split + c) / 2],
    ];
  },
  'snack box': ([{ size: [a, b, c] }]) => {
    const [orange, cream] = [0xd98a2b, 0xf3e3b4];
    const paint = (name, draw) => material(painted(`snack ${name}`, 256, 384, (g, w, h) => {
      g.fillStyle = css(orange);
      g.fillRect(0, 0, w, h);
      draw?.(g, w, h);
    }), 0.55);
    // three.js turns the pictures of the sides of a box for y up: here z is up.
    const face = (turn) => paint(`face ${turn}`, (g, w, h) => {
      g.translate(w / 2, h / 2);
      g.rotate(turn);
      g.fillStyle = css(cream);
      g.fillRect(-0.3 * w, -0.25 * h, 0.6 * w, 0.5 * h);
      for (const [x, y] of [[-0.13, 0.12], [0.12, 0.1], [0, 0.0]]) {
        g.fillStyle = '#c98b3c';
        g.beginPath();
        g.arc(x * w, y * h, 0.12 * w, 0, 7);
        g.fill();
        g.fillStyle = '#8d5a20';
        for (let k = 0; k < 5; k++) g.fillRect(x * w + 15 * Math.cos(1.26 * k) - 2, y * h + 15 * Math.sin(1.26 * k) - 2, 4, 4);
      }
      g.fillStyle = '#8c2f1c';
      g.font = `bold ${Math.round(0.13 * w)}px sans-serif`;
      g.textAlign = 'center';
      g.fillText('CRACKERS', 0, -0.15 * h, 0.54 * w);
    });
    const side = paint('side', (g, w, h) => {
      // The strips along the edges: of the picture's width y, of its height z, after the turn.
      g.fillStyle = css(cream);
      g.fillRect(0.25 * w, 0, 0.5 * w, 0.25 * h);
      g.fillRect(0.25 * w, 0.75 * h, 0.5 * w, 0.25 * h);
    });
    const end = paint('end');
    return [[new BoxGeometry(2 * a, 2 * b, 2 * c), [side, side, face(Math.PI), face(0), end, end]]];
  },
};

export const THINGS = Object.keys(DRAW);

/** What to draw for the thing `body`, from its colliders. */
export function drawThing(body) {
  const group = new Group();
  for (const [geometry, look, z = 0] of DRAW[body.name](body.parts)) {
    const mesh = new Mesh(geometry, look);
    mesh.position.z = z;
    mesh.castShadow = mesh.receiveShadow = true;
    group.add(mesh);
  }
  return group;
}
