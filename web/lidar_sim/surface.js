// What surfaces are made of, drawn: the grain of asphalt, stains and joints in concrete, blades of
// grass, leaves, bark, worn paint, weave. The models' materials are flat colours or coarse
// textures; this adds the detail in their shaders, from noise at each point's place in the world,
// so there is nothing to load and no triangle more. Only drawing: the LiDAR sees the model as it is.
//
// Each octave fades out where it gets finer than the pixels, so nothing shimmers in the distance.

// [material name, surface, strength]; the first match counts. Names: models/*.glb and tunnel.js.
export const SURFACES = [
  [/glass|glazing|lens|lamp|diffuser|display|glow/i, null, 0],
  [/^tunnel asphalt/i, 'carriageway', 1],
  [/^asphalt/i, 'asphalt', 1],
  [/tunnel lining/i, 'lining', 1],
  [/^wall panels/i, 'tiles', 1],
  [/road paint|traffic paint/i, 'worn', 1],
  [/lawn|meadow|grass/i, 'grass', 1],
  [/foliage|^leaf/i, 'leaves', 1],
  [/bark/i, 'bark', 1],
  [/mulch|soil/i, 'soil', 1],
  [/power floated|trowelled/i, 'concrete', 0.55],
  [/drywall|cladding|insulated wall|acoustic tile|warm stone/i, 'paint', 1],
  [/concrete|limestone|kerb|dock sill|^stone/i, 'concrete', 1],
  [/brick|pavers|roof membrane|plaster/i, 'concrete', 0.6],
  [/wool|weave|felt|carpet/i, 'cloth', 1],
  [/tyre|rubber/i, 'concrete', 0.5],
];

// `p` is the place in the world (z up, metres), `w` a pixel's size there, `n` the face's normal.
// A surface sets `tone` (times the colour), `tint` (likewise, per channel), `bump` (m) and `rough`.
export const CODE = {
  asphalt: `
    float grain = noise(p * 95.0) * seen(95.0, w) + 0.6 * noise(p * 210.0) * seen(210.0, w);
    float patch_ = noise(p * 0.23) + 0.5 * noise(p * 1.1);
    float crack = 1.0 - smoothstep(0.0, 0.012 + w, abs(noise(p * 0.55 + 7.0) + 0.22 * noise(p * 4.0) - 0.1));
    crack *= smoothstep(0.05, 0.3, noise(p * 0.17 + 3.0)) * seen(20.0, w);
    tone += 0.3 * grain + 0.13 * patch_ - 0.5 * crack;
    bump = 0.0016 * grain - 0.004 * crack;
    rough = -0.1 * patch_;`,
  // The road in the tunnel (tunnel.js): wheels polish two tracks a lane, oil drips between them.
  carriageway: `
    float grain = noise(p * 95.0) * seen(95.0, w) + 0.6 * noise(p * 210.0) * seen(210.0, w);
    float across = abs(p.y - (p.y > 14.0 ? 28.0 : 0.0));
    float lane = abs(across - 1.75);
    float track = 1.0 - smoothstep(0.12, 0.42, abs(lane - 0.78) + 0.05 * noise(p * vec3(0.3, 1.0, 1.0)));
    float drip = (1.0 - smoothstep(0.0, 0.38, lane)) * (0.6 + 0.6 * noise(p * vec3(0.8, 3.0, 1.0)));
    float dust = smoothstep(3.1, 3.9, across);
    float seam = 1.0 - smoothstep(0.012, 0.022 + w, abs(across - 0.12));
    float cut = 1.0 - smoothstep(0.01, 0.018 + w, abs(fract(p.x / 20.0 + 0.31) - 0.5) * 20.0);
    float patch_ = noise(p * vec3(0.2, 0.7, 1.0)) + 0.5 * noise(p * 1.3);
    tone += 0.24 * grain + 0.12 * patch_ - 0.2 * track - 0.34 * drip + 0.5 * dust - 0.5 * max(seam, cut);
    tint += dust * vec3(0.05, 0.02, -0.03);
    bump = 0.0014 * grain * (1.0 - 0.6 * track) - 0.003 * max(seam, cut);
    rough = -0.32 * track - 0.25 * drip;`,
  concrete: `
    float stain = noise(p * 0.45) + 0.6 * noise(p * 1.9) * seen(1.9, w) + 0.4 * noise(p * 8.0) * seen(8.0, w);
    float pores = smoothstep(0.45, 0.75, noise(p * 60.0)) * seen(60.0, w);
    float wall = 1.0 - smoothstep(0.3, 0.7, abs(n.z));
    float runs = wall * max(0.0, noise(vec3(p.xy * 4.5, p.z * 0.35)));
    tone += 0.12 * stain - 0.11 * pores - 0.12 * runs + 0.05 * noise(p * 120.0) * seen(120.0, w);
    bump = -0.0007 * pores + 0.0008 * noise(p * 25.0) * seen(25.0, w);
    rough = 0.12 * stain;`,
  paint: `
    tone += 0.035 * noise(p * 0.6) + 0.03 * noise(p * 110.0) * seen(110.0, w);
    bump = 0.0002 * noise(p * 110.0) * seen(110.0, w);`,
  lining: `
    float x = abs(fract(p.x / 8.0 + 0.5) - 0.5) * 8.0;
    float joint = 1.0 - smoothstep(0.012, 0.02 + w, x);
    float bay = noise(vec3(floor(p.x / 8.0 + 0.5) * 3.7, 0.5, 0.5));
    float stain = noise(p * 0.5) + 0.6 * noise(p * vec3(2.6, 2.6, 0.7)) + 0.4 * noise(p * 9.0) * seen(9.0, w);
    // Water comes in at the joints and runs down; soot gathers in the crown.
    float leak = (1.0 - smoothstep(0.0, 0.9, x)) * smoothstep(-0.1, 0.5, noise(vec3(p.x * 5.0, p.y * 0.6, p.z * 0.4)));
    tone += 0.13 * stain + 0.12 * bay - 0.55 * joint - 0.3 * leak - 0.16 * smoothstep(4.5, 6.8, p.z);
    tint += leak * vec3(0.05, 0.0, -0.05);
    bump = -0.006 * joint + 0.0012 * noise(p * 30.0) * seen(30.0, w);`,
  tiles: `
    vec2 cell = vec2(p.x / 1.2, p.z / 0.8);
    vec2 d = (0.5 - abs(fract(cell) - 0.5)) * vec2(1.2, 0.8);
    float seam = 1.0 - smoothstep(0.004, 0.009 + w, min(d.x, d.y));
    float grime = (1.0 - smoothstep(0.2, 1.7, p.z + 0.5 * noise(p * 1.3))) * (0.7 + 0.5 * noise(vec3(p.x * 3.0, p.y, p.z * 0.6)));
    tone += 0.07 * noise(vec3(floor(cell) * 3.1, 1.5)) - 0.45 * seam - 0.3 * grime + 0.04 * noise(p * 3.0);
    bump = -0.003 * seam;
    rough = 0.35 * grime + 0.2 * seam;`,
  worn: `
    float wear = noise(p * 6.0) * seen(6.0, w) + 0.8 * noise(p * 28.0) * seen(28.0, w) + 0.6 * noise(p * 95.0) * seen(95.0, w);
    float off = smoothstep(0.45, 0.8, wear + 0.4 * noise(p * 0.7));
    tone += 0.08 * wear - 0.6 * off;
    bump = -0.001 * off;`,
  grass: `
    float field = noise(p * 0.16) + 0.6 * noise(p * 0.7) + 0.5 * noise(p * 3.1) * seen(3.1, w);
    float blades = noise(p * vec3(46.0, 46.0, 6.0)) * seen(46.0, w) + 0.7 * noise(p * vec3(17.0, 17.0, 3.0)) * seen(17.0, w);
    tone += 0.14 * field + 0.42 * blades;
    tint += (0.16 * field + 0.1 * blades) * vec3(0.9, 0.12, -0.5);
    bump = 0.012 * blades;`,
  leaves: `
    // Leaves are ragged: the cells' edges are pushed about by finer noise.
    vec3 q = p * vec3(13.0, 13.0, 17.0);
    q += 0.55 * vec3(noise(p * 21.0), noise(p * 21.0 + 5.0), noise(p * 21.0 + 9.0));
    vec2 leaf = cells(q);
    float s = seen(8.0, w);
    float clump = noise(p * 1.7) + 0.7 * noise(p * 4.5) * seen(4.5, w);
    float gap = smoothstep(0.4, 0.7, leaf.x + 0.18 * clump);
    tone += 0.2 * clump + s * (0.6 * (leaf.y - 0.5) - 0.55 * gap);
    tint += (0.16 * clump + 0.3 * s * (leaf.y - 0.5)) * vec3(0.8, 0.15, -0.4);
    bump = 0.014 * s * (leaf.y - gap);`,
  bark: `
    float ridge = noise(p * vec3(26.0, 26.0, 3.5)) * seen(26.0, w) + 0.6 * noise(p * vec3(60.0, 60.0, 9.0)) * seen(60.0, w);
    tone += 0.5 * ridge + 0.15 * noise(p * 1.5);
    bump = 0.008 * ridge;`,
  soil: `
    float crumbs = noise(p * 38.0) * seen(38.0, w) + 0.6 * noise(p * 90.0) * seen(90.0, w);
    tone += 0.55 * crumbs;
    bump = 0.006 * crumbs;`,
  cloth: `
    float thread = noise(p * 130.0) * seen(130.0, w) + 0.6 * noise(p * 50.0) * seen(50.0, w);
    tone += 0.22 * thread + 0.04 * noise(p * 2.0);
    bump = 0.0008 * thread;`,
};

const HEAD = `
  uniform float surfaceOn;
  varying vec3 vPlace;
  float hash(vec3 q) { q = fract(q * 0.1031); q += dot(q, q.zyx + 31.32); return fract((q.x + q.y) * q.z); }
  // Smooth noise about 0, within -1 and 1.
  float noise(vec3 q) {
    vec3 i = floor(q), f = fract(q);
    f = f * f * (3.0 - 2.0 * f);
    vec2 e = vec2(0.0, 1.0);
    return 2.0 * mix(
      mix(mix(hash(i), hash(i + e.yxx), f.x), mix(hash(i + e.xyx), hash(i + e.yyx), f.x), f.y),
      mix(mix(hash(i + e.xxy), hash(i + e.yxy), f.x), mix(hash(i + e.xyy), hash(i + e.yyy), f.x), f.y), f.z) - 1.0;
  }
  // The distance to the nearest of scattered points, and that point's own number.
  vec2 cells(vec3 q) {
    vec3 i = floor(q), f = fract(q);
    vec2 best = vec2(9.0, 0.0);
    for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++) for (int z = -1; z <= 1; z++) {
      vec3 g = vec3(float(x), float(y), float(z));
      float a = hash(i + g);
      vec3 d = g + 0.15 + 0.7 * vec3(a, hash(i + g + 19.7), hash(i + g + 41.3)) - f;
      float l = dot(d, d);
      if (l < best.x) best = vec2(l, a);
    }
    return vec2(sqrt(best.x), best.y);
  }
  // 1 where a pattern of k cells a metre is coarser than a pixel w metres wide, 0 where it is finer.
  float seen(float k, float w) { return 1.0 - smoothstep(0.35, 0.9, k * w); }
`;

const on = { value: 1 };
/** Draws the surfaces' detail, or leaves it away (it costs the graphics card some work). */
export function showSurfaces(yes) { on.value = yes ? 1 : 0; }

// The tunnel's lamps (tunnel.js): their light on what is near, reckoned in the shader from where
// they hang, as there are too many for lights of three.js's. The share of them that is there, or
// -1 in the other scenes.
const lamps = { value: -1 };
export function showLamps(share) { lamps.value = share; }
export const LAMP_LIGHT = `
  uniform float lampShare;
  vec3 lampLight(vec3 p, vec3 n) {
    float bore = p.y > 14.0 ? 1.0 : 0.0;
    float y = p.y - 28.0 * bore, first = 5.0 + 3.5 * bore;
    float out_ = max(-p.x, p.x - 160.0);
    if (lampShare >= 0.0 && out_ > -0.02 && out_ < 0.9 && abs(y) < 9.0 && p.z < 9.3) {
      // The floodlights on the coping wash down the wall round the mouth.
      return vec3(1.0, 0.87, 0.66) * 0.9 * exp(-0.22 * (9.3 - p.z)) * exp(-0.3 * abs(abs(y) - 3.0)) * (1.0 - smoothstep(6.0, 8.8, abs(y)));
    }
    if (lampShare < 0.0 || abs(y) > 5.6 || p.z > 7.0 || out_ > 14.0) return vec3(0.0);
    float near = floor((p.x - first) / 4.0 + 0.5);
    float direct = 0.0, thrown = 0.0;
    for (int k = -4; k <= 4; k++) {
      float i = near + float(k);
      if (i < 0.0 || first + 4.0 * i > 155.0) continue;
      if (max(0.02, fract((i + 1.0) * 0.6180339887 + 0.37 * bore + 0.52)) > lampShare) continue;
      vec3 l = vec3(first + 4.0 * i, mod(i, 2.0) > 0.5 ? 2.7 : -2.7, 5.5) - vec3(p.x, y, p.z);
      float d2 = dot(l, l) + 0.35;
      float d = sqrt(d2);
      direct += max(0.0, dot(n, l) / d) * smoothstep(-0.05, 0.75, l.z / d) / d2;
      thrown += 1.0 / (d2 + 9.0);  // off the road and the walls
    }
    if (out_ > 0.0) { direct *= exp(-0.4 * out_); thrown = 0.0; }
    return vec3(1.0, 0.87, 0.66) * (LAMP_POWER * direct + 1.3 * thrown);
  }
`.replace('LAMP_POWER', '15.0');

/** The rule for a material's name, [pattern, surface or null, strength], if there is one. */
export const surfaceOf = (name) => SURFACES.find(([pattern]) => pattern.test(name));

/** Gives a material the detail of its surface, by its name, and the light of the tunnel's lamps. */
export function addSurface(material) {
  if (!material.isMeshStandardMaterial) return;
  const [, kind, strength] = surfaceOf(material.name) ?? [];
  material.onBeforeCompile = (shader) => {
    shader.uniforms.surfaceOn = on;
    const after = (stage, chunk, code) => {
      const at = `#include <${chunk}>`;
      if (!shader[stage].includes(at)) throw new Error(`surface.js: no ${chunk} in three.js's shader`);
      shader[stage] = shader[stage].replace(at, `${at}\n${code}`);
    };
    after('vertexShader', 'common', 'varying vec3 vPlace;');
    after('vertexShader', 'project_vertex', 'vPlace = (modelMatrix * vec4(transformed, 1.0)).xyz;');
    shader.uniforms.lampShare = lamps;
    after('fragmentShader', 'common', (kind ? HEAD : 'varying vec3 vPlace;') + LAMP_LIGHT);
    after('fragmentShader', 'emissivemap_fragment', `
      if (lampShare >= 0.0) totalEmissiveRadiance += diffuseColor.rgb * lampLight(vPlace, inverseTransformDirection(normal, viewMatrix));`);
    if (!kind) return;
    after('fragmentShader', 'color_fragment', `
      float surfaceBump = 0.0;
      float surfaceRough = 0.0;
      if (surfaceOn > 0.5) {
        vec3 p = vPlace, px = dFdx(p), py = dFdy(p);
        vec3 n = normalize(cross(px, py));
        float w = max(length(px), length(py));
        float tone = 1.0, bump = 0.0, rough = 0.0;
        vec3 tint = vec3(1.0);
        ${CODE[kind]}
        diffuseColor.rgb *= mix(vec3(1.0), clamp(tone, 0.12, 2.0) * max(tint, 0.0), ${strength.toFixed(2)});
        surfaceBump = bump * ${strength.toFixed(2)};
        surfaceRough = rough * ${strength.toFixed(2)};
      }`);
    after('fragmentShader', 'roughnessmap_fragment', 'roughnessFactor = clamp(roughnessFactor + surfaceRough, 0.05, 1.0);');
    after('fragmentShader', 'normal_fragment_maps', `
      if (surfaceOn > 0.5) {
        vec3 sx = dFdx(-vViewPosition), sy = dFdy(-vViewPosition);
        vec3 r1 = cross(sy, normal), r2 = cross(normal, sx);
        float det = dot(sx, r1);
        vec3 slope = sign(det) * (dFdx(surfaceBump) * r1 + dFdy(surfaceBump) * r2);
        normal = normalize(abs(det) * normal - slope);
      }`);
  };
  material.customProgramCacheKey = () => `surface ${kind || ''} ${strength || ''}`;
}
