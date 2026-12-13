/**
 * Test fixtures for the sensor system: a RigInfo built by hand from the spike's
 * 19-part humanoid table, pose synthesis (rigid transforms of the rest pose and
 * simple articulated poses by forward kinematics), geometric contact generation
 * and probes. Independent of the implementation under test (uses the spike's own
 * shape helpers for geometry and inertia).
 */
import { STATE_STRIDE, type ShapeDesc } from '../../src/core/types.js';
import { CONTACT_STRIDE } from '../../src/backend/types.js';
import type { PartDef, Region, RigDefinition, RigInfo } from '../../src/rig/types.js';
import type { GroundProbe, PartContacts, SensorInput } from '../../src/sensors/types.js';
import { BODY_MASS, HUMANOID, STATURE, shapeInertiaDiag, shapeLowestY } from '../../src/spike/humanoid.js';
import { qAxisAngle, qConj, qMul, qNormalize, qRotate, type Q4, type V3 } from '../../src/core/math.js';

export const DT = 1 / 60;

function regionOf(name: string): Region {
  if (name === 'pelvis') return 'pelvis';
  if (name.startsWith('spine')) return 'spine';
  if (name === 'neck') return 'neck';
  if (name === 'head') return 'head';
  const side = name.endsWith('_l') ? 'l' : 'r';
  if (/^(clavicle|upperarm|forearm|hand)/.test(name)) return side === 'l' ? 'arm_l' : 'arm_r';
  return side === 'l' ? 'leg_l' : 'leg_r';
}

export function buildRig(): RigInfo {
  const parts: PartDef[] = HUMANOID.map((p) => ({
    name: p.name,
    parent: p.parent,
    region: regionOf(p.name),
    shape: p.shape as ShapeDesc,
    position: p.position,
    rotation: p.rotation,
    mass: p.mass,
    friction: p.friction,
    joint: p.joint as PartDef['joint'],
  }));
  const def: RigDefinition = {
    name: 'spike-humanoid',
    stature: STATURE,
    mass: BODY_MASS,
    parts,
    roles: { pelvis: 'pelvis', chest: 'spine_upper', head: 'head', handL: 'hand_l', handR: 'hand_r', footL: 'foot_l', footR: 'foot_r' },
  };
  const P = parts.length;
  const names = parts.map((p) => p.name);
  const idx = (n: string): number => names.indexOf(n);
  const partParent = new Int32Array(parts.map((p) => (p.parent === null ? -1 : idx(p.parent))));
  const partMass = new Float32Array(parts.map((p) => p.mass));
  const jointChild = new Int32Array(P - 1);
  const partJoint = new Int32Array(P).fill(-1);
  const jointNames: string[] = [];
  let j = 0;
  for (let p = 0; p < P; p++) {
    if (partParent[p]! >= 0) {
      jointChild[j] = p;
      partJoint[p] = j;
      jointNames.push(parts[p]!.joint!.name);
      j++;
    }
  }
  const partRestRotation = new Float32Array(P * 4);
  const partRestPosition = new Float32Array(P * 3);
  parts.forEach((p, i) => {
    partRestRotation.set(p.rotation, i * 4);
    partRestPosition.set(p.position, i * 3);
  });
  const partRegion = parts.map((p) => p.region);
  const jointRegion = Array.from(jointChild, (c) => partRegion[c]!);
  return {
    def,
    partCount: P,
    jointCount: P - 1,
    partNames: names,
    jointNames,
    partParent,
    partRegion,
    partMass,
    totalMass: partMass.reduce((a, b) => a + b, 0),
    jointChild,
    partJoint,
    jointRegion,
    jointType: Array.from(jointChild, (c) => parts[c]!.joint!.type),
    jointStiffness: new Float32Array(Array.from(jointChild, (c) => parts[c]!.joint!.stiffness)),
    jointMaxTorque: new Float32Array(Array.from(jointChild, (c) => parts[c]!.joint!.maxTorque)),
    jointChainInertia: new Float32Array(P - 1).fill(1),
    partRestRotation,
    partRestPosition,
    pelvis: idx('pelvis'),
    chest: idx('spine_upper'),
    head: idx('head'),
    handL: idx('hand_l'),
    handR: idx('hand_r'),
    footL: idx('foot_l'),
    footR: idx('foot_r'),
    partIndex: idx,
    jointIndex: (n: string) => jointNames.indexOf(n),
    jointsIn: (regions) => new Int32Array(Array.from(jointChild.keys()).filter((k) => regions.includes(jointRegion[k]!))),
  };
}

export const RIG = buildRig();
export const P = RIG.partCount;
export const I = (name: string): number => {
  const i = RIG.partIndex(name);
  if (i < 0) throw new Error(`no part ${name}`);
  return i;
};

// ---- poses -------------------------------------------------------------------

export const rotX = (deg: number): Q4 => qAxisAngle([1, 0, 0], (deg * Math.PI) / 180);
export const rotY = (deg: number): Q4 => qAxisAngle([0, 1, 0], (deg * Math.PI) / 180);
export const rotZ = (deg: number): Q4 => qAxisAngle([0, 0, 1], (deg * Math.PI) / 180);

/**
 * Articulated pose by forward kinematics. `deltas` maps part name -> world-space
 * rotation D applied on top of the rest orientation (R = D·R0); parts not listed
 * inherit their parent's delta (move rigidly with it). Each child is attached at
 * its rest joint anchor. Then the whole body is rotated by `base` about the origin
 * and translated by `offset`. Velocities are zero.
 */
export function articulatedPose(deltas: Record<string, Q4> = {}, base: Q4 = [0, 0, 0, 1], offset: V3 = [0, 0, 0]): Float32Array {
  const D: Q4[] = [];
  const pos: V3[] = [];
  for (let p = 0; p < P; p++) {
    const def = RIG.def.parts[p]!;
    const parent = RIG.partParent[p]!;
    const d = deltas[def.name] ?? (parent >= 0 ? D[parent]! : ([0, 0, 0, 1] as Q4));
    D.push(d);
    if (parent < 0) {
      pos.push([...def.position] as V3);
    } else {
      const pd = RIG.def.parts[parent]!;
      const a = def.joint!.anchor;
      const pa = qRotate(D[parent]!, [a[0] - pd.position[0], a[1] - pd.position[1], a[2] - pd.position[2]]);
      const anchorW: V3 = [pos[parent]![0] + pa[0], pos[parent]![1] + pa[1], pos[parent]![2] + pa[2]];
      const ca = qRotate(d, [def.position[0] - a[0], def.position[1] - a[1], def.position[2] - a[2]]);
      pos.push([anchorW[0] + ca[0], anchorW[1] + ca[1], anchorW[2] + ca[2]]);
    }
  }
  const s = new Float32Array(P * STATE_STRIDE);
  for (let p = 0; p < P; p++) {
    const r0 = RIG.def.parts[p]!.rotation;
    const q = qNormalize(qMul(base, qMul(D[p]!, r0)));
    const x = qRotate(base, pos[p]!);
    const o = p * STATE_STRIDE;
    s[o] = x[0] + offset[0];
    s[o + 1] = x[1] + offset[1];
    s[o + 2] = x[2] + offset[2];
    s.set(q, o + 3);
  }
  return s;
}

export const restPose = (base?: Q4, offset?: V3): Float32Array => articulatedPose({}, base, offset);

export function partPos(s: Float32Array, p: number): V3 {
  const o = p * STATE_STRIDE;
  return [s[o]!, s[o + 1]!, s[o + 2]!];
}
export function partQuat(s: Float32Array, p: number): Q4 {
  const o = p * STATE_STRIDE;
  return [s[o + 3]!, s[o + 4]!, s[o + 5]!, s[o + 6]!];
}

/** Lowest point (y) of part p, via the spike's independent helper. */
export function partLowest(s: Float32Array, p: number): number {
  return shapeLowestY(HUMANOID[p]!.shape, partPos(s, p), partQuat(s, p));
}

export function bodyLowest(s: Float32Array): number {
  let m = Infinity;
  for (let p = 0; p < P; p++) m = Math.min(m, partLowest(s, p));
  return m;
}

/** Translate the body vertically so its lowest point is at `groundY`. */
export function placeOnGround(s: Float32Array, groundY = 0): Float32Array {
  const dy = groundY - bodyLowest(s);
  for (let p = 0; p < P; p++) s[p * STATE_STRIDE + 1]! += dy;
  return s;
}

export function translate(s: Float32Array, d: V3): Float32Array {
  for (let p = 0; p < P; p++) {
    const o = p * STATE_STRIDE;
    s[o]! += d[0];
    s[o + 1]! += d[1];
    s[o + 2]! += d[2];
  }
  return s;
}

export function setUniformVelocity(s: Float32Array, v: V3): Float32Array {
  for (let p = 0; p < P; p++) s.set(v, p * STATE_STRIDE + 7);
  return s;
}

/** Rigid rotation about `center` with angular velocity w: v = w × (x − c), every part spins at w. */
export function setRigidRotation(s: Float32Array, center: V3, w: V3, vLin: V3 = [0, 0, 0]): Float32Array {
  for (let p = 0; p < P; p++) {
    const o = p * STATE_STRIDE;
    const r: V3 = [s[o]! - center[0], s[o + 1]! - center[1], s[o + 2]! - center[2]];
    s[o + 7] = vLin[0] + w[1] * r[2] - w[2] * r[1];
    s[o + 8] = vLin[1] + w[2] * r[0] - w[0] * r[2];
    s[o + 9] = vLin[2] + w[0] * r[1] - w[1] * r[0];
    s.set(w, o + 10);
  }
  return s;
}

/** Independent COM from the table masses. */
export function comOf(s: Float32Array): V3 {
  let m = 0;
  const c: V3 = [0, 0, 0];
  for (let p = 0; p < P; p++) {
    const mp = HUMANOID[p]!.mass;
    const x = partPos(s, p);
    c[0] += mp * x[0];
    c[1] += mp * x[1];
    c[2] += mp * x[2];
    m += mp;
  }
  return [c[0] / m, c[1] / m, c[2] / m];
}

/** Whole-body inertia tensor about `c` (3x3 row-major), independent of the implementation. */
export function inertiaTensorAbout(s: Float32Array, c: V3): number[] {
  const T = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (let p = 0; p < P; p++) {
    const m = HUMANOID[p]!.mass;
    const d = shapeInertiaDiag(HUMANOID[p]!.shape, m);
    const q = partQuat(s, p);
    // R diag(d) R^T
    const cols = [qRotate(q, [1, 0, 0]), qRotate(q, [0, 1, 0]), qRotate(q, [0, 0, 1])];
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++) {
        let v = 0;
        for (let k = 0; k < 3; k++) v += cols[k]![i]! * d[k]! * cols[k]![j]!;
        T[3 * i + j]! += v;
      }
    const x = partPos(s, p);
    const r = [x[0] - c[0], x[1] - c[1], x[2] - c[2]];
    const r2 = r[0]! ** 2 + r[1]! ** 2 + r[2]! ** 2;
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++) T[3 * i + j]! += m * ((i === j ? r2 : 0) - r[i]! * r[j]!);
  }
  return T;
}

export const matVec = (M: number[], v: V3): V3 => [
  M[0]! * v[0] + M[1]! * v[1] + M[2]! * v[2],
  M[3]! * v[0] + M[4]! * v[1] + M[5]! * v[2],
  M[6]! * v[0] + M[7]! * v[1] + M[8]! * v[2],
];

// ---- contacts and probes ---------------------------------------------------------

export function makeContacts(capacity = 256): PartContacts & { count: number } {
  return { count: 0, part: new Int32Array(capacity), self: new Uint8Array(capacity), data: new Float32Array(capacity * CONTACT_STRIDE) };
}

export function addContact(
  c: PartContacts & { count: number },
  part: number,
  point: V3,
  normal: V3 = [0, 1, 0],
  opts: { self?: boolean; approach?: number; impulse?: number; depth?: number } = {},
): void {
  const i = c.count++;
  c.part[i] = part;
  c.self[i] = opts.self ? 1 : 0;
  const o = i * CONTACT_STRIDE;
  c.data.set([point[0], point[1], point[2], normal[0], normal[1], normal[2], opts.depth ?? 0, opts.approach ?? 0, opts.impulse ?? 0], o);
}

/**
 * Contacts with a flat ground at `groundY` for every part whose lowest point is
 * within `tol`: box corners within tol each get a contact, other shapes one at
 * their lowest point. Normal up. `exclude` skips parts (e.g. a lifted foot).
 */
export function groundContacts(
  s: Float32Array,
  groundY = 0,
  opts: { tol?: number; exclude?: number[]; impulse?: (p: number) => number; approach?: number } = {},
): PartContacts & { count: number } {
  const tol = opts.tol ?? 1e-3;
  const c = makeContacts();
  for (let p = 0; p < P; p++) {
    if (opts.exclude?.includes(p)) continue;
    if (partLowest(s, p) > groundY + tol) continue;
    const shape = HUMANOID[p]!.shape;
    const x = partPos(s, p);
    const q = partQuat(s, p);
    const extra = { impulse: opts.impulse?.(p) ?? 0, approach: opts.approach ?? 0 };
    if (shape.kind === 'box') {
      const [hx, hy, hz] = shape.halfExtents;
      const pts: V3[] = [];
      for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) {
        const r = qRotate(q, [sx * hx, sy * hy, sz * hz]);
        const w: V3 = [x[0] + r[0], x[1] + r[1], x[2] + r[2]];
        if (w[1] <= groundY + tol) pts.push(w);
      }
      const n = Math.max(pts.length, 1);
      if (pts.length === 0) pts.push([x[0], partLowest(s, p), x[2]]);
      for (const w of pts) addContact(c, p, [w[0], groundY, w[2]], [0, 1, 0], { ...extra, impulse: extra.impulse / n });
    } else {
      addContact(c, p, [x[0], groundY, x[2]], [0, 1, 0], extra);
    }
  }
  return c;
}

/** Flat ground at y0 everywhere; fails when the probe starts below the ground. */
export function flatProbe(y0 = 0): GroundProbe {
  return (_x, _z, fromY, out) => {
    if (fromY < y0) return false;
    out.height = y0;
    out.normal[0] = 0;
    out.normal[1] = 1;
    out.normal[2] = 0;
    return true;
  };
}

export const failingProbe: GroundProbe = () => false;

export function input(states: Float32Array, contacts: PartContacts, probe: GroundProbe = flatProbe(0), time = 0, dt = DT): SensorInput {
  return { time, dt, states, contacts, groundProbe: probe };
}

// ---- misc -------------------------------------------------------------------------

/** Deterministic PRNG (mulberry32). */
export function rng(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function randomUnitQuat(r: () => number): Q4 {
  // Shoemake's uniform random rotation.
  const u1 = r(), u2 = r(), u3 = r();
  const a = Math.sqrt(1 - u1), b = Math.sqrt(u1);
  return [a * Math.sin(2 * Math.PI * u2), a * Math.cos(2 * Math.PI * u2), b * Math.sin(2 * Math.PI * u3), b * Math.cos(2 * Math.PI * u3)];
}

/** Small random perturbation of every part (position ±dp metres, rotation up to ±da radians about a random axis). */
export function perturb(s: Float32Array, r: () => number, dp: number, da: number): Float32Array {
  const out = s.slice();
  for (let p = 0; p < P; p++) {
    const o = p * STATE_STRIDE;
    for (let k = 0; k < 3; k++) out[o + k]! += (2 * r() - 1) * dp;
    const axis: V3 = [2 * r() - 1, 2 * r() - 1, 2 * r() - 1];
    const dq = qAxisAngle(axis, (2 * r() - 1) * da);
    out.set(qNormalize(qMul(dq, partQuat(s, p))), o + 3);
  }
  return out;
}

export { qConj, qMul, qRotate };
export type { Q4, V3 };
