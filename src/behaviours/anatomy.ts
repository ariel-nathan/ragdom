/**
 * Side-safe anatomical joint angles: THE recommended way to author poses.
 *
 *     setJointAngles(rig, pose, 'hip_r', { flexion: 30 * DEG, abduction: 10 * DEG })
 *
 * The same numbers mean the same motion on either side, and signs follow
 * anatomy, not axes (with the raw swing/twist functions, hip_l flexion is
 * swing1 < 0 but hip_r flexion is swing1 > 0). Angles are RADIANS here; the
 * degree form is `definePose(rig, { hip_r: { flexion: 30 } })`.
 *
 * Vocabulary (positive direction first; omitted DOFs are 0):
 *   hip, shoulder   flexion (limb forward) / extension, abduction (limb out to
 *                   the side) / adduction, rotation: internal (front of the limb
 *                   turns toward the midline) / external
 *   knee            flexion (heel toward buttock)
 *   elbow           flexion (hand toward shoulder)
 *   ankle           dorsiflexion (toes up) / plantarflexion, inversion (sole
 *                   turns toward the midline) / eversion, rotation (toes turn in)
 *   wrist           flexion (toward the palm) / extension, radialDeviation
 *                   (toward the thumb) / ulnar, pronation (palm turns backward
 *                   from the rest "palms facing the thighs") / supination
 *   clavicle        elevation (shoulder up) / depression, protraction (shoulder
 *                   forward) / retraction, rotation (front edge rolls up)
 *   lumbar, thoracic, neck, head (and other spine names)
 *                   flexion (forward bend) / extension, lateralBend toward the
 *                   CHARACTER'S LEFT (+X) / right, rotation: turn toward the
 *                   character's left (face goes to +X) / right
 * Midline DOFs are absolute: lateralBend +0.2 always bends to the character's
 * left. Use negative values for the right. Limb DOFs are side-relative.
 *
 * Joint classes come from the joint NAME (base name with `_l`/`_r` removed:
 * hip, knee, ankle, shoulder, elbow, wrist, clavicle; spine class: lumbar,
 * thoracic, neck, head, spine*, chest, cervical). The RigDefinition carries no
 * anatomical metadata; joints with other names have no anatomical DOFs (use the
 * raw functions).
 *
 * The mapping DOF → (definition axis, sign) is NOT a hand-typed table. For each
 * DOF the anatomical meaning is stated as "carry direction A toward direction B"
 * (e.g. hip flexion carries the limb's down direction toward forward, i.e. a
 * rotation about down × forward), resolved per side (lateral = +X on the left,
 * −X on the right). At first use for a rig, forward kinematics measures how the
 * child segment actually rotates for a small +ε on each of the joint's raw axes;
 * the DOF takes the raw axis whose measured rotation best matches (|cos| ≥ 0.8,
 * runner-up ≤ 0.6, each raw axis used once), with its sign. The result is then
 * validated: every left/right pair must give mirror-image FK results (all part
 * positions and orientations) for the same anatomical values, and midline DOFs
 * must be mirror-symmetric (flexion) or mirror-antisymmetric (lateral bend,
 * rotation). Any failure throws, naming the joint and DOF.
 */
import type { PoseArray, RigInfo } from '../rig/types.js';
import { forwardKinematics } from './kinematics.js';
import { KIND_HINGE, mirrorName, rigCache, type RigCache } from './rigCache.js';
import { CLAMP_OUT, clampJointInternal, clampJointInto, composeST, readRawArr, writeAxisAngle, writeRawArr } from './poseKernels.js';

// ---------------------------------------------------------------------------
// Vocabulary and types

/** Anatomical degrees of freedom per joint class, in raw-axis-independent order. */
export const ANATOMY = {
  hip: ['flexion', 'abduction', 'rotation'],
  knee: ['flexion'],
  ankle: ['dorsiflexion', 'inversion', 'rotation'],
  shoulder: ['flexion', 'abduction', 'rotation'],
  elbow: ['flexion'],
  wrist: ['flexion', 'radialDeviation', 'pronation'],
  clavicle: ['elevation', 'protraction', 'rotation'],
  spine: ['flexion', 'lateralBend', 'rotation'],
} as const;

export type AnatomicalClass = keyof typeof ANATOMY;
export type AnatomicalDof = (typeof ANATOMY)[AnatomicalClass][number];

/** Midline joint names of the reference humanoid that belong to the spine class. */
export type SpineJointName = 'lumbar' | 'thoracic' | 'neck' | 'head';
type BaseOf<N extends string> = N extends `${infer B}_l` ? B : N extends `${infer B}_r` ? B : N;
type ClassOf<N extends string> = BaseOf<N> extends AnatomicalClass ? BaseOf<N> : BaseOf<N> extends SpineJointName ? 'spine' : never;
/** DOF names of a joint name (`'hip_r'` → flexion | abduction | rotation); any DOF for unknown names. */
export type DofsOf<N extends string> = [ClassOf<N>] extends [never] ? AnatomicalDof : (typeof ANATOMY)[ClassOf<N>][number];

/** Anatomical angles of one joint (radians in setJointAngles, degrees in definePose). Omitted = 0. */
export type JointAngles<N extends string = string> = { readonly [D in DofsOf<N>]?: number };
/** Result of getJointAngles: every DOF of the joint (radians). */
export type JointAnglesOut<N extends string = string> = string extends N
  ? { [D in AnatomicalDof]?: number }
  : { [D in DofsOf<N>]: number };

/** Degree form used in pose specs (any DOF name; checked per joint at runtime). */
export type AnatomicalDeg = { readonly [D in AnatomicalDof]?: number };

const ALL_DOFS: ReadonlySet<string> = new Set(Object.values(ANATOMY).flat());
const SPINE_RE = /^(lumbar|thoracic|cervical|neck|head|chest|spine)/;

/** Anatomical class of a joint name, or null. */
export function anatomicalClassOf(jointName: string): AnatomicalClass | null {
  const base = jointName.replace(/_[lr]$/, '');
  if (base in ANATOMY && base !== 'spine') return base as AnatomicalClass;
  if (SPINE_RE.test(base) && !/_[lr]$/.test(jointName)) return 'spine';
  return null;
}

// ---------------------------------------------------------------------------
// Semantics: "carry A toward B" per DOF, LEFT/midline side

type Dir = 'up' | 'down' | 'forward' | 'back' | 'lateral' | 'medial' | 'left';
const SEMANTICS: { readonly [K in AnatomicalClass]: readonly (readonly [Dir, Dir])[] } = {
  hip: [['down', 'forward'], ['down', 'lateral'], ['forward', 'medial']],
  knee: [['down', 'back']],
  ankle: [['forward', 'up'], ['down', 'medial'], ['forward', 'medial']],
  shoulder: [['down', 'forward'], ['down', 'lateral'], ['forward', 'medial']],
  elbow: [['down', 'forward']],
  wrist: [['down', 'medial'], ['down', 'forward'], ['medial', 'back']],
  clavicle: [['lateral', 'up'], ['lateral', 'forward'], ['forward', 'up']],
  spine: [['up', 'forward'], ['up', 'left'], ['forward', 'left']],
};

function dirVec(d: Dir, side: number): [number, number, number] {
  switch (d) {
    case 'up': return [0, 1, 0];
    case 'down': return [0, -1, 0];
    case 'forward': return [0, 0, 1];
    case 'back': return [0, 0, -1];
    case 'lateral': return [side, 0, 0];
    case 'medial': return [-side, 0, 0];
    case 'left': return [1, 0, 0];
  }
}

function cross(a: readonly number[], b: readonly number[]): [number, number, number] {
  return [a[1]! * b[2]! - a[2]! * b[1]!, a[2]! * b[0]! - a[0]! * b[2]!, a[0]! * b[1]! - a[1]! * b[0]!];
}

// ---------------------------------------------------------------------------
// Per-rig anatomy cache

interface AnatomyCache {
  /** Number of anatomical DOFs per joint (0 = none). */
  readonly count: Uint8Array;
  /** Per joint, 3 slots: raw axis index (0 = swing1 or hinge, 1 = swing2, 2 = twist) and sign. */
  readonly raw: Uint8Array;
  readonly sign: Float64Array;
  /** Global DOF id (DOF_ID) per slot. */
  readonly dofId: Uint8Array;
  /** DOF names per joint (empty for non-anatomical joints). */
  readonly names: readonly (readonly AnatomicalDof[])[];
  readonly cls: readonly (AnatomicalClass | null)[];
}

const anatomyCaches = new WeakMap<RigInfo, AnatomyCache>();
const EPS = 1e-3;
const raw3 = new Float64Array(3);

/** Write raw angles (rad) of joint j into q at o (no clamping). */
function writeRaw(c: RigCache, j: number, a0: number, a1: number, a2: number, q: Float32Array | Float64Array, o: number): void {
  if (c.kind[j] === KIND_HINGE) writeAxisAngle(q, o, c.axis, 3 * j, a0);
  else composeST(c, j, a0, a1, a2, q, o);
}

function buildAnatomy(rig: RigInfo): AnatomyCache {
  const c = rigCache(rig);
  const J = c.J, P = c.P;
  const count = new Uint8Array(J);
  const raw = new Uint8Array(J * 3);
  const sign = new Float64Array(J * 3);
  const dofId = new Uint8Array(J * 3);
  const names: AnatomicalDof[][] = [];
  const cls: (AnatomicalClass | null)[] = [];
  const pose = new Float64Array(J * 4);
  const statesA = new Float64Array(P * 7);
  const statesB = new Float64Array(P * 7);
  const rootPos = Array.from(rig.partRestPosition.subarray(0, 3));
  const rootRot = Array.from(rig.partRestRotation.subarray(0, 4));
  const identity = (): void => { pose.fill(0); for (let j = 0; j < J; j++) pose[4 * j + 3] = 1; };

  // Prefer the rig's anatomy metadata (RigInfo.jointAnatomy, when the rig provides it); fall back to names.
  const meta = (rig as { readonly jointAnatomy?: readonly (string | null | undefined)[] }).jointAnatomy;
  for (let j = 0; j < J; j++) {
    const name = rig.jointNames[j]!;
    const m = meta?.[j];
    if (m != null && !(m in ANATOMY)) throw new Error(`anatomy: joint ${name} has unknown anatomy '${m}'`);
    const k = m != null ? (m as AnatomicalClass) : anatomicalClassOf(name);
    cls.push(k);
    if (k === null) { names.push([]); continue; }
    const dofs = ANATOMY[k];
    const nRaw = c.kind[j] === KIND_HINGE ? 1 : 3;
    if (dofs.length > nRaw) throw new Error(`anatomy: joint ${name} (${k}) needs ${dofs.length} DOFs but is a hinge`);
    // side from the name suffix, else from the joint anchor (character's left = +X)
    const side = name.endsWith('_r') ? -1 : name.endsWith('_l') ? 1 : c.anchor[3 * j]! < -1e-4 ? -1 : 1;
    const child = rig.jointChild[j]!;
    // Measured rotation (world, rotation vector per radian) of the child for +EPS on each raw axis.
    const measured: [number, number, number][] = [];
    for (let r = 0; r < nRaw; r++) {
      identity();
      writeRaw(c, j, r === 0 ? EPS : 0, r === 1 ? EPS : 0, r === 2 ? EPS : 0, pose, 4 * j);
      forwardKinematics(rig, pose as unknown as Float32Array, rootPos, rootRot, statesA);
      // Δ = R · R0⁻¹
      const o = 7 * child + 3, ro = 4 * child;
      const ax = statesA[o]!, ay = statesA[o + 1]!, az = statesA[o + 2]!, aw = statesA[o + 3]!;
      const bx = -rig.partRestRotation[ro]!, by = -rig.partRestRotation[ro + 1]!, bz = -rig.partRestRotation[ro + 2]!, bw = rig.partRestRotation[ro + 3]!;
      let dx = aw * bx + ax * bw + ay * bz - az * by;
      let dy = aw * by - ax * bz + ay * bw + az * bx;
      let dz = aw * bz + ax * by - ay * bx + az * bw;
      const dw = aw * bw - ax * bx - ay * by - az * bz;
      const s = (dw < 0 ? -2 : 2) / EPS;
      dx *= s; dy *= s; dz *= s;
      measured.push([dx, dy, dz]);
    }
    const used = new Set<number>();
    for (let i = 0; i < dofs.length; i++) {
      const [A, B] = SEMANTICS[k][i]!;
      const w = cross(dirVec(A, side), dirVec(B, side));
      const scores = measured.map((m) => (m[0] * w[0] + m[1] * w[1] + m[2] * w[2]) / Math.max(1e-12, Math.hypot(m[0], m[1], m[2])));
      const order = scores.map((s, r) => r).sort((a, b) => Math.abs(scores[b]!) - Math.abs(scores[a]!));
      const best = order[0]!;
      const runnerUp = order.length > 1 ? Math.abs(scores[order[1]!]!) : 0;
      if (Math.abs(scores[best]!) < 0.8 || runnerUp > 0.6 || used.has(best)) {
        throw new Error(`anatomy: cannot map ${name}.${dofs[i]} (rotation carrying ${A} toward ${B}) onto a joint axis; ` +
          `alignment with [${nRaw === 1 ? 'hinge' : 'swing1, swing2, twist'}] = [${scores.map((s) => s.toFixed(2)).join(', ')}]`);
      }
      used.add(best);
      raw[3 * j + i] = best;
      sign[3 * j + i] = scores[best]! > 0 ? 1 : -1;
      dofId[3 * j + i] = DOF_ID[dofs[i]!];
    }
    count[j] = dofs.length;
    names.push([...dofs]);
  }
  const cache: AnatomyCache = { count, raw, sign, dofId, names, cls };

  // ---- validation: mirror-image FK results -----------------------------------
  const partMirror = new Int32Array(P);
  for (let p = 0; p < P; p++) {
    const m = mirrorName(rig.partNames[p]!);
    const mi = m === null ? -1 : rig.partIndex(m);
    partMirror[p] = mi >= 0 ? mi : p;
  }
  const setAnat = (j: number, values: readonly number[]): void => {
    raw3.fill(0);
    for (let i = 0; i < count[j]!; i++) raw3[raw[3 * j + i]!] = raw3[raw[3 * j + i]!]! + sign[3 * j + i]! * values[i]!;
    writeRaw(c, j, raw3[0]!, raw3[1]!, raw3[2]!, pose, 4 * j);
  };
  const mirrorError = (): number => {
    // max deviation of statesB from the mirror image of statesA
    let e = 0;
    for (let p = 0; p < P; p++) {
      const a = 7 * p, b = 7 * partMirror[p]!;
      e = Math.max(e, Math.abs(statesB[b]! + statesA[a]!), Math.abs(statesB[b + 1]! - statesA[a + 1]!), Math.abs(statesB[b + 2]! - statesA[a + 2]!));
      // mirrored orientation: (x, -y, -z, w) composed with the mirrored rest frames; compare rotations relative to rest
      const qa = relRot(rig, statesA, p), qb = relRot(rig, statesB, partMirror[p]!);
      // component-wise (rest quaternions are Float32, so |q| ≠ 1 by ~1e-7 and acos(dot) would be noisy)
      const s = qa[0] * qb[0] - qa[1] * qb[1] - qa[2] * qb[2] + qa[3] * qb[3] < 0 ? -1 : 1;
      e = Math.max(e, Math.abs(qa[0] - s * qb[0]), Math.abs(qa[1] + s * qb[1]), Math.abs(qa[2] + s * qb[2]), Math.abs(qa[3] - s * qb[3]));
    }
    return e;
  };
  const tests: readonly (readonly number[])[] = [[0.35, 0, 0], [0, 0.3, 0], [0, 0, 0.25], [0.3, -0.2, 0.25]];
  for (let j = 0; j < J; j++) {
    if (count[j] === 0) continue;
    const m = c.mirror[j]!;
    const name = rig.jointNames[j]!;
    if (m !== j) {
      if (m < j) continue;
      if (count[m] !== count[j] || cls[m] !== cls[j]) throw new Error(`anatomy: ${name} and ${rig.jointNames[m]} have different anatomical classes`);
      for (const t of tests) {
        identity(); setAnat(j, t);
        forwardKinematics(rig, pose as unknown as Float32Array, rootPos, rootRot, statesA);
        identity(); setAnat(m, t);
        forwardKinematics(rig, pose as unknown as Float32Array, rootPos, rootRot, statesB);
        const e = mirrorError();
        if (e > 1e-5) throw new Error(`anatomy: ${name} / ${rig.jointNames[m]} angles [${t.join(', ')}] are not mirror images (error ${e.toExponential(2)})`);
      }
    } else {
      // midline: flip the DOFs whose rotation sense is mirror-odd, the mirror image must match
      for (const t of tests) {
        const flipped = t.map((v, i) => {
          if (i >= count[j]!) return v;
          const [A, B] = SEMANTICS[cls[j]!][i]!;
          const w = cross(dirVec(A, 1), dirVec(B, 1));
          return Math.abs(w[0]) > 0.5 ? v : -v; // mirrorAxial(w) = (wx, -wy, -wz)
        });
        identity(); setAnat(j, t);
        forwardKinematics(rig, pose as unknown as Float32Array, rootPos, rootRot, statesA);
        identity(); setAnat(j, flipped);
        forwardKinematics(rig, pose as unknown as Float32Array, rootPos, rootRot, statesB);
        const e = mirrorError();
        if (e > 1e-5) throw new Error(`anatomy: midline joint ${name} angles [${t.join(', ')}] are not mirror-consistent (error ${e.toExponential(2)})`);
      }
    }
  }
  return cache;
}

/** World rotation of part p relative to its rest rotation, R·R0⁻¹ (allocates; build time only). */
function relRot(rig: RigInfo, states: Float64Array, p: number): [number, number, number, number] {
  const o = 7 * p + 3, ro = 4 * p;
  const ax = states[o]!, ay = states[o + 1]!, az = states[o + 2]!, aw = states[o + 3]!;
  const bx = -rig.partRestRotation[ro]!, by = -rig.partRestRotation[ro + 1]!, bz = -rig.partRestRotation[ro + 2]!, bw = rig.partRestRotation[ro + 3]!;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
}

function anatomy(rig: RigInfo): AnatomyCache {
  let a = anatomyCaches.get(rig);
  if (!a) {
    a = buildAnatomy(rig);
    anatomyCaches.set(rig, a);
  }
  return a;
}

/**
 * Build (once per rig) and validate the anatomical mapping; throws if the rig's
 * left/right definitions are not mirror images or a DOF cannot be mapped. Called
 * by createBehaviourStack, so every spawned character is checked.
 */
export function validateAnatomy(rig: RigInfo): void {
  anatomy(rig);
}

/** Description of the derived mapping (for docs, tools and tests). */
export interface AnatomyMapping {
  readonly joint: string;
  readonly class: AnatomicalClass;
  readonly dofs: readonly { readonly dof: AnatomicalDof; readonly axis: 'hinge' | 'swing1' | 'swing2' | 'twist'; readonly sign: 1 | -1 }[];
}

export function describeAnatomy(rig: RigInfo): AnatomyMapping[] {
  const a = anatomy(rig);
  const c = rigCache(rig);
  const out: AnatomyMapping[] = [];
  for (let j = 0; j < c.J; j++) {
    const k = a.cls[j];
    if (!k || a.count[j] === 0) continue;
    out.push({
      joint: rig.jointNames[j]!,
      class: k,
      dofs: a.names[j]!.map((dof, i) => ({
        dof,
        axis: c.kind[j] === KIND_HINGE ? 'hinge' as const : (['swing1', 'swing2', 'twist'] as const)[a.raw[3 * j + i]!]!,
        sign: a.sign[3 * j + i]! > 0 ? 1 as const : -1 as const,
      })),
    });
  }
  return out;
}

// ---------------------------------------------------------------------------
// Public API

function resolveJoint(rig: RigInfo, joint: string | number, fn: string): number {
  if (typeof joint === 'number') {
    if (!(joint >= 0 && joint < rig.jointCount) || !Number.isInteger(joint)) throw new RangeError(`${fn}: joint index ${joint} out of range [0, ${rig.jointCount})`);
    return joint;
  }
  const j = rig.jointIndex(joint);
  if (j < 0) throw new RangeError(`${fn}: unknown joint '${joint}'. Valid: ${rig.jointNames.join(', ')}`);
  return j;
}

function noDofs(rig: RigInfo, j: number, fn: string): never {
  throw new TypeError(`${fn}: ${rig.jointNames[j]} has no anatomical degrees of freedom (unrecognised joint name); use the low-level setSwingTwist / setHingeAngle / setQuat`);
}

function badDof(rig: RigInfo, a: AnatomyCache, j: number, key: string, fn: string): never {
  throw new RangeError(`${fn}: '${key}' is not a degree of freedom of ${rig.jointNames[j]}. Valid: ${a.names[j]!.join(', ')}`);
}

/** Valid DOF names of a joint (empty for joints without an anatomical class). */
export function jointDofs(rig: RigInfo, joint: string | number): readonly AnatomicalDof[] {
  return anatomy(rig).names[resolveJoint(rig, joint, 'jointDofs')]!;
}

/** Global DOF ids (switch keys for named property access, which V8 keeps allocation-free). */
const DOF_ID: Readonly<Record<AnatomicalDof, number>> = {
  flexion: 0, abduction: 1, rotation: 2, dorsiflexion: 3, inversion: 4,
  radialDeviation: 5, pronation: 6, elevation: 7, protraction: 8, lateralBend: 9,
};
type AnyAngles = { readonly [D in AnatomicalDof]?: unknown };
type AnyAnglesOut = { [D in AnatomicalDof]?: number };
const vals = new Float64Array(3);
const present = new Uint8Array(3);

/** vals[i] / present[i] = angles[DOF id] (named loads). */
function loadDof(angles: AnyAngles, id: number, i: number): void {
  let v: unknown;
  switch (id) {
    case 0: v = angles.flexion; break;
    case 1: v = angles.abduction; break;
    case 2: v = angles.rotation; break;
    case 3: v = angles.dorsiflexion; break;
    case 4: v = angles.inversion; break;
    case 5: v = angles.radialDeviation; break;
    case 6: v = angles.pronation; break;
    case 7: v = angles.elevation; break;
    case 8: v = angles.protraction; break;
    default: v = angles.lateralBend; break;
  }
  if (v === undefined) {
    present[i] = 0;
    vals[i] = 0;
  } else {
    present[i] = 1;
    vals[i] = typeof v === 'number' ? v : Number.NaN;
  }
}

/** out[DOF id] = src[i] (named stores). */
function storeDof(out: AnyAnglesOut, id: number, src: Float64Array, i: number): void {
  switch (id) {
    case 0: out.flexion = src[i]!; break;
    case 1: out.abduction = src[i]!; break;
    case 2: out.rotation = src[i]!; break;
    case 3: out.dorsiflexion = src[i]!; break;
    case 4: out.inversion = src[i]!; break;
    case 5: out.radialDeviation = src[i]!; break;
    case 6: out.pronation = src[i]!; break;
    case 7: out.elevation = src[i]!; break;
    case 8: out.protraction = src[i]!; break;
    default: out.lateralBend = src[i]!; break;
  }
}

/** Fill raw3 from anatomical values times k (e.g. DEG); validates DOF names and values. */
function toRaw(rig: RigInfo, a: AnatomyCache, j: number, angles: AnyAngles, k: number, fn: string): void {
  const n = a.count[j]!;
  if (n === 0) noDofs(rig, j, fn);
  let given = 0;
  for (let i = 0; i < n; i++) {
    loadDof(angles, a.dofId[3 * j + i]!, i);
    given += present[i]!;
  }
  // Any other own key is a misspelt or foreign DOF. Counting keys with for-in is cheap and allocation-free
  // for ordinary object literals; the slow path (building the message) only runs on error.
  let keys = 0;
  for (const key in angles) {
    if (Object.hasOwn(angles, key)) keys++;
  }
  if (keys !== given) {
    for (const key of Object.keys(angles)) if (!a.names[j]!.includes(key as AnatomicalDof)) badDof(rig, a, j, key, fn);
  }
  raw3[0] = 0; raw3[1] = 0; raw3[2] = 0;
  for (let i = 0; i < n; i++) {
    if (present[i] === 0) continue;
    const v = vals[i]!;
    if (!Number.isFinite(v)) throw new RangeError(`${fn}: ${rig.jointNames[j]}.${a.names[j]![i]} must be a finite number`);
    const r = a.raw[3 * j + i]!;
    raw3[r] = raw3[r]! + a.sign[3 * j + i]! * v * k;
  }
}

/**
 * Set joint `joint` (name or index) from anatomical angles in RADIANS (see the
 * vocabulary in the file header; omitted DOFs = 0, i.e. this sets the whole
 * joint). Misspelt or foreign DOF names are compile errors for literal joint
 * names and throw at runtime otherwise. With `clampToLimits` (default true) the
 * result is clamped into the physics limits (clampJointToLimits). Returns the
 * clamping correction (rad), 0 when within limits. Allocation-free with a
 * reused angles object and a joint INDEX (resolve names once, at creation).
 * Note: if one call site passes many differently-shaped angle objects, V8's
 * property loads go megamorphic and box the numbers (~70 B per call, measured).
 * That is harmless young garbage, but keep one constant-shape object per call
 * site on hot paths.
 */
export function setJointAngles<N extends string = string>(
  rig: RigInfo, pose: PoseArray, joint: N | number, angles: NoInfer<JointAngles<N>>, clampToLimits = true,
): number {
  const c = rigCache(rig);
  const a = anatomy(rig);
  const j = resolveJoint(rig, joint, 'setJointAngles');
  if (pose.length !== c.J * 4) throw new RangeError(`setJointAngles: pose has length ${pose.length}, expected ${c.J * 4}`);
  toRaw(rig, a, j, angles as AnyAngles, 1, 'setJointAngles');
  writeRawArr(c, j, raw3, pose, 4 * j);
  return clampToLimits ? clampJointInternal(c, pose, j) : 0;
}

/**
 * Fast positional form of setJointAngles for hot paths: `values[i]` (radians) is
 * the joint's i-th anatomical DOF in jointDofs(rig, joint) order, i.e. the
 * ANATOMY order of its class (spine: flexion, lateralBend, rotation; shoulder/hip:
 * flexion, abduction, rotation; clavicle: elevation, protraction, rotation;
 * wrist: flexion, radialDeviation, pronation; ankle: dorsiflexion, inversion,
 * rotation; elbow/knee: flexion). Extra entries are ignored. Joint INDEX only.
 * Unlike the object form, it never touches property names, so it allocates
 * nothing whatever the call pattern. Returns the clamp correction (rad).
 */
export function setJointDofs(rig: RigInfo, pose: PoseArray, joint: number, values: ArrayLike<number>, clampToLimits = true): number {
  writeJointDofs(rig, pose, joint, values, clampToLimits);
  return clampToLimits ? CLAMP_OUT[0]! : 0;
}

/** As setJointDofs without the return value (hot paths: a returned double is boxed). The clamp correction is left in poseKernels' CLAMP_OUT[0]. */
export function writeJointDofs(rig: RigInfo, pose: PoseArray, joint: number, values: ArrayLike<number>, clampToLimits = true): void {
  const c = rigCache(rig);
  const a = anatomy(rig);
  const j = joint;
  if (!(j >= 0 && j < c.J)) throw new RangeError(`setJointDofs: joint index ${j} out of range`);
  const n = a.count[j]!;
  if (n === 0) noDofs(rig, j, 'setJointDofs');
  raw3[0] = 0; raw3[1] = 0; raw3[2] = 0;
  for (let i = 0; i < n; i++) {
    const v = values[i]!;
    if (!Number.isFinite(v)) throw new RangeError(`setJointDofs: ${rig.jointNames[j]}.${a.names[j]![i]} must be a finite number`);
    const r = a.raw[3 * j + i]!;
    raw3[r] = raw3[r]! + a.sign[3 * j + i]! * v;
  }
  writeRawArr(c, j, raw3, pose, 4 * j);
  if (clampToLimits) clampJointInto(c, pose, j);
}

/**
 * Read joint `joint`'s anatomical angles (radians) from `pose` into `out`
 * (allocated when omitted; pass a reused object in hot code). Inverse of
 * setJointAngles for swings < 180°.
 */
export function getJointAngles<N extends string = string>(
  rig: RigInfo, pose: PoseArray, joint: N | number, out?: JointAnglesOut<N>,
): JointAnglesOut<N> {
  const c = rigCache(rig);
  const a = anatomy(rig);
  const j = resolveJoint(rig, joint, 'getJointAngles');
  const n = a.count[j]!;
  if (n === 0) noDofs(rig, j, 'getJointAngles');
  readRawArr(c, j, pose, 4 * j, raw3);
  const r = (out ?? {}) as AnyAnglesOut;
  for (let i = 0; i < n; i++) {
    vals[i] = a.sign[3 * j + i]! * raw3[a.raw[3 * j + i]!]!;
    storeDof(r, a.dofId[3 * j + i]!, vals, i);
  }
  return r as JointAnglesOut<N>;
}

// ---------------------------------------------------------------------------
// Pose-spec support (degrees), used by definePose / writePose

/** True when `spec` is a non-empty object whose keys are all anatomical DOF names. Throws on a mix with raw keys. */
export function isAnatomicalSpec(spec: object, label: string): boolean {
  const keys = Object.keys(spec);
  if (keys.length === 0) return false;
  const anat = keys.filter((k) => ALL_DOFS.has(k));
  if (anat.length === 0) return false;
  if (anat.length !== keys.length) {
    const other = keys.filter((k) => !ALL_DOFS.has(k));
    throw new TypeError(`${label}: unknown or mixed fields ${other.map((k) => `'${k}'`).join(', ')} next to anatomical ${anat.map((k) => `'${k}'`).join(', ')}. ` +
      `Use only anatomical DOFs (${[...ALL_DOFS].join(', ')}) or only raw swing1/swing2/twist`);
  }
  return true;
}

/** Write an anatomical spec in DEGREES into out (no clamping). */
export function writeAnatomicalDeg(rig: RigInfo, out: PoseArray, joint: number, spec: AnatomicalDeg, label: string): void {
  const c = rigCache(rig);
  const a = anatomy(rig);
  toRaw(rig, a, joint, spec as AnyAngles, Math.PI / 180, label);
  writeRawArr(c, joint, raw3, out, 4 * joint);
}
