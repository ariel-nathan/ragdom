/**
 * Pose authoring helpers. A pose is a PoseArray of J joint deltas D_j (x,y,z,w
 * per joint) in ANATOMICAL axes (X = character's left, Y = up, Z = forward);
 * identity = rest. See POSE CONVENTION in rig/types.ts.
 *
 * Units: every function here takes RADIANS, except `definePose` / `writePose`,
 * whose hand-written specs are in DEGREES.
 *
 * All `set*` / `get*` / `clamp*` / `mirror*` / `blend*` functions write into
 * existing arrays and never allocate (safe inside Behaviour.update). Passing a
 * joint of the wrong type (e.g. a hinge to setSwingTwist) or an out-of-range
 * index throws: that is a programming error, not a runtime condition.
 *
 * Swing-twist angle convention (used by setSwingTwist / getSwingTwist /
 * clamping / definePose):
 *     D = S · T
 * where T is a rotation of `twist` about the joint's rest twist axis t, and S is
 * the single rotation whose rotation vector is swing1·s1 + swing2·s2 (s1, s2 =
 * the definition's swing axes, both perpendicular to t). Since S·T = T'·S with
 * T' the same twist about the SWUNG segment axis S·t, this is "swing the segment,
 * then twist it about its own (new) axis". A swing about a single axis gives
 * exactly that anatomical angle (e.g. hip flexion alone), and S carries no
 * twist, which matches the swing/twist split used by swing-twist constraints.
 * Angles are signed rotations about the definition's axes; e.g. hip_l flexion is
 * swing1 < 0 (axis +X) but hip_r flexion is swing1 > 0 (its axis is −X). Use
 * `mirrorPose` or definePose's symmetric keys rather than hand-mirroring signs.
 */
import type { PoseArray, RigInfo } from '../rig/types.js';
import { angleBetween, clamp, mulInto, normalizeAt, slerpInto } from './quat.js';
import { KIND_HINGE, KIND_SWING_TWIST, rigCache, type RigCache } from './rigCache.js';
import { clampJointInternal, clampSTPhysics, composeST, decomposeST, twistAngleAbout, writeAxisAngle } from './poseKernels.js';
import {
  isAnatomicalSpec, writeAnatomicalDeg, type AnatomicalDeg, type AnatomicalDof, type DofsOf, type JointAngles, type SpineJointName,
} from './anatomy.js';

const DEG = Math.PI / 180;

// Module scratch (single-threaded, never held across calls).
const q0 = new Float64Array(4);
const q1 = new Float64Array(4);
const ang = new Float64Array(3);

function checkJoint(c: RigCache, joint: number): void {
  if (!(joint >= 0 && joint < c.J) || !Number.isInteger(joint)) throw new RangeError(`joint index ${joint} out of range [0, ${c.J})`);
}

/** Split-spine rig: pose[l] := pose[l] · pose[f], pose[f] := identity (exactly unchanged when pose[f] is identity). */
function foldFollower(pose: PoseArray, l: number, f: number): void {
  const a = 4 * l, b = 4 * f;
  const bx = pose[b]!, by = pose[b + 1]!, bz = pose[b + 2]!, bw = pose[b + 3]!;
  if (bx === 0 && by === 0 && bz === 0 && bw === 1) return;
  const ax = pose[a]!, ay = pose[a + 1]!, az = pose[a + 2]!, aw = pose[a + 3]!;
  pose[a] = aw * bx + ax * bw + ay * bz - az * by;
  pose[a + 1] = aw * by - ax * bz + ay * bw + az * bx;
  pose[a + 2] = aw * bz + ax * by - ay * bx + az * bw;
  pose[a + 3] = aw * bw - ax * bx - ay * by - az * bz;
  pose[b] = 0; pose[b + 1] = 0; pose[b + 2] = 0; pose[b + 3] = 1;
}

function checkPose(c: RigCache, pose: PoseArray, what = 'pose'): void {
  if (pose.length !== c.J * 4) throw new RangeError(`${what} has length ${pose.length}, expected ${c.J * 4} (4 per joint)`);
}

function jointLabel(rig: RigInfo, joint: number): string {
  return `${rig.jointNames[joint]} (#${joint})`;
}

// ---------------------------------------------------------------------------
// Basic writes

/** New identity (rest) pose for a rig or a joint count. Allocates; call outside update. */
export function createPose(rigOrJointCount: RigInfo | number): PoseArray {
  const J = typeof rigOrJointCount === 'number' ? rigOrJointCount : rigOrJointCount.jointCount;
  const p = new Float32Array(J * 4);
  for (let j = 0; j < J; j++) p[4 * j + 3] = 1;
  return p;
}

/** Reset the whole pose to rest (identity everywhere). */
export function setPoseIdentity(pose: PoseArray): void {
  for (let i = 0; i < pose.length; i += 4) {
    pose[i] = 0; pose[i + 1] = 0; pose[i + 2] = 0; pose[i + 3] = 1;
  }
}

/** D_joint = identity (rest). */
export function setIdentity(pose: PoseArray, joint: number): void {
  const o = 4 * joint;
  if (!(o >= 0 && o + 3 < pose.length)) throw new RangeError(`joint index ${joint} out of range`);
  pose[o] = 0; pose[o + 1] = 0; pose[o + 2] = 0; pose[o + 3] = 1;
}

/** D_joint = q (x, y, z, w), renormalised (zero/NaN → identity). */
export function setQuat(pose: PoseArray, joint: number, q: ArrayLike<number>): void {
  const o = 4 * joint;
  if (!(o >= 0 && o + 3 < pose.length)) throw new RangeError(`joint index ${joint} out of range`);
  pose[o] = q[0]!; pose[o + 1] = q[1]!; pose[o + 2] = q[2]!; pose[o + 3] = q[3]!;
  normalizeAt(pose, o);
}

/** Read D_joint into out[0..3]. Returns out. */
export function getQuat<T extends Float64Array | Float32Array | number[]>(pose: PoseArray, joint: number, out: T): T {
  const o = 4 * joint;
  out[0] = pose[o]!; out[1] = pose[o + 1]!; out[2] = pose[o + 2]!; out[3] = pose[o + 3]!;
  return out;
}

/** D_joint = rotation of `angle` rad about `axis` (anatomical axes; normalised here; zero axis → identity). */
export function setAxisAngle(pose: PoseArray, joint: number, axis: ArrayLike<number>, angle: number): void {
  const o = 4 * joint;
  if (!(o >= 0 && o + 3 < pose.length)) throw new RangeError(`joint index ${joint} out of range`);
  const ax = axis[0]!, ay = axis[1]!, az = axis[2]!;
  const l = Math.sqrt(ax * ax + ay * ay + az * az);
  if (!(l > 1e-12) || !Number.isFinite(angle)) {
    pose[o] = 0; pose[o + 1] = 0; pose[o + 2] = 0; pose[o + 3] = 1;
    return;
  }
  const s = Math.sin(angle / 2) / l;
  pose[o] = ax * s; pose[o + 1] = ay * s; pose[o + 2] = az * s; pose[o + 3] = Math.cos(angle / 2);
}

// ---------------------------------------------------------------------------
// Hinges

/**
 * Flex a hinge to `angle` rad about its own axis (positive = flexion), clamped
 * to the joint range. Returns the clamped-off amount, requested − applied (0
 * when within range).
 */
export function setHingeAngle(rig: RigInfo, pose: PoseArray, joint: number, angle: number): number {
  const c = rigCache(rig);
  checkJoint(c, joint);
  if (c.kind[joint] !== KIND_HINGE) throw new TypeError(`setHingeAngle: ${jointLabel(rig, joint)} is not a hinge`);
  const a = Number.isFinite(angle) ? angle : 0;
  const applied = clamp(a, c.lim[6 * joint]!, c.lim[6 * joint + 1]!);
  writeAxisAngle(pose, 4 * joint, c.axis, 3 * joint, applied);
  return a - applied;
}

/** Hinge angle (rad) of D_joint about the hinge axis (off-axis components ignored). */
export function getHingeAngle(rig: RigInfo, pose: PoseArray, joint: number): number {
  const c = rigCache(rig);
  checkJoint(c, joint);
  if (c.kind[joint] !== KIND_HINGE) throw new TypeError(`getHingeAngle: ${jointLabel(rig, joint)} is not a hinge`);
  return twistAngleAbout(pose, 4 * joint, c.axis, 3 * joint);
}


// ---------------------------------------------------------------------------
// Swing-twist joints

/** Mutable result of getSwingTwist (radians). */
export interface SwingTwistAngles {
  swing1: number;
  swing2: number;
  twist: number;
}


/**
 * LOW-LEVEL: prefer `setJointAngles` (anatomy.ts), whose signs mean the same
 * motion on both sides. Sets a swing-twist joint from signed angles (rad) about
 * the DEFINITION's swing1 axis, swing2 axis and twist axis, composed as
 * documented in the file header (right-side axes are mirrored, so e.g. hip_r
 * flexion is swing1 > 0). With `clampToLimits` (default true) the result is then
 * clamped into the physics limits (see clampJointToLimits). Returns the clamping
 * correction (rad, the rotation angle between requested and applied D), 0 when
 * within limits.
 */
export function setSwingTwist(
  rig: RigInfo, pose: PoseArray, joint: number, swing1: number, swing2: number, twist: number, clampToLimits = true,
): number {
  const c = rigCache(rig);
  checkJoint(c, joint);
  if (c.kind[joint] !== KIND_SWING_TWIST) throw new TypeError(`setSwingTwist: ${jointLabel(rig, joint)} is a hinge; use setHingeAngle`);
  composeST(c, joint, Number.isFinite(swing1) ? swing1 : 0, Number.isFinite(swing2) ? swing2 : 0, Number.isFinite(twist) ? twist : 0, pose, 4 * joint);
  // (a split-spine leader is clamped as its pair: clampJointInternal)
  return clampToLimits ? (c.splitFollower[joint]! >= 0 ? clampJointInternal(c, pose, joint) : clampSTPhysics(c, joint, pose, 4 * joint)) : 0;
}

/** Read a swing-twist joint's angles (rad) into `out` (exact inverse of setSwingTwist for swings < 180°). */
export function getSwingTwist(rig: RigInfo, pose: PoseArray, joint: number, out: SwingTwistAngles): SwingTwistAngles {
  const c = rigCache(rig);
  checkJoint(c, joint);
  if (c.kind[joint] !== KIND_SWING_TWIST) throw new TypeError(`getSwingTwist: ${jointLabel(rig, joint)} is a hinge; use getHingeAngle`);
  decomposeST(c, joint, pose, 4 * joint, ang);
  out.swing1 = ang[0]!;
  out.swing2 = ang[1]!;
  out.twist = ang[2]!;
  return out;
}

/**
 * Point the child segment's twist axis along `direction` (parent's anatomical
 * frame, i.e. as if the parent were at rest; need not be unit) using the
 * minimum-twist (shortest-arc) swing, then twist by `twist` rad about the
 * segment's own axis. The resulting D has a swing/twist decomposition with
 * twist exactly `twist`, unlike a single large rotation about a fixed axis.
 * For an exactly opposite direction the swing is 180° about the joint's swing1
 * axis. Swing-twist joints only (hinges: use setHingeAngle). Not clamped; call
 * clampJointToLimits if needed. Returns the swing angle (rad).
 */
export function aimSegment(rig: RigInfo, pose: PoseArray, joint: number, direction: ArrayLike<number>, twist = 0): number {
  const c = rigCache(rig);
  checkJoint(c, joint);
  if (c.kind[joint] !== KIND_SWING_TWIST) throw new TypeError(`aimSegment: ${jointLabel(rig, joint)} is a hinge; use setHingeAngle`);
  const b = 3 * joint;
  let dx = direction[0]!, dy = direction[1]!, dz = direction[2]!;
  const dl = Math.sqrt(dx * dx + dy * dy + dz * dz);
  if (!(dl > 1e-12)) throw new RangeError('aimSegment: direction must be non-zero and finite');
  dx /= dl; dy /= dl; dz /= dl;
  const tx = c.axis[b]!, ty = c.axis[b + 1]!, tz = c.axis[b + 2]!;
  const d = clamp(tx * dx + ty * dy + tz * dz, -1, 1);
  let cx = ty * dz - tz * dy, cy = tz * dx - tx * dz, cz = tx * dy - ty * dx;
  const cl = Math.sqrt(cx * cx + cy * cy + cz * cz);
  let angle: number;
  if (cl < 1e-9) {
    if (d > 0) {
      angle = 0;
      cx = 0; cy = 0; cz = 0;
    } else {
      angle = Math.PI;
      cx = c.s1[b]!; cy = c.s1[b + 1]!; cz = c.s1[b + 2]!;
    }
  } else {
    angle = Math.atan2(cl, d);
    cx /= cl; cy /= cl; cz /= cl;
  }
  const s = Math.sin(angle / 2);
  q0[0] = cx * s; q0[1] = cy * s; q0[2] = cz * s; q0[3] = Math.cos(angle / 2);
  writeAxisAngle(q1, 0, c.axis, b, Number.isFinite(twist) ? twist : 0);
  mulInto(pose, 4 * joint, q0, 0, q1, 0);
  return angle;
}

// ---------------------------------------------------------------------------
// Limits

/**
 * Clamp one joint into the limits the PHYSICS enforces (same model as
 * rig/limits.ts `limitViolation` and the Jolt constraints, so a clamped pose
 * reports ~0 limit violation once tracked). Hinges are projected onto their axis
 * (off-axis rotation removed) and clamped to range; swing-twist joints are
 * clamped in the range-centred constraint frame (see clampSTPhysics). Returns
 * the rotation angle (rad) between the original and clamped D (0 when valid).
 */
export function clampJointToLimits(rig: RigInfo, pose: PoseArray, joint: number): number {
  const c = rigCache(rig);
  checkJoint(c, joint);
  return clampJointInternal(c, pose, joint);
}

/** Clamp every joint into its limits. Returns the largest per-joint correction (rad). */
export function clampPoseToLimits(rig: RigInfo, pose: PoseArray): number {
  const c = rigCache(rig);
  checkPose(c, pose);
  let worst = 0;
  // split-spine rig: a follower's rotation is folded into its leader (leader := D_l · D_f, follower := identity, the pose
  // convention; the muscles drive the pair the same either way), then the leader is clamped as the base's joint
  for (let j = 0; j < c.J; j++) if (c.splitFollower[j]! >= 0) foldFollower(pose, j, c.splitFollower[j]!);
  for (let j = 0; j < c.J; j++) {
    const e = clampJointInternal(c, pose, j);
    if (e > worst) worst = e;
  }
  return worst;
}

// ---------------------------------------------------------------------------
// Whole-pose operations

/**
 * Mirror a pose across the sagittal plane: joint j's rotation goes to its
 * `_l`/`_r` partner (midline joints map to themselves) and every rotation is
 * reflected, q = (x, y, z, w) → (x, −y, −z, w). Flexion stays flexion, a left
 * lateral bend becomes a right one. Involution. `src` and `dst` may alias.
 */
export function mirrorPose(rig: RigInfo, src: PoseArray, dst: PoseArray): void {
  const c = rigCache(rig);
  checkPose(c, src, 'src');
  checkPose(c, dst, 'dst');
  let from: PoseArray = src;
  if (src === dst) {
    c.scratchPose.set(src);
    from = c.scratchPose;
  }
  for (let j = 0; j < c.J; j++) {
    const m = 4 * c.mirror[j]!;
    const o = 4 * j;
    dst[m] = from[o]!;
    dst[m + 1] = 0 - from[o + 1]!; // "0 -" avoids producing -0
    dst[m + 2] = 0 - from[o + 2]!;
    dst[m + 3] = from[o + 3]!;
  }
}

/** out = per-joint shortest-arc slerp(a, b, t), t clamped to [0, 1]. `out` may alias a or b. */
export function blendPoses(a: PoseArray, b: PoseArray, t: number, out: PoseArray): void {
  if (a.length !== b.length || a.length !== out.length) throw new RangeError('blendPoses: poses must have equal length');
  const u = t > 0 ? (t < 1 ? t : 1) : 0;
  for (let o = 0; o < a.length; o += 4) slerpInto(out, o, a, o, b, o, u);
}

export function copyPose(src: PoseArray, dst: PoseArray): void {
  if (src.length !== dst.length) throw new RangeError('copyPose: poses must have equal length');
  if (src !== dst) dst.set(src);
}

/** Result of poseDistance: largest and RMS per-joint rotation angle between two poses (rad). */
export interface PoseDistance {
  max: number;
  rms: number;
}

/** Largest and RMS joint angle between two poses (rad). Writes into `out` if given (allocation-free), else allocates. */
export function poseDistance(a: PoseArray, b: PoseArray, out?: PoseDistance): PoseDistance {
  if (a.length !== b.length) throw new RangeError('poseDistance: poses must have equal length');
  const r = out ?? { max: 0, rms: 0 };
  let max = 0, sum = 0;
  const J = a.length / 4;
  for (let o = 0; o < a.length; o += 4) {
    const angle = angleBetween(a, o, b, o);
    if (angle > max) max = angle;
    sum += angle * angle;
  }
  r.max = max;
  r.rms = J > 0 ? Math.sqrt(sum / J) : 0;
  return r;
}

// ---------------------------------------------------------------------------
// Named poses (degrees)

/** Swing-twist joint angles in DEGREES (omitted = 0). */
export interface SwingTwistDeg {
  readonly swing1?: number;
  readonly swing2?: number;
  readonly twist?: number;
}
/** Aim a swing-twist segment along a direction (parent anatomical frame) with optional twist in DEGREES. */
export interface AimDeg {
  readonly aim: readonly [number, number, number];
  readonly twist?: number;
}
/**
 * One joint of a pose spec, in DEGREES:
 *  - RECOMMENDED: anatomical angles, the same on both sides, e.g. `{ flexion: 30, abduction: 10 }`
 *    (vocabulary in anatomy.ts; works for hinges too: `{ flexion: 90 }`);
 *  - low-level: a number (hinge angle about the definition's axis), raw
 *    `{ swing1, swing2, twist }` about the definition's axes (side-dependent signs!),
 *    or `{ aim: [x, y, z], twist? }`.
 */
export type JointSpec = number | AnatomicalDeg | SwingTwistDeg | AimDeg;
/**
 * Keys are joint names (`knee_l`) or SYMMETRIC base names (`knee` when both
 * `knee_l` and `knee_r` exist): a symmetric entry is written to the left joint
 * as given and to the right joint MIRRORED, so `{ hip: { flexion: 30 } }` flexes
 * both hips 30°. Using both `hip` and `hip_l` in one spec throws.
 */
export type PoseSpec = Readonly<Record<string, JointSpec>>;

type RawSpecKey = 'swing1' | 'swing2' | 'twist' | 'aim';
type CheckJointSpec<K, V> = V extends number ? number
  : { readonly [P in keyof V]: P extends (K extends string ? DofsOf<K> : AnatomicalDof) | RawSpecKey ? V[P] : never };
/**
 * Compile-time check of a literal pose spec: each object field must be a DOF of
 * that joint's class (by name, e.g. `knee: { abduction: 5 }` is an error) or a
 * raw field. Unknown joint names are only caught at runtime (rigs vary).
 */
export type CheckedPoseSpec<S> = { readonly [K in keyof S]: CheckJointSpec<K, S[K]> };

/** Joint keys of the reference humanoid (individual and symmetric). */
export type HumanoidJointKey = SpineJointName
  | `${'clavicle' | 'shoulder' | 'elbow' | 'wrist' | 'hip' | 'knee' | 'ankle'}${'' | '_l' | '_r'}`;
/** A pose spec for the reference humanoid, typed per joint (misspelt joints and DOFs are compile errors). */
export type HumanoidPoseSpec = { readonly [K in HumanoidJointKey]?: number | JointAngles<K> | SwingTwistDeg | AimDeg };

export interface DefinePoseOptions {
  /** What to do when a joint ends up outside its limits: 'throw' (default), 'clamp' or 'ignore'. */
  readonly limits?: 'throw' | 'clamp' | 'ignore';
}

const ST_KEYS = new Set(['swing1', 'swing2', 'twist']);

function writeJointSpec(rig: RigInfo, c: RigCache, out: PoseArray, j: number, spec: JointSpec, key: string): void {
  const label = `definePose: '${key}'`;
  if (typeof spec === 'number') {
    if (!Number.isFinite(spec)) throw new RangeError(`${label}: angle must be finite`);
    if (c.kind[j] !== KIND_HINGE) {
      throw new TypeError(`${label}: ${rig.jointNames[j]} is a swing-twist joint; use anatomical angles such as { flexion }, raw { swing1, swing2, twist } or { aim }`);
    }
    writeAxisAngle(out, 4 * j, c.axis, 3 * j, spec * DEG);
    return;
  }
  if (typeof spec !== 'object' || spec === null) throw new TypeError(`${label}: expected a number or an object`);
  if (isAnatomicalSpec(spec, label)) {
    writeAnatomicalDeg(rig, out, j, spec as AnatomicalDeg, label);
    return;
  }
  if (c.kind[j] !== KIND_SWING_TWIST) throw new TypeError(`${label}: ${rig.jointNames[j]} is a hinge; use { flexion } (or its raw angle as a number)`);
  if ('aim' in spec) {
    for (const k of Object.keys(spec)) if (k !== 'aim' && k !== 'twist') throw new TypeError(`${label}: unknown field '${k}' (valid: aim, twist)`);
    const tw = spec.twist ?? 0;
    if (!Number.isFinite(tw)) throw new RangeError(`${label}: twist must be finite`);
    aimSegment(rig, out, j, spec.aim, tw * DEG);
    return;
  }
  for (const k of Object.keys(spec)) if (!ST_KEYS.has(k)) throw new TypeError(`${label}: unknown field '${k}' (valid: swing1, swing2, twist, or aim)`);
  const st = spec as SwingTwistDeg;
  const s1 = st.swing1 ?? 0, s2 = st.swing2 ?? 0, tw = st.twist ?? 0;
  if (!Number.isFinite(s1) || !Number.isFinite(s2) || !Number.isFinite(tw)) throw new RangeError(`${label}: angles must be finite`);
  composeST(c, j, s1 * DEG, s2 * DEG, tw * DEG, out, 4 * j);
}

/**
 * Write a hand-authored pose (degrees, see PoseSpec) into `out`. Joints not
 * mentioned are left at rest. Unknown names throw with the list of valid names.
 * Allocates a little (key parsing): call at creation time, not every step.
 */
export function writePose(rig: RigInfo, spec: PoseSpec, out: PoseArray, options: DefinePoseOptions = {}): PoseArray {
  const c = rigCache(rig);
  checkPose(c, out, 'out');
  setPoseIdentity(out);
  const limits = options.limits ?? 'throw';
  const touched: number[] = [];
  const explicit = new Set<string>();
  const symmetric: [string, JointSpec][] = [];
  for (const [key, value] of Object.entries(spec)) {
    const j = rig.jointIndex(key);
    if (j >= 0) {
      explicit.add(key);
      writeJointSpec(rig, c, out, j, value, key);
      touched.push(j);
      continue;
    }
    const jl = rig.jointIndex(`${key}_l`);
    const jr = rig.jointIndex(`${key}_r`);
    if (jl >= 0 && jr >= 0) {
      symmetric.push([key, value]);
      continue;
    }
    const symNames = [...new Set(rig.jointNames.filter((n) => /_[lr]$/.test(n)).map((n) => n.slice(0, -2)))]
      .filter((b) => rig.jointIndex(`${b}_l`) >= 0 && rig.jointIndex(`${b}_r`) >= 0);
    throw new RangeError(`definePose: unknown joint '${key}'. Valid joints: ${rig.jointNames.join(', ')}; symmetric: ${symNames.join(', ')}`);
  }
  for (const [key, value] of symmetric) {
    if (explicit.has(`${key}_l`) || explicit.has(`${key}_r`)) {
      throw new Error(`definePose: '${key}' conflicts with '${key}_l'/'${key}_r' in the same spec`);
    }
    const jl = rig.jointIndex(`${key}_l`);
    const jr = rig.jointIndex(`${key}_r`);
    writeJointSpec(rig, c, out, jl, value, key);
    const a = 4 * jl, b = 4 * jr;
    out[b] = out[a]!; out[b + 1] = 0 - out[a + 1]!; out[b + 2] = 0 - out[a + 2]!; out[b + 3] = out[a + 3]!;
    touched.push(jl, jr);
  }
  if (limits !== 'ignore') {
    for (const j of touched) {
      const o = 4 * j;
      const before = [out[o]!, out[o + 1]!, out[o + 2]!, out[o + 3]!];
      const err = clampJointInternal(c, out, j);
      if (err > 1e-4 && limits === 'throw') {
        throw new RangeError(`definePose: ${rig.jointNames[j]} is ${(err / DEG).toFixed(2)}° outside its limits (use { limits: 'clamp' } to clamp)`);
      }
      if (limits === 'throw') out.set(before, o); // keep exact authored value when within tolerance
    }
  }
  return out;
}

/**
 * Build a new PoseArray from a hand-authored spec in DEGREES (see PoseSpec /
 * writePose), e.g. `definePose(rig, { hip: { flexion: 30 }, knee: { flexion: 60 } })`.
 * Literal specs are checked at compile time (CheckedPoseSpec).
 */
export function definePose<const S extends PoseSpec>(rig: RigInfo, spec: S & CheckedPoseSpec<S>, options?: DefinePoseOptions): PoseArray {
  return writePose(rig, spec, createPose(rig), options);
}

/** Joint indices that have a `_l`/`_r` partner map to it; midline joints map to themselves. */
export function mirrorJointIndex(rig: RigInfo, joint: number): number {
  const c = rigCache(rig);
  checkJoint(c, joint);
  return c.mirror[joint]!;
}
