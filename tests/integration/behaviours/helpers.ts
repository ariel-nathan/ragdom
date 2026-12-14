/**
 * Shared helpers for the real-physics behaviour tests: world setup, state
 * reading, FK comparison.
 */
import { STATE_STRIDE, type Vec3 } from '../../../src/core/types.js';
import type { PoseArray, RigInfo } from '../../../src/rig/types.js';
import type { Character, World } from '../../../src/world/types.js';
import { forwardKinematics } from '../../../src/behaviours/index.js';
import { spineSplitOf } from '../../../src/rig/variants.js';

export const DEG = Math.PI / 180;
/** Height of the pelvis centre at rest (rig origin on the ground). */
export const PELVIS_REST_Y = 0.985;

/** Read a character's part states (STATE_STRIDE per part: pos, quat, linvel, angvel). */
export function readStates(world: World, ch: Character, out = new Float32Array(ch.rig.partCount * STATE_STRIDE)): Float32Array {
  world.backend.readStates(ch.bodies, out);
  return out;
}

/** Spawn a character whose pelvis will be pinned at `pelvisY` (pin it after spawning). */
export function spawnPinned(world: World, x: number, pelvisY = 1.3, z = 0): Character {
  const ch = world.spawnCharacter({ position: [x, pelvisY - PELVIS_REST_Y, z] });
  ch.setPinned('pelvis', true);
  return ch;
}

export function quatAngle(a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number): number {
  // robust: 2·atan2(|vec(a⁻¹b)|, |w|)
  const ax = -a[ai]!, ay = -a[ai + 1]!, az = -a[ai + 2]!, aw = a[ai + 3]!;
  const bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  const x = aw * bx + ax * bw + ay * bz - az * by;
  const y = aw * by - ax * bz + ay * bw + az * bx;
  const z = aw * bz + ax * by - ay * bx + az * bw;
  const w = aw * bw - ax * bx - ay * by - az * bz;
  return 2 * Math.atan2(Math.hypot(x, y, z), Math.abs(w));
}

export interface TrackingError {
  /** Largest angle between simulated and FK-predicted part orientations (deg). */
  maxAngDeg: number;
  /** Largest angular error among the parts moved by the commanded joint (its subtree), deg; = maxAngDeg without a joint. */
  subtreeAngDeg: number;
  /** Part with the largest angular error. */
  worstPart: string;
  /** Position error of hands / feet (m). */
  handL: number;
  handR: number;
  footL: number;
  footR: number;
}

/** FK prediction from the simulated pelvis pose, compared with the simulated parts. */
export function trackingError(rig: RigInfo, pose: PoseArray, states: Float32Array, joint: string | null = null): TrackingError {
  const P = rig.partCount;
  const fk = new Float64Array(P * 7);
  forwardKinematics(rig, pose, [states[0]!, states[1]!, states[2]!], [states[3]!, states[4]!, states[5]!, states[6]!], fk);
  const j = joint === null ? -1 : rig.jointIndex(joint);
  if (joint !== null && j < 0) throw new Error(`no joint ${joint}`);
  const inSubtree = (i: number): boolean => {
    if (j < 0) return true;
    for (let k = i; k >= 0; k = rig.partParent[k]!) if (k === rig.jointChild[j]) return true;
    return false;
  };
  let maxAng = 0, worst = 0, sub = 0;
  for (let i = 0; i < P; i++) {
    const e = quatAngle(fk, 7 * i + 3, states, STATE_STRIDE * i + 3);
    if (e > maxAng) { maxAng = e; worst = i; }
    if (inSubtree(i) && e > sub) sub = e;
  }
  const perr = (i: number): number => Math.hypot(
    fk[7 * i]! - states[STATE_STRIDE * i]!, fk[7 * i + 1]! - states[STATE_STRIDE * i + 1]!, fk[7 * i + 2]! - states[STATE_STRIDE * i + 2]!);
  return {
    maxAngDeg: maxAng / DEG, subtreeAngDeg: sub / DEG, worstPart: rig.partNames[worst]!,
    handL: perr(rig.handL), handR: perr(rig.handR), footL: perr(rig.footL), footR: perr(rig.footR),
  };
}

export function partPos(rig: RigInfo, states: Float32Array, part: string): Vec3 {
  const i = rig.partIndex(part);
  if (i < 0) throw new Error(`no part ${part}`);
  return [states[STATE_STRIDE * i]!, states[STATE_STRIDE * i + 1]!, states[STATE_STRIDE * i + 2]!];
}

/** Print a report line to stderr (vitest shows stderr of passing tests). */
export function report(line: string): void {
  process.stderr.write(`${line}\n`);
}

/**
 * Joint delta D_j = Rp0 · (Rparent⁻¹ · Rchild) · Rc0⁻¹ of the simulated character. On a split-spine rig in the pose
 * convention: a leader joint over its pair (its parent to the follower's child), a follower as identity.
 */
export function simDelta(rig: RigInfo, s: Float32Array, j: number): number[] {
  const pr = spineSplitOf(rig.def)?.pairs.find((x) => x.leader === rig.jointNames[j] || x.follower === rig.jointNames[j]);
  if (pr && pr.follower === rig.jointNames[j]) return [0, 0, 0, 1];
  return physDelta(rig, s, j, pr ? rig.jointChild[rig.jointIndex(pr.follower)]! : rig.jointChild[j]!);
}

/** The physical joint's own delta (each joint of a split pair by itself); `child` overrides the joint's child part. */
export function physDelta(rig: RigInfo, s: Float32Array, j: number, child = rig.jointChild[j]!): number[] {
  const c = child;
  const p = rig.partParent[rig.jointChild[j]!]!;
  const mul = (a: readonly number[], b: readonly number[]): number[] => [
    a[3]! * b[0]! + a[0]! * b[3]! + a[1]! * b[2]! - a[2]! * b[1]!,
    a[3]! * b[1]! - a[0]! * b[2]! + a[1]! * b[3]! + a[2]! * b[0]!,
    a[3]! * b[2]! + a[0]! * b[1]! - a[1]! * b[0]! + a[2]! * b[3]!,
    a[3]! * b[3]! - a[0]! * b[0]! - a[1]! * b[1]! - a[2]! * b[2]!,
  ];
  const conj = (q: readonly number[]): number[] => [-q[0]!, -q[1]!, -q[2]!, q[3]!];
  const q = (arr: ArrayLike<number>, o: number): number[] => [arr[o]!, arr[o + 1]!, arr[o + 2]!, arr[o + 3]!];
  const rel = mul(conj(q(s, STATE_STRIDE * p + 3)), q(s, STATE_STRIDE * c + 3));
  return mul(mul(q(rig.partRestRotation, 4 * p), rel), conj(q(rig.partRestRotation, 4 * c)));
}
