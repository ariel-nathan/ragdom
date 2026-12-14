/**
 * Per-rig derived data (joint axes, limits in radians, anchors, mirror pairs,
 * scratch buffers), computed once per RigInfo and cached in a WeakMap so the
 * pose helpers can run allocation-free.
 */
import type { JointDef, RigInfo } from '../rig/types.js';
import { createLimitFrames } from '../rig/limits.js';
import { hypot3 } from '../core/math.js';
import { spineSplitOf } from '../rig/variants.js';
import { HUMANOID } from '../rig/humanoid.js';
import { createRigInfo } from '../rig/rigInfo.js';

export const KIND_HINGE = 0;
export const KIND_SWING_TWIST = 1;

export interface RigCache {
  readonly J: number;
  readonly P: number;
  /** KIND_HINGE | KIND_SWING_TWIST per joint. */
  readonly kind: Uint8Array;
  /** 1 when the swing limit is an elliptical cone. */
  readonly cone: Uint8Array;
  /** Hinge axis, or twist axis for swing-twist joints (unit, anatomical), 3 per joint. */
  readonly axis: Float64Array;
  /** Swing axes (unit, anatomical), 3 per joint; zero for hinges. */
  readonly s1: Float64Array;
  readonly s2: Float64Array;
  /**
   * Limits in radians, 6 per joint:
   * hinge: [min, max, 0, 0, 0, 0]; swing-twist: [s1min, s1max, s2min, s2max, twmin, twmax].
   */
  readonly lim: Float64Array;
  /**
   * Physics-limit model of swing-twist joints, identical to rig/limits.ts (and the
   * Jolt backend): constraint frames CS1 (parent, centred on the swing ranges) and
   * CS2 (child) as quaternions in anatomical axes, 4 per joint, and the symmetric
   * half angles (rad) about CS Z (= swing1, halfN) and CS Y (halfP). Twist limits
   * are lim[4], lim[5]. Zero/identity for hinges.
   */
  readonly cs1: Float64Array;
  readonly cs2: Float64Array;
  readonly halfN: Float64Array;
  readonly halfP: Float64Array;
  /** Rest joint anchor (world, character at origin), 3 per joint. */
  readonly anchor: Float64Array;
  /** Mirror partner joint (by `_l`/`_r` name), itself for midline joints. */
  readonly mirror: Int32Array;
  /** Joint definitions, by joint index. */
  readonly defs: readonly JointDef[];
  /**
   * Split-spine rigs (rig/variants.ts): per joint, the follower of a leader joint (else -1) and the leader of a follower
   * joint (else -1). All -1 on today's rig. A pose drives the pair through its leader (the muscles give each joint half of
   * D_leader · D_follower), so forwardKinematics and clampPoseToLimits read the pair the same way.
   */
  readonly splitFollower: Int32Array;
  readonly splitLeader: Int32Array;
  /** Scratch buffers (single-threaded use only, never held across calls). */
  readonly scratchPose: Float32Array;
  readonly scratchStates: Float64Array;
}

const caches = new WeakMap<RigInfo, RigCache>();
let legacyRig: RigInfo | undefined;
const DEG = Math.PI / 180;

function unit3(v: readonly number[], what: string): [number, number, number] {
  const l = hypot3(v[0]!, v[1]!, v[2]!);
  if (!(l > 1e-9)) throw new Error(`rig: zero axis for ${what}`);
  return [v[0]! / l, v[1]! / l, v[2]! / l];
}

/** Name of the mirror partner of a joint/part name, or null for midline names. */
export function mirrorName(name: string): string | null {
  if (name.endsWith('_l')) return `${name.slice(0, -2)}_r`;
  if (name.endsWith('_r')) return `${name.slice(0, -2)}_l`;
  return null;
}

export function rigCache(rig: RigInfo): RigCache {
  const hit = caches.get(rig);
  if (hit) return hit;
  const J = rig.jointCount;
  const P = rig.partCount;
  const kind = new Uint8Array(J);
  const cone = new Uint8Array(J);
  const axis = new Float64Array(J * 3);
  const s1 = new Float64Array(J * 3);
  const s2 = new Float64Array(J * 3);
  const lim = new Float64Array(J * 6);
  const anchor = new Float64Array(J * 3);
  const mirror = new Int32Array(J);
  const cs1 = new Float64Array(J * 4);
  const cs2 = new Float64Array(J * 4);
  const halfN = new Float64Array(J);
  const halfP = new Float64Array(J);
  const defs: JointDef[] = [];
  const partByName = new Map(rig.def.parts.map((p) => [p.name, p]));
  // single source of truth for the limit model: the rig's own frames (rig/limits.ts), which the
  // physics backend and limitViolation use; nothing is re-derived here
  const frames = createLimitFrames(rig);

  for (let i = 0; i < P; i++) {
    const parent = rig.partParent[i]!;
    if (parent >= i) throw new Error(`rig: part ${rig.partNames[i]} precedes its parent; parents must come first`);
  }

  for (let j = 0; j < J; j++) {
    const child = rig.jointChild[j]!;
    const part = partByName.get(rig.partNames[child]!);
    const def = part?.joint;
    if (!def) throw new Error(`rig: no joint definition for joint ${j} (${rig.jointNames[j]})`);
    defs.push(def);
    anchor.set(def.anchor, 3 * j);
    if (def.type === 'hinge') {
      kind[j] = KIND_HINGE;
      axis.set(unit3(def.axis, def.name), 3 * j);
      lim[6 * j] = def.range[0] * DEG;
      lim[6 * j + 1] = def.range[1] * DEG;
      cs1[4 * j + 3] = 1;
      cs2[4 * j + 3] = 1;
    } else {
      kind[j] = KIND_SWING_TWIST;
      cone[j] = def.swingType === 'cone' ? 1 : 0;
      axis.set(unit3(def.twistAxis, def.name), 3 * j);
      s1.set(unit3(def.swing1.axis, def.name), 3 * j);
      s2.set(unit3(def.swing2.axis, def.name), 3 * j);
      lim[6 * j] = def.swing1.range[0] * DEG;
      lim[6 * j + 1] = def.swing1.range[1] * DEG;
      lim[6 * j + 2] = def.swing2.range[0] * DEG;
      lim[6 * j + 3] = def.swing2.range[1] * DEG;
      const f = frames[j]!;
      if (f.type !== 'swingTwist') throw new Error(`rig: ${def.name}: limit frame type mismatch`);
      lim[6 * j + 4] = f.twistMin;
      lim[6 * j + 5] = f.twistMax;
      cone[j] = f.cone ? 1 : 0;
      cs1.set(f.cs1, 4 * j);
      cs2.set(f.cs2, 4 * j);
      halfN[j] = f.halfNormal;
      halfP[j] = f.halfPlane;
      if (!(f.halfNormal < Math.PI && f.halfPlane < Math.PI)) throw new Error(`rig: ${def.name}: swing ranges wider than 360° are not supported`);
    }
  }

  // spine4 variant: behaviours drive the leader joint of each split pair as today's joint (the muscles split its target
  // over the pair), so the pose helpers clamp, ease and decompose it with today's joint and limits; the follower keeps
  // its own (half) definition. Physics limits (rig.def, rig/limits.ts) are untouched.
  const split = spineSplitOf(rig.def);
  const splitFollower = new Int32Array(J).fill(-1), splitLeader = new Int32Array(J).fill(-1);
  if (split) {
    legacyRig ??= createRigInfo(HUMANOID);
    const lc = rigCache(legacyRig);
    for (const pr of split.pairs) {
      const j = rig.jointIndex(pr.leader), k = legacyRig.jointIndex(pr.leader);
      kind[j] = lc.kind[k]!; cone[j] = lc.cone[k]!; halfN[j] = lc.halfN[k]!; halfP[j] = lc.halfP[k]!;
      for (let i = 0; i < 3; i++) { axis[3 * j + i] = lc.axis[3 * k + i]!; s1[3 * j + i] = lc.s1[3 * k + i]!; s2[3 * j + i] = lc.s2[3 * k + i]!; anchor[3 * j + i] = lc.anchor[3 * k + i]!; }
      for (let i = 0; i < 4; i++) { cs1[4 * j + i] = lc.cs1[4 * k + i]!; cs2[4 * j + i] = lc.cs2[4 * k + i]!; }
      for (let i = 0; i < 6; i++) lim[6 * j + i] = lc.lim[6 * k + i]!;
      defs[j] = lc.defs[k]!;
      const f = rig.jointIndex(pr.follower);
      if (f >= 0) { splitFollower[j] = f; splitLeader[f] = j; }
    }
  }

  for (let j = 0; j < J; j++) {
    const name = rig.jointNames[j]!;
    const partner = mirrorName(name);
    const m = partner === null ? -1 : rig.jointIndex(partner);
    mirror[j] = m >= 0 ? m : j;
  }

  const cache: RigCache = {
    J, P, kind, cone, axis, s1, s2, lim, cs1, cs2, halfN, halfP, anchor, mirror, defs, splitFollower, splitLeader,
    scratchPose: new Float32Array(J * 4),
    scratchStates: new Float64Array(P * 7),
  };
  caches.set(rig, cache);
  return cache;
}
