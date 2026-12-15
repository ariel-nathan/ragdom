/**
 * Mirror audit: checks that a rig definition is exactly left/right symmetric about the sagittal
 * plane (x -> -x), in the definition and in what it means.
 *
 * Mirror maps: a point p -> (-x, y, z); a rotation of angle a about n -> angle -a about mirror(n),
 * i.e. q = (x, y, z, w) -> (x, -y, -z, w). For every `_l` part the `_r` twin must have the same
 * shape, mass, friction and inertia floor, a mirrored position, rest rotation and joint anchor, and
 * the same joint type, gains and swing type. A midline part (no suffix) must be its own mirror.
 *
 * Joint conventions differ by side (a mirrored right-handed frame is left-handed, so a right joint's
 * axes are not just the mirrored left ones), so the limits are compared by what they DO: for many
 * sampled anatomical joint deltas D, the left limit's violation at D must equal the right limit's
 * violation at mirror(D) (limits.ts evaluates the limits the way the Jolt constraint enforces them).
 * The same holds for the rest-pose margin to each limit. The derived simulation values are checked
 * too: stabilised inertia, chain inertia about each joint, rest pose, solver priority.
 *
 * Engine independent. The physics side (does the solver keep a mirrored state mirrored?) is in
 * tests/integration/world/mirror.test.ts.
 */
import { qAxisAngle, type Q4 } from '../core/math.js';
import type { Quat, ShapeDesc, Vec3 } from '../core/types.js';
import { jointPriorities } from './build.js';
import { stabilisedInertia } from './inertia.js';
import { createLimitFrames, limitViolationDelta } from './limits.js';
import { createRigInfo } from './rigInfo.js';
import type { PartDef, RigDefinition } from './types.js';

export interface MirrorIssue {
  /** Left (or midline) part name. */
  readonly part: string;
  readonly field: string;
  readonly left: string;
  readonly right: string;
}

export interface MirrorAuditOptions {
  /** Absolute tolerance on lengths, masses, angles (rad), inertia. Default 1e-9. */
  readonly tolerance?: number;
  /** Sampled joint deltas per joint for the limit comparison. Default 400. */
  readonly samples?: number;
}

/** Name of the mirror twin: `_l` <-> `_r`, otherwise itself (midline). */
export function mirrorPartName(n: string): string {
  return n.endsWith('_l') ? `${n.slice(0, -2)}_r` : n.endsWith('_r') ? `${n.slice(0, -2)}_l` : n;
}
export const mirrorPoint = (v: readonly number[]): Vec3 => [-v[0]!, v[1]!, v[2]!];
export const mirrorRotation = (q: readonly number[]): Quat => [q[0]!, -q[1]!, -q[2]!, q[3]!];

const fmt = (v: unknown): string => JSON.stringify(v, (_k, x) => (typeof x === 'number' ? Number(x.toPrecision(10)) : x));
const near = (a: number, b: number, tol: number): boolean => Math.abs(a - b) <= tol;
const nearVec = (a: readonly number[], b: readonly number[], tol: number): boolean => a.length === b.length && a.every((x, i) => near(x, b[i]!, tol));
/** Same rotation (q and -q). */
const nearQuat = (a: readonly number[], b: readonly number[], tol: number): boolean => {
  const d = Math.abs(a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]! + a[3]! * b[3]!);
  return d >= 1 - tol;
};

function shapeEqual(a: ShapeDesc, b: ShapeDesc, tol: number): boolean {
  if (a.kind !== b.kind) return false;
  switch (a.kind) {
    case 'box': return nearVec(a.halfExtents, (b as typeof a).halfExtents, tol);
    case 'sphere': return near(a.radius, (b as typeof a).radius, tol);
    case 'capsule': return near(a.radius, (b as typeof a).radius, tol) && near(a.halfHeight, (b as typeof a).halfHeight, tol);
    default: return fmt(a) === fmt(b); // hulls / meshes: must be literally the same local geometry
  }
}

/** Deterministic unit-quaternion samples: random rotations up to ~200 deg plus single-axis sweeps. */
function sampleDeltas(n: number): Q4[] {
  let s = 0x2545f491;
  const rnd = (): number => {
    s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
    return s / 4294967296;
  };
  const out: Q4[] = [];
  // open interval: a half turn (d = +-180) has two swing-twist decompositions (twist +pi or -pi), so its violation is not a
  // function of the rotation; which one a limit reports depends on rounding in its frames
  for (const ax of [[1, 0, 0], [0, 1, 0], [0, 0, 1]]) for (let d = -172.5; d <= 172.5; d += 7.5) out.push(qAxisAngle(ax, (d * Math.PI) / 180));
  while (out.length < n) {
    const u = rnd() * 2 - 1, phi = rnd() * 2 * Math.PI, r = Math.sqrt(1 - u * u);
    out.push(qAxisAngle([r * Math.cos(phi), r * Math.sin(phi), u], (rnd() * 2 - 1) * 3.5));
  }
  return out;
}

/** Audit `def`; returns every mismatch found (empty: exactly mirror symmetric within the tolerance). */
export function auditMirror(def: RigDefinition, options: MirrorAuditOptions = {}): MirrorIssue[] {
  const tol = options.tolerance ?? 1e-9;
  const issues: MirrorIssue[] = [];
  const add = (part: string, field: string, l: unknown, r: unknown): void => {
    issues.push({ part, field, left: fmt(l), right: fmt(r) });
  };
  const byName = new Map(def.parts.map((p, i) => [p.name, i]));
  const pairs: [number, number][] = [];
  for (let i = 0; i < def.parts.length; i++) {
    const p = def.parts[i]!;
    if (p.name.endsWith('_r')) {
      if (!byName.has(mirrorPartName(p.name))) add(p.name, 'twin', 'missing', p.name);
      continue;
    }
    const j = byName.get(mirrorPartName(p.name));
    if (j === undefined) {
      add(p.name, 'twin', p.name, 'missing');
      continue;
    }
    pairs.push([i, j]);
  }

  // ---- definition ----
  for (const [i, j] of pairs) {
    const a = def.parts[i]!, b = def.parts[j]!;
    const n = a.name;
    if ((a.parent === null ? null : mirrorPartName(a.parent)) !== b.parent) add(n, 'parent', a.parent, b.parent);
    const mr = a.region === 'arm_l' ? 'arm_r' : a.region === 'leg_l' ? 'leg_r' : a.region;
    if (mr !== b.region) add(n, 'region', a.region, b.region);
    if (!shapeEqual(a.shape, b.shape, tol)) add(n, 'shape', a.shape, b.shape);
    if (!near(a.mass, b.mass, tol)) add(n, 'mass', a.mass, b.mass);
    if (!near(a.friction, b.friction, tol)) add(n, 'friction', a.friction, b.friction);
    if (!near(a.minInertia ?? 0, b.minInertia ?? 0, tol)) add(n, 'minInertia', a.minInertia, b.minInertia);
    if (!nearVec(mirrorPoint(a.position), b.position, tol)) add(n, 'position', a.position, b.position);
    if (!nearQuat(mirrorRotation(a.rotation), b.rotation, tol)) add(n, 'rotation', a.rotation, b.rotation);
    auditJointDefs(n, a, b, tol, add);
  }

  // ---- what the definition means in simulation ----
  const rig = createRigInfo(def);
  const inertia = stabilisedInertia(def);
  const prio = jointPriorities(rig);
  const frames = createLimitFrames(rig);
  const deltas = sampleDeltas(options.samples ?? 400);
  for (const [i, j] of pairs) {
    const n = def.parts[i]!.name;
    if (!nearVec(inertia[i]!, inertia[j]!, tol)) add(n, 'stabilisedInertia', inertia[i], inertia[j]);
    const ji = rig.partJoint[i]!, jj = rig.partJoint[j]!;
    if ((ji < 0) !== (jj < 0)) continue;
    if (ji < 0) continue;
    if (!near(rig.jointChainInertia[ji]!, rig.jointChainInertia[jj]!, tol * 10)) add(n, 'jointChainInertia', rig.jointChainInertia[ji], rig.jointChainInertia[jj]);
    if (rig.jointStiffness[ji] !== rig.jointStiffness[jj]) add(n, 'jointStiffness', rig.jointStiffness[ji], rig.jointStiffness[jj]);
    if (rig.jointMaxTorque[ji] !== rig.jointMaxTorque[jj]) add(n, 'jointMaxTorque', rig.jointMaxTorque[ji], rig.jointMaxTorque[jj]);
    if (prio[ji] !== prio[jj]) add(n, 'solverPriority', prio[ji], prio[jj]);
    const fl = frames[ji]!, fr = frames[jj]!;
    // the rest pose itself (D = identity) must sit equally deep inside both limits, and every
    // sampled delta must be equally (in)admissible on both sides
    let worst = 0, worstD: Q4 | null = null;
    for (const d of deltas) {
      const vl = limitViolationDelta(fl, d), vr = limitViolationDelta(fr, mirrorRotation(d));
      if (Math.abs(vl - vr) > worst) { worst = Math.abs(vl - vr); worstD = d; }
    }
    if (worst > 1e-6) add(n, 'limits (violation at D vs mirror(D))', worstD, `differs by ${worst.toFixed(6)} rad`);
    // rest margin: the smallest rotation about each anatomical axis that reaches the limit, both senses
    for (const ax of [[1, 0, 0], [0, 1, 0], [0, 0, 1]] as const) {
      for (const sgn of [1, -1]) {
        const ml = restMargin(fl, ax, sgn), mr = restMargin(fr, mirrorPoint(ax), -sgn);
        if (Math.abs(ml - mr) > 1e-6) add(n, `rest margin about ${fmt(ax)} sense ${sgn}`, ml, mr);
      }
    }
  }
  return issues;
}

/** Angle (rad, up to pi) of rotation about `axis` (sense `sgn`) from rest until the limit is reached. */
function restMargin(f: ReturnType<typeof createLimitFrames>[number], axis: readonly number[], sgn: number): number {
  let lo = 0, hi = Math.PI;
  if (limitViolationDelta(f, qAxisAngle(axis, sgn * hi)) <= 0) return hi;
  if (limitViolationDelta(f, [0, 0, 0, 1]) > 0) return 0;
  for (let k = 0; k < 50; k++) {
    const m = 0.5 * (lo + hi);
    if (limitViolationDelta(f, qAxisAngle(axis, sgn * m)) > 0) hi = m;
    else lo = m;
  }
  return lo;
}

function auditJointDefs(n: string, a: PartDef, b: PartDef, tol: number, add: (p: string, f: string, l: unknown, r: unknown) => void): void {
  const ja = a.joint, jb = b.joint;
  if (!ja || !jb) {
    if (ja !== jb) add(n, 'joint', ja, jb);
    return;
  }
  if (ja.type !== jb.type) {
    add(n, 'joint.type', ja.type, jb.type);
    return;
  }
  if (mirrorPartName(ja.name) !== jb.name) add(n, 'joint.name', ja.name, jb.name);
  if (!nearVec(mirrorPoint(ja.anchor), jb.anchor, tol)) add(n, 'joint.anchor', ja.anchor, jb.anchor);
  if (ja.maxTorque !== jb.maxTorque) add(n, 'joint.maxTorque', ja.maxTorque, jb.maxTorque);
  if (ja.stiffness !== jb.stiffness) add(n, 'joint.stiffness', ja.stiffness, jb.stiffness);
  if ((ja.anatomy ?? null) !== (jb.anatomy ?? null)) add(n, 'joint.anatomy', ja.anatomy, jb.anatomy);
  if (ja.type === 'swingTwist' && (jb as typeof ja).swingType !== ja.swingType) add(n, 'joint.swingType', ja.swingType, (jb as typeof ja).swingType);
}

