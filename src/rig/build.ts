/**
 * Instantiate a rig in a physics backend: one dynamic body per part (stabilised
 * inertia, masses unchanged), one joint per non-root part with root-first solver
 * priorities, parent/child pair collisions disabled, contacts reported.
 */
import type { Quat, Vec3 } from '../core/types.js';
import type { PhysicsBackend } from '../backend/types.js';
import { DEG } from '../core/math.js';
import { stabilisedInertia } from './inertia.js';
import type { RigInfo } from './types.js';
import { spineSplitOf } from './variants.js';

export interface BuildOptions {
  /** World position of the rig origin (point between the feet at rest). Default origin. */
  readonly position?: Vec3;
  /** Heading about +Y (rad); 0 faces +Z. Default 0. */
  readonly heading?: number;
  /** Collision group shared by all parts (required: neighbours are filtered inside it). */
  readonly group: number;
  /** Prefix for body/joint names. Default ''. */
  readonly namePrefix?: string;
  readonly allowSleep?: boolean; // default true
  /** userData echoed by queries/contacts, per part. Default: part index. */
  readonly userData?: (part: number) => number;
  readonly ccd?: boolean; // default false
}

export interface BuiltRig {
  /** Backend body id per part. */
  readonly bodies: Int32Array;
  /** Backend joint id per rig joint. */
  readonly joints: Int32Array;
}

/** Rotation about +Y by `heading`. */
export function headingQuat(heading: number): [number, number, number, number] {
  return [0, Math.sin(heading / 2), 0, Math.cos(heading / 2)];
}

function rotY(heading: number, v: ArrayLike<number>, o: number, out: number[] | Float32Array | Float64Array, oo: number): void {
  const c = Math.cos(heading), s = Math.sin(heading);
  const x = v[o]!, y = v[o + 1]!, z = v[o + 2]!;
  out[oo] = c * x + s * z;
  out[oo + 1] = y;
  out[oo + 2] = -s * x + c * z;
}

/**
 * World rest pose of every part for a rig placed at `position` with `heading`:
 * p' = position + Ry·p0,  q' = Ry·q0. Writes 3 / 4 floats per part.
 */
export function restPose(rig: RigInfo, position: Vec3, heading: number, outPos: Float64Array, outRot: Float64Array): void {
  const hq = headingQuat(heading);
  for (let i = 0; i < rig.partCount; i++) {
    rotY(heading, rig.partRestPosition, i * 3, outPos, i * 3);
    outPos[i * 3] = outPos[i * 3]! + position[0];
    outPos[i * 3 + 1] = outPos[i * 3 + 1]! + position[1];
    outPos[i * 3 + 2] = outPos[i * 3 + 2]! + position[2];
    const q = rig.partRestRotation;
    const bx = q[i * 4]!, by = q[i * 4 + 1]!, bz = q[i * 4 + 2]!, bw = q[i * 4 + 3]!;
    const ax = hq[0], ay = hq[1], az = hq[2], aw = hq[3];
    outRot[i * 4] = aw * bx + ax * bw + ay * bz - az * by;
    outRot[i * 4 + 1] = aw * by - ax * bz + ay * bw + az * bx;
    outRot[i * 4 + 2] = aw * bz + ax * by - ay * bx + az * bw;
    outRot[i * 4 + 3] = aw * bw - ax * bx - ay * by - az * bz;
  }
}

/** Root-first solver priorities (as RagdollSettings::CalculateConstraintPriorities): per part, its height in the tree. */
export function jointPriorities(rig: RigInfo): Int32Array {
  const P = rig.partCount;
  const pr = new Int32Array(P);
  for (let i = P - 1; i >= 0; i--) {
    let cur = 0;
    let j = i;
    while (j >= 0) {
      pr[j] = Math.max(pr[j]!, cur);
      cur++;
      j = rig.partParent[j]!;
    }
  }
  const out = new Int32Array(rig.jointCount);
  for (let j = 0; j < rig.jointCount; j++) out[j] = pr[rig.jointChild[j]!]!;
  return out;
}

export function buildRig(backend: PhysicsBackend, rig: RigInfo, opts: BuildOptions): BuiltRig {
  const position = opts.position ?? [0, 0, 0];
  const heading = opts.heading ?? 0;
  const prefix = opts.namePrefix ?? '';
  const def = rig.def;
  const P = rig.partCount;
  const inertia = stabilisedInertia(def);
  const pos = new Float64Array(P * 3);
  const rot = new Float64Array(P * 4);
  restPose(rig, position, heading, pos, rot);
  const bodies = new Int32Array(P);
  const joints = new Int32Array(rig.jointCount);
  let made = 0;
  let madeJ = 0;
  try {
    for (let i = 0; i < P; i++) {
      const p = def.parts[i]!;
      bodies[i] = backend.createBody({
        name: prefix + p.name,
        motion: 'dynamic',
        layer: 'character',
        shape: p.shape,
        position: [pos[i * 3]!, pos[i * 3 + 1]!, pos[i * 3 + 2]!],
        rotation: [rot[i * 4]!, rot[i * 4 + 1]!, rot[i * 4 + 2]!, rot[i * 4 + 3]!],
        mass: p.mass,
        inertiaDiag: inertia[i]!,
        friction: p.friction,
        restitution: 0,
        group: opts.group,
        userData: opts.userData ? opts.userData(i) : i,
        reportContacts: true,
        allowSleep: opts.allowSleep ?? true,
        ccd: opts.ccd ?? false,
      });
      made++;
    }
    const prio = jointPriorities(rig);
    const hq = headingQuat(heading);
    const w = (v: Vec3): Vec3 => {
      const o = [0, 0, 0];
      rotY(heading, v, 0, o, 0);
      return [o[0]!, o[1]!, o[2]!];
    };
    void hq;
    for (let j = 0; j < rig.jointCount; j++) {
      const c = rig.jointChild[j]!;
      const parent = rig.partParent[c]!;
      const jd = def.parts[c]!.joint!;
      const anchorLocal = w(jd.anchor);
      const anchor: Vec3 = [anchorLocal[0] + position[0], anchorLocal[1] + position[1], anchorLocal[2] + position[2]];
      const common = { name: prefix + jd.name, parent: bodies[parent]!, child: bodies[c]!, anchor, priority: prio[j]! };
      if (jd.type === 'swingTwist') {
        joints[j] = backend.createJoint({
          ...common,
          type: 'swingTwist',
          twistAxis: w(jd.twistAxis),
          swing1Axis: w(jd.swing1.axis),
          swing2Axis: w(jd.swing2.axis),
          swing1Range: [jd.swing1.range[0] * DEG, jd.swing1.range[1] * DEG],
          swing2Range: [jd.swing2.range[0] * DEG, jd.swing2.range[1] * DEG],
          twistRange: [jd.twist[0] * DEG, jd.twist[1] * DEG],
          swingType: jd.swingType,
        });
      } else {
        joints[j] = backend.createJoint({ ...common, type: 'hinge', axis: w(jd.axis), range: [jd.range[0] * DEG, jd.range[1] * DEG] });
      }
      madeJ++;
      backend.setPairCollision(bodies[parent]!, bodies[c]!, false);
    }
    // split spine only: column bodies that are one body / a jointed pair in the base do not collide
    const split = spineSplitOf(def);
    if (split) for (const [a, b] of split.noCollide) backend.setPairCollision(bodies[rig.partIndex(a)]!, bodies[rig.partIndex(b)]!, false);
  } catch (e) {
    for (let j = 0; j < madeJ; j++) backend.removeJoint(joints[j]!);
    for (let i = 0; i < made; i++) backend.removeBody(bodies[i]!);
    throw e;
  }
  return { bodies, joints };
}

/** Rest orientation of a part in the world for a heading (convenience for tests). */
export function restRotation(rig: RigInfo, part: number, heading: number): Quat {
  const pos = new Float64Array(rig.partCount * 3);
  const rot = new Float64Array(rig.partCount * 4);
  restPose(rig, [0, 0, 0], heading, pos, rot);
  return [rot[part * 4]!, rot[part * 4 + 1]!, rot[part * 4 + 2]!, rot[part * 4 + 3]!];
}
