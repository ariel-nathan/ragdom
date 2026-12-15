/**
 * Test fixtures: the humanoid RigInfo (real, plus the old hand-built one), a
 * neutral standing SensorFrame and a no-hit world. Read-only use of src/spike.
 */
import { STATE_STRIDE, type Quat, type ShapeDesc, type Vec3 } from '../../src/core/types.js';
import type { BehaviourWorld } from '../../src/behaviours/types.js';
import type { JointDef, PartDef, Region, RigDefinition, RigInfo } from '../../src/rig/types.js';
import type { FootSensor, SensorFrame } from '../../src/sensors/types.js';
import { BODY_MASS, HUMANOID, STATURE } from '../../src/spike/humanoid.js';
import { HUMANOID as REAL_HUMANOID } from '../../src/rig/humanoid.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { limitViolationDelta, type JointLimitFrame } from '../../src/rig/limits.js';
import { spineSplitOf } from '../../src/rig/variants.js';

function regionOf(name: string): Region {
  if (name === 'pelvis') return 'pelvis';
  if (name.startsWith('spine')) return 'spine';
  if (name === 'neck') return 'neck';
  if (name === 'head') return 'head';
  const side = name.endsWith('_l') ? 'l' : 'r';
  if (/^(clavicle|upperarm|forearm|hand)/.test(name)) return `arm_${side}`;
  if (/^(thigh|shin|foot)/.test(name)) return `leg_${side}`;
  throw new Error(`no region for ${name}`);
}

function convertJoint(j: (typeof HUMANOID)[number]['joint']): JointDef | null {
  if (!j) return null;
  if (j.type === 'hinge') {
    return { type: 'hinge', name: j.name, anchor: j.anchor as Vec3, axis: j.axis as Vec3, range: j.range, maxTorque: j.maxTorque, stiffness: j.stiffness };
  }
  return {
    type: 'swingTwist', name: j.name, anchor: j.anchor as Vec3, twistAxis: j.twistAxis as Vec3,
    swing1: { axis: j.swing1.axis as Vec3, range: j.swing1.range }, swing2: { axis: j.swing2.axis as Vec3, range: j.swing2.range },
    twist: j.twist, swingType: j.swingType, maxTorque: j.maxTorque, stiffness: j.stiffness,
  };
}

export function buildDefinition(): RigDefinition {
  const parts: PartDef[] = HUMANOID.map((p) => ({
    name: p.name,
    parent: p.parent,
    region: regionOf(p.name),
    shape: p.shape as unknown as ShapeDesc,
    position: p.position as Vec3,
    rotation: p.rotation as unknown as Quat,
    mass: p.mass,
    friction: p.friction,
    joint: convertJoint(p.joint),
  }));
  return {
    name: 'spike-humanoid',
    stature: STATURE,
    mass: BODY_MASS,
    parts,
    roles: { pelvis: 'pelvis', chest: 'spine_upper', head: 'head', handL: 'hand_l', handR: 'hand_r', footL: 'foot_l', footR: 'foot_r' },
  };
}

/**
 * The rig used by the unit tests: the REAL RigInfo of the humanoid
 * (createRigInfo(HUMANOID)), cached. Until the real rig module existed this was
 * the hand-built buildHandBuiltRig below; tests/integration/behaviours/rigFixture
 * compares the two (they differ only in jointChainInertia: point masses vs. the
 * stabilised shape inertia of the real rig).
 */
let realRig: RigInfo | null = null;
export function buildRig(def?: RigDefinition): RigInfo {
  if (def) return createRigInfo(def);
  return (realRig ??= createRigInfo(REAL_HUMANOID));
}

/**
 * Physics limit violation (rad) of joint j's pose delta d, as the physics sees the pose: rig/limits.ts limitViolationDelta
 * on the joint's own frame, except the leader of a split spine pair, whose D drives the whole pair: each half gets sqrt(D)
 * (muscles.ts), so the violation is that of sqrt(D) in the half's (follower's) frame (poseKernels.ts clampSplitLeader).
 */
export function poseLimitViolation(rig: RigInfo, frames: readonly JointLimitFrame[], j: number, d: ArrayLike<number>): number {
  const split = spineSplitOf(rig.def);
  const pr = split?.pairs.find((x) => x.leader === rig.jointNames[j]);
  if (!pr) return limitViolationDelta(frames[j]!, Array.from(d));
  let x = d[0]!, y = d[1]!, z = d[2]!, w = d[3]!;
  const l = Math.hypot(x, y, z, w); x /= l; y /= l; z /= l; w /= l;
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const m = Math.hypot(x, y, z, 1 + w);
  return limitViolationDelta(frames[rig.jointIndex(pr.follower)]!, [x / m, y / m, z / m, (1 + w) / m]);
}

/** Hand-built RigInfo from the spike table (joint j attaches part j+1 to its parent; point-mass chain inertia). */
export function buildHandBuiltRig(def: RigDefinition = buildDefinition()): RigInfo {
  const P = def.parts.length;
  const J = P - 1;
  const partNames = def.parts.map((p) => p.name);
  const index = new Map(partNames.map((n, i) => [n, i]));
  const partParent = new Int32Array(P);
  const partJoint = new Int32Array(P);
  const jointChild = new Int32Array(J);
  const partMass = new Float32Array(P);
  const partRestRotation = new Float32Array(P * 4);
  const partRestPosition = new Float32Array(P * 3);
  const jointNames: string[] = [];
  const jointRegion: Region[] = [];
  const jointType: ('swingTwist' | 'hinge')[] = [];
  const jointStiffness = new Float32Array(J);
  const jointMaxTorque = new Float32Array(J);
  const jointChainInertia = new Float32Array(J);
  def.parts.forEach((p, i) => {
    partParent[i] = p.parent === null ? -1 : index.get(p.parent)!;
    partMass[i] = p.mass;
    partRestRotation.set(p.rotation, 4 * i);
    partRestPosition.set(p.position, 3 * i);
    if (p.joint) {
      const j = jointNames.length;
      partJoint[i] = j;
      jointChild[j] = i;
      jointNames.push(p.joint.name);
      jointRegion.push(p.region);
      jointType.push(p.joint.type);
      jointStiffness[j] = p.joint.stiffness;
      jointMaxTorque[j] = p.joint.maxTorque;
    } else {
      partJoint[i] = -1;
    }
  });
  // Chain inertia: point masses of all distal parts about the joint anchor.
  for (let j = 0; j < J; j++) {
    const a = def.parts[jointChild[j]!]!.joint!.anchor;
    let I = 0;
    for (let i = 0; i < P; i++) {
      let k = i;
      while (k >= 0 && k !== jointChild[j]) k = partParent[k]!;
      if (k < 0) continue;
      const p = def.parts[i]!.position;
      I += def.parts[i]!.mass * ((p[0] - a[0]) ** 2 + (p[1] - a[1]) ** 2 + (p[2] - a[2]) ** 2);
    }
    jointChainInertia[j] = I;
  }
  const partRegion = def.parts.map((p) => p.region);
  const roleIndex = (n: string): number => index.get(n) ?? -1;
  return {
    def,
    partCount: P,
    jointCount: J,
    partNames,
    jointNames,
    partParent,
    partRegion,
    partMass,
    totalMass: def.parts.reduce((s, p) => s + p.mass, 0),
    jointChild,
    partJoint,
    jointRegion,
    jointType,
    jointStiffness,
    jointMaxTorque,
    jointChainInertia,
    partRestRotation,
    partRestPosition,
    pelvis: roleIndex(def.roles.pelvis),
    chest: roleIndex(def.roles.chest),
    head: roleIndex(def.roles.head),
    handL: roleIndex(def.roles.handL),
    handR: roleIndex(def.roles.handR),
    footL: roleIndex(def.roles.footL),
    footR: roleIndex(def.roles.footR),
    partIndex: (name) => index.get(name) ?? -1,
    jointIndex: (name) => jointNames.indexOf(name),
    jointsIn: (regions) => Int32Array.from(jointRegion.flatMap((r, j) => (regions.includes(r) ? [j] : []))),
  };
}

function foot(x: number, z: number): FootSensor {
  return {
    position: Float64Array.of(x, 0, z), velocity: new Float64Array(3), contact: true, contactCount: 4,
    groundNormal: Float64Array.of(0, 1, 0), groundHeight: 0, clearance: 0, slipSpeed: 0, tilt: 0, load: 0.5,
    touching: true,
    corners: Float64Array.of(x + 0.045, 0, z + 0.13, x - 0.045, 0, z + 0.13, x - 0.045, 0, z - 0.13, x + 0.045, 0, z - 0.13),
    cornerClearance: new Float64Array(4),
    supportPoints: Float64Array.of(x + 0.045, z + 0.13, x - 0.045, z + 0.13, x - 0.045, z - 0.13, x + 0.045, z - 0.13),
    supportPointCount: 4, yaw: 0, phaseTime: 10, groundBody: -1, groundVelocity: new Float64Array(3),
  };
}

/** A neutral standing SensorFrame (character at rest at the origin, on flat ground). */
export function neutralSensors(rig: RigInfo): SensorFrame {
  const states = new Float32Array(rig.partCount * STATE_STRIDE);
  for (let i = 0; i < rig.partCount; i++) {
    states.set(rig.partRestPosition.subarray(3 * i, 3 * i + 3), STATE_STRIDE * i);
    states.set(rig.partRestRotation.subarray(4 * i, 4 * i + 4), STATE_STRIDE * i + 3);
  }
  return {
    time: 0, dt: 1 / 60,
    com: Float64Array.of(0, 0.95, 0), comVel: new Float64Array(3), comAcc: new Float64Array(3), angularMomentum: new Float64Array(3),
    kineticEnergy: 0, maxPartSpeed: 0,
    pelvisForward: Float64Array.of(0, 0, 1), pelvisUp: Float64Array.of(0, 1, 0), pelvisLeft: Float64Array.of(1, 0, 0),
    chestForward: Float64Array.of(0, 0, 1), chestUp: Float64Array.of(0, 1, 0), chestLeft: Float64Array.of(1, 0, 0),
    facing: Float64Array.of(0, 0, 1), heading: 0, uprightness: 1, tilt: 0, tiltDirection: Float64Array.of(0, 0, 1),
    trunkAngVel: new Float64Array(3),
    groundHeight: 0, comHeight: 0.95, groundNormal: Float64Array.of(0, 1, 0),
    footL: foot(0.088, 0.07), footR: foot(-0.088, 0.07),
    supportPolygon: Float64Array.of(-0.13, -0.06, 0.13, -0.06, 0.13, 0.2, -0.13, 0.2), supportCount: 4,
    supportCenter: Float64Array.of(0, 0, 0.07), groundVelocity: new Float64Array(3), pendulumHeight: 0.95,
    omega0: Math.sqrt(9.81 / 0.95), capturePoint: Float64Array.of(0, 0, 0), stabilityMargin: 0.06, comMargin: 0.06,
    fallDirection: Float64Array.of(0, 0, 1),
    partContact: new Uint8Array(rig.partCount), partImpactSpeed: new Float32Array(rig.partCount),
    partContactNormal: new Float32Array(rig.partCount * 3),
    nonFootContact: false, airborne: false, airTime: 0, impactSpeed: 0,
    timeToImpact: Float64Array.of(Infinity, Infinity, Infinity), impactPoint: new Float64Array(3),
    posture: 'upright', postureTime: 10, restTime: 10,
    states,
  };
}

export const noWorld: BehaviourWorld = {
  raycast: () => false,
  sphereCast: () => false,
};

export const DT = 1 / 60;
export const DEG = Math.PI / 180;

/** Precise rotation angle between two quaternions (sign-insensitive, robust near 0). */
export function quatAngle(a: ArrayLike<number>, b: ArrayLike<number>, ai = 0, bi = 0): number {
  const ax = -a[ai]!, ay = -a[ai + 1]!, az = -a[ai + 2]!, aw = a[ai + 3]!;
  const bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  const x = aw * bx + ax * bw + ay * bz - az * by;
  const y = aw * by - ax * bz + ay * bw + az * bx;
  const z = aw * bz + ax * by - ay * bx + az * bw;
  const w = aw * bw - ax * bx - ay * by - az * bz;
  return 2 * Math.atan2(Math.hypot(x, y, z), Math.abs(w));
}

export function axisAngle(axis: readonly number[], angle: number): number[] {
  const l = Math.hypot(axis[0]!, axis[1]!, axis[2]!);
  const s = Math.sin(angle / 2) / l;
  return [axis[0]! * s, axis[1]! * s, axis[2]! * s, Math.cos(angle / 2)];
}
