/**
 * createRigInfo: validate a RigDefinition and build its immutable index-based view.
 */
import type { JointAnatomy, PartDef, Region, RigDefinition, RigInfo, RigRoles } from './types.js';
import { chainInertiaAbout, stabilisedInertia } from './inertia.js';

const MASS_TOLERANCE = 0.5;
const AXIS_TOLERANCE = 1e-4;

function len(v: readonly number[]): number {
  return Math.hypot(v[0]!, v[1]!, v[2]!);
}
function norm(v: readonly number[]): [number, number, number] {
  const l = len(v);
  return [v[0]! / l, v[1]! / l, v[2]! / l];
}
function cross(a: readonly number[], b: readonly number[]): [number, number, number] {
  return [a[1]! * b[2]! - a[2]! * b[1]!, a[2]! * b[0]! - a[0]! * b[2]!, a[0]! * b[1]! - a[1]! * b[0]!];
}
function dot(a: readonly number[], b: readonly number[]): number {
  return a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]!;
}
const finite3 = (v: readonly number[]): boolean => v.length >= 3 && Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]);

/** Throws an Error listing every problem found in the definition. */
export function validateRigDefinition(def: RigDefinition): void {
  const errors: string[] = [];
  const err = (m: string): void => void errors.push(m);
  const parts = def.parts;
  if (!parts || parts.length === 0) throw new Error(`rig "${def.name}": no parts`);
  const index = new Map<string, number>();
  parts.forEach((p, i) => {
    if (index.has(p.name)) err(`duplicate part name "${p.name}"`);
    index.set(p.name, i);
  });
  let roots = 0;
  let mass = 0;
  parts.forEach((p, i) => {
    const where = `part "${p.name}" (#${i})`;
    if (!(Number.isFinite(p.mass) && p.mass > 0)) err(`${where}: mass must be positive, got ${p.mass}`);
    else mass += p.mass;
    if (!finite3(p.position)) err(`${where}: position is not finite`);
    const q = p.rotation;
    if (Math.abs(Math.hypot(q[0], q[1], q[2], q[3]) - 1) > 1e-4) err(`${where}: rotation is not a unit quaternion`);
    if (p.parent === null) {
      roots++;
      if (i !== 0) err(`${where}: the root part must be first`);
      if (p.joint !== null) err(`${where}: the root part must not have a joint`);
      return;
    }
    const pi = index.get(p.parent);
    if (pi === undefined) err(`${where}: unknown parent "${p.parent}"`);
    else if (pi >= i) err(`${where}: parent "${p.parent}" (#${pi}) must precede its child`);
    const j = p.joint;
    if (j === null) {
      err(`${where}: non-root part needs a joint to its parent`);
      return;
    }
    const jw = `joint "${j.name}" of ${where}`;
    if (!finite3(j.anchor)) err(`${jw}: anchor is not finite`);
    if (!(j.maxTorque >= 0) || !(j.stiffness >= 0)) err(`${jw}: maxTorque and stiffness must be >= 0`);
    const checkRange = (r: readonly [number, number], what: string): void => {
      if (!(Number.isFinite(r[0]) && Number.isFinite(r[1]) && r[0] <= r[1])) err(`${jw}: ${what} range must be [min <= max], got [${r[0]}, ${r[1]}]`);
    };
    if (j.type === 'swingTwist') {
      if (!(len(j.twistAxis) > 1e-6) || !(len(j.swing1.axis) > 1e-6) || !(len(j.swing2.axis) > 1e-6)) {
        err(`${jw}: zero-length axis`);
        return;
      }
      const t = norm(j.twistAxis), s1 = norm(j.swing1.axis), s2 = norm(j.swing2.axis);
      if (Math.abs(dot(t, s1)) > AXIS_TOLERANCE) err(`${jw}: swing1 axis must be perpendicular to the twist axis`);
      const expected = cross(s1, t);
      if (Math.abs(Math.abs(dot(expected, s2)) - 1) > AXIS_TOLERANCE) {
        err(`${jw}: swing2 axis must be +-(swing1 x twist) = +-[${expected.map((x) => x.toFixed(3)).join(', ')}]`);
      }
      checkRange(j.swing1.range, 'swing1');
      checkRange(j.swing2.range, 'swing2');
      checkRange(j.twist, 'twist');
    } else {
      if (!(len(j.axis) > 1e-6)) err(`${jw}: zero-length hinge axis`);
      checkRange(j.range, 'hinge');
    }
  });
  if (roots !== 1) err(`exactly one root part (parent null) required, found ${roots}`);
  if (Number.isFinite(mass) && Math.abs(mass - def.mass) > MASS_TOLERANCE) {
    err(`total part mass ${mass.toFixed(3)} kg differs from def.mass ${def.mass} kg by more than ${MASS_TOLERANCE} kg`);
  }
  const roleKeys: (keyof RigRoles)[] = ['pelvis', 'chest', 'head', 'handL', 'handR', 'footL', 'footR'];
  for (const k of roleKeys) {
    const n = def.roles?.[k];
    if (typeof n !== 'string' || !index.has(n)) err(`role "${k}" names unknown part "${String(n)}"`);
  }
  if (errors.length) throw new Error(`invalid rig definition "${def.name}":\n  - ${errors.join('\n  - ')}`);
}

export function createRigInfo(def: RigDefinition): RigInfo {
  validateRigDefinition(def);
  const parts = def.parts;
  const P = parts.length;
  const J = P - 1;
  const index = new Map(parts.map((p, i) => [p.name, i]));
  const partParent = new Int32Array(P);
  const partJoint = new Int32Array(P).fill(-1);
  const jointChild = new Int32Array(J);
  const partMass = new Float32Array(P);
  const partRestRotation = new Float32Array(P * 4);
  const partRestPosition = new Float32Array(P * 3);
  const jointStiffness = new Float32Array(J);
  const jointMaxTorque = new Float32Array(J);
  const jointChainInertia = new Float32Array(J);
  const jointNames: string[] = [];
  const jointRegion: Region[] = [];
  const jointType: ('swingTwist' | 'hinge')[] = [];
  const inertia = stabilisedInertia(def);
  let totalMass = 0;

  let j = 0;
  for (let i = 0; i < P; i++) {
    const p = parts[i]!;
    partParent[i] = p.parent === null ? -1 : index.get(p.parent)!;
    partMass[i] = p.mass;
    totalMass += p.mass;
    partRestRotation.set(p.rotation, i * 4);
    partRestPosition.set(p.position, i * 3);
    const jd = p.joint;
    if (jd === null) continue;
    jointChild[j] = i;
    partJoint[i] = j;
    jointNames.push(jd.name);
    jointRegion.push(p.region);
    jointType.push(jd.type);
    jointStiffness[j] = jd.stiffness;
    jointMaxTorque[j] = jd.maxTorque;
    // Worst-axis chain inertia (the axes the joint can rotate about).
    const axes = jd.type === 'hinge' ? [norm(jd.axis)] : [norm(jd.swing1.axis), norm(jd.swing2.axis), norm(jd.twistAxis)];
    let worst = 0;
    for (const a of axes) worst = Math.max(worst, chainInertiaAbout(def, i, jd.anchor, a, inertia));
    jointChainInertia[j] = worst;
    j++;
  }
  const jointIndexMap = new Map(jointNames.map((n, k) => [n, k]));
  const jointAnatomy: (JointAnatomy | null)[] = [];
  for (let i = 0; i < P; i++) if (parts[i]!.joint) jointAnatomy.push(parts[i]!.joint!.anatomy ?? null);
  const partInertiaDiag = new Float32Array(P * 3);
  for (let i = 0; i < P; i++) partInertiaDiag.set(inertia[i]!, i * 3);
  // leg length: the joint attaching the left foot's chain to the root, down to the foot's lowest rest point
  const footL = index.get(def.roles.footL)!;
  let hipPart = footL;
  while (partParent[hipPart]! >= 0 && partParent[partParent[hipPart]!]! >= 0) hipPart = partParent[hipPart]!;
  const hipJoint = parts[hipPart]!.joint;
  const legLength = hipJoint ? hipJoint.anchor[1] - restMinY(parts[footL]!) : 0;
  const role = (n: string): number => index.get(n)!;

  return {
    def,
    partCount: P,
    jointCount: J,
    partNames: parts.map((p) => p.name),
    jointNames,
    partParent,
    partRegion: parts.map((p) => p.region),
    partMass,
    totalMass,
    jointChild,
    partJoint,
    jointRegion,
    jointType,
    jointStiffness,
    jointMaxTorque,
    jointChainInertia,
    partRestRotation,
    partRestPosition,
    pelvis: role(def.roles.pelvis),
    chest: role(def.roles.chest),
    head: role(def.roles.head),
    handL: role(def.roles.handL),
    handR: role(def.roles.handR),
    footL: role(def.roles.footL),
    footR: role(def.roles.footR),
    partIndex: (name: string): number => index.get(name) ?? -1,
    jointIndex: (name: string): number => jointIndexMap.get(name) ?? -1,
    jointAnatomy,
    partInertiaDiag,
    stature: def.stature,
    legLength,
    jointsIn(regions: readonly Region[]): Int32Array {
      const out: number[] = [];
      for (let k = 0; k < J; k++) if (regions.includes(jointRegion[k]!)) out.push(k);
      return Int32Array.from(out);
    },
  };
}

/** Lowest world y of a part's shape at rest (box / sphere / capsule exact; other shapes: body origin). */
function restMinY(p: PartDef): number {
  const [x, y, z, w] = p.rotation;
  // world-y row of the rotation matrix: how much each local axis contributes to world y
  const r0 = 2 * (x * y + w * z), r1 = 1 - 2 * (x * x + z * z), r2 = 2 * (y * z - w * x);
  const s = p.shape;
  let ext = 0;
  if (s.kind === 'box') ext = Math.abs(r0) * s.halfExtents[0] + Math.abs(r1) * s.halfExtents[1] + Math.abs(r2) * s.halfExtents[2];
  else if (s.kind === 'sphere') ext = s.radius;
  else if (s.kind === 'capsule') ext = Math.abs(r1) * s.halfHeight + s.radius; // capsule axis = local Y
  return p.position[1] - ext;
}
