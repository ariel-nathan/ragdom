/**
 * Reachability specification of the humanoid's joint limits, in ANATOMICAL angles
 * (shared by tests/core/reachability.test.ts and scripts/core-report.ts).
 *
 * Conventions (identical to src/behaviours/anatomy.ts, but derived here
 * independently from the anatomy, not from the rig's axes): every DOF is "carry
 * direction A toward direction B", i.e. a rotation about A × B, with lateral = +X
 * on the left and −X on the right. For a 3-DOF joint the anatomical delta is
 *     D = swing(a0·w0 + a1·w1) · twist(a2 about w2)
 * (rotation vector swing measured from the rest pose, twist about the rest segment
 * axis applied first); for a hinge D = rotation(w0, a0). Angles are degrees here.
 *
 * Sources for the numbers (each case names its own):
 *   AAOS   American Academy of Orthopaedic Surgeons, "Joint Motion: Method of
 *          Measuring and Recording" (1965), average adult ranges.
 *   N&W    Norkin & White, "Measurement of Joint Motion: A Guide to Goniometry",
 *          5th ed. (2016), normative adult values.
 *   Soucie Soucie et al., "Range of motion measurements: reference values and a
 *          database for comparison studies", Haemophilia 17 (2011).
 *   Lud    Ludewig et al., "Motion of the shoulder complex during multiplanar humeral
 *          elevation", J Bone Joint Surg Am 91 (2009) (sternoclavicular motion).
 *   ADL    functional ranges for activities of daily living, Namdari et al., J
 *          Shoulder Elbow Surg 21 (2012) (hand to mouth / head / back / hip).
 * Where a reference range is wider than what a game character needs, the MUST-REACH
 * value is a little below it (e.g. shoulder flexion 170 of 180), and MUST-NOT-REACH
 * values sit clearly beyond every reference range.
 */
import { DEG, qAxisAngle, qConj, qFromRotVec, qMul, vAdd, vCross, vScale, type Q4, type V3 } from '../../src/core/math.js';
import type { RigInfo } from '../../src/rig/types.js';

export type AnatClass = 'hip' | 'knee' | 'ankle' | 'shoulder' | 'elbow' | 'wrist' | 'clavicle' | 'spine';
type Dir = 'up' | 'down' | 'forward' | 'back' | 'lateral' | 'medial' | 'left';

/** DOF semantics (same table as src/behaviours/anatomy.ts SEMANTICS). */
const SEMANTICS: Record<AnatClass, readonly (readonly [Dir, Dir])[]> = {
  hip: [['down', 'forward'], ['down', 'lateral'], ['forward', 'medial']], // flexion, abduction, internal rotation
  knee: [['down', 'back']], // flexion
  ankle: [['forward', 'up'], ['down', 'medial'], ['forward', 'medial']], // dorsiflexion, inversion, rotation (toes in)
  shoulder: [['down', 'forward'], ['down', 'lateral'], ['forward', 'medial']], // flexion, abduction, internal rotation
  elbow: [['down', 'forward']], // flexion
  wrist: [['down', 'medial'], ['down', 'forward'], ['medial', 'back']], // flexion, radial deviation, pronation
  clavicle: [['lateral', 'up'], ['lateral', 'forward'], ['forward', 'up']], // elevation, protraction, rotation
  spine: [['up', 'forward'], ['up', 'left'], ['forward', 'left']], // flexion, lateral bend (left), rotation (left)
};

function dirVec(d: Dir, side: number): V3 {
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

/** Rotation axis (world, rest pose) of DOF i of a joint class on a side (+1 left / midline, −1 right). */
export function dofAxis(cls: AnatClass, side: number, i: number): V3 {
  const [a, b] = SEMANTICS[cls][i]!;
  return vCross(dirVec(a, side), dirVec(b, side));
}

export const isHingeClass = (cls: AnatClass): boolean => cls === 'knee' || cls === 'elbow';

/**
 * Anatomical delta from anatomical angles (deg). Midline (spine) DOFs lateralBend
 * and rotation are toward the character's LEFT and are absolute (not mirrored).
 */
export function anatDelta(cls: AnatClass, side: number, a: readonly number[]): Q4 {
  if (isHingeClass(cls)) return qAxisAngle(dofAxis(cls, side, 0), (a[0] ?? 0) * DEG);
  const swing = qFromRotVec(vAdd(vScale(dofAxis(cls, side, 0), (a[0] ?? 0) * DEG), vScale(dofAxis(cls, side, 1), (a[1] ?? 0) * DEG)));
  return qMul(swing, qAxisAngle(dofAxis(cls, side, 2), (a[2] ?? 0) * DEG));
}

/**
 * The anatomical delta of a joint of `rig` in the rig's rest frame of the limb: elbow and wrist DOFs are about the axes
 * of the arm as it hangs at rest (the rig's arm hangs a few degrees abducted, so elbow flexion is about the medio-lateral
 * axis of that arm, not the world X axis), i.e. D conjugated by the parent segment's rest rotation. Every other joint:
 * D unchanged (their parents' rest rotations are not anatomical: the clavicle capsule lies along X).
 */
export function inRestFrame(rig: RigInfo, joint: number, cls: AnatClass, d: Q4): Q4 {
  if (cls !== 'elbow' && cls !== 'wrist') return d;
  const p = rig.partParent[rig.jointChild[joint]!]!, r = rig.partRestRotation;
  const q: Q4 = [r[4 * p]!, r[4 * p + 1]!, r[4 * p + 2]!, r[4 * p + 3]!];
  return qMul(qMul(q, d), qConj(q));
}

/** World-frame rotation about a joint's DOF axis applied AFTER a delta (e.g. horizontal adduction of a flexed arm). */
export function thenAbout(cls: AnatClass, side: number, i: number, deg: number, d: Q4): Q4 {
  return qMul(qAxisAngle(dofAxis(cls, side, i), deg * DEG), d);
}

/** One joint of a case: base joint name (without _l/_r), class and the delta as a function of the side. */
export interface CaseJoint {
  readonly joint: string;
  readonly cls: AnatClass;
  readonly delta: (side: number) => Q4;
}
export interface ReachCase {
  readonly name: string;
  readonly source: string;
  readonly joints: readonly CaseJoint[];
}
/** A must-not-reach case: a single joint delta, or a chain bound (sum of pure reaches along one DOF). */
export interface NoReachCase extends ReachCase {
  /** Minimum required limit violation (deg) of the delta (single-joint cases). */
  readonly margin: number;
}
export interface ChainBound {
  readonly name: string;
  readonly source: string;
  readonly joints: readonly string[];
  readonly cls: AnatClass;
  readonly dof: number;
  readonly sign: 1 | -1;
  /** The summed pure reach of the chain must stay below bound − margin (deg). */
  readonly bound: number;
  readonly margin: number;
}

const J = (joint: string, cls: AnatClass, a: readonly number[]): CaseJoint => ({ joint, cls, delta: (s) => anatDelta(cls, s, a) });
const one = (name: string, source: string, joint: string, cls: AnatClass, a: readonly number[]): ReachCase => ({ name, source, joints: [J(joint, cls, a)] });

// ---------------------------------------------------------------------------------------------
// MUST-REACH (0 violation). Limb cases are run on both sides with the same numbers.
// ---------------------------------------------------------------------------------------------
export const MUST_REACH: readonly ReachCase[] = [
  // ---- hip [flexion, abduction, internal rotation]
  one('hip flexion 120', 'AAOS 120, N&W 120', 'hip', 'hip', [120, 0, 0]),
  one('hip extension 20', 'N&W 20 (AAOS 30)', 'hip', 'hip', [-20, 0, 0]),
  one('hip abduction 45', 'AAOS 45, N&W 40', 'hip', 'hip', [0, 45, 0]),
  one('hip adduction 25', 'AAOS 30, N&W 20-30', 'hip', 'hip', [0, -25, 0]),
  one('hip flexion 90 + abduction 40', 'sitting straddle; AAOS abduction 45', 'hip', 'hip', [90, 40, 0]),
  one('hip flexion 120 + abduction 20 (deep squat)', 'AAOS; deep squat kinematics', 'hip', 'hip', [120, 20, 0]),
  one('hip extension 20 + abduction 20', 'AAOS', 'hip', 'hip', [-20, 20, 0]),
  one('hip internal rotation 40', 'AAOS 45, N&W 45', 'hip', 'hip', [0, 0, 40]),
  one('hip external rotation 40', 'AAOS 45, N&W 45', 'hip', 'hip', [0, 0, -40]),
  one('hip flexion 90 + internal rotation 40', 'N&W (measured sitting) 45', 'hip', 'hip', [90, 0, 40]),
  one('hip flexion 90 + external rotation 40', 'N&W (measured sitting) 45', 'hip', 'hip', [90, 0, -40]),
  // ---- knee
  ...[0, 30, 60, 90, 120, 140].map((a) => one(`knee flexion ${a}`, 'AAOS 135, Soucie 140 (males)', 'knee', 'knee', [a])),
  // ---- ankle [dorsiflexion, inversion, rotation (toes in)]
  one('ankle dorsiflexion 20', 'AAOS 20, N&W 20', 'ankle', 'ankle', [20, 0, 0]),
  one('ankle plantarflexion 45', 'AAOS 50, N&W 50', 'ankle', 'ankle', [-45, 0, 0]),
  one('ankle inversion 20', 'AAOS 35 (subtalar+ankle)', 'ankle', 'ankle', [0, 20, 0]),
  one('ankle eversion 20', 'AAOS 15, Kapandji 25', 'ankle', 'ankle', [0, -20, 0]),
  one('ankle plantarflexion 30 + inversion 20', 'AAOS', 'ankle', 'ankle', [-30, 20, 0]),
  one('ankle dorsiflexion 15 + eversion 15', 'AAOS', 'ankle', 'ankle', [15, -15, 0]),
  one('ankle rotation toes in 10', 'foot adduction ~20 (N&W)', 'ankle', 'ankle', [0, 0, 10]),
  one('ankle rotation toes out 10', 'foot abduction ~10 (N&W)', 'ankle', 'ankle', [0, 0, -10]),
  // ---- shoulder [flexion, abduction, internal rotation]
  ...[0, 30, 60, 90, 120, 150, 170].map((a) => one(`shoulder flexion ${a}`, 'AAOS 180, N&W 180', 'shoulder', 'shoulder', [a, 0, 0])),
  one('shoulder extension 50', 'AAOS 60, N&W 60', 'shoulder', 'shoulder', [-50, 0, 0]),
  ...[30, 60, 90, 120, 150, 170].map((a) => one(`shoulder abduction ${a}`, 'AAOS 180, N&W 180', 'shoulder', 'shoulder', [0, a, 0])),
  { name: 'shoulder horizontal adduction 40 at flexion 90 (hand to opposite shoulder)', source: 'AAOS horizontal adduction 135 from 90 abduction', joints: [{ joint: 'shoulder', cls: 'shoulder', delta: (s) => thenAbout('shoulder', s, 2, 40, anatDelta('shoulder', s, [90, 0, 0])) }] },
  { name: 'shoulder horizontal abduction 30 at abduction 90', source: 'AAOS horizontal abduction 45', joints: [{ joint: 'shoulder', cls: 'shoulder', delta: (s) => thenAbout('shoulder', s, 2, -30, anatDelta('shoulder', s, [0, 90, 0])) }] },
  one('shoulder internal rotation 70 (arm at side)', 'AAOS 70', 'shoulder', 'shoulder', [0, 0, 70]),
  one('shoulder external rotation 70 (arm at side)', 'AAOS 90, N&W 90', 'shoulder', 'shoulder', [0, 0, -70]),
  one('shoulder internal rotation 70 at abduction 90', 'AAOS 70 (measured at 90 abduction)', 'shoulder', 'shoulder', [0, 90, 70]),
  one('shoulder external rotation 70 at abduction 90', 'AAOS 90 (measured at 90 abduction)', 'shoulder', 'shoulder', [0, 90, -70]),
  { name: 'hand behind head', source: 'ADL: abduction ~110, external rotation ~60, elbow 140', joints: [J('shoulder', 'shoulder', [30, 110, -60]), J('elbow', 'elbow', [140])] },
  { name: 'hand to mouth', source: 'ADL: flexion ~45, abduction ~20, internal rotation ~30, elbow 140', joints: [J('shoulder', 'shoulder', [45, 20, 30]), J('elbow', 'elbow', [140])] },
  { name: 'hand to lower back', source: 'ADL: extension ~30, internal rotation ~70, elbow 90', joints: [J('shoulder', 'shoulder', [-30, 10, 70]), J('elbow', 'elbow', [90])] },
  { name: 'hand on same-side hip', source: 'ADL: abduction ~40, internal rotation ~40, elbow 100', joints: [J('shoulder', 'shoulder', [0, 40, 40]), J('elbow', 'elbow', [100])] },
  { name: 'arm across the abdomen', source: 'ADL: flexion ~20, internal rotation ~80, elbow 90', joints: [J('shoulder', 'shoulder', [20, 10, 80]), J('elbow', 'elbow', [90])] },
  { name: 'arms overhead (flexion 170, rotation 0)', source: 'AAOS', joints: [J('shoulder', 'shoulder', [170, 0, 0]), J('elbow', 'elbow', [0])] },
  // ---- elbow
  ...[0, 45, 90, 120, 145].map((a) => one(`elbow flexion ${a}`, 'AAOS 150, N&W 150', 'elbow', 'elbow', [a])),
  // ---- wrist [flexion, radial deviation, pronation]
  one('wrist flexion 70', 'AAOS 80, N&W 80', 'wrist', 'wrist', [70, 0, 0]),
  one('wrist extension 70', 'AAOS 70, N&W 70', 'wrist', 'wrist', [-70, 0, 0]),
  one('wrist radial deviation 20', 'AAOS 20', 'wrist', 'wrist', [0, 20, 0]),
  one('wrist ulnar deviation 30', 'AAOS 30', 'wrist', 'wrist', [0, -30, 0]),
  one('forearm pronation 80', 'AAOS 80 (lumped into the wrist twist)', 'wrist', 'wrist', [0, 0, 80]),
  one('forearm supination 80', 'AAOS 80 (lumped into the wrist twist)', 'wrist', 'wrist', [0, 0, -80]),
  one('wrist extension 45 + ulnar deviation 20 + pronation 60', 'AAOS (push-up / catch)', 'wrist', 'wrist', [-45, -20, 60]),
  // ---- clavicle [elevation, protraction, rotation]
  one('clavicle elevation 25 (shrug)', 'Lud: SC elevation up to ~30', 'clavicle', 'clavicle', [25, 0, 0]),
  one('clavicle depression 5', 'Lud', 'clavicle', 'clavicle', [-5, 0, 0]),
  one('clavicle protraction 15', 'Lud: SC protraction/retraction 15-30', 'clavicle', 'clavicle', [0, 15, 0]),
  one('clavicle retraction 15', 'Lud', 'clavicle', 'clavicle', [0, -15, 0]),
  one('clavicle elevation 20 + protraction 10', 'Lud (reach forward and up)', 'clavicle', 'clavicle', [20, 10, 0]),
  // ---- spine (lumbar + thoracic): [flexion, lateral bend left, rotation left]; split noted per case
  { name: 'thoracolumbar flexion 80 (lumbar 40 + thoracic 40)', source: 'AAOS 80', joints: [J('lumbar', 'spine', [40, 0, 0]), J('thoracic', 'spine', [40, 0, 0])] },
  { name: 'thoracolumbar extension 25 (12.5 + 12.5)', source: 'AAOS 25 (20-30)', joints: [J('lumbar', 'spine', [-12.5, 0, 0]), J('thoracic', 'spine', [-12.5, 0, 0])] },
  { name: 'thoracolumbar lateral bend left 35 (17.5 + 17.5)', source: 'AAOS 35', joints: [J('lumbar', 'spine', [0, 17.5, 0]), J('thoracic', 'spine', [0, 17.5, 0])] },
  { name: 'thoracolumbar lateral bend right 35', source: 'AAOS 35', joints: [J('lumbar', 'spine', [0, -17.5, 0]), J('thoracic', 'spine', [0, -17.5, 0])] },
  { name: 'thoracolumbar rotation left 45 (lumbar 15 + thoracic 30)', source: 'AAOS 45', joints: [J('lumbar', 'spine', [0, 0, 15]), J('thoracic', 'spine', [0, 0, 30])] },
  { name: 'thoracolumbar rotation right 45', source: 'AAOS 45', joints: [J('lumbar', 'spine', [0, 0, -15]), J('thoracic', 'spine', [0, 0, -30])] },
  { name: 'thoracolumbar flexion 60 + rotation 30', source: 'AAOS (bend and reach)', joints: [J('lumbar', 'spine', [30, 0, 10]), J('thoracic', 'spine', [30, 0, 20])] },
  // ---- cervical (neck + head joints)
  { name: 'cervical flexion 50 (neck 30 + head 20)', source: 'AAOS 45, N&W 45-50', joints: [J('neck', 'spine', [30, 0, 0]), J('head', 'spine', [20, 0, 0])] },
  { name: 'cervical extension 60 (neck 35 + head 25)', source: 'N&W 45-70', joints: [J('neck', 'spine', [-35, 0, 0]), J('head', 'spine', [-25, 0, 0])] },
  { name: 'cervical rotation left 80 (neck 40 + head 40)', source: 'AAOS 60, N&W 80', joints: [J('neck', 'spine', [0, 0, 40]), J('head', 'spine', [0, 0, 40])] },
  { name: 'cervical rotation right 80', source: 'AAOS 60, N&W 80', joints: [J('neck', 'spine', [0, 0, -40]), J('head', 'spine', [0, 0, -40])] },
  { name: 'cervical lateral bend 45 (neck 25 + head 20)', source: 'AAOS 45', joints: [J('neck', 'spine', [0, 25, 0]), J('head', 'spine', [0, 20, 0])] },
  { name: 'look over the shoulder (rotation 70 + extension 20)', source: 'AAOS', joints: [J('neck', 'spine', [-10, 0, 35]), J('head', 'spine', [-10, 0, 35])] },
];

// ---------------------------------------------------------------------------------------------
// MUST-NOT-REACH (violation ≥ margin, deg)
// ---------------------------------------------------------------------------------------------
const no = (name: string, source: string, joint: string, cls: AnatClass, a: readonly number[], margin = 10): NoReachCase => ({ name, source, joints: [J(joint, cls, a)], margin });
export const MUST_NOT_REACH: readonly NoReachCase[] = [
  no('knee hyperextension 15', 'beyond N&W 0-5 (10 is genu recurvatum)', 'knee', 'knee', [-15], 9),
  no('knee flexion 175', 'beyond Soucie 140-150', 'knee', 'knee', [175]),
  no('elbow hyperextension 15', 'beyond N&W 0 (5 in some)', 'elbow', 'elbow', [-15], 9),
  no('elbow flexion 175', 'beyond AAOS 150', 'elbow', 'elbow', [175]),
  no('hip extension 60', 'beyond AAOS 30', 'hip', 'hip', [-60, 0, 0]),
  no('hip flexion 160', 'beyond AAOS 120 (+ pelvic tilt)', 'hip', 'hip', [160, 0, 0]),
  no('hip abduction 80', 'beyond AAOS 45', 'hip', 'hip', [0, 80, 0]),
  no('hip adduction 60', 'beyond AAOS 30', 'hip', 'hip', [0, -60, 0]),
  no('hip internal rotation 90', 'beyond AAOS 45', 'hip', 'hip', [0, 0, 90]),
  no('hip external rotation 90', 'beyond AAOS 45', 'hip', 'hip', [0, 0, -90]),
  no('ankle dorsiflexion 50', 'beyond AAOS 20', 'ankle', 'ankle', [50, 0, 0]),
  no('ankle plantarflexion 90', 'beyond AAOS 50', 'ankle', 'ankle', [-90, 0, 0]),
  no('ankle inversion 60', 'beyond AAOS 35', 'ankle', 'ankle', [0, 60, 0]),
  no('ankle eversion 50', 'beyond AAOS 15', 'ankle', 'ankle', [0, -50, 0]),
  no('shoulder extension 100 (arm straight back and up)', 'beyond AAOS 60', 'shoulder', 'shoulder', [-100, 0, 0]),
  { name: 'shoulder horizontal abduction 100 at abduction 90 (arm straight back)', source: 'beyond AAOS 45', joints: [{ joint: 'shoulder', cls: 'shoulder', delta: (s) => thenAbout('shoulder', s, 2, -100, anatDelta('shoulder', s, [0, 90, 0])) }], margin: 10 },
  { name: 'shoulder horizontal adduction 90 at flexion 90 (arm pointing to the opposite side)', source: 'beyond AAOS horizontal adduction 135 (45 past forward)', joints: [{ joint: 'shoulder', cls: 'shoulder', delta: (s) => thenAbout('shoulder', s, 2, 90, anatDelta('shoulder', s, [90, 0, 0])) }], margin: 10 },
  no('shoulder adduction 60 at the side (through the trunk)', 'beyond AAOS ~0-30', 'shoulder', 'shoulder', [0, -60, 0]),
  no('shoulder internal rotation 150 (arm at side)', 'beyond AAOS 70', 'shoulder', 'shoulder', [0, 0, 150]),
  no('shoulder external rotation 150 (arm at side)', 'beyond AAOS 90', 'shoulder', 'shoulder', [0, 0, -150]),
  // Rotation away from the side: "rotation" here is measured from the REST-based swing (Codman's
  // convention), and a singularity-free joint necessarily sees flexion 170 and abduction 170 (both
  // with rotation 0, both must-reach) as twists ~160 deg apart (Codman's paradox). The shoulder's
  // rotation window therefore shifts with elevation, so the bounds away from the side are looser
  // than AAOS; no bound is set overhead, where rest-based rotation is not meaningful.
  no('shoulder internal rotation 160 at flexion 90', 'beyond AAOS internal rotation 70 (loose: see above)', 'shoulder', 'shoulder', [90, 0, 160]),
  no('shoulder external rotation 140 at flexion 90', 'beyond AAOS external rotation 90', 'shoulder', 'shoulder', [90, 0, -140]),
  no('shoulder internal rotation 140 at abduction 90', 'beyond AAOS internal rotation 70', 'shoulder', 'shoulder', [0, 90, 140]),
  no('shoulder external rotation 140 at abduction 90', 'beyond AAOS external rotation 90', 'shoulder', 'shoulder', [0, 90, -140]),
  no('wrist flexion 120', 'beyond AAOS 80', 'wrist', 'wrist', [120, 0, 0]),
  no('wrist extension 120', 'beyond AAOS 70', 'wrist', 'wrist', [-120, 0, 0]),
  no('forearm pronation 150', 'beyond AAOS 80', 'wrist', 'wrist', [0, 0, 150]),
  no('wrist radial deviation 60', 'beyond AAOS 20', 'wrist', 'wrist', [0, 60, 0]),
  no('clavicle elevation 70', 'beyond Lud ~30-45', 'clavicle', 'clavicle', [70, 0, 0]),
];

/** Chain bounds (sum of the pure reaches of each joint along one DOF; any split). */
export const CHAIN_BOUNDS: readonly ChainBound[] = [
  { name: 'head rotation 150 (neck + head)', source: 'beyond N&W 80', joints: ['neck', 'head'], cls: 'spine', dof: 2, sign: 1, bound: 150, margin: 10 },
  { name: 'cervical flexion 120', source: 'beyond AAOS 45', joints: ['neck', 'head'], cls: 'spine', dof: 0, sign: 1, bound: 120, margin: 10 },
  { name: 'cervical extension 130', source: 'beyond N&W 70', joints: ['neck', 'head'], cls: 'spine', dof: 0, sign: -1, bound: 130, margin: 10 },
  { name: 'thoracolumbar flexion 140', source: 'beyond AAOS 80', joints: ['lumbar', 'thoracic'], cls: 'spine', dof: 0, sign: 1, bound: 140, margin: 10 },
  { name: 'thoracolumbar extension 70', source: 'beyond AAOS 25', joints: ['lumbar', 'thoracic'], cls: 'spine', dof: 0, sign: -1, bound: 70, margin: 10 },
  { name: 'thoracolumbar lateral bend 80', source: 'beyond AAOS 35', joints: ['lumbar', 'thoracic'], cls: 'spine', dof: 1, sign: 1, bound: 80, margin: 10 },
  { name: 'thoracolumbar rotation 100', source: 'beyond AAOS 45', joints: ['lumbar', 'thoracic'], cls: 'spine', dof: 2, sign: 1, bound: 100, margin: 10 },
];

/** Full joint name for a base name on a side (midline joints have no suffix). */
export const sideName = (base: string, side: number, midline: boolean): string => (midline ? base : `${base}${side > 0 ? '_l' : '_r'}`);
export const isMidline = (cls: AnatClass): boolean => cls === 'spine';
