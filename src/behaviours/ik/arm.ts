/**
 * Arm IK: clavicle (optional contribution) + shoulder + elbow + wrist targets so
 * that the hand reaches a world position, with optional palm orientation and a
 * controllable elbow swivel, clamped into the rig's physics joint limits, with
 * the achieved hand position and residual reported. Allocation-free.
 *
 * Geometry. Everything is solved in the REST SPACE of the clavicle's parent
 * part (the chest; see bodyFrame.ts): the target is mapped through the chest's
 * current world transform (from `states`, e.g. sensors.states), so the
 * solution is relative to where the chest actually is, which is exactly what
 * the muscles track (joint targets are relative to the parent). With chest
 * rotation A = R·R0⁻¹ and the cumulative rotations G (G_clavicle = D_clavicle,
 * G_shoulder = G_clavicle·D_shoulder, ...), each joint centre in rest space is
 * anchor_k = anchor_{k-1} + G_{k-1}·(anchor0_k − anchor0_{k-1}).
 *
 * Steps:
 *  1. clavicle: elevation grows with the target's elevation above the shoulder,
 *     protraction with how far forward / across the midline it is (scaled by
 *     `clavicle`, 0 = off), clamped to the clavicle limits;
 *  2. two-bone solve shoulder → elbow → hand point (or wrist point when a palm
 *     orientation is requested): the elbow lies on the circle around the
 *     shoulder–target axis; its position on it is the natural pole (down,
 *     slightly back and out) rotated by `swivel` (positive = elbow up and away
 *     from the body, for either arm);
 *  3. the shoulder rotation maps the rest upper-arm direction and the rest
 *     elbow bend direction onto the solved ones (so the elbow hinge lies in the
 *     bend plane), then is clamped into the physics limit model;
 *  4. the elbow angle is re-solved for the CLAMPED shoulder (best hinge angle
 *     toward the target), clamped to the hinge range;
 *  5. wrist: neutral, or the rotation that gives the requested palm normal
 *     (and finger direction; default: the forearm direction made perpendicular
 *     to the palm normal), clamped;
 *  6. forward kinematics of the clamped chain gives the achieved hand point and
 *     the residual. With `searchSwivel` (default true), when the residual is
 *     above 5 mm other swivels are tried and the best (residual + a small
 *     preference for the requested swivel) is kept, since the joint limits often
 *     make one elbow position reachable where another is not.
 *
 * The hand point is the hand part's centre of mass plus `palmOffset` metres
 * along the palm normal (the palm faces medially at rest: −X for the left hand,
 * +X for the right; fingers point down the hand's long axis).
 */
import { STATE_STRIDE } from '../../core/types.js';
import type { PoseArray, RigInfo } from '../../rig/types.js';
import { anatomicalClassOf, writeJointDofs } from '../anatomy.js';
import { setIdentity, setQuat } from '../pose.js';
import { CLAMP_OUT, clampJointInto } from '../poseKernels.js';
import { conjInto, mulInto, rotateInto } from '../quat.js';
import { rigCache, type RigCache } from '../rigCache.js';

export type ArmSide = 'left' | 'right';

export interface ArmIKOptions {
  /** Elbow swivel (rad) about the shoulder–target axis; 0 = natural, positive = elbow up/out. Default 0. */
  swivel?: number;
  /** Clavicle contribution 0..1 (shrug / protraction toward the target). Default 0.5. */
  clavicle?: number;
  /** Try other swivels when the requested one leaves a residual > 5 mm (joint limits). Default true. */
  searchSwivel?: boolean;
  /** Desired palm normal (world, need not be unit), or null for a neutral wrist. */
  palmNormal?: ArrayLike<number> | null;
  /** Desired finger direction (world) with palmNormal; default: forearm direction ⊥ palm normal. */
  fingers?: ArrayLike<number> | null;
  /** Hand point = hand centre of mass + palmOffset · palm normal (m). Default 0. */
  palmOffset?: number;
  /** Clamp shoulder, elbow and wrist into the joint limits. Default true. */
  clampToLimits?: boolean;
  /**
   * Keep the upper arm and forearm out of the trunk and head (their rest shapes'
   * boxes): penetration is added to the swivel search score and triggers the
   * search. Default true.
   */
  avoidBody?: boolean;
}

export interface ArmIKResult {
  /** |achieved hand point − target| after clamping (m). */
  residual: number;
  /** Target within the geometric reach of the shoulder (|L1 − L2| ≤ d ≤ L1 + L2), ignoring joint limits. */
  inRange: boolean;
  /** Total limit correction applied to shoulder + wrist + elbow (rad). */
  clampCorrection: number;
  /** Swivel actually used (rad). */
  swivel: number;
  /** Deepest penetration of the upper arm / forearm into the trunk or head boxes (m; 0 with avoidBody false). */
  penetration: number;
  /** Elbow flexion written (rad). */
  elbowFlexion: number;
  /** Achieved hand point, elbow and shoulder centre (world). */
  readonly hand: Float64Array;
  readonly elbow: Float64Array;
  readonly shoulder: Float64Array;
}

export function createArmIKResult(): ArmIKResult {
  return {
    residual: 0, inRange: true, clampCorrection: 0, swivel: 0, penetration: 0, elbowFlexion: 0,
    hand: new Float64Array(3), elbow: new Float64Array(3), shoulder: new Float64Array(3),
  };
}

/** Joint and geometry data of one arm. */
export interface ArmChain {
  readonly side: 1 | -1;
  /** Parent part of the clavicle (the chest). */
  readonly chest: number;
  readonly hand: number;
  readonly clavicle: number;
  readonly shoulder: number;
  readonly elbow: number;
  readonly wrist: number;
  /** Upper arm (shoulder→elbow), forearm (elbow→wrist), elbow→hand point at a neutral wrist (m). */
  readonly upperLength: number;
  readonly forearmLength: number;
  readonly reachLength: number;
}

interface Chain extends ArmChain {
  /** Rest geometry (rest space): anchors clavicle, shoulder, elbow, wrist; hand centre. 3 each. */
  readonly geo: Float64Array;
  /** Rest directions: a0 (upper arm), b0 (bend), h0 (hinge axis), r0n (elbow→hand), r0w (elbow→wrist), f0 (fingers), n0 (palm). */
  readonly dirs: Float64Array;
  /** Keep-out boxes (rest space): centre xyz, half extents xyz, 6 per box. */
  readonly boxes: Float64Array;
  /** Radii of the upper arm and forearm parts. */
  readonly upperRadius: number;
  readonly foreRadius: number;
  readonly cache: RigCache;
}

const chains = new WeakMap<RigInfo, Chain[]>();

function jointSide(rig: RigInfo, j: number): number {
  const n = rig.jointNames[j]!;
  if (n.endsWith('_l')) return 1;
  if (n.endsWith('_r')) return -1;
  const x = rigCache(rig).anchor[3 * j]!;
  return x > 1e-4 ? 1 : x < -1e-4 ? -1 : 0;
}

function jointClass(rig: RigInfo, j: number): string | null {
  const meta = (rig as { readonly jointAnatomy?: readonly (string | null | undefined)[] }).jointAnatomy?.[j];
  return meta ?? anatomicalClassOf(rig.jointNames[j]!);
}

function findJoint(rig: RigInfo, cls: string, side: number): number {
  for (let j = 0; j < rig.jointCount; j++) if (jointClass(rig, j) === cls && jointSide(rig, j) === side) return j;
  throw new Error(`arm IK: rig has no ${cls} joint on the ${side > 0 ? 'left' : 'right'}`);
}

function sub3(o: Float64Array, oi: number, a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number): void {
  o[oi] = a[ai]! - b[bi]!; o[oi + 1] = a[ai + 1]! - b[bi + 1]!; o[oi + 2] = a[ai + 2]! - b[bi + 2]!;
}
/** Normalise in place; the length goes to S[0] (see S). */
function norm3(o: Float64Array, oi: number): void {
  const l = Math.sqrt(o[oi]! * o[oi]! + o[oi + 1]! * o[oi + 1]! + o[oi + 2]! * o[oi + 2]!);
  if (l > 1e-12) { o[oi] = o[oi]! / l; o[oi + 1] = o[oi + 1]! / l; o[oi + 2] = o[oi + 2]! / l; }
  S[0] = l;
}
function cross3(o: Float64Array, oi: number, a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number): void {
  const x = a[ai + 1]! * b[bi + 2]! - a[ai + 2]! * b[bi + 1]!;
  const y = a[ai + 2]! * b[bi]! - a[ai]! * b[bi + 2]!;
  const z = a[ai]! * b[bi + 1]! - a[ai + 1]! * b[bi]!;
  o[oi] = x; o[oi + 1] = y; o[oi + 2] = z;
}
function dot3(a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number): number {
  return a[ai]! * b[bi]! + a[ai + 1]! * b[bi + 1]! + a[ai + 2]! * b[bi + 2]!;
}

function buildChain(rig: RigInfo, side: 1 | -1): Chain {
  const c = rigCache(rig);
  const clavicle = findJoint(rig, 'clavicle', side), shoulder = findJoint(rig, 'shoulder', side);
  const elbow = findJoint(rig, 'elbow', side), wrist = findJoint(rig, 'wrist', side);
  if (c.kind[elbow] !== 0) throw new Error('arm IK: the elbow must be a hinge');
  const hand = rig.jointChild[wrist]!;
  const chest = rig.partParent[rig.jointChild[clavicle]!]!;
  if (rig.partParent[rig.jointChild[shoulder]!] !== rig.jointChild[clavicle] || rig.partParent[rig.jointChild[elbow]!] !== rig.jointChild[shoulder]
    || rig.partParent[hand] !== rig.jointChild[elbow]) throw new Error('arm IK: clavicle → shoulder → elbow → wrist must be a chain');
  const geo = new Float64Array(15);
  for (let k = 0; k < 3; k++) {
    geo[k] = c.anchor[3 * clavicle + k]!;
    geo[3 + k] = c.anchor[3 * shoulder + k]!;
    geo[6 + k] = c.anchor[3 * elbow + k]!;
    geo[9 + k] = c.anchor[3 * wrist + k]!;
    geo[12 + k] = rig.partRestPosition[3 * hand + k]!;
  }
  const d = new Float64Array(21);
  sub3(d, 0, geo, 6, geo, 3); norm3(d, 0); const L1 = S[0]!; // a0
  for (let k = 0; k < 3; k++) d[6 + k] = c.axis[3 * elbow + k]!; // h0
  cross3(d, 3, d, 6, d, 0); norm3(d, 3); // b0 = h0 × a0
  sub3(d, 9, geo, 12, geo, 6); norm3(d, 9); const Ln = S[0]!; // r0n
  sub3(d, 12, geo, 9, geo, 6); norm3(d, 12); const Lf = S[0]!; // r0w
  sub3(d, 15, geo, 12, geo, 9); norm3(d, 15); // f0
  d[18] = -side; d[19] = 0; d[20] = 0; // n0 (medial), made ⊥ f0
  const fn = dot3(d, 18, d, 15);
  for (let k = 0; k < 3; k++) d[18 + k] = d[18 + k]! - fn * d[15 + k]!;
  norm3(d, 18);
  // keep-out: trunk and head parts, as axis-aligned boxes of their rest shapes (parts whose rest rotation is not axis-aligned are skipped)
  const bx: number[] = [];
  for (let i = 0; i < rig.partCount; i++) {
    const reg = rig.partRegion[i];
    if (reg !== 'pelvis' && reg !== 'spine' && reg !== 'head' && reg !== 'neck') continue;
    const q = rig.partRestRotation;
    if (Math.abs(q[4 * i + 3]!) < 0.9999) continue;
    const sh = rig.def.parts[i]!.shape;
    let hx: number, hy: number, hz: number;
    if (sh.kind === 'box') { [hx, hy, hz] = sh.halfExtents; }
    else if (sh.kind === 'sphere') { hx = hy = hz = sh.radius; }
    else if (sh.kind === 'capsule') { hx = hz = sh.radius; hy = sh.halfHeight + sh.radius; }
    else continue;
    bx.push(rig.partRestPosition[3 * i]!, rig.partRestPosition[3 * i + 1]!, rig.partRestPosition[3 * i + 2]!, hx, hy, hz);
  }
  const radius = (part: number): number => {
    const sh = rig.def.parts[part]!.shape;
    return sh.kind === 'capsule' || sh.kind === 'sphere' ? sh.radius : sh.kind === 'box' ? Math.min(sh.halfExtents[0], sh.halfExtents[2]) : 0.04;
  };
  return {
    side, chest, hand, clavicle, shoulder, elbow, wrist,
    upperLength: L1, forearmLength: Lf, reachLength: Ln, geo, dirs: d,
    boxes: Float64Array.from(bx), upperRadius: radius(rig.jointChild[shoulder]!), foreRadius: radius(rig.jointChild[elbow]!), cache: c,
  };
}

function chainsOf(rig: RigInfo): Chain[] {
  let cs = chains.get(rig);
  if (!cs) {
    cs = [buildChain(rig, 1), buildChain(rig, -1)];
    chains.set(rig, cs);
  }
  return cs;
}

/** Joint/part indices and segment lengths of an arm. */
export function armChain(rig: RigInfo, side: ArmSide): ArmChain {
  return chainsOf(rig)[side === 'left' ? 0 : 1]!;
}

/** Rest geometry of an arm (for solvers built on the same chain; read only). */
export interface ArmChainGeometry extends ArmChain {
  /** Rest-space anchors: clavicle (0), shoulder (3), elbow (6), wrist (9); hand centre (12). */
  readonly geo: Float64Array;
  /** Rest directions: upper arm (0), bend (3), hinge axis (6), elbow→hand (9), elbow→wrist (12), fingers (15), palm normal (18). */
  readonly dirs: Float64Array;
}

/** Rest geometry of the arm on `side` (cached per rig). */
export function armChainGeometry(rig: RigInfo, side: ArmSide): ArmChainGeometry {
  return chainsOf(rig)[side === 'left' ? 0 : 1]!;
}

/** Finger-pad offset (m) of the hand: from the hand's centre of mass to the centre of its distal end (capsule tip sphere). */
export function fingerPadOffset(rig: RigInfo, side: ArmSide): number {
  const sh = rig.def.parts[chainsOf(rig)[side === 'left' ? 0 : 1]!.hand]!.shape;
  return sh.kind === 'capsule' ? sh.halfHeight : sh.kind === 'box' ? Math.max(0, sh.halfExtents[1] - Math.min(sh.halfExtents[0], sh.halfExtents[2])) : 0;
}

// ---------------------------------------------------------------------------
// scratch (module-level; single-threaded, never held across calls)

const A = new Float64Array(8); // chest rotation A (0..3), A⁻¹ (4..7)
const X = new Float64Array(6); // chest position (0..2), chest rest position (3..5)
const TB = new Float64Array(3); // target, rest space
const NB = new Float64Array(6); // palm normal (0..2), fingers (3..5), rest space
const G = new Float64Array(24); // G1 (0), D (4), G2 (8), G3 (12), G4 (16), tmp (20)
const G4V = G.subarray(4, 8); // made once: subarray() allocates
const P = new Float64Array(48); // general vectors
const M = new Float64Array(9);
const BEST = new Float64Array(16); // best quaternions: clavicle, shoulder, elbow, wrist
const G4S = new Float64Array(4); // desired hand rotation (palm orientation)
const CLAV = new Float64Array(3); // clavicle DOFs: elevation, protraction, rotation (setJointDofs order)
/** Swivel search score = residual + PEN_WEIGHT · max(0, penetration − PEN_FREE) + small swivel preference. */
/**
 * Scalar channel between the internal helpers. Doubles passed to or returned from a
 * non-inlined function are boxed by V8 (a HeapNumber each), so the hot helpers
 * exchange scalars through this array instead: S[0] norm3 length, S[1] solveTwoBone
 * correction, S[2] swivel in, S[3] solveOnce residual, S[4] penetration.
 */
const S = new Float64Array(5);
const HINGE = new Float64Array(1);
const PEN_WEIGHT = 1;
const PEN_FREE = 0.01;
const SWIVELS = Float64Array.of(0, 0.35, -0.35, 0.7, -0.7, 1.05, -1.05, 1.4, -1.4, 1.9, -1.9);

/** Quaternion from a row-major rotation matrix M (Shepperd). */
function matToQuat(out: Float64Array, o: number): void {
  const m00 = M[0]!, m01 = M[1]!, m02 = M[2]!, m10 = M[3]!, m11 = M[4]!, m12 = M[5]!, m20 = M[6]!, m21 = M[7]!, m22 = M[8]!;
  const tr = m00 + m11 + m22;
  let x: number, y: number, z: number, w: number;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    w = 0.25 * s; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    w = (m21 - m12) / s; x = 0.25 * s; y = (m01 + m10) / s; z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    w = (m02 - m20) / s; x = (m01 + m10) / s; y = 0.25 * s; z = (m12 + m21) / s;
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = 0.25 * s;
  }
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  out[o] = x / l; out[o + 1] = y / l; out[o + 2] = z / l; out[o + 3] = w / l;
}

/**
 * out = rotation taking the orthonormal pair (u0, v0) to (u, v) (third axes by
 * cross product). u0/v0 at d[ui0]/d[vi0], u/v at P[ui]/P[vi].
 */
function rotationFromPairs(out: Float64Array, o: number, d: Float64Array, ui0: number, vi0: number, ui: number, vi: number): void {
  cross3(P, 42, d, ui0, d, vi0); // w0
  cross3(P, 45, P, ui, P, vi); // w
  for (let r = 0; r < 3; r++) {
    for (let k = 0; k < 3; k++) {
      M[3 * r + k] = P[ui + r]! * d[ui0 + k]! + P[vi + r]! * d[vi0 + k]! + P[45 + r]! * P[42 + k]!;
    }
  }
  matToQuat(out, o);
}

// P layout: 0 S (shoulder), 3 target point, 6 u, 9 e (elbow dir), 12 E, 15 fdir, 18 a, 21 b, 24 tmp, 27 tmp2,
// 30 W, 33 H, 36 r (second-bone dir), 39 tmp3, 42/45 rotationFromPairs.

/**
 * Two-bone solve to the point P[3..5] (rest space) with second bone of length L2
 * and rest direction dirs[r0i]; writes shoulder (clamped) and elbow into `pose`.
 * Returns the limit correction. Uses G1 (G[0..3]) and S (P[0..2]).
 */
function solveTwoBone(rig: RigInfo, ch: Chain, pose: PoseArray, toWrist: boolean, clampOn: boolean, res: ArmIKResult): void {
  const L2 = toWrist ? ch.forearmLength : ch.reachLength, r0i = toWrist ? 12 : 9, swivel = S[2]!;
  const d = ch.dirs, side = ch.side;
  const L1 = ch.upperLength;
  sub3(P, 6, P, 3, P, 0);
  norm3(P, 6);
  const dist = S[0]!;
  res.inRange = dist <= L1 + L2 + 1e-6 && dist >= Math.abs(L1 - L2) - 1e-6;
  const lo = Math.abs(L1 - L2) + 1e-4, hi = L1 + L2 - 1e-4;
  const dc = dist < lo ? lo : dist > hi ? hi : dist;
  let cosA = (L1 * L1 + dc * dc - L2 * L2) / (2 * L1 * dc);
  cosA = cosA > 1 ? 1 : cosA < -1 ? -1 : cosA;
  const sinA = Math.sqrt(1 - cosA * cosA);
  // natural pole: down, a little back and out
  P[24] = 0.35 * side; P[25] = -1; P[26] = -0.3;
  let qu = dot3(P, 24, P, 6);
  for (let k = 0; k < 3; k++) P[9 + k] = P[24 + k]! - qu * P[6 + k]!;
  norm3(P, 9);
  if (S[0]! < 1e-3) {
    P[24] = side; P[25] = 0; P[26] = 0;
    qu = dot3(P, 24, P, 6);
    for (let k = 0; k < 3; k++) P[9 + k] = P[24 + k]! - qu * P[6 + k]!;
    norm3(P, 9);
  }
  if (swivel !== 0) {
    cross3(P, 27, P, 6, P, 9); // u × e
    const s = P[27]! * side + 0.25 * P[28]! >= 0 ? 1 : -1; // positive swivel = toward lateral / up
    const cs = Math.cos(swivel), sn = Math.sin(swivel) * s;
    for (let k = 0; k < 3; k++) P[9 + k] = P[9 + k]! * cs + P[27 + k]! * sn;
  }
  // elbow
  for (let k = 0; k < 3; k++) {
    P[18 + k] = cosA * P[6 + k]! + sinA * P[9 + k]!; // a (upper arm dir)
    P[12 + k] = P[k]! + L1 * P[18 + k]!;
  }
  sub3(P, 15, P, 3, P, 12);
  norm3(P, 15); // fdir
  const fa = dot3(P, 15, P, 18);
  for (let k = 0; k < 3; k++) P[21 + k] = P[15 + k]! - fa * P[18 + k]!;
  norm3(P, 21);
  if (S[0]! < 1e-6) {
    const ea = dot3(P, 9, P, 18);
    for (let k = 0; k < 3; k++) P[21 + k] = -(P[9 + k]! - ea * P[18 + k]!);
    norm3(P, 21);
  }
  // shoulder: G2 maps (a0, b0) → (a, b); D = G1⁻¹·G2
  rotationFromPairs(G, 8, d, 0, 3, 18, 21);
  conjInto(G, 20, G, 0);
  mulInto(G, 4, G, 20, G, 8);
  setQuat(pose, ch.shoulder, G4V);
  let corr = 0;
  if (clampOn) { clampJointInto(ch.cache, pose, ch.shoulder); corr = CLAMP_OUT[0]!; }
  const ps = 4 * ch.shoulder;
  G[4] = pose[ps]!; G[5] = pose[ps + 1]!; G[6] = pose[ps + 2]!; G[7] = pose[ps + 3]!;
  mulInto(G, 8, G, 0, G, 4); // G2 (clamped)
  // elbow angle for the clamped shoulder
  sub3(P, 24, ch.geo, 6, ch.geo, 3);
  rotateInto(P, 24, G, 8, P, 24);
  for (let k = 0; k < 3; k++) P[12 + k] = P[k]! + P[24 + k]!; // E
  rotateInto(P, 39, G, 8, d, 6); // hinge axis h
  rotateInto(P, 36, G, 8, d, r0i); // r
  sub3(P, 24, P, 3, P, 12); // p = target − E
  const ph = dot3(P, 24, P, 39);
  for (let k = 0; k < 3; k++) P[24 + k] = P[24 + k]! - ph * P[39 + k]!;
  cross3(P, 27, P, 39, P, 36); // h × r
  const theta = Math.atan2(dot3(P, 24, P, 27), dot3(P, 24, P, 36));
  HINGE[0] = theta;
  writeJointDofs(rig, pose, ch.elbow, HINGE, true); // the hinge range always applies (|correction|)
  const extra = CLAMP_OUT[0]!;
  corr += extra;
  res.elbowFlexion = extra === 0 ? theta : theta > 1.2 ? theta - extra : theta + extra;
  S[1] = corr;
}

function loadQ(pose: PoseArray, j: number, gi: number): void {
  const o = 4 * j;
  G[gi] = pose[o]!; G[gi + 1] = pose[o + 1]!; G[gi + 2] = pose[o + 2]!; G[gi + 3] = pose[o + 3]!;
}

/** Forward kinematics of the arm from `pose`: fills S (P0), E (P12), W (P30), H (P33), G1..G4. */
function chainFK(ch: Chain, pose: PoseArray, palmOffset: number): void {
  const geo = ch.geo, d = ch.dirs;
  loadQ(pose, ch.clavicle, 0);
  sub3(P, 0, geo, 3, geo, 0); rotateInto(P, 0, G, 0, P, 0);
  for (let k = 0; k < 3; k++) P[k] = P[k]! + geo[k]!;
  loadQ(pose, ch.shoulder, 4); mulInto(G, 8, G, 0, G, 4);
  sub3(P, 12, geo, 6, geo, 3); rotateInto(P, 12, G, 8, P, 12);
  for (let k = 0; k < 3; k++) P[12 + k] = P[12 + k]! + P[k]!;
  loadQ(pose, ch.elbow, 4); mulInto(G, 12, G, 8, G, 4);
  sub3(P, 30, geo, 9, geo, 6); rotateInto(P, 30, G, 12, P, 30);
  for (let k = 0; k < 3; k++) P[30 + k] = P[30 + k]! + P[12 + k]!;
  loadQ(pose, ch.wrist, 4); mulInto(G, 16, G, 12, G, 4);
  sub3(P, 33, geo, 12, geo, 9);
  for (let k = 0; k < 3; k++) P[33 + k] = P[33 + k]! + palmOffset * d[18 + k]!;
  rotateInto(P, 33, G, 16, P, 33);
  for (let k = 0; k < 3; k++) P[33 + k] = P[33 + k]! + P[30 + k]!;
}

/** Deepest penetration of capsule segment P[ai]→P[bi] (radius r) into the keep-out boxes. */
function segmentPenetration(ch: Chain, ai: number, bi: number, upper: boolean): void {
  const b = ch.boxes, r = upper ? ch.upperRadius : ch.foreRadius;
  let worst = 0;
  for (let k = 1; k <= 6; k++) {
    const t = k / 6;
    const x = P[ai]! + (P[bi]! - P[ai]!) * t, y = P[ai + 1]! + (P[bi + 1]! - P[ai + 1]!) * t, z = P[ai + 2]! + (P[bi + 2]! - P[ai + 2]!) * t;
    for (let o = 0; o < b.length; o += 6) {
      const dx = Math.abs(x - b[o]!) - b[o + 3]!, dy = Math.abs(y - b[o + 1]!) - b[o + 4]!, dz = Math.abs(z - b[o + 2]!) - b[o + 5]!;
      // signed distance to the box (negative inside)
      const ox = dx > 0 ? dx : 0, oy = dy > 0 ? dy : 0, oz = dz > 0 ? dz : 0;
      const outside = Math.sqrt(ox * ox + oy * oy + oz * oz);
      const inside = Math.min(Math.max(dx, dy, dz), 0);
      const pen = r - (outside + inside);
      if (pen > worst) worst = pen;
    }
  }
  if (worst > S[4]!) S[4] = worst;
}

/** Penetration of upper arm (S→E) and forearm (E→W) after chainFK. */
function armPenetration(ch: Chain): void {
  S[4] = 0;
  segmentPenetration(ch, 0, 12, true);
  segmentPenetration(ch, 12, 30, false);
}

function restToWorld(src: Float64Array, si: number, out: Float64Array): void {
  P[24] = src[si]! - X[3]!; P[25] = src[si + 1]! - X[4]!; P[26] = src[si + 2]! - X[5]!;
  rotateInto(P, 24, A, 0, P, 24);
  out[0] = P[24]! + X[0]!; out[1] = P[25]! + X[1]!; out[2] = P[26]! + X[2]!;
}

function saveBest(ch: Chain, pose: PoseArray): void {
  for (let k = 0; k < 4; k++) {
    BEST[k] = pose[4 * ch.clavicle + k]!; BEST[4 + k] = pose[4 * ch.shoulder + k]!;
    BEST[8 + k] = pose[4 * ch.elbow + k]!; BEST[12 + k] = pose[4 * ch.wrist + k]!;
  }
}
function loadBest(ch: Chain, pose: PoseArray): void {
  for (let k = 0; k < 4; k++) {
    pose[4 * ch.clavicle + k] = BEST[k]!; pose[4 * ch.shoulder + k] = BEST[4 + k]!;
    pose[4 * ch.elbow + k] = BEST[8 + k]!; pose[4 * ch.wrist + k] = BEST[12 + k]!;
  }
}

/** Load the chest transform from `states`. */
function loadChest(rig: RigInfo, ch: Chain, states: ArrayLike<number>, stride: number): void {
  const s = stride * ch.chest;
  conjInto(A, 4, rig.partRestRotation, 4 * ch.chest);
  mulInto(A, 0, states, s + 3, A, 4);
  const l = Math.sqrt(A[0]! * A[0]! + A[1]! * A[1]! + A[2]! * A[2]! + A[3]! * A[3]!);
  for (let k = 0; k < 4; k++) A[k] = A[k]! / l;
  conjInto(A, 4, A, 0);
  X[0] = states[s]!; X[1] = states[s + 1]!; X[2] = states[s + 2]!;
  X[3] = rig.partRestPosition[3 * ch.chest]!; X[4] = rig.partRestPosition[3 * ch.chest + 1]!; X[5] = rig.partRestPosition[3 * ch.chest + 2]!;
}

const DEFAULTS: ArmIKOptions = Object.freeze({});
const D2R = Math.PI / 180;

/** One complete solve for a given swivel (pose written); returns the residual. */
function solveOnce(rig: RigInfo, ch: Chain, pose: PoseArray, opts: ArmIKOptions, res: ArmIKResult): void {
  const swivel = S[2]!;
  const clampOn = opts.clampToLimits !== false;
  const palmOffset = opts.palmOffset ?? 0;
  const geo = ch.geo, d = ch.dirs, side = ch.side;
  // 1. clavicle
  const wc = opts.clavicle ?? 0.5;
  if (wc > 0) {
    sub3(P, 24, TB, 0, geo, 3);
    const len = Math.sqrt(dot3(P, 24, P, 24)) || 1;
    const elev = Math.atan2(P[25]!, Math.sqrt(P[24]! * P[24]! + P[26]! * P[26]!));
    let e = (elev + 0.35) / 1.75;
    e = e < 0 ? 0 : e > 1 ? 1 : e;
    CLAV[0] = wc * 20 * D2R * e * e * (3 - 2 * e);
    const fwd = P[26]! / len, medial = Math.max(0, -side * P[24]!) / len;
    CLAV[1] = wc * D2R * (fwd > 0 ? 14 * fwd + 8 * medial : 8 * fwd);
    CLAV[2] = 0;
    writeJointDofs(rig, pose, ch.clavicle, CLAV, clampOn);
  } else {
    setIdentity(pose, ch.clavicle);
  }
  setIdentity(pose, ch.wrist);
  chainFK(ch, pose, 0); // S and G1 for the current clavicle
  let corr: number;
  const pn = opts.palmNormal;
  if (pn == null) {
    // neutral wrist: second bone = elbow → hand point
    for (let k = 0; k < 3; k++) P[3 + k] = TB[k]!;
    solveTwoBone(rig, ch, pose, false, clampOn, res); corr = S[1]!;
  } else {
    // palm normal in rest space
    P[24] = pn[0]!; P[25] = pn[1]!; P[26] = pn[2]!;
    rotateInto(NB, 0, A, 4, P, 24);
    norm3(NB, 0);
    const fi = opts.fingers;
    if (fi == null) {
      // pass 1: neutral solve, for the forearm direction
      for (let k = 0; k < 3; k++) P[3 + k] = TB[k]!;
      solveTwoBone(rig, ch, pose, false, clampOn, res);
      chainFK(ch, pose, 0);
      sub3(NB, 3, P, 30, P, 12);
    } else {
      P[24] = fi[0]!; P[25] = fi[1]!; P[26] = fi[2]!;
      rotateInto(NB, 3, A, 4, P, 24);
    }
    const fnn = dot3(NB, 3, NB, 0);
    for (let k = 0; k < 3; k++) NB[3 + k] = NB[3 + k]! - fnn * NB[k]!;
    norm3(NB, 3);
    if (S[0]! < 1e-6) { NB[3] = 0; NB[4] = -1; NB[5] = 0; }
    // desired hand rotation G4*: (f0, n0) → (f, n)
    for (let k = 0; k < 3; k++) { P[24 + k] = NB[3 + k]!; P[27 + k] = NB[k]!; }
    rotationFromPairs(G4S, 0, d, 15, 18, 24, 27);
    // wrist target = T − G4*·(hand0 − wrist0 + palmOffset·n0)
    chainFK(ch, pose, 0); // S and G1 (the clavicle is unchanged by pass 1)
    sub3(P, 39, geo, 12, geo, 9);
    for (let k = 0; k < 3; k++) P[39 + k] = P[39 + k]! + palmOffset * d[18 + k]!;
    rotateInto(P, 39, G4S, 0, P, 39);
    for (let k = 0; k < 3; k++) P[3 + k] = TB[k]! - P[39 + k]!;
    solveTwoBone(rig, ch, pose, true, clampOn, res); corr = S[1]!;
    // wrist D = G3⁻¹·G4*, clamped; when the clamp changes the hand orientation, re-aim the
    // forearm for the ACHIEVED hand orientation (position first, orientation best effort)
    let wc = 0;
    for (let it = 0; it < 3; it++) {
      chainFK(ch, pose, 0);
      conjInto(G, 20, G, 12);
      mulInto(G, 4, G, 20, G4S, 0);
      setQuat(pose, ch.wrist, G4V);
      wc = 0;
      if (clampOn) { clampJointInto(ch.cache, pose, ch.wrist); wc = CLAMP_OUT[0]!; }
      if (wc < 1e-3) break;
      chainFK(ch, pose, 0); // G4 = achieved hand rotation
      sub3(P, 39, geo, 12, geo, 9);
      for (let k = 0; k < 3; k++) P[39 + k] = P[39 + k]! + palmOffset * d[18 + k]!;
      rotateInto(P, 39, G, 16, P, 39);
      for (let k = 0; k < 3; k++) P[3 + k] = TB[k]! - P[39 + k]!;
      solveTwoBone(rig, ch, pose, true, clampOn, res); corr = S[1]!;
    }
    corr += wc;
  }
  chainFK(ch, pose, palmOffset);
  res.clampCorrection = corr;
  res.swivel = swivel;
  if (opts.avoidBody === false) res.penetration = 0;
  else { armPenetration(ch); res.penetration = S[4]!; }
  sub3(P, 24, P, 33, TB, 0);
  S[3] = Math.sqrt(dot3(P, 24, P, 24));
}

/**
 * Solve the arm on `side` so the hand point reaches `target` (world). Writes the
 * clavicle, shoulder, elbow and wrist joints of `pose` (other joints untouched)
 * and fills `result`; returns the residual (m). `states` holds the current
 * part states (position, quaternion; `stride` floats per part, default
 * STATE_STRIDE as in sensors.states); only the chest's state is used.
 */
export function solveArmIK(
  rig: RigInfo,
  side: ArmSide,
  states: ArrayLike<number>,
  target: ArrayLike<number>,
  pose: PoseArray,
  options: ArmIKOptions = DEFAULTS,
  result: ArmIKResult = SCRATCH_RESULT,
  stride = STATE_STRIDE,
): number {
  solveArmIKInto(rig, side, states, target, pose, options, result, stride);
  return result.residual;
}

/** As solveArmIK without the return value (read result.residual): for hot paths, where a returned double is boxed. */
export function solveArmIKInto(
  rig: RigInfo,
  side: ArmSide,
  states: ArrayLike<number>,
  target: ArrayLike<number>,
  pose: PoseArray,
  options: ArmIKOptions,
  result: ArmIKResult,
  stride = STATE_STRIDE,
): void {
  const ch = chainsOf(rig)[side === 'left' ? 0 : side === 'right' ? 1 : badSide(side)]!;
  loadChest(rig, ch, states, stride);
  P[24] = target[0]! - X[0]!; P[25] = target[1]! - X[1]!; P[26] = target[2]! - X[2]!;
  rotateInto(TB, 0, A, 4, P, 24);
  TB[0] = TB[0]! + X[3]!; TB[1] = TB[1]! + X[4]!; TB[2] = TB[2]! + X[5]!;
  const swivel0 = options.swivel ?? 0;
  S[2] = swivel0;
  solveOnce(rig, ch, pose, options, result);
  let best = S[3]!;
  if ((best > 0.005 || result.penetration > PEN_FREE) && options.searchSwivel !== false) {
    let bestScore = best + PEN_WEIGHT * Math.max(0, result.penetration - PEN_FREE), bestSwivel = swivel0, bestPen = result.penetration;
    let bestInRange = result.inRange, bestCorr = result.clampCorrection, bestFlex = result.elbowFlexion;
    saveBest(ch, pose);
    for (let i = 1; i < SWIVELS.length; i++) {
      const sw = swivel0 + SWIVELS[i]!;
      S[2] = sw;
      solveOnce(rig, ch, pose, options, result);
      const r = S[3]!;
      const score = r + PEN_WEIGHT * Math.max(0, result.penetration - PEN_FREE) + 0.01 * Math.abs(SWIVELS[i]!);
      if (score < bestScore - 1e-9) {
        bestScore = score; best = r; bestSwivel = sw; bestPen = result.penetration;
        bestInRange = result.inRange; bestCorr = result.clampCorrection; bestFlex = result.elbowFlexion;
        saveBest(ch, pose);
      }
    }
    loadBest(ch, pose);
    result.swivel = bestSwivel; result.inRange = bestInRange; result.clampCorrection = bestCorr; result.elbowFlexion = bestFlex;
    result.penetration = bestPen;
    chainFK(ch, pose, options.palmOffset ?? 0);
  }
  result.residual = best;
  restToWorld(P, 33, result.hand);
  restToWorld(P, 12, result.elbow);
  restToWorld(P, 0, result.shoulder);
}

const SCRATCH_RESULT = createArmIKResult();
const SCRATCH_POSE_BY_RIG = new WeakMap<RigInfo, Float32Array>();

function badSide(side: unknown): never {
  throw new RangeError(`arm IK: side must be 'left' or 'right', got ${String(side)}`);
}

/**
 * Can the hand on `side` reach `target` (world) within `tolerance` metres,
 * respecting the joint limits? Solves into a scratch pose (your poses are not
 * touched). Allocation-free after the first call per rig.
 */
export function canReach(
  rig: RigInfo, side: ArmSide, states: ArrayLike<number>, target: ArrayLike<number>,
  tolerance = 0.02, options: ArmIKOptions = DEFAULTS, stride = STATE_STRIDE,
): boolean {
  let pose = SCRATCH_POSE_BY_RIG.get(rig);
  if (!pose) {
    pose = new Float32Array(rig.jointCount * 4);
    SCRATCH_POSE_BY_RIG.set(rig, pose);
  }
  return solveArmIK(rig, side, states, target, pose, options, SCRATCH_RESULT, stride) <= tolerance;
}

/**
 * World position of the hand point of `side` from part states (the hand part's
 * centre of mass + palmOffset along its palm normal). Allocation-free.
 */
export function handPoint(
  rig: RigInfo, side: ArmSide, states: ArrayLike<number>, out: Float64Array, palmOffset = 0, stride = STATE_STRIDE,
): Float64Array {
  const ch = chainsOf(rig)[side === 'left' ? 0 : side === 'right' ? 1 : badSide(side)]!;
  const s = stride * ch.hand;
  out[0] = states[s]!; out[1] = states[s + 1]!; out[2] = states[s + 2]!;
  if (palmOffset !== 0) {
    // palm normal (world) = A_hand · n0
    conjInto(A, 4, rig.partRestRotation, 4 * ch.hand);
    mulInto(A, 4, states, s + 3, A, 4);
    rotateInto(P, 24, A, 4, ch.dirs, 18);
    for (let k = 0; k < 3; k++) out[k] = out[k]! + palmOffset * P[24 + k]!;
  }
  return out;
}

/**
 * World position of the hand's contact point of `side`: the palm centre (hand centre of mass,
 * `fingers` = 0) or the finger pad (`fingers` = fingerPadOffset metres along the fingers, the
 * centre of the hand's distal end). Either point sits one hand radius off the skin when that
 * part of the hand touches it. Allocation-free.
 */
export function handContactPoint(
  rig: RigInfo, side: ArmSide, states: ArrayLike<number>, fingers: number, out: Float64Array, stride = STATE_STRIDE,
): Float64Array {
  const ch = chainsOf(rig)[side === 'left' ? 0 : side === 'right' ? 1 : badSide(side)]!;
  const s = stride * ch.hand;
  out[0] = states[s]!; out[1] = states[s + 1]!; out[2] = states[s + 2]!;
  if (fingers !== 0) {
    conjInto(A, 4, rig.partRestRotation, 4 * ch.hand);
    mulInto(A, 4, states, s + 3, A, 4);
    rotateInto(P, 24, A, 4, ch.dirs, 15);
    for (let k = 0; k < 3; k++) out[k] = out[k]! + fingers * P[24 + k]!;
  }
  return out;
}

/** World palm normal of `side` from part states (unit). */
export function palmNormal(rig: RigInfo, side: ArmSide, states: ArrayLike<number>, out: Float64Array, stride = STATE_STRIDE): Float64Array {
  const ch = chainsOf(rig)[side === 'left' ? 0 : side === 'right' ? 1 : badSide(side)]!;
  conjInto(A, 4, rig.partRestRotation, 4 * ch.hand);
  mulInto(A, 4, states, stride * ch.hand + 3, A, 4);
  rotateInto(out, 0, A, 4, ch.dirs, 18);
  return out;
}
