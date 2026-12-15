/**
 * Rig fitting: a humanoid RigDefinition resized to a character's proportions (the other direction from the skin
 * binding, which stretches the model onto the rig). Renderer-agnostic, pure functions on definitions.
 *
 *   const lm = humanoidLandmarks(HUMANOID);                       // the stock body's joint heights and half-widths
 *   const def = fitHumanoid(HUMANOID, { hip: 0.97, knee: 0.53, ankle: 0.09, shoulder: 1.35, shoulderHalfWidth: 0.18 });
 *   const big = scaleHumanoid(HUMANOID, { height: 1.95, segments: { trunk: 0.9 } });
 *   world.spawnCharacter({ definition: def });
 *
 * GEOMETRY. The base body is warped piecewise linearly, per body region, so every given landmark lands exactly on the
 * matching joint of the result (and every missing one is inferred in proportion, see inferLandmarks):
 *   legs   y: knots floor (0), ankle, knee, hip                      x: scaled by hipHalfWidth / base
 *   trunk  y: knots floor, hip, lumbar, thoracic, shoulder, neckBase, headJoint, headTop       (pelvis, spine, neck, head)
 *   arms   y: knots handTip, wrist, elbow, shoulder                  x: shifted by shoulderHalfWidth - base
 *   clavicles: x scaled by shoulderHalfWidth / base (sternoclavicular end too), y at the shoulder height
 *   feet   z: scaled about the ankle by footLength / base (heel and toe)
 * Shapes follow their mapped end points: capsule half-heights and box Y extents from the mapped span, the head sphere's
 * radius from the mapped span headJoint..headTop. Cross sections (capsule radii, box X/Z extents) scale by a girth factor
 * per group (default: the stature ratio), then are clamped so that no pair of bodies that collide at rest gets closer than
 * min(the base body's own clearance, 1 cm) scaled by the stature ratio (thighs and shins apart, feet apart, arms clear of the trunk,
 * any two capsules apart, e.g. hands clear of the thighs, neck clear of the clavicles; a fit that cannot be separated this way
 * (arms hanging inside the hips) throws. The clamps change collision geometry only: masses follow the
 * girth-scaled shapes before clamping, so narrow shoulders do not take mass off the trunk or thighs). Joint axes, limits, swing types and rest rotations are unchanged (angles do not scale).
 *
 * PHYSICS (the rules, all stated on the result so a host can check them):
 *  - Mass: massRule 'density' (default): constant density per segment, m_i = m_i,base · V_i / V_i,base (shape volumes,
 *    before the clearance clamps);
 *    with `mass` given, all segments are then scaled by one factor so the total is `mass` (segment shares follow volume).
 *    massRule 'fractions': the host's total mass (default base mass · stature ratio³) distributed by the base segment
 *    fractions (the de Leva shares of the stock body).
 *  - Inertia: computed by the library from each shape and mass (uniform density shapes, rig/inertia.ts, unchanged). The
 *    absolute simulation floors PartDef.minInertia scale by (M / M_base)·(H / H_base)² (inertia ∝ mass · length²).
 *  - Strength: maxTorque and stiffness of every joint scale by (M / M_base)·(H / H_base) (gravity torque ∝ mass · length;
 *    with stiffness ∝ m·L the natural frequency sqrt(k / I) ∝ sqrt(g / L), the dynamically similar body). strength:
 *    'stock' keeps the base values, a number multiplies them. Damping is derived by the muscles from the chain inertia.
 *  - Friction, joint limits and axes are carried over unchanged.
 * Split-spine (21-part) bases are fitted as their two-segment definition, then split with splitSpine (same rule as the
 * stock variant), so the pairs' damping and collision set refer to the fitted two-segment body.
 *
 * Fitting a base to its own landmarks (fitHumanoid(def, humanoidLandmarks(def))) returns a definition whose every number
 * equals the base's bit for bit (values within 1e-9 of the base value are snapped to it).
 */
import type { ShapeDesc, Vec3 } from '../core/types.js';
import type { JointDef, PartDef, RigDefinition } from './types.js';
import { legacyDefinitionOf, spineSplitOf, splitSpine } from './variants.js';

/** Landmark heights (m, above the floor) and half-widths (m, from the midline) of a standing character in rest pose. */
export interface HumanoidLandmarks {
  /** Joint centre heights. */
  readonly ankle?: number;
  readonly knee?: number;
  readonly hip?: number;
  readonly lumbar?: number;
  readonly thoracic?: number;
  readonly shoulder?: number;
  /** Neck base (the neck joint at the top of the chest). */
  readonly neckBase?: number;
  /** Head joint (top of the neck, base of the skull). */
  readonly headJoint?: number;
  /** Centre of the head (the head sphere's centre, halfway headJoint..headTop). Used only to infer missing ones. */
  readonly headCentre?: number;
  /** Top of the head = standing height. */
  readonly headTop?: number;
  readonly elbow?: number;
  readonly wrist?: number;
  /** Lowest point of the hand hanging at the side (finger tips). */
  readonly handTip?: number;
  /** Pelvis centre height (the pelvis body's centre of mass; its box spans 2·pelvisCentre - lumbar .. lumbar). */
  readonly pelvisCentre?: number;
  /** Hip joint centre and shoulder joint centre distance from the midline. */
  readonly hipHalfWidth?: number;
  readonly shoulderHalfWidth?: number;
  /** Heel to toe. */
  readonly footLength?: number;
}

/** Every landmark of a definition (what humanoidLandmarks returns). */
export type FullHumanoidLandmarks = { readonly [K in keyof HumanoidLandmarks]-?: number } & {
  /** Sternoclavicular joint distance from the midline (follows shoulderHalfWidth in proportion; not an input). */
  readonly sternoHalfWidth: number;
  /** Heel distance behind the ankle (follows footLength in proportion; not an input). */
  readonly heelBack: number;
  /** Rest position of each joint centre, left side (by joint name; right-side joints mirror). */
  readonly joints: Readonly<Record<string, Vec3>>;
};

export type GirthGroup = 'trunk' | 'neck' | 'arm' | 'leg' | 'foot' | 'clavicle';

export interface FitOptions {
  /** Name of the result (default `${base.name}-fitted`). */
  readonly name?: string;
  /** Total body mass (kg). Default: what massRule gives. */
  readonly mass?: number;
  /** 'density' (default) or 'fractions'; see the module comment. */
  readonly massRule?: 'density' | 'fractions';
  /** Cross-section scale: one factor for every group, or per group (missing groups: the stature ratio). */
  readonly girth?: number | Partial<Readonly<Record<GirthGroup, number>>>;
  /** 'scaled' (default): torque and stiffness ∝ mass · stature; 'stock': base values; a number: base values × number. */
  readonly strength?: 'scaled' | 'stock' | number;
}

export interface ScaleOptions extends FitOptions {
  /** Standing height (m). Default: the base's. */
  readonly height?: number;
  /** Length multipliers on top of the uniform height scale (1 = in proportion). `leg` multiplies thigh and shin, `arm`
   * upper arm, forearm and hand. `trunk` is hip to neck base, `neck` neck base to head joint, `head` head joint to top.
   * Widths: `shoulderWidth`, `hipWidth`; `foot` the foot length. */
  readonly segments?: Partial<Readonly<Record<'leg' | 'thigh' | 'shin' | 'ankle' | 'trunk' | 'neck' | 'head' | 'arm' | 'upperArm' | 'forearm' | 'hand' | 'shoulderWidth' | 'hipWidth' | 'foot', number>>>;
}

// ---------------------------------------------------------------------------------------------------------------- reading

function partOf(def: RigDefinition, name: string): PartDef {
  const p = def.parts.find((q) => q.name === name);
  if (!p) throw new Error(`rig fit: "${def.name}" has no part "${name}" (a humanoid with the standard part names is required)`);
  return p;
}
function jointPart(def: RigDefinition, joint: string): PartDef {
  const p = def.parts.find((q) => q.joint?.name === joint);
  if (!p || !p.joint) throw new Error(`rig fit: "${def.name}" has no joint "${joint}"`);
  return p;
}
const anchorOf = (def: RigDefinition, joint: string): Vec3 => jointPart(def, joint).joint!.anchor;

/** Half extent of a shape along world axis `axis` (0 x, 1 y, 2 z) at the part's rest rotation (box / sphere / capsule). */
function worldHalfExtent(p: PartDef, axis: number): number {
  const [x, y, z, w] = p.rotation;
  // row `axis` of the rotation matrix
  const rows = [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
  const r = rows[axis]!;
  const s = p.shape;
  if (s.kind === 'box') return Math.abs(r[0]!) * s.halfExtents[0] + Math.abs(r[1]!) * s.halfExtents[1] + Math.abs(r[2]!) * s.halfExtents[2];
  if (s.kind === 'sphere') return s.radius;
  if (s.kind === 'capsule') return Math.abs(r[1]!) * s.halfHeight + s.radius;
  return 0;
}

/** The rest landmarks of a humanoid definition (two-segment or split spine), left side. */
export function humanoidLandmarks(def: RigDefinition): FullHumanoidLandmarks {
  const names = ['ankle_l', 'knee_l', 'hip_l', 'lumbar', 'thoracic', 'shoulder_l', 'neck', 'head', 'elbow_l', 'wrist_l', 'clavicle_l'];
  const joints: Record<string, Vec3> = {};
  for (const n of names) joints[n] = [...anchorOf(def, n)] as Vec3;
  for (const p of def.parts) if (p.joint && !(p.joint.name in joints) && !p.joint.name.endsWith('_r')) joints[p.joint.name] = [...p.joint.anchor] as Vec3;
  const head = partOf(def, def.roles.head), hand = partOf(def, def.roles.handL), foot = partOf(def, def.roles.footL);
  const pelvis = partOf(def, def.roles.pelvis);
  const ankle = joints.ankle_l!;
  const footHalfZ = worldHalfExtent(foot, 2);
  return {
    ankle: ankle[1], knee: joints.knee_l![1], hip: joints.hip_l![1], lumbar: joints.lumbar![1], thoracic: joints.thoracic![1],
    shoulder: joints.shoulder_l![1], neckBase: joints.neck![1], headJoint: joints.head![1],
    headCentre: head.position[1], headTop: head.position[1] + worldHalfExtent(head, 1),
    elbow: joints.elbow_l![1], wrist: joints.wrist_l![1], handTip: hand.position[1] - worldHalfExtent(hand, 1),
    pelvisCentre: pelvis.position[1],
    hipHalfWidth: Math.abs(joints.hip_l![0]), shoulderHalfWidth: Math.abs(joints.shoulder_l![0]),
    footLength: 2 * footHalfZ,
    sternoHalfWidth: Math.abs(joints.clavicle_l![0]),
    heelBack: ankle[2] - (foot.position[2] - footHalfZ),
    joints,
  };
}

// -------------------------------------------------------------------------------------------------------------- inference

const VERTICAL = ['ankle', 'knee', 'hip', 'lumbar', 'thoracic', 'shoulder', 'neckBase', 'headJoint', 'headCentre', 'headTop'] as const;
const ARM = ['handTip', 'wrist', 'elbow', 'shoulder'] as const;
type Key = keyof HumanoidLandmarks;
const INPUT_KEYS: readonly Key[] = [...VERTICAL, 'elbow', 'wrist', 'handTip', 'pelvisCentre', 'hipHalfWidth', 'shoulderHalfWidth', 'footLength'];

function finitePos(v: unknown): v is number {
  return typeof v === 'number' && Number.isFinite(v);
}

/**
 * Complete a partial landmark set against a base: every missing height is interpolated in the base's proportions between
 * the nearest given landmarks of its chain (floor..headTop, shoulder..handTip), or extrapolated from the nearest one with
 * the overall scale (headTop ratio when given, else the least-squares ratio of the given heights, else 1). Missing widths
 * and the foot length scale by the overall ratio. headCentre is redundant with headJoint and headTop: it only fills them.
 */
export function inferLandmarks(base: RigDefinition | FullHumanoidLandmarks, given: HumanoidLandmarks): FullHumanoidLandmarks {
  const b = 'parts' in base ? humanoidLandmarks(base) : base;
  for (const k of INPUT_KEYS) {
    const v = given[k];
    if (v !== undefined && !finitePos(v)) throw new Error(`rig fit: landmark ${k} is not a finite number`);
  }
  // the head sphere spans headJoint..headTop: a given centre fills the one of them that is missing
  if (finitePos(given.headCentre)) {
    if (finitePos(given.headTop) && !finitePos(given.headJoint)) given = { ...given, headJoint: 2 * given.headCentre - given.headTop };
    else if (finitePos(given.headJoint) && !finitePos(given.headTop)) given = { ...given, headTop: 2 * given.headCentre - given.headJoint };
  }
  const out: Record<string, number> = {};
  // overall scale
  let s: number;
  if (finitePos(given.headTop)) s = given.headTop / b.headTop;
  else {
    let num = 0, den = 0;
    for (const k of VERTICAL) if (finitePos(given[k])) { num += given[k] * b[k]; den += b[k] * b[k]; }
    s = den > 0 ? num / den : 1;
  }
  // vertical chain, with the floor as a known point
  const vKeys: string[] = ['floor', ...VERTICAL];
  const vBase = vKeys.map((k) => (k === 'floor' ? 0 : b[k as Key]));
  const vGiven = vKeys.map((k) => (k === 'floor' ? 0 : given[k as Key]));
  const vOut = fillChain(vBase, vGiven, s);
  vKeys.forEach((k, i) => { if (k !== 'floor') out[k] = vOut[i]!; });
  // arm chain hanging from the (now known) shoulder; its extrapolation scale from the given arm landmarks
  const aBase = ARM.map((k) => b[k]);
  const aGiven: (number | undefined)[] = ARM.map((k) => given[k]);
  aGiven[3] = out.shoulder;
  let sa = s;
  for (let i = 0; i < 3; i++) {
    if (finitePos(aGiven[i])) { sa = (out.shoulder! - aGiven[i]!) / (aBase[3]! - aBase[i]!); break; }
  }
  const aOut = fillChain(aBase, aGiven, sa);
  ARM.forEach((k, i) => { out[k] = aOut[i]!; });
  out.pelvisCentre = finitePos(given.pelvisCentre) ? given.pelvisCentre : NaN; // resolved by the map (see fitTwoSegment)
  out.hipHalfWidth = given.hipHalfWidth ?? b.hipHalfWidth * s;
  out.shoulderHalfWidth = given.shoulderHalfWidth ?? b.shoulderHalfWidth * s;
  out.footLength = given.footLength ?? b.footLength * s;
  out.sternoHalfWidth = b.sternoHalfWidth * (out.shoulderHalfWidth / b.shoulderHalfWidth);
  out.heelBack = b.heelBack * (out.footLength / b.footLength);
  // head sphere spans headJoint..headTop: the centre is their midpoint
  out.headCentre = (out.headJoint! + out.headTop!) / 2;
  return { ...(out as unknown as FullHumanoidLandmarks), joints: {} };
}

function fillChain(base: readonly number[], given: readonly (number | undefined)[], s: number): number[] {
  const n = base.length;
  const out = given.map((v) => (finitePos(v) ? v : NaN));
  for (let i = 0; i < n; i++) {
    if (!Number.isNaN(out[i]!)) continue;
    let lo = -1, hi = -1;
    for (let k = i - 1; k >= 0; k--) if (finitePos(given[k])) { lo = k; break; }
    for (let k = i + 1; k < n; k++) if (finitePos(given[k])) { hi = k; break; }
    if (lo >= 0 && hi >= 0) {
      const t = (base[i]! - base[lo]!) / (base[hi]! - base[lo]!);
      out[i] = given[lo]! + t * (given[hi]! - given[lo]!);
    } else if (lo >= 0) out[i] = given[lo]! + (base[i]! - base[lo]!) * s;
    else if (hi >= 0) out[i] = given[hi]! - (base[hi]! - base[i]!) * s;
    else out[i] = base[i]! * s;
  }
  return out;
}

// ----------------------------------------------------------------------------------------------------------------- warping

/** Piecewise-linear map through knots (xs strictly increasing), extrapolated with the end segments. */
function piecewise(xs: readonly number[], ys: readonly number[], what: string): (y: number) => number {
  for (let i = 1; i < xs.length; i++) {
    if (!(xs[i]! > xs[i - 1]!)) throw new Error(`rig fit: base ${what} knots are not increasing`);
    if (!(ys[i]! > ys[i - 1]!)) throw new Error(`rig fit: ${what} landmarks out of order (each must be above the one below: ${ys.map((v) => v.toFixed(3)).join(' < ')})`);
  }
  return (y: number): number => {
    let i = 1;
    while (i < xs.length - 1 && y > xs[i]!) i++;
    const x0 = xs[i - 1]!, x1 = xs[i]!, y0 = ys[i - 1]!, y1 = ys[i]!;
    return y0 + ((y - x0) * (y1 - y0)) / (x1 - x0);
  };
}

/** Rest clearance (m, × stature ratio) kept by the girth clamps: the base clearance, at most this. */
const MIN_CLEAR = 0.01;

const snap = (v: number, b: number): number => (Math.abs(v - b) <= 1e-9 * Math.max(1, Math.abs(b)) ? b : v);
const snap3 = (v: readonly number[], b: readonly number[]): Vec3 => [snap(v[0]!, b[0]!), snap(v[1]!, b[1]!), snap(v[2]!, b[2]!)];

type Group = 'leg' | 'arm' | 'clavicle' | 'trunk';
function groupOf(p: PartDef): Group {
  if (p.region === 'leg_l' || p.region === 'leg_r') return 'leg';
  if (p.region === 'arm_l' || p.region === 'arm_r') return p.joint?.anatomy === 'clavicle' || /^clavicle/.test(p.name) ? 'clavicle' : 'arm';
  return 'trunk';
}
const girthGroupOf = (p: PartDef, g: Group, footName: (n: string) => boolean): GirthGroup =>
  g === 'leg' ? (footName(p.name) ? 'foot' : 'leg') : g === 'arm' ? 'arm' : g === 'clavicle' ? 'clavicle' : p.region === 'neck' ? 'neck' : 'trunk';

function volume(s: ShapeDesc): number {
  if (s.kind === 'box') return 8 * s.halfExtents[0] * s.halfExtents[1] * s.halfExtents[2];
  if (s.kind === 'sphere') return (4 / 3) * Math.PI * s.radius ** 3;
  if (s.kind === 'capsule') return Math.PI * s.radius * s.radius * (2 * s.halfHeight) + (4 / 3) * Math.PI * s.radius ** 3;
  throw new Error(`rig fit: unsupported shape ${s.kind}`);
}

/** Rotate v by q. */
function rot(q: readonly number[], v: readonly number[]): Vec3 {
  const [qx, qy, qz, qw] = q as [number, number, number, number];
  const tx = 2 * (qy * v[2]! - qz * v[1]!), ty = 2 * (qz * v[0]! - qx * v[2]!), tz = 2 * (qx * v[1]! - qy * v[0]!);
  return [v[0]! + qw * tx + (qy * tz - qz * ty), v[1]! + qw * ty + (qz * tx - qx * tz), v[2]! + qw * tz + (qx * ty - qy * tx)];
}

/** Fit a humanoid definition (two-segment or split spine) to landmarks. See the module comment for the rules. */
export function fitHumanoid(base: RigDefinition, landmarks: HumanoidLandmarks, options: FitOptions = {}): RigDefinition {
  if (spineSplitOf(base)) {
    const legacy = legacyDefinitionOf(base);
    const name = options.name ?? `${base.name}-fitted`;
    const two = fitTwoSegment(legacy, landmarks, { ...options, name: `${name}-2seg` });
    return splitSpine(two, name);
  }
  return fitTwoSegment(base, landmarks, options);
}

function fitTwoSegment(base: RigDefinition, landmarks: HumanoidLandmarks, options: FitOptions): RigDefinition {
  const b = humanoidLandmarks(base);
  const t = inferLandmarks(b, landmarks);
  const sH = t.headTop / b.headTop;
  // ---- maps
  const legY = piecewise([0, b.ankle, b.knee, b.hip], [0, t.ankle, t.knee, t.hip], 'leg');
  const trunkY = piecewise(
    [0, b.hip, b.lumbar, b.thoracic, b.shoulder, b.neckBase, b.headJoint, b.headTop],
    [0, t.hip, t.lumbar, t.thoracic, t.shoulder, t.neckBase, t.headJoint, t.headTop], 'trunk');
  const armY = piecewise([b.handTip, b.wrist, b.elbow, b.shoulder], [t.handTip, t.wrist, t.elbow, t.shoulder], 'arm');
  const kHipX = t.hipHalfWidth / b.hipHalfWidth;
  const kClavX = t.shoulderHalfWidth / b.shoulderHalfWidth;
  const dArmX = t.shoulderHalfWidth - b.shoulderHalfWidth;
  const kFoot = t.footLength / b.footLength;
  const ankleZ = b.joints.ankle_l![2];
  const footSet = new Set([base.roles.footL, base.roles.footR]);
  const isFoot = (n: string): boolean => footSet.has(n);
  const pelvisName = base.roles.pelvis;
  const mapPoint = (p: PartDef, v: readonly number[]): Vec3 => {
    const g = groupOf(p);
    const x = v[0]!, y = v[1]!, z = v[2]!;
    if (g === 'leg') return [x * kHipX, legY(y), isFoot(p.name) ? ankleZ + (z - ankleZ) * kFoot : z];
    if (g === 'arm') {
      // An arm that rests tilted outward keeps its direction: the sideways offset from the shoulder joint stretches by
      // the same ratio as the drop below it (a ratio of exactly 1, and so no change, when the arm keeps its length).
      const ny = armY(y);
      const drop = y - b.shoulder;
      const k = Math.abs(drop) > 1e-6 ? (ny - t.shoulder) / drop : 1;
      const out = Math.abs(x) - b.shoulderHalfWidth;
      return [x + Math.sign(x) * (dArmX + out * (k - 1)), ny, z];
    }
    if (g === 'clavicle') return [x * kClavX, trunkY(y), z];
    return [x, trunkY(y), z];
  };
  // ---- girth
  const girth = (gg: GirthGroup): number => {
    const o = options.girth;
    if (typeof o === 'number') return o;
    return o?.[gg] ?? sH;
  };

  // ---- shapes and positions
  interface Work { p: PartDef; shape: ShapeDesc; position: Vec3; joint: JointDef | null }
  const work: Work[] = base.parts.map((p): Work => {
    const g = groupOf(p);
    const gr = girth(girthGroupOf(p, g, isFoot));
    const s = p.shape;
    let shape: ShapeDesc;
    let position: Vec3;
    if (s.kind === 'capsule') {
      const e = rot(p.rotation, [0, s.halfHeight + s.radius, 0]);
      const a = mapPoint(p, [p.position[0] + e[0], p.position[1] + e[1], p.position[2] + e[2]]);
      const c = mapPoint(p, [p.position[0] - e[0], p.position[1] - e[1], p.position[2] - e[2]]);
      const len = Math.hypot(a[0] - c[0], a[1] - c[1], a[2] - c[2]);
      const r = s.radius * gr;
      shape = { kind: 'capsule', halfHeight: Math.max(0.005, (len - 2 * r) / 2), radius: r };
      position = [(a[0] + c[0]) / 2, (a[1] + c[1]) / 2, (a[2] + c[2]) / 2];
    } else if (s.kind === 'box') {
      if (Math.abs(Math.abs(p.rotation[3]) - 1) > 1e-9) throw new Error(`rig fit: rotated box "${p.name}" is not supported`);
      const [hx, hy, hz] = s.halfExtents;
      let y0 = p.position[1] - hy, y1 = p.position[1] + hy;
      const top = mapPoint(p, [p.position[0], y1, p.position[2]]);
      let bot = mapPoint(p, [p.position[0], y0, p.position[2]]);
      if (p.name === pelvisName && finitePos(t.pelvisCentre)) {
        // the host's pelvis centre: the box spans 2·centre - top .. top (top = the lumbar joint)
        bot = [bot[0], 2 * t.pelvisCentre - top[1], bot[2]];
        if (!(bot[1] < t.hip)) throw new Error('rig fit: pelvisCentre must leave the pelvis bottom below the hip joints');
      }
      y0 = bot[1]; y1 = top[1];
      const zf = isFoot(p.name);
      const zc = zf ? ankleZ + (p.position[2] - ankleZ) * kFoot : p.position[2];
      shape = { kind: 'box', halfExtents: [hx * gr, (y1 - y0) / 2, zf ? hz * kFoot : hz * gr] };
      position = [top[0], (y0 + y1) / 2, zc];
    } else if (s.kind === 'sphere') {
      const a = mapPoint(p, [p.position[0], p.position[1] + s.radius, p.position[2]]);
      const c = mapPoint(p, [p.position[0], p.position[1] - s.radius, p.position[2]]);
      shape = { kind: 'sphere', radius: (a[1] - c[1]) / 2 };
      position = [a[0], (a[1] + c[1]) / 2, a[2]];
    } else throw new Error(`rig fit: unsupported shape ${s.kind} on "${p.name}"`);
    const joint = p.joint ? { ...p.joint, anchor: mapPoint(p, p.joint.anchor) } : null;
    return { p, shape, position, joint };
  });

  const preVolume = work.map((w) => volume(w.shape));
  // ---- clearance clamps (rest pose): keep at least the base clearance × stature ratio between bodies that collide
  const byName = new Map(work.map((w) => [w.p.name, w]));
  const baseByName = new Map(base.parts.map((p) => [p.name, p]));
  const sideParts = (re: RegExp): Work[] => work.filter((w) => re.test(w.p.name) && w.position[0] > 0);
  const radius = (s: ShapeDesc): number => (s.kind === 'capsule' || s.kind === 'sphere' ? s.radius : s.kind === 'box' ? s.halfExtents[0] : 0);
  const setLateral = (w: Work, v: number): void => {
    const s = w.shape;
    if (s.kind === 'capsule') {
      const len = 2 * s.halfHeight + 2 * s.radius;
      w.shape = { kind: 'capsule', halfHeight: Math.max(0.005, (len - 2 * v) / 2), radius: v };
    } else if (s.kind === 'box') w.shape = { kind: 'box', halfExtents: [v, s.halfExtents[1], s.halfExtents[2]] };
  };
  const yRange = (w: Work): [number, number] => {
    const h = worldHalfExtent({ ...w.p, shape: w.shape }, 1);
    return [w.position[1] - h, w.position[1] + h];
  };
  const overlapY = (a: Work, c: Work): boolean => { const ra = yRange(a), rc = yRange(c); return ra[0] < rc[1] && rc[0] < ra[1]; };
  // (1) left-right leg bodies (vertical capsules / foot boxes at ±x): lateral extent <= x - clearance
  for (const w of sideParts(/^(thigh|shin|foot)_/)) {
    const bp = baseByName.get(w.p.name)!;
    const clear = Math.min(MIN_CLEAR, bp.position[0] - radius(bp.shape)) * sH;
    const lim = w.position[0] - clear;
    if (radius(w.shape) > lim) setLateral(w, Math.max(lim, 0.25 * radius(bp.shape) * sH));
  }
  // (2) trunk boxes clear of the arm bodies beside them; (3) thighs clear of the hands / forearms beside them
  const arms = sideParts(/^(upperarm|forearm|hand)_/);
  for (const w of work) {
    if (groupOf(w.p) !== 'trunk' || w.shape.kind !== 'box') continue;
    const bp = baseByName.get(w.p.name)!;
    for (const a of arms) {
      if (!overlapY(w, a)) continue;
      const ba = baseByName.get(a.p.name)!;
      const clear = Math.min(MIN_CLEAR, ba.position[0] - radius(ba.shape) - radius(bp.shape)) * sH;
      const lim = a.position[0] - radius(a.shape) - clear;
      if (radius(w.shape) > lim) setLateral(w, Math.max(lim, 0.25 * radius(bp.shape) * sH));
    }
  }
  // (3) any two capsules that collide (left side and midline; the right side mirrors): radii shrunk together, in proportion,
  // until their clearance is min(base clearance, MIN_CLEAR) x sH (hands / forearms beside the thighs, neck and clavicles)
  const asPart = (w: Work): PartDef => ({ ...w.p, shape: w.shape, position: w.position });
  for (let i = 0; i < work.length; i++) {
    for (let k = i + 1; k < work.length; k++) {
      const A = work[i]!, B = work[k]!;
      if (A.shape.kind !== 'capsule' || B.shape.kind !== 'capsule') continue;
      if (A.p.parent === B.p.name || B.p.parent === A.p.name || /_r$/.test(A.p.name) || /_r$/.test(B.p.name)) continue;
      const base = primDistance(primOf(baseByName.get(A.p.name)!), primOf(baseByName.get(B.p.name)!));
      const clear = Math.max(0, Math.min(MIN_CLEAR, base)) * sH;
      const d = primDistance(primOf(asPart(A)), primOf(asPart(B)));
      if (d >= clear) continue;
      const ra = A.shape.radius, rb = B.shape.radius, axis = d + ra + rb;
      const f = Math.max(0, axis - clear) / (ra + rb);
      // not thinner than a quarter of the base radius x sH: past that the pair is left and the final check refuses the fit
      const minA = 0.25 * radius(baseByName.get(A.p.name)!.shape) * sH, minB = 0.25 * radius(baseByName.get(B.p.name)!.shape) * sH;
      if (ra * f < minA || rb * f < minB) continue;
      setLateral(A, ra * f); setLateral(B, rb * f);
    }
  }
  // mirror: right side takes the left side's lateral sizes
  for (const w of work) {
    if (w.position[0] >= 0 || !/_r$/.test(w.p.name)) continue;
    const l = byName.get(w.p.name.replace(/_r$/, '_l'));
    if (l) w.shape = l.shape;
  }
  // whatever the clamps could not resolve (bodies whose axes are closer than the clearance: arms hanging inside the hips)
  {
    const fitted: RigDefinition = { ...base, parts: work.map(asPart) };
    const bad = restOverlaps(fitted, 1e-6);
    if (bad.length) throw new Error(`rig fit: bodies overlap at rest that no girth can separate: ${bad.map((o) => `${o.a}/${o.b} ${(o.depth * 1000).toFixed(1)} mm`).join(', ')} (check the shoulder and hip half-widths)`);
  }
  /** Constant density on the girth-scaled shape (before the clearance clamps). */

  // ---- masses
  const rule = options.massRule ?? 'density';
  let masses = work.map((w) => (rule === 'density' ? w.p.mass * (preVolume[work.indexOf(w)]! / volume(w.p.shape)) : w.p.mass));
  const sum = (a: number[]): number => a.reduce((x, y) => x + y, 0);
  const total0 = sum(base.parts.map((p) => p.mass));
  const target = options.mass ?? (rule === 'density' ? undefined : total0 * sH ** 3);
  if (target !== undefined) {
    if (!(target > 0)) throw new Error('rig fit: mass must be positive');
    const k = target / sum(masses);
    masses = masses.map((m) => m * k);
  }
  masses = masses.map((m, i) => snap(m, work[i]!.p.mass));
  const totalMass = snap(sum(masses), base.mass);
  const kM = totalMass / base.mass;
  const kStrength = options.strength === 'stock' ? 1 : typeof options.strength === 'number' ? options.strength : kM * sH;
  const kInertia = kM * sH * sH;

  // ---- assemble (every number snapped to the base value when within 1e-9)
  const parts: PartDef[] = work.map((w, i): PartDef => {
    const p = w.p;
    const shape = snapShape(w.shape, p.shape);
    let joint: JointDef | null = null;
    if (w.joint && p.joint) {
      joint = {
        ...w.joint,
        anchor: snap3(w.joint.anchor, p.joint.anchor),
        maxTorque: snap(p.joint.maxTorque * kStrength, p.joint.maxTorque),
        stiffness: snap(p.joint.stiffness * kStrength, p.joint.stiffness),
      } as JointDef;
    }
    const out: PartDef = { ...p, shape, position: snap3(w.position, p.position), mass: masses[i]!, joint };
    if (p.minInertia !== undefined) return { ...out, minInertia: snap(p.minInertia * kInertia, p.minInertia) };
    return out;
  });
  const headPart = parts.find((p) => p.name === base.roles.head)!;
  const stature = snap(headPart.position[1] + worldHalfExtent(headPart, 1), base.stature);
  return { ...base, name: options.name ?? `${base.name}-fitted`, stature, mass: totalMass, parts };
}

function snapShape(s: ShapeDesc, b: ShapeDesc): ShapeDesc {
  if (s.kind === 'capsule' && b.kind === 'capsule') return { kind: 'capsule', halfHeight: snap(s.halfHeight, b.halfHeight), radius: snap(s.radius, b.radius) };
  if (s.kind === 'box' && b.kind === 'box') return { kind: 'box', halfExtents: snap3(s.halfExtents, b.halfExtents) };
  if (s.kind === 'sphere' && b.kind === 'sphere') return { kind: 'sphere', radius: snap(s.radius, b.radius) };
  return s;
}

/**
 * Uniform and per-segment scaling: the base's landmarks scaled by height / base height, then each segment length
 * multiplied by its factor (bottom up: ankle height, shin, thigh, trunk, neck, head; arms down from the shoulder), then
 * fitHumanoid. With no options it returns a definition equal to the base.
 */
export function scaleHumanoid(base: RigDefinition, options: ScaleOptions = {}): RigDefinition {
  const b = humanoidLandmarks(base);
  const s = (options.height ?? b.headTop) / b.headTop;
  const g = options.segments ?? {};
  const f = (k: keyof NonNullable<ScaleOptions['segments']>): number => g[k] ?? 1;
  const leg = f('leg');
  const ankle = b.ankle * s * f('ankle');
  const knee = ankle + (b.knee - b.ankle) * s * leg * f('shin');
  const hip = knee + (b.hip - b.knee) * s * leg * f('thigh');
  const tr = s * f('trunk');
  const lumbar = hip + (b.lumbar - b.hip) * tr;
  const thoracic = hip + (b.thoracic - b.hip) * tr;
  const shoulder = hip + (b.shoulder - b.hip) * tr;
  const neckBase = hip + (b.neckBase - b.hip) * tr;
  const headJoint = neckBase + (b.headJoint - b.neckBase) * s * f('neck');
  const headTop = headJoint + (b.headTop - b.headJoint) * s * f('head');
  const arm = s * f('arm');
  const elbow = shoulder - (b.shoulder - b.elbow) * arm * f('upperArm');
  const wrist = elbow - (b.elbow - b.wrist) * arm * f('forearm');
  const handTip = wrist - (b.wrist - b.handTip) * arm * f('hand');
  const lm: HumanoidLandmarks = {
    ankle, knee, hip, lumbar, thoracic, shoulder, neckBase, headJoint, headTop, elbow, wrist, handTip,
    hipHalfWidth: b.hipHalfWidth * s * f('hipWidth'),
    shoulderHalfWidth: b.shoulderHalfWidth * s * f('shoulderWidth'),
    footLength: b.footLength * s * f('foot'),
  };
  const { height: _h, segments: _s, ...fit } = options;
  return fitHumanoid(base, lm, fit);
}

// ------------------------------------------------------------------------------------------------------ rest-pose overlap

export interface RestOverlap {
  readonly a: string;
  readonly b: string;
  /** Penetration depth (m, > 0) of the two shapes at rest. */
  readonly depth: number;
}

interface Prim { seg: [Vec3, Vec3]; r: number; box?: { c: Vec3; h: Vec3 } }
function primOf(p: PartDef): Prim {
  const s = p.shape;
  if (s.kind === 'sphere') return { seg: [p.position, p.position], r: s.radius };
  if (s.kind === 'capsule') {
    const e = rot(p.rotation, [0, s.halfHeight, 0]);
    return { seg: [[p.position[0] + e[0], p.position[1] + e[1], p.position[2] + e[2]], [p.position[0] - e[0], p.position[1] - e[1], p.position[2] - e[2]]], r: s.radius };
  }
  if (s.kind === 'box') {
    if (Math.abs(Math.abs(p.rotation[3]) - 1) > 1e-9) throw new Error(`restOverlaps: rotated box "${p.name}" is not supported`);
    return { seg: [p.position, p.position], r: 0, box: { c: p.position, h: s.halfExtents } };
  }
  throw new Error(`restOverlaps: unsupported shape ${s.kind}`);
}
/** Signed distance from a point to an axis-aligned box (negative inside). */
function pointBox(q: readonly number[], c: Vec3, h: Vec3): number {
  const d = [Math.abs(q[0]! - c[0]) - h[0], Math.abs(q[1]! - c[1]) - h[1], Math.abs(q[2]! - c[2]) - h[2]];
  const out = Math.hypot(Math.max(d[0]!, 0), Math.max(d[1]!, 0), Math.max(d[2]!, 0));
  return out > 0 ? out : Math.max(d[0]!, d[1]!, d[2]!);
}
function segSeg(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3): number {
  // closest points of two segments (Ericson 5.1.9), sampled refinement-free
  const d1 = [q1[0] - p1[0], q1[1] - p1[1], q1[2] - p1[2]], d2 = [q2[0] - p2[0], q2[1] - p2[1], q2[2] - p2[2]];
  const r = [p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]];
  const dot = (a: readonly number[], c: readonly number[]): number => a[0]! * c[0]! + a[1]! * c[1]! + a[2]! * c[2]!;
  const a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
  let s = 0, t = 0;
  const cl = (v: number): number => (v < 0 ? 0 : v > 1 ? 1 : v);
  if (a <= 1e-12 && e <= 1e-12) { s = 0; t = 0; }
  else if (a <= 1e-12) { s = 0; t = cl(f / e); }
  else {
    const c = dot(d1, r);
    if (e <= 1e-12) { t = 0; s = cl(-c / a); }
    else {
      const bb = dot(d1, d2), den = a * e - bb * bb;
      s = den > 1e-12 ? cl((bb * f - c * e) / den) : 0;
      t = (bb * s + f) / e;
      if (t < 0) { t = 0; s = cl(-c / a); } else if (t > 1) { t = 1; s = cl((bb - c) / a); }
    }
  }
  const x = [p1[0] + d1[0]! * s - p2[0] - d2[0]! * t, p1[1] + d1[1]! * s - p2[1] - d2[1]! * t, p1[2] + d1[2]! * s - p2[2] - d2[2]! * t];
  return Math.hypot(x[0]!, x[1]!, x[2]!);
}
function primDistance(A: Prim, B: Prim): number {
  if (!A.box && !B.box) return segSeg(A.seg[0], A.seg[1], B.seg[0], B.seg[1]) - A.r - B.r;
  if (A.box && B.box) {
    const g = [0, 1, 2].map((k) => Math.abs(A.box!.c[k]! - B.box!.c[k]!) - A.box!.h[k]! - B.box!.h[k]!);
    const out = Math.hypot(Math.max(g[0]!, 0), Math.max(g[1]!, 0), Math.max(g[2]!, 0));
    return out > 0 ? out : Math.max(g[0]!, g[1]!, g[2]!);
  }
  const box = (A.box ? A : B).box!, other = A.box ? B : A;
  // segment sampled densely against the box (exact to well under 0.1 mm for body-sized shapes)
  let best = Infinity;
  const N = 400;
  for (let i = 0; i <= N; i++) {
    const u = i / N;
    const q = [other.seg[0][0] + (other.seg[1][0] - other.seg[0][0]) * u, other.seg[0][1] + (other.seg[1][1] - other.seg[0][1]) * u, other.seg[0][2] + (other.seg[1][2] - other.seg[0][2]) * u];
    best = Math.min(best, pointBox(q, box.c, box.h));
  }
  return best - other.r;
}

/**
 * Pairs of bodies that collide in the simulation (not parent and child, not disabled by the spine split) and
 * interpenetrate at rest, with the depth. The stock humanoid has none.
 */
export function restOverlaps(def: RigDefinition, tolerance = 0): RestOverlap[] {
  const split = spineSplitOf(def);
  const off = new Set((split?.noCollide ?? []).map(([a, b]) => `${a}|${b}`));
  const prims = def.parts.map(primOf);
  const out: RestOverlap[] = [];
  for (let i = 0; i < def.parts.length; i++) {
    for (let k = i + 1; k < def.parts.length; k++) {
      const a = def.parts[i]!, b = def.parts[k]!;
      if (a.parent === b.name || b.parent === a.name || off.has(`${a.name}|${b.name}`) || off.has(`${b.name}|${a.name}`)) continue;
      const d = primDistance(prims[i]!, prims[k]!);
      if (d < -tolerance) out.push({ a: a.name, b: b.name, depth: -d });
    }
  }
  return out;
}

/** Smallest rest distance (m) between any two colliding bodies of a definition, with the pair. */
export function restClearance(def: RigDefinition): { a: string; b: string; distance: number } {
  const split = spineSplitOf(def);
  const off = new Set((split?.noCollide ?? []).map(([a, b]) => `${a}|${b}`));
  const prims = def.parts.map(primOf);
  let best = { a: '', b: '', distance: Infinity };
  for (let i = 0; i < def.parts.length; i++) {
    for (let k = i + 1; k < def.parts.length; k++) {
      const a = def.parts[i]!, b = def.parts[k]!;
      if (a.parent === b.name || b.parent === a.name || off.has(`${a.name}|${b.name}`) || off.has(`${b.name}|${a.name}`)) continue;
      const d = primDistance(prims[i]!, prims[k]!);
      if (d < best.distance) best = { a: a.name, b: b.name, distance: d };
    }
  }
  return best;
}
