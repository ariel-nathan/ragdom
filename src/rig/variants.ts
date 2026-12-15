/**
 * The split spine of the stock humanoid (rig/humanoid.ts: 21 parts, 20 joints; the Euphoria / GTA V layout with spine
 * 0-3) and the helpers that work on any rig with or without it. The stock body is the two-segment table
 * (humanoidBase.ts) with each of its two trunk bodies split in two and each of its two trunk joints a PAIR of joints in
 * series:
 *
 *        base (two segments)        stock body (names)              span (y, m)  mass
 *        pelvis                     pelvis                          0.90-1.07    unchanged
 *        [lumbar]      1.07   ->    [lumbar]          1.07
 *        spine_lower   1.07-1.25    spine_lumbar   (L5-L3)          1.07-1.16    1/2 of spine_lower
 *                                   [lumbar_upper]    1.16
 *                                   spine_lower    (L2-T12)         1.16-1.25    1/2 of spine_lower
 *        [thoracic]    1.25   ->    [thoracic]        1.25
 *        spine_upper   1.25-1.47    spine_thoracic (T11-T7)         1.25-1.36    1/2 of spine_upper
 *                                   [thoracic_upper]  1.36
 *                                   spine_upper    (T6-T1)          1.36-1.47    1/2 of spine_upper
 *                                   (neck, clavicles, role chest attach here)
 *
 *    Part order: pelvis, spine_lumbar, spine_lower, spine_thoracic, spine_upper, neck, ... (parents before children).
 *    Look parts and joints up by name (rig.partIndex / rig.jointIndex), never by number.
 *
 *    Naming rule: the TOP body of each pair keeps the base's body name (so the chest role, the clavicles, the neck and
 *    every `spine_upper` push / site keep a body at the top of the column), the BOTTOM joint of each pair keeps the base's
 *    joint name and anchor (so a gravity / feed-forward torque computed "at the lumbar joint" sees the same chain above
 *    it). The joints added by the split are the followers `lumbar_upper` / `thoracic_upper`. Throughout the library,
 *    "legacy" names the base's view of a split rig: legacyPartName('spine_lumbar') is 'spine_lower', the body of the base
 *    the half belongs to.
 *
 *    Mass: uniform density, the boxes keep the base's cross-sections, so each half gets half the mass; the trunk mass and
 *    the whole-body COM are the base's (75 kg total).
 *    Limits: each pair shares the base joint's range equally (the pair reproduces its total range).
 *    Gains: two springs k in series give k/2, so each joint of a pair gets 2x the base stiffness and the pair's bending /
 *    twist stiffness equals the base joint's. Dampers in series add the same way, so each joint needs 2x the base damping
 *    coefficient: the muscles multiply the drive damping of each spine joint by sqrt(2 I_old / I_new) (`dampingScale`, from
 *    the chain inertias) on top of c = 2 ζ sqrt(k I_new). Peak torque is NOT doubled (in series every joint carries the
 *    full torque).
 *    Control: behaviours write the two leader joints (lumbar, thoracic) as one joint each; the muscle layer gives each
 *    joint of a pair half of the bend asked of the pair (sqrt(D_leader · D_follower)) and the follower the leader's tone /
 *    damping / scales (muscles.ts splitSpine). Under load the follower is slaved to the leader's measured angle
 *    (muscles.ts slaveFollowers; stiffness 16× the leader's drive, its own peak torque), so the two halves bend equally and
 *    the pair behaves like the base joint seen from outside: bend = M / k on the pair's total angle, the leader yields at
 *    the base peak torque, and both halves reach their half limits together (the full range). With independent springs the
 *    lower joint, which carries the larger moment under a push or a landing, hit its half limit and its cap first and the
 *    pair bent less than a single joint. The slaved follower lags its leader for a few steps in a fast load; meanwhile the
 *    leader's target is shifted by half the measured angle / damping-weighted speed difference of the halves (muscles.ts
 *    compensateLeader), so its drive gives the single joint's law on the pair's total angle and speed. Gravity feed-forward
 *    at a leader joint (balance2/dynamics addGravityS / addGravityA) adds the follower's own gravity torque.
 *
 * A custom rig need not be split: every helper here also takes a rig without the follower joints (spineSplitOf is then
 * undefined and the trunk is its own bodies), and fitHumanoid / scaleHumanoid fit a split rig through its base.
 */
import type { Vec3 } from '../core/types.js';
import type { Character } from '../world/types.js';
import { HUMANOID_BASE } from './humanoidBase.js';
import { createRigInfo } from './rigInfo.js';
import type { PartDef, RigDefinition, RigInfo, SwingTwistJointDef } from './types.js';

/** One leader/follower joint pair of a split spine (both named; `parts` bottom then top body). */
export interface SpinePair {
  readonly leader: string;
  readonly follower: string;
  /** The base's body this pair replaces, and the two bodies (bottom, top) that make it up. */
  readonly oldPart: string;
  readonly parts: readonly [string, string];
}

export interface SpineSplit {
  readonly pairs: readonly SpinePair[];
  /** Drive damping multiplier per joint name (spine joints of the split column only). */
  readonly dampingScale: Readonly<Record<string, number>>;
  /** Non-adjacent column bodies whose collisions are disabled (in the base they are one body or a jointed pair, whose collision is off). */
  readonly noCollide: readonly (readonly [string, string])[];
}

const SPLIT = new WeakMap<RigDefinition, SpineSplit | null>();
const PAIRS: readonly SpinePair[] = [
  { leader: 'lumbar', follower: 'lumbar_upper', oldPart: 'spine_lower', parts: ['spine_lumbar', 'spine_lower'] },
  { leader: 'thoracic', follower: 'thoracic_upper', oldPart: 'spine_upper', parts: ['spine_thoracic', 'spine_upper'] },
];

/**
 * Split-spine description of a rig definition, or undefined (a rig without the split, e.g. a custom two-segment rig).
 * Read from the definition's structure (the follower joints `lumbar_upper` / `thoracic_upper` on the split bodies), so a
 * copy of the stock body (reordered parts, another name) is recognised too. Cached per definition.
 */
export function spineSplitOf(def: RigDefinition): SpineSplit | undefined {
  let v = SPLIT.get(def);
  if (v === undefined) {
    const has = (part: string, joint: string): boolean => def.parts.some((p) => p.name === part && p.joint?.name === joint);
    const pairs = PAIRS.filter((pr) => has(pr.parts[0], pr.leader) && has(pr.parts[1], pr.follower));
    v = pairs.length === 0 ? null : describeSplit(def, pairs);
    SPLIT.set(def, v);
  }
  return v ?? undefined;
}

function describeSplit(def: RigDefinition, pairs: readonly SpinePair[]): SpineSplit {
  // damping: c_new_j = 2 c_old(pair) -> multiplier sqrt(2 I_old / I_new) on c = 2 ζ sqrt(k_new I_new), k_new = 2 k_old
  const legacy = legacyDefinitionOf(def);
  const oldInfo = createRigInfo(legacy);
  const newInfo = createRigInfo(def);
  const dampingScale: Record<string, number> = {};
  for (const pr of pairs) {
    const iOld = oldInfo.jointChainInertia[oldInfo.jointIndex(pr.leader)]!;
    for (const jn of [pr.leader, pr.follower]) {
      const iNew = newInfo.jointChainInertia[newInfo.jointIndex(jn)]!;
      dampingScale[jn] = Math.sqrt((2 * iOld) / iNew);
    }
  }
  // the base's collision set: two bodies that are one body in the base, or stand for a parent and its child there (whose
  // collision is off, build.ts), do not collide; the split rig's own parent-child pairs are off already. So the clavicles and
  // the neck do not collide with spine_thoracic (in the base: spine_upper, their parent), nor the column bodies with each
  // other except as in the base (pelvis vs the thorax collides there and still does).
  const legacyParent = new Map(legacy.parts.map((p) => [p.name, p.parent]));
  const off = (a: string, b: string): boolean => a === b || legacyParent.get(a) === b || legacyParent.get(b) === a;
  const noCollide: (readonly [string, string])[] = [];
  for (let i = 0; i < def.parts.length; i++) {
    for (let k = i + 1; k < def.parts.length; k++) {
      const a = def.parts[i]!, b = def.parts[k]!;
      if (a.parent === b.name || b.parent === a.name) continue;
      if (off(legacyPartName(a.name), legacyPartName(b.name))) noCollide.push([a.name, b.name]);
    }
  }
  return { pairs, dampingScale, noCollide };
}

/**
 * Trunk bodies of a rig, bottom to top (excluding the pelvis): the stock body ['spine_lumbar', 'spine_lower',
 * 'spine_thoracic', 'spine_upper'], a rig without the split ['spine_lower', 'spine_upper'].
 */
export function trunkPartNames(def: RigDefinition): readonly string[] {
  return spineSplitOf(def) ? SPINE4_TRUNK : SPINE2_TRUNK;
}
const SPINE2_TRUNK: readonly string[] = Object.freeze(['spine_lower', 'spine_upper']);
const SPINE4_TRUNK: readonly string[] = Object.freeze(['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper']);

/**
 * The base's trunk body a part stands for: 'spine_lumbar' -> 'spine_lower' and 'spine_thoracic' -> 'spine_upper', every
 * other name (and every part of a rig without the split) itself.
 */
export function legacyPartName(name: string): string {
  return name === 'spine_lumbar' ? 'spine_lower' : name === 'spine_thoracic' ? 'spine_upper' : name;
}

/**
 * The bodies of `def` that make up the base's part `name`: on a split rig 'spine_lower' -> ['spine_lumbar', 'spine_lower'],
 * 'spine_upper' -> ['spine_thoracic', 'spine_upper'] (bottom, top); [name] itself for every part that is not split and on a
 * rig without the split.
 */
export function legacyBodiesOf(def: RigDefinition, name: string): readonly string[] {
  const pr = spineSplitOf(def)?.pairs.find((x) => x.oldPart === name);
  return pr ? pr.parts : [name];
}

/**
 * The bodies that make up the chest (the base's `chest` role body, spine_upper) on a rig: on a split rig the two halves
 * [spine_thoracic, spine_upper] (bottom, top; rig.chest is the top one); [rig.chest] on a rig without the split.
 * Cached per RigInfo.
 */
export function chestBodiesOf(rig: RigInfo): Int32Array {
  let v = CHEST_BODIES.get(rig);
  if (!v) {
    const names = legacyBodiesOf(rig.def, rig.partNames[rig.chest]!);
    v = names.length === 2 ? Int32Array.from(names.map((n) => rig.partIndex(n))) : Int32Array.of(rig.chest);
    CHEST_BODIES.set(rig, v);
  }
  return v;
}
const CHEST_BODIES = new WeakMap<RigInfo, Int32Array>();

/**
 * The chest point from body states (stride 13: position 0-2, velocity 7-9): position into out[o..o+2], velocity into
 * out[o+3..o+5]. Split rig: the mass-weighted centre of mass / velocity of the two chest halves (the base's chest body's
 * point at rest and for the rigid pair), not the top half's own centre, which sits half a body higher. A rig without the
 * split: the chest body's own centre of mass and velocity. Allocation-free.
 */
export function chestPointInto(rig: RigInfo, st: ArrayLike<number>, out: Float64Array, o = 0): void {
  const b = chestBodiesOf(rig);
  if (b.length === 1) {
    const c = b[0]! * 13;
    out[o] = st[c]!; out[o + 1] = st[c + 1]!; out[o + 2] = st[c + 2]!;
    out[o + 3] = st[c + 7]!; out[o + 4] = st[c + 8]!; out[o + 5] = st[c + 9]!;
    return;
  }
  let m = 0, px = 0, py = 0, pz = 0, vx = 0, vy = 0, vz = 0;
  for (let i = 0; i < b.length; i++) {
    const p = b[i]!, w = rig.partMass[p]!, c = p * 13;
    m += w; px += w * st[c]!; py += w * st[c + 1]!; pz += w * st[c + 2]!;
    vx += w * st[c + 7]!; vy += w * st[c + 8]!; vz += w * st[c + 9]!;
  }
  out[o] = px / m; out[o + 1] = py / m; out[o + 2] = pz / m;
  out[o + 3] = vx / m; out[o + 4] = vy / m; out[o + 5] = vz / m;
}

function halfRange(r: readonly [number, number]): [number, number] {
  return [r[0] / 2, r[1] / 2];
}

function splitBody(p: PartDef, names: [string, string], joints: [string, string], parentName: string): [PartDef, PartDef] {
  const j = p.joint as SwingTwistJointDef;
  if (p.shape.kind !== 'box' || j.type !== 'swingTwist') throw new Error('spine split expects box bodies on swing-twist joints');
  const [hx, hy, hz] = p.shape.halfExtents;
  // bottom at the base joint's anchor exactly (so the leader joint keeps it bit for bit), split at the body centre
  const y0 = j.anchor[1], ym = p.position[1], y1 = p.position[1] + hy;
  const half = (name: string, parent: string, jointName: string, ya: number, yb: number): PartDef => ({
    ...p,
    name,
    parent,
    shape: { kind: 'box', halfExtents: [hx, (yb - ya) / 2, hz] },
    position: [p.position[0], (ya + yb) / 2, p.position[2]],
    mass: p.mass / 2,
    joint: {
      ...j,
      name: jointName,
      anchor: [j.anchor[0], ya, j.anchor[2]],
      swing1: { axis: j.swing1.axis, range: halfRange(j.swing1.range) },
      swing2: { axis: j.swing2.axis, range: halfRange(j.swing2.range) },
      twist: halfRange(j.twist),
      stiffness: 2 * j.stiffness,
    },
  });
  return [half(names[0], parentName, joints[0], y0, ym), half(names[1], names[0], joints[1], ym, y1)];
}

/**
 * Two-segment base each split definition stands for: the one it was split from (splitSpine registers it), the stock base
 * (humanoidBase.ts) for any other definition (e.g. a copy of the stock body). Used wherever a split rig refers to its
 * base (damping of the pairs, collision set, the leader joints' pose limits, surface projection), so a fitted rig split in
 * four refers to its own two-segment fit, not to the stock body.
 */
const LEGACY = new WeakMap<RigDefinition, RigDefinition>();
export function legacyDefinitionOf(def: RigDefinition): RigDefinition {
  return LEGACY.get(def) ?? HUMANOID_BASE;
}
const LEGACY_INFO = new WeakMap<RigDefinition, RigInfo>();
/** createRigInfo(legacyDefinitionOf(def)), cached per legacy definition. */
export function legacyRigInfoOf(def: RigDefinition): RigInfo {
  const l = legacyDefinitionOf(def);
  let v = LEGACY_INFO.get(l);
  if (!v) { v = createRigInfo(l); LEGACY_INFO.set(l, v); }
  return v;
}

/**
 * The four-segment spine of a two-segment humanoid definition: the rule that builds the stock body (HUMANOID is
 * splitSpine of the base table) and fitted bodies (fitHumanoid fits the base, then splits). Not cached: call it once per
 * definition and keep the result.
 */
export function splitSpine(base: RigDefinition, name = `${base.name}-spine4`): RigDefinition {
  const parts: PartDef[] = [];
  const pairs: SpinePair[] = [];
  for (const p of base.parts) {
    if (p.name === 'spine_lower') {
      parts.push(...splitBody(p, ['spine_lumbar', 'spine_lower'], ['lumbar', 'lumbar_upper'], 'pelvis'));
      pairs.push({ leader: 'lumbar', follower: 'lumbar_upper', oldPart: 'spine_lower', parts: ['spine_lumbar', 'spine_lower'] });
    } else if (p.name === 'spine_upper') {
      parts.push(...splitBody(p, ['spine_thoracic', 'spine_upper'], ['thoracic', 'thoracic_upper'], 'spine_lower'));
      pairs.push({ leader: 'thoracic', follower: 'thoracic_upper', oldPart: 'spine_upper', parts: ['spine_thoracic', 'spine_upper'] });
    } else parts.push(p);
  }
  const def: RigDefinition = { ...base, name, parts };
  LEGACY.set(def, base);
  if (spineSplitOf(def)?.pairs.length !== 2 || pairs.length !== 2) throw new Error('splitSpine: spine split not recognised');
  return def;
}

/**
 * Apply an impulse meant for a trunk region (`spine_lower`: the abdomen, `spine_upper`: the chest) at its centre of
 * mass. On a split rig (the stock body) it is shared between the region's two bodies in proportion to their mass (each at
 * its own COM): the same linear and angular impulse as one rigid body. Any other part (or a rig without the split) is a
 * plain applyImpulse.
 */
export function applyTrunkImpulse(ch: Character, part: string | number, impulse: Vec3): void {
  const split = typeof part === 'string' ? spineSplitOf(ch.rig.def) : undefined;
  const pr = split?.pairs.find((x) => x.oldPart === part);
  if (!pr) {
    ch.applyImpulse(part, [impulse[0], impulse[1], impulse[2]]);
    return;
  }
  const a = ch.rig.partIndex(pr.parts[0]), b = ch.rig.partIndex(pr.parts[1]);
  const ma = ch.rig.partMass[a]!, mb = ch.rig.partMass[b]!, s = ma / (ma + mb);
  ch.applyImpulse(a, [impulse[0] * s, impulse[1] * s, impulse[2] * s]);
  ch.applyImpulse(b, [impulse[0] * (1 - s), impulse[1] * (1 - s), impulse[2] * (1 - s)]);
}
