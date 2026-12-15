/**
 * Rig variants of the standard humanoid: the four-segment spine (21 parts, 20 joints; the Euphoria /
 * GTA V layout with spine 0-3). OFF by default: `createHumanoid()` with no options (or 2 segments)
 * returns the very same HUMANOID object, so nothing changes on the default path.
 *
 *  spineSegments: 2 (today) | 4. With 4, each of today's two trunk bodies is split in two and each of
 *  today's two trunk joints becomes a PAIR of joints in series:
 *
 *        today                      4 segments (names)              span (y, m)  mass
 *        pelvis                     pelvis                          0.90-1.07    unchanged
 *        [lumbar]      1.07   ->    [lumbar]          1.07
 *        spine_lower   1.07-1.25    spine_lumbar   (L5-L3)          1.07-1.16    1/2 of spine_lower
 *                                   [lumbar_upper]    1.16
 *                                   spine_lower    (L2-T12)         1.16-1.25    1/2 of spine_lower
 *        [thoracic]    1.25   ->    [thoracic]        1.25
 *        spine_upper   1.25-1.47    spine_thoracic (T11-T7)         1.25-1.36    1/2 of spine_upper
 *                                   [thoracic_upper]  1.36
 *                                   spine_upper    (T6-T1)          1.36-1.47    1/2 of spine_upper
 *                                   (neck, clavicles, role chest attach here, as today)
 *
 *    Part order: pelvis, spine_lumbar, spine_lower, spine_thoracic, spine_upper, neck, ... (parents before
 *    children), so every part / joint index after the pelvis / lumbar moves by 1 or 2: look parts and joints
 *    up by name (rig.partIndex / rig.jointIndex), never by number.
 *
 *    Naming rule: the TOP body of each pair keeps today's body name (so the chest role, the clavicles, the
 *    neck and every `spine_upper` push / site keep a body at the top of the column), the BOTTOM joint of
 *    each pair keeps today's joint name and today's anchor (so a gravity / feed-forward torque computed "at
 *    the lumbar joint" sees the same chain above it). The new joints are the followers `lumbar_upper` /
 *    `thoracic_upper`.
 *
 *    Mass: uniform density, the boxes keep today's cross-sections, so each half gets half the mass; the
 *    trunk mass and the whole-body COM are unchanged (75 kg total).
 *    Limits: each pair shares today's joint range equally (the pair reproduces today's total range).
 *    Gains: two springs k in series give k/2, so each joint of a pair gets 2x today's stiffness and the
 *    pair's bending / twist stiffness equals today's single joint. Dampers in series add the same way, so
 *    each joint needs 2x today's damping coefficient: the muscles multiply the drive damping of each spine
 *    joint by sqrt(2 I_old / I_new) (`dampingScale`, from the chain inertias) on top of c = 2 ζ sqrt(k I_new).
 *    Peak torque is NOT doubled (in series every joint carries the full torque).
 *    Control: behaviours keep writing today's two joints (the leaders); the muscle layer gives each joint
 *    of a pair half of the bend asked of the pair (sqrt(D_leader · D_follower)) and the follower the
 *    leader's tone / damping / scales (muscles.ts splitSpine). Under load the follower is then slaved to the leader's
 *    measured angle (muscles.ts slaveFollowers; stiffness 16× the leader's drive, its own peak torque), so the two halves
 *    bend equally and the pair behaves like today's joint seen from outside: bend = M / k on the pair's total angle, the
 *    leader yields at today's peak torque, and both halves reach their half limits together (today's full range).
 *    With independent springs the lower joint, which carries the larger moment under a push or a landing, hit its half
 *    limit and its cap first and the pair bent less than today's joint. The slaved follower lags its leader for a few steps in
 *    a fast load; meanwhile the leader's target is shifted by half the measured angle / damping-weighted speed difference of
 *    the halves (muscles.ts compensateLeader), so its drive gives today's joint law on the pair's total angle and speed
 *    (without it the lagging pair is stiffer and twice as damped as today's joint). Gravity feed-forward at a leader joint
 *    (balance2/dynamics addGravityS / addGravityA) adds the follower's own gravity torque.
 *
 * Selecting it: `world.spawnCharacter({ definition: createHumanoid({ spineSegments: 4 }) })`, or process-wide
 * for tools and harness workers: RAGDOM_SPINE=4 in the environment makes `defaultHumanoid()` (what
 * World.spawnCharacter uses when no definition is given) return the variant. Unset = HUMANOID.
 */
import type { Vec3 } from '../core/types.js';
import type { Character } from '../world/types.js';
import { HUMANOID } from './humanoid.js';
import { createRigInfo } from './rigInfo.js';
import type { PartDef, RigDefinition, RigInfo, SwingTwistJointDef } from './types.js';

export interface HumanoidOptions {
  readonly spineSegments?: 2 | 4;
}

/** One leader/follower joint pair of a split spine (both named; `parts` bottom then top body). */
export interface SpinePair {
  readonly leader: string;
  readonly follower: string;
  /** Today's body this pair replaces, and the two bodies (bottom, top) that make it up. */
  readonly oldPart: string;
  readonly parts: readonly [string, string];
}

export interface SpineSplit {
  readonly pairs: readonly SpinePair[];
  /** Drive damping multiplier per joint name (spine joints of the split column only). */
  readonly dampingScale: Readonly<Record<string, number>>;
  /** Non-adjacent column bodies whose collisions are disabled (today they are one body or a jointed pair, whose collision is off). */
  readonly noCollide: readonly (readonly [string, string])[];
}

const SPLIT = new WeakMap<RigDefinition, SpineSplit | null>();
const PAIRS: readonly SpinePair[] = [
  { leader: 'lumbar', follower: 'lumbar_upper', oldPart: 'spine_lower', parts: ['spine_lumbar', 'spine_lower'] },
  { leader: 'thoracic', follower: 'thoracic_upper', oldPart: 'spine_upper', parts: ['spine_thoracic', 'spine_upper'] },
];

/**
 * Split-spine description of a rig definition, or undefined (today's rig). Read from the definition's structure (the
 * follower joints `lumbar_upper` / `thoracic_upper` on the variant's bodies), so a copy of the variant (reordered parts,
 * another name) is recognised too. Cached per definition.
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
  // today's collision set: two bodies that are one body today, or stand for a parent and its child today (whose collision is
  // off, build.ts), do not collide; the variant's own parent-child pairs are off already. So the clavicles and the neck do
  // not collide with spine_thoracic (today: spine_upper, their parent), nor the column bodies with each other except as
  // today (pelvis vs the thorax collides today and still does).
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
 * Trunk bodies of a rig, bottom to top (excluding the pelvis): today ['spine_lower', 'spine_upper'], the spine4
 * variant ['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper'].
 */
export function trunkPartNames(def: RigDefinition): readonly string[] {
  return spineSplitOf(def) ? SPINE4_TRUNK : SPINE2_TRUNK;
}
const SPINE2_TRUNK: readonly string[] = Object.freeze(['spine_lower', 'spine_upper']);
const SPINE4_TRUNK: readonly string[] = Object.freeze(['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper']);

/**
 * Today's trunk body a part stands for: the part's own name on today's rig and for every non-split part; on the
 * spine4 variant 'spine_lumbar' -> 'spine_lower' and 'spine_thoracic' -> 'spine_upper'.
 */
export function legacyPartName(name: string): string {
  return name === 'spine_lumbar' ? 'spine_lower' : name === 'spine_thoracic' ? 'spine_upper' : name;
}

/**
 * The bodies of `def` that make up today's part `name`: [name] itself on today's rig and for every part that is not
 * split; on the spine4 variant 'spine_lower' -> ['spine_lumbar', 'spine_lower'], 'spine_upper' -> ['spine_thoracic',
 * 'spine_upper'] (bottom, top).
 */
export function legacyBodiesOf(def: RigDefinition, name: string): readonly string[] {
  const pr = spineSplitOf(def)?.pairs.find((x) => x.oldPart === name);
  return pr ? pr.parts : [name];
}

/**
 * The bodies that make up today's chest (the `chest` role body, spine_upper) on a rig: [rig.chest] on today's rig; on the
 * spine4 variant the two halves of the old body [spine_thoracic, spine_upper] (bottom, top; rig.chest is the top one).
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
 * Today's chest point from body states (stride 13: position 0-2, velocity 7-9): position into out[o..o+2], velocity into
 * out[o+3..o+5]. Today's rig: the chest body's own centre of mass and velocity (copied, bit for bit). Spine4 variant: the
 * mass-weighted centre of mass / velocity of the two halves of today's chest body (the same point and velocity as today's
 * body at rest and for the rigid pair), not the top half's own centre, which sits half a body higher. Allocation-free.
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
  // bottom at today's joint anchor exactly (so the leader joint keeps today's anchor bit for bit), split at the body centre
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

let spine4: RigDefinition | undefined;

/**
 * Two-segment ("today's") definition each split definition stands for: the one it was split from (splitSpine registers
 * it), HUMANOID for any other definition. Used wherever the spine4 variant reproduces today's rig (damping of the pairs,
 * collision set, the leader joints' pose limits, surface projection), so a fitted rig split in four refers to its own
 * two-segment fit, not to the stock body.
 */
const LEGACY = new WeakMap<RigDefinition, RigDefinition>();
export function legacyDefinitionOf(def: RigDefinition): RigDefinition {
  return LEGACY.get(def) ?? HUMANOID;
}
const LEGACY_INFO = new WeakMap<RigDefinition, RigInfo>();
/** createRigInfo(legacyDefinitionOf(def)), cached per legacy definition. */
export function legacyRigInfoOf(def: RigDefinition): RigInfo {
  const l = legacyDefinitionOf(def);
  let v = LEGACY_INFO.get(l);
  if (!v) { v = createRigInfo(l); LEGACY_INFO.set(l, v); }
  return v;
}

/** The humanoid with the given options (default options: HUMANOID itself). Cached. */
export function createHumanoid(opts: HumanoidOptions = {}): RigDefinition {
  const seg = opts.spineSegments ?? 2;
  if (seg === 2) return HUMANOID;
  if (spine4) return spine4;
  spine4 = splitSpine(HUMANOID);
  return spine4;
}

/**
 * The four-segment spine variant of a two-segment humanoid definition (same rule as createHumanoid({ spineSegments: 4 }),
 * which is splitSpine(HUMANOID)). Not cached: call it once per definition and keep the result.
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
  if (base !== HUMANOID) LEGACY.set(def, base);
  if (spineSplitOf(def)?.pairs.length !== 2 || pairs.length !== 2) throw new Error('createHumanoid: spine split not recognised');
  return def;
}

function envVar(name: string): string | undefined {
  const p = (globalThis as { process?: { env?: Record<string, string | undefined> } }).process;
  return p?.env?.[name];
}

/** The humanoid selected by RAGDOM_SPINE (2|4); HUMANOID when unset. */
export function defaultHumanoid(): RigDefinition {
  return createHumanoid({ spineSegments: envVar('RAGDOM_SPINE') === '4' ? 4 : 2 });
}

/**
 * Apply an impulse meant for one of today's trunk bodies (`spine_lower` / `spine_upper`) at its centre
 * of mass. On a split rig it is shared between the two bodies that replace it in proportion to their mass
 * (each at its own COM): the same linear and angular impulse as today's single body for the rigid pair.
 * Anything else (or today's rig) is a plain applyImpulse.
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
