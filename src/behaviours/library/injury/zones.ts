/**
 * Body zones of the injury model: which zone a hit on a part (and where on it) falls in, and per zone the
 * physiology (bleed rate, clotting, pain, stun, instant-kill threshold) and which functions it impairs.
 *
 * Numbers are plausible orders of magnitude, not medicine (sources summarised in injury/README section of
 * index.ts): a femoral or carotid bleed is lethal within minutes unless compressed; distal limb wounds bleed
 * slowly and clot; head hits stun and can knock out; heart / brain / high-neck hits can kill outright.
 */

export type HitKind = 'bullet' | 'blunt' | 'blade' | 'blast';
export const HIT_KINDS: readonly HitKind[] = ['bullet', 'blunt', 'blade', 'blast'];

export type Zone =
  | 'head' | 'neck' | 'chest' | 'upperBack' | 'abdomen' | 'lowerBack' | 'pelvis' | 'buttock'
  | 'shoulder' | 'upperArm' | 'forearm' | 'hand' | 'thigh' | 'knee' | 'shin' | 'foot';
export const ZONES: readonly Zone[] = [
  'head', 'neck', 'chest', 'upperBack', 'abdomen', 'lowerBack', 'pelvis', 'buttock',
  'shoulder', 'upperArm', 'forearm', 'hand', 'thigh', 'knee', 'shin', 'foot',
];

/** Limb index used by capability arrays: 0 left arm, 1 right arm, 2 left leg, 3 right leg. */
export const LIMB_ARM_L = 0, LIMB_ARM_R = 1, LIMB_LEG_L = 2, LIMB_LEG_R = 3;

export interface ZoneSpec {
  /** Bleed rate (litres / s) of a severity-1 bullet wound, before clotting and pressure. */
  readonly bleed: number;
  /** Clotting time constant (s): the bleed decays toward 0 with this tau; Infinity = does not clot (arterial / internal). */
  readonly clotTau: number;
  /** Pain added by a severity-1 wound (0..1 scale, decays to a floor). */
  readonly pain: number;
  /** Stun (consciousness loss, recovers) per unit severity × kind stun factor. */
  readonly stun: number;
  /** Severity at or above which a bullet / blade / blast wound kills outright (Infinity = never). */
  readonly lethal: number;
  /** Severity at or above which the stun is a knockout (Infinity = never). */
  readonly knockout: number;
  /** Which limb loses capability (-1 none; for midline zones the side decides nothing). */
  readonly limb: 'arm' | 'leg' | null;
  /** Capability lost by that limb per unit severity (capability = 1 − k·severity, floored at 0). */
  readonly impair: number;
  /** Midline torso zone (side from the hit point) vs a limb zone (side from the part). */
  readonly reach: boolean;
}

export const ZONE_SPECS: Readonly<Record<Zone, ZoneSpec>> = Object.freeze({
  head: { bleed: 0.004, clotTau: 90, pain: 0.6, stun: 1.2, lethal: 0.75, knockout: 0.35, limb: null, impair: 0, reach: true },
  neck: { bleed: 0.010, clotTau: Infinity, pain: 0.7, stun: 0.4, lethal: 0.85, knockout: Infinity, limb: null, impair: 0, reach: true },
  chest: { bleed: 0.012, clotTau: Infinity, pain: 0.7, stun: 0.15, lethal: 0.9, knockout: Infinity, limb: null, impair: 0, reach: true },
  upperBack: { bleed: 0.010, clotTau: Infinity, pain: 0.6, stun: 0.1, lethal: 0.95, knockout: Infinity, limb: null, impair: 0, reach: true },
  abdomen: { bleed: 0.010, clotTau: Infinity, pain: 0.9, stun: 0.1, lethal: Infinity, knockout: Infinity, limb: null, impair: 0, reach: true },
  lowerBack: { bleed: 0.008, clotTau: Infinity, pain: 0.8, stun: 0.1, lethal: Infinity, knockout: Infinity, limb: 'leg', impair: 0.3, reach: true },
  pelvis: { bleed: 0.010, clotTau: Infinity, pain: 0.8, stun: 0.05, lethal: Infinity, knockout: Infinity, limb: 'leg', impair: 0.6, reach: true },
  buttock: { bleed: 0.005, clotTau: 120, pain: 0.5, stun: 0, lethal: Infinity, knockout: Infinity, limb: 'leg', impair: 0.4, reach: true },
  shoulder: { bleed: 0.007, clotTau: 150, pain: 0.6, stun: 0.05, lethal: Infinity, knockout: Infinity, limb: 'arm', impair: 1.2, reach: true },
  upperArm: { bleed: 0.006, clotTau: 120, pain: 0.5, stun: 0, lethal: Infinity, knockout: Infinity, limb: 'arm', impair: 1.4, reach: true },
  forearm: { bleed: 0.003, clotTau: 60, pain: 0.4, stun: 0, lethal: Infinity, knockout: Infinity, limb: 'arm', impair: 1.2, reach: true },
  hand: { bleed: 0.0015, clotTau: 40, pain: 0.5, stun: 0, lethal: Infinity, knockout: Infinity, limb: 'arm', impair: 1.6, reach: true },
  thigh: { bleed: 0.012, clotTau: Infinity, pain: 0.6, stun: 0, lethal: Infinity, knockout: Infinity, limb: 'leg', impair: 1.0, reach: true },
  knee: { bleed: 0.004, clotTau: 90, pain: 0.8, stun: 0, lethal: Infinity, knockout: Infinity, limb: 'leg', impair: 1.6, reach: true },
  shin: { bleed: 0.004, clotTau: 60, pain: 0.5, stun: 0, lethal: Infinity, knockout: Infinity, limb: 'leg', impair: 1.0, reach: true },
  foot: { bleed: 0.0015, clotTau: 40, pain: 0.5, stun: 0, lethal: Infinity, knockout: Infinity, limb: 'leg', impair: 0.9, reach: true },
});

export interface KindSpec {
  /** Impulse (N·s) that maps to severity 1 when the host gives no `damage`. */
  readonly refImpulse: number;
  /** Multiplier on the zone bleed rate. */
  readonly bleed: number;
  /** Multiplier on the zone stun. */
  readonly stun: number;
  /** Can this kind kill outright (penetrating)? */
  readonly penetrating: boolean;
  /** Multiplier on the physical reaction intensity (a blast throws, a blade barely pushes). */
  readonly reaction: number;
}

export const KIND_SPECS: Readonly<Record<HitKind, KindSpec>> = Object.freeze({
  bullet: { refImpulse: 30, bleed: 1, stun: 0.6, penetrating: true, reaction: 1 },
  blunt: { refImpulse: 80, bleed: 0.08, stun: 1.4, penetrating: false, reaction: 1.1 },
  blade: { refImpulse: 20, bleed: 1.4, stun: 0.2, penetrating: true, reaction: 0.5 },
  blast: { refImpulse: 120, bleed: 0.8, stun: 1.5, penetrating: true, reaction: 1.4 },
});

// ---- per-instance tables (InjuryModel / InjuryDirector `zones`, `kinds`) ----

/** Zone fields a host may override per model / director (`limb` and `reach` are structural: not overridable). */
export type ZoneTunable = Omit<ZoneSpec, 'limb' | 'reach'>;
/** Per-zone overrides: only the fields given change, everything else keeps ZONE_SPECS. */
export type ZoneOverrides = { readonly [Z in Zone]?: Partial<ZoneTunable> };
/** Per-kind overrides: only the fields given change, everything else keeps KIND_SPECS. */
export type KindOverrides = { readonly [K in HitKind]?: Partial<KindSpec> };
/** The tables of one model / director: ZONE_SPECS and KIND_SPECS deep-merged with these (the frozen defaults are never
 *  modified). */
export interface InjuryTables {
  readonly zones?: ZoneOverrides;
  readonly kinds?: KindOverrides;
}

/** Fields that may be Infinity (never / no clotting); the others must be finite. All must be ≥ 0. */
const ZONE_INF = new Set(['clotTau', 'lethal', 'knockout']);
const ZONE_NUM = ['bleed', 'clotTau', 'pain', 'stun', 'lethal', 'knockout', 'impair'] as const;
const KIND_NUM = ['refImpulse', 'bleed', 'stun', 'reaction'] as const;

/** ZONE_SPECS deep-merged with `over` (validated, frozen). No overrides: ZONE_SPECS itself (the same object). */
export function resolveZoneTable(over?: ZoneOverrides): Readonly<Record<Zone, ZoneSpec>> {
  if (!over || Object.keys(over).length === 0) return ZONE_SPECS;
  const out = {} as Record<Zone, ZoneSpec>;
  for (const z of Object.keys(over)) if (!ZONES.includes(z as Zone)) throw new Error(`injury tables: unknown zone '${z}'`);
  for (const z of ZONES) {
    const o = over[z] as Record<string, unknown> | undefined;
    if (!o) { out[z] = ZONE_SPECS[z]; continue; }
    for (const [k, v] of Object.entries(o)) {
      if (k === 'limb' || k === 'reach') throw new Error(`injury tables: zone '${z}' field '${k}' is structural and cannot be overridden`);
      if (!(ZONE_NUM as readonly string[]).includes(k)) throw new Error(`injury tables: unknown zone field '${k}' (zone '${z}')`);
      if (typeof v !== 'number' || Number.isNaN(v) || v < 0 || (!Number.isFinite(v) && !ZONE_INF.has(k))) throw new Error(`injury tables: zone '${z}' ${k} must be a number ≥ 0${ZONE_INF.has(k) ? ' (Infinity allowed)' : ''}, got ${String(v)}`);
    }
    out[z] = Object.freeze({ ...ZONE_SPECS[z], ...(o as Partial<ZoneTunable>) });
  }
  return Object.freeze(out);
}

/** KIND_SPECS deep-merged with `over` (validated, frozen). No overrides: KIND_SPECS itself. */
export function resolveKindTable(over?: KindOverrides): Readonly<Record<HitKind, KindSpec>> {
  if (!over || Object.keys(over).length === 0) return KIND_SPECS;
  const out = {} as Record<HitKind, KindSpec>;
  for (const k of Object.keys(over)) if (!HIT_KINDS.includes(k as HitKind)) throw new Error(`injury tables: unknown kind '${k}'`);
  for (const kind of HIT_KINDS) {
    const o = over[kind] as Record<string, unknown> | undefined;
    if (!o) { out[kind] = KIND_SPECS[kind]; continue; }
    for (const [k, v] of Object.entries(o)) {
      if (k === 'penetrating') { if (typeof v !== 'boolean') throw new Error(`injury tables: kind '${kind}' penetrating must be a boolean`); continue; }
      if (!(KIND_NUM as readonly string[]).includes(k)) throw new Error(`injury tables: unknown kind field '${k}' (kind '${kind}')`);
      if (typeof v !== 'number' || !Number.isFinite(v) || v < 0 || (k === 'refImpulse' && v <= 0)) throw new Error(`injury tables: kind '${kind}' ${k} must be a finite number ${k === 'refImpulse' ? '> 0' : '≥ 0'}, got ${String(v)}`);
    }
    out[kind] = Object.freeze({ ...KIND_SPECS[kind], ...(o as Partial<KindSpec>) });
  }
  return Object.freeze(out);
}

/** JSON-safe copy of table overrides (Infinity → null) and back. */
export type EncodedTables = { zones?: Record<string, Record<string, number | null>>; kinds?: Record<string, Record<string, number | boolean>> };
export function encodeTables(t: InjuryTables): EncodedTables {
  const out: EncodedTables = {};
  if (t.zones && Object.keys(t.zones).length) {
    out.zones = {};
    for (const [z, o] of Object.entries(t.zones)) { const e: Record<string, number | null> = {}; for (const [k, v] of Object.entries(o as object)) e[k] = Number.isFinite(v) ? (v as number) : null; out.zones[z] = e; }
  }
  if (t.kinds && Object.keys(t.kinds).length) {
    out.kinds = {};
    for (const [k, o] of Object.entries(t.kinds)) out.kinds[k] = { ...(o as Record<string, number | boolean>) };
  }
  return out;
}
export function decodeTables(e: EncodedTables | undefined): InjuryTables {
  if (!e) return {};
  const zones: Record<string, Record<string, number>> = {};
  for (const [z, o] of Object.entries(e.zones ?? {})) { const d: Record<string, number> = {}; for (const [k, v] of Object.entries(o)) d[k] = v === null ? Infinity : v; zones[z] = d; }
  return { ...(e.zones ? { zones: zones as ZoneOverrides } : {}), ...(e.kinds ? { kinds: e.kinds as KindOverrides } : {}) };
}

/**
 * Zone of a hit on `partName` at `local` (point in the part's rest axes, from its centre of mass: X left, Y up,
 * Z forward) and its side (+1 left, -1 right, 0 midline).
 */
export function zoneOf(partName: string, local: ArrayLike<number>): { zone: Zone; side: number } {
  const suffix = partName.endsWith('_l') ? 1 : partName.endsWith('_r') ? -1 : 0;
  const base = suffix !== 0 ? partName.slice(0, -2) : partName;
  const x = local[0]!, y = local[1]!, z = local[2]!;
  const mid = Math.abs(x) < 0.025 ? 0 : x > 0 ? 1 : -1;
  switch (base) {
    case 'head': return { zone: 'head', side: mid };
    case 'neck': return { zone: 'neck', side: mid };
    case 'spine_upper': return { zone: z < -0.02 ? 'upperBack' : 'chest', side: mid };
    case 'spine_lower': return { zone: z < -0.02 ? 'lowerBack' : 'abdomen', side: mid };
    // the lower half of each split trunk body (four-segment spine) has the zones of the body it was split from
    case 'spine_thoracic': return { zone: z < -0.02 ? 'upperBack' : 'chest', side: mid };
    case 'spine_lumbar': return { zone: z < -0.02 ? 'lowerBack' : 'abdomen', side: mid };
    case 'pelvis': return { zone: z < -0.03 ? 'buttock' : 'pelvis', side: mid };
    case 'clavicle': return { zone: 'shoulder', side: suffix };
    case 'upperarm': return { zone: y > 0.08 ? 'shoulder' : 'upperArm', side: suffix };
    case 'forearm': return { zone: 'forearm', side: suffix };
    case 'hand': return { zone: 'hand', side: suffix };
    case 'thigh': return { zone: 'thigh', side: suffix };
    case 'shin': return { zone: y > 0.14 ? 'knee' : 'shin', side: suffix };
    case 'foot': return { zone: 'foot', side: suffix };
    default: return { zone: 'chest', side: mid };
  }
}

/** Major arteries a penetrating hit can open, by vessel: bleed rate at severity 1 (L/s, before the kind factor and timeScale). */
export const ARTERIES = {
  carotid: 0.06,
  femoral: 0.05,
  brachial: 0.03,
} as const;
export type Artery = keyof typeof ARTERIES;

/**
 * Does a penetrating hit at `local` (part rest axes: X left, Y up, Z forward, from the centre of mass) open an artery?
 * 'yes' / 'no' from the point, or 'maybe' in a 1 cm band at the edge of a vessel's region (the caller decides with a
 * seeded draw). Regions:
 *  - neck: carotid on the side / front-side (|x| ≥ 1.8 cm, z ≥ −1.5 cm); the back of the neck (z < −1.5 cm) and the
 *    windpipe at the front midline (|x| < 1 cm) are not;
 *  - thigh: femoral on the inner side (x toward the midline ≥ 2 cm) in its upper part (y ≥ −12 cm);
 *  - upper arm: brachial on the inner side (x toward the body ≥ 1.5 cm);
 *  - pelvis front (groin): femoral at 5–13 cm from the midline, z ≥ 3 cm, y ≤ 2 cm.
 */
export function arteryAt(partName: string, zone: Zone, local: ArrayLike<number>): { artery: Artery | null; decide: 'yes' | 'no' | 'maybe' } {
  const suffix = partName.endsWith('_l') ? 1 : partName.endsWith('_r') ? -1 : 0;
  const x = local[0]!, y = local[1]!, z = local[2]!;
  const band = (v: number, edge: number): 'yes' | 'no' | 'maybe' => (v >= edge ? 'yes' : v >= edge - 0.01 ? 'maybe' : 'no');
  switch (zone) {
    case 'neck': {
      if (z < -0.015) return { artery: null, decide: 'no' };
      return { artery: 'carotid', decide: band(Math.abs(x), 0.018) };
    }
    case 'thigh': {
      if (y < -0.12) return { artery: null, decide: 'no' };
      return { artery: 'femoral', decide: band(-x * suffix, 0.02) };
    }
    case 'upperArm':
      return { artery: 'brachial', decide: band(-x * suffix, 0.015) };
    case 'pelvis': {
      const ax = Math.abs(x);
      if (z < 0.03 || y > 0.02 || ax > 0.14) return { artery: null, decide: 'no' };
      return { artery: 'femoral', decide: band(Math.min(ax - 0.04, 0.14 - ax), 0.01) };
    }
    default:
      return { artery: null, decide: 'no' };
  }
}

/** Damage type of a wound: what it does to the joints below it.
 *  - muscle: pain-limited weakness of the joint the muscle moves (and a little of the next one): the old per-limb rule;
 *  - nerve: nerve / tendon cut: the joint it serves is lost (limp, truly loose), nothing else;
 *  - bone: a broken bone: the joints at both ends cannot drive or carry load (loose);
 *  - pain: a bruise (blunt): like muscle, fading with the bruise clock. */
export type DamageType = 'muscle' | 'nerve' | 'bone' | 'pain';
export const DAMAGE_TYPES: readonly DamageType[] = ['muscle', 'nerve', 'bone', 'pain'];

/** Per-joint capability slots: limb × 3 (LIMB_* order), arm: shoulder, elbow, wrist; leg: hip, knee, ankle. */
export const JOINT_SLOTS = ['shoulderL', 'elbowL', 'wristL', 'shoulderR', 'elbowR', 'wristR', 'hipL', 'kneeL', 'ankleL', 'hipR', 'kneeR', 'ankleR'] as const;
export type JointSlot = (typeof JOINT_SLOTS)[number];
/** Rig joints per slot (the clavicle follows the shoulder). */
export const JOINT_SLOT_RIG: readonly (readonly string[])[] = [
  ['clavicle_l', 'shoulder_l'], ['elbow_l'], ['wrist_l'], ['clavicle_r', 'shoulder_r'], ['elbow_r'], ['wrist_r'],
  ['hip_l'], ['knee_l'], ['ankle_l'], ['hip_r'], ['knee_r'], ['ankle_r'],
];

/** Per zone, the joints of its limb (0 proximal .. 2 distal) a wound affects: `p` the joint its muscles move (full
 *  loss), `s` the next one (muscle: 0.4 of it; -1 none), `bone` the joints at the ends of its bone (bone type). A
 *  forearm wound moves the wrist only (shoulder and elbow keep working); a shin wound the ankle; a knee wound the knee. */
export const ZONE_JOINTS: Readonly<Partial<Record<Zone, { readonly p: number; readonly s: number; readonly bone: readonly number[]; readonly longBone: boolean }>>> = Object.freeze({
  shoulder: { p: 0, s: 1, bone: [0], longBone: false },
  upperArm: { p: 1, s: 0, bone: [0, 1], longBone: true },
  forearm: { p: 2, s: -1, bone: [1, 2], longBone: true },
  hand: { p: 2, s: -1, bone: [2], longBone: false },
  thigh: { p: 1, s: 0, bone: [0, 1], longBone: true },
  knee: { p: 1, s: -1, bone: [1], longBone: false },
  shin: { p: 2, s: 1, bone: [1, 2], longBone: true },
  foot: { p: 2, s: -1, bone: [2], longBone: false },
  buttock: { p: 0, s: -1, bone: [0], longBone: false },
  pelvis: { p: 0, s: -1, bone: [0], longBone: false },
  lowerBack: { p: 0, s: -1, bone: [0], longBone: false },
});

/** Limb index (LIMB_*) a zone on `side` impairs, or -1. Midline leg zones (pelvis, lower back) impair the side hit, or both when midline (-2). */
export function limbOf(zone: Zone, side: number): number {
  const l = ZONE_SPECS[zone].limb;
  if (l === null) return -1;
  if (side === 0) return -2;
  if (l === 'arm') return side > 0 ? LIMB_ARM_L : LIMB_ARM_R;
  return side > 0 ? LIMB_LEG_L : LIMB_LEG_R;
}
