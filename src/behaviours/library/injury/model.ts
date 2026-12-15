/**
 * Injury model: engine-agnostic, deterministic, serialisable physiology of one character. No physics, no
 * behaviours: wounds, blood volume, pain, stun, consciousness, per-limb capability and the bleed-out stage.
 * The InjuryDirector (director.ts) feeds it hits and advances it every step; hosts may also use it alone.
 *
 * Stage machine (INJURY_STAGES, numeric order = severity):
 *   healthy → wounded → weakening → sinking → downed → unconscious → dead
 * The stage is a function of the state, so stages are skipped when the state jumps (an instant kill goes
 * healthy → dead; a knockout goes to unconscious and comes back), and it goes back down when the host heals,
 * bandages or a knockout wears off. Each change emits ONE `stageChanged {from, to}`.
 *   wounded      any open wound
 *   weakening    blood loss ≥ weakLoss   (ATLS class II, 15 %: anxious, weaker)
 *   sinking      blood loss ≥ sinkLoss   (class II–III: a controlled, tired descent)
 *   downed       blood loss ≥ downedLoss (class III, ~30 %: can no longer stand)
 *   unconscious  consciousness ≤ unconsciousAt (knockout, or class IV blood loss ~40 %)
 *   dead         blood loss ≥ deathLoss, or an instant kill
 *
 * Every number is a parameter (INJURY_DEFAULTS). Times scale with `timeScale` (bleed rates multiply by it).
 */
import { ARTERIES, arteryAt, DAMAGE_TYPES, decodeTables, encodeTables, HIT_KINDS, JOINT_SLOTS, KIND_SPECS, LIMB_ARM_L, LIMB_LEG_L, limbOf, resolveKindTable, resolveZoneTable, ZONE_JOINTS, ZONES, type Artery, type DamageType, type EncodedTables, type HitKind, type InjuryTables, type KindSpec, type Zone, type ZoneSpec } from './zones.js';

export const INJURY_STAGES = ['healthy', 'wounded', 'weakening', 'sinking', 'downed', 'unconscious', 'dead'] as const;
export type InjuryStage = (typeof INJURY_STAGES)[number];
export const STAGE_HEALTHY = 0, STAGE_WOUNDED = 1, STAGE_WEAKENING = 2, STAGE_SINKING = 3, STAGE_DOWNED = 4, STAGE_UNCONSCIOUS = 5, STAGE_DEAD = 6;

export interface InjuryConfig {
  /** Circulating blood volume (L). 75 kg adult ≈ 70 ml/kg. */
  bloodVolume: number;
  /** Multiplier on every bleed rate (games: 5–20 for minute-scale bleed-outs; 1 = physiological order). */
  timeScale: number;
  /** Blood-loss fractions of the stages. */
  weakLoss: number;
  sinkLoss: number;
  downedLoss: number;
  deathLoss: number;
  /** Consciousness is 1 up to hypoFull blood loss and falls linearly to 0 at hypoZero. */
  hypoFull: number;
  hypoZero: number;
  /** Consciousness at or below which the character is unconscious. */
  unconsciousAt: number;
  /** Fraction by which a hand pressing on a wound reduces its bleed. */
  pressureFactor: number;
  /** The same for two hands pressing one wound (stacked: twice the force on the same spot). */
  pressureFactor2: number;
  /** Fraction by which a bandage reduces a bleed. */
  bandageFactor: number;
  /** Pain decay time constant (s) and the floor (fraction of the wound's pain) it decays to. */
  painTau: number;
  painFloor: number;
  /** Stun recovery time constant (s). */
  stunTau: number;
  /** Knockout duration (s, before the stun starts to wear off). */
  knockoutTime: number;
  /** Allow instant kills (zone `lethal` thresholds). */
  instantKill: boolean;
  /** Bleed rate (L/s) under which a wound counts as stopped (`bleedStop`). */
  bleedStopRate: number;
  /** A non-penetrating hit (blunt) opens a bleeding wound only from this severity (the skin splits); below it, a bruise. */
  bluntBleedMin: number;
  /** A blunt wound's bleed clots with at most this time constant (s), whatever the zone. */
  bluntClotTau: number;
  /** A blunt wound's limb impairment fades with this time constant (s) to bruiseResidual of its first value. */
  bruiseTau: number;
  bruiseResidual: number;
  /** Bleed class thresholds on the wound's current rate in ml/s at timeScale 1 (rate / timeScale): below trickleMax
   *  'trickle', below steadyMax 'steady', below heavyMax 'heavy', else 'arterial'. */
  trickleMax: number;
  steadyMax: number;
  heavyMax: number;
  /** Lowest severity at which a penetrating hit on a vessel's region opens the artery. */
  arterialMinSeverity: number;
  /** Chance an artery is opened when the hit point is in the 1 cm edge band of its region (seeded draw). */
  arterialEdgeChance: number;
  /** Seed for the model's draws (arterial edge cases); same seed, same hits → same wounds. */
  seed: number;
}

/** Bleed class of a wound from its current rate. 'none' when it does not bleed. */
export type BleedClass = 'none' | 'trickle' | 'steady' | 'heavy' | 'arterial';
export const BLEED_CLASSES: readonly BleedClass[] = ['none', 'trickle', 'steady', 'heavy', 'arterial'];

export const INJURY_DEFAULTS: Readonly<InjuryConfig> = Object.freeze({
  bloodVolume: 5.0,
  timeScale: 1,
  weakLoss: 0.15,
  sinkLoss: 0.25,
  downedLoss: 0.32,
  deathLoss: 0.5,
  hypoFull: 0.25,
  hypoZero: 0.42,
  unconsciousAt: 0.1,
  pressureFactor: 0.6,
  pressureFactor2: 0.8,
  bandageFactor: 0.9,
  painTau: 30,
  painFloor: 0.4,
  stunTau: 3,
  knockoutTime: 8,
  instantKill: true,
  bleedStopRate: 0.0002,
  bluntBleedMin: 0.6,
  bluntClotTau: 20,
  bruiseTau: 30,
  bruiseResidual: 0.25,
  trickleMax: 1.5,
  steadyMax: 6,
  heavyMax: 15,
  arterialMinSeverity: 0.3,
  arterialEdgeChance: 0.35,
  seed: 0,
});

/** A resolved hit (the director fills part / local / normal from the physics; hosts using the model alone pass them). */
export interface ResolvedHit {
  readonly part: string;
  readonly partIndex: number;
  /** Surface point in the part's rest axes from its centre of mass (m). */
  readonly local: readonly [number, number, number];
  /** Outward surface normal there (part rest axes). */
  readonly normal: readonly [number, number, number];
  /** World point and unit travel direction of the hit. */
  readonly point: readonly [number, number, number];
  readonly direction: readonly [number, number, number];
  /** Physical impulse (N·s). */
  readonly impulse: number;
  readonly kind: HitKind;
  /** Severity 0..1 (overrides the impulse-derived one). */
  readonly damage?: number;
  /** Force an instant kill / forbid one, regardless of the zone. */
  readonly lethal?: boolean;
  /** Force (true) or forbid (false) an opened artery; default: from the hit point (arteryAt), seeded at region edges. */
  readonly arterial?: boolean;
  /** Force the damage type (see DamageType); default: seeded from the zone, kind and severity (damageTypeOf). */
  readonly damageType?: DamageType;
  /** false: this hit never knocks out (the stun is still added). Default: the zone's knockout threshold decides. */
  readonly knockout?: boolean;
  /** A knockout this hit causes lands this many seconds later (the reaction plays first). Default 0: at once. */
  readonly knockoutDelay?: number;
  /** A mortal wound: no instant kill (unless `lethal: true`), death `mortal` seconds later (cause 'mortal'), or after a
   *  seeded delay in [min, max] (config `seed`, wound id). Cancelled by `stabilise()` or `heal({ closeWounds | revive })`. */
  readonly mortal?: number | readonly [number, number];
}

/** Why a character died: an instant kill (zone threshold or `lethal: true`), blood loss, a host `kill()`, or a mortal
 *  wound / scheduled death running out. */
export type DeathCause = 'instant' | 'bloodLoss' | 'host' | 'mortal';

/** What a hit would do (InjuryModel.describe / InjuryDirector.describeHit): nothing is changed. The seeded parts (an
 *  artery in a region's edge band, the damage type, a seeded mortal delay) are exact for the NEXT hit only (they depend
 *  on the next wound id). */
export interface HitAssessment {
  readonly zone: Zone;
  readonly side: number;
  readonly kind: HitKind;
  /** Severity 0..1 (host damage, else impulse / reference impulse). */
  readonly severity: number;
  /** Instant kill (zone `lethal` threshold, `lethal`, instantKill config). */
  readonly wouldKill: boolean;
  /** Knockout (severity × kind stun ≥ zone `knockout`, unless `knockout: false`), its duration (s) and delay (s). */
  readonly wouldKnockOut: boolean;
  readonly knockoutDuration: number;
  readonly knockoutDelay: number;
  /** Seconds to a mortal death, or -1 (not mortal / an instant kill instead). */
  readonly mortalDelay: number;
  /** Initial bleed rate (L/s, timeScale included) and its class; the artery opened, or null. */
  readonly bleedRate: number;
  readonly bleedClass: BleedClass;
  readonly arterial: Artery | null;
  readonly damageType: DamageType;
  /** Stun and pain added (0..1 scale), limb (LIMB_*, -1 none, -2 both legs) and the capability it loses. */
  readonly stun: number;
  readonly pain: number;
  readonly limb: number;
  readonly impair: number;
  /** The thresholds used (this model's zone table). */
  readonly lethalAt: number;
  readonly knockoutAt: number;
}

export interface Wound {
  readonly id: number;
  readonly time: number;
  readonly part: string;
  readonly partIndex: number;
  readonly zone: Zone;
  /** +1 left, -1 right, 0 midline. */
  readonly side: number;
  readonly kind: HitKind;
  readonly local: readonly [number, number, number];
  readonly normal: readonly [number, number, number];
  readonly impulse: number;
  readonly severity: number;
  /** Initial bleed rate (L/s, timeScale included). */
  readonly bleedRate0: number;
  /** Current bleed rate (L/s). */
  bleedRate: number;
  bloodLost: number;
  pressure: boolean;
  /** Hands pressing: 0, 1, or 2 (two hands stacked: the bleed × (1 − pressureFactor2)). */
  pressureHands: number;
  bandaged: boolean;
  /** Limb impaired (LIMB_* or -1; -2 both legs) and the capability lost (0..1). */
  readonly limb: number;
  readonly impair: number;
  bleeding: boolean;
  /** An artery is opened (non-clotting, high rate): the vessel, or null. */
  readonly arterial: Artery | null;
  /** Bleed class from the current rate (updated as it clots, is pressed or bandaged). */
  bleedClass: BleedClass;
  /** What it does to the joints below it (see DamageType). */
  readonly damageType: DamageType;
}

export type InjuryEvent =
  | { type: 'hit'; time: number; woundId: number; part: string; zone: Zone; side: number; kind: HitKind; impulse: number; severity: number; point: readonly number[]; direction: readonly number[] }
  | { type: 'wound'; time: number; wound: Readonly<Wound> }
  | { type: 'limbImpaired'; time: number; limb: 'armL' | 'armR' | 'legL' | 'legR'; capability: number; woundId: number }
  /** A joint's capability dropped (JOINT_SLOTS name), with the wound's damage type; `loose`: the part of the loss that
   *  is structural (nerve / bone: no drive at all, the segment hangs). */
  | { type: 'jointImpaired'; time: number; joint: string; capability: number; loose: number; woundId: number; damageType: DamageType }
  | { type: 'bleedStart'; time: number; woundId: number; part: string; zone: Zone; rate: number }
  | { type: 'bleedStop'; time: number; woundId: number; reason: 'clotted' | 'bandaged' | 'healed' }
  | { type: 'pressure'; time: number; woundId: number; on: boolean; hands: number }
  | { type: 'bleedClass'; time: number; woundId: number; from: BleedClass; to: BleedClass }
  | { type: 'stun'; time: number; level: number; woundId: number }
  | { type: 'knockout'; time: number; duration: number; woundId: number }
  | { type: 'stageChanged'; time: number; from: InjuryStage; to: InjuryStage; bloodLoss: number }
  | { type: 'unconscious'; time: number; cause: 'knockout' | 'bloodLoss' }
  | { type: 'conscious'; time: number }
  | { type: 'dead'; time: number; cause: DeathCause; woundId: number }
  /** A death was scheduled (a mortal wound, `scheduleDeath`, `kill({ reaction })`): it comes `delay` s from now. */
  | { type: 'mortal'; time: number; woundId: number; delay: number; cause: DeathCause }
  /** A scheduled death was cancelled (`stabilise()`, `heal({ closeWounds | revive })`). */
  | { type: 'stabilised'; time: number; woundId: number }
  /** From the director (not the model): the hand going to / on / leaving a wound. state: 'start' (a hand sets off, or
   *  another hand takes over), 'reached' (on the wound, pressing), 'lost' (knocked off; it goes back), 'unreachable'
   *  (this hand cannot get there), 'timeout' (no reached / unreachable from the reach within reachTimeout: treated as
   *  lost), 'released' (stopped: unconscious, wound closed, or no hand left). hand: 'left' | 'right' | 'auto' (the
   *  reach picks the nearer free hand; reached / lost / unreachable name the hand that did). */
  | { type: 'hand'; time: number; woundId: number; hand: string; state: 'start' | 'reached' | 'lost' | 'unreachable' | 'timeout' | 'released' | 'letGo' }
  /** From the director: a leg that cannot bear weight (capability < legGoneCap) while standing. phase 'stagger' (the
   *  director waits `delay` s, the balance keeps the body up on the other leg), 'descent' (startDescent), 'cancelled'
   *  (the leg came back, the body went down another way, or the stagger was cut by balanceLost: startFall). */
  | { type: 'legGone'; time: number; limb: 'legL' | 'legR'; phase: 'stagger' | 'lift' | 'descent' | 'cancelled'; delay: number };

export const LIMB_NAMES = ['armL', 'armR', 'legL', 'legR'] as const;

export interface InjurySnapshot {
  readonly version: 1;
  readonly config: InjuryConfig;
  readonly time: number;
  readonly nextId: number;
  readonly wounds: readonly Wound[];
  readonly bloodLost: number;
  readonly pain: number;
  readonly painFloorLevel: number;
  readonly stun: number;
  readonly knockoutLeft: number;
  readonly dead: boolean;
  readonly deathCause: string;
  readonly stage: number;
  readonly frozen: boolean;
  /** Scheduled death: seconds left, the wound and the cause (absent in older snapshots: none). */
  readonly deathLeft?: number;
  readonly deathWound?: number;
  readonly deathNext?: DeathCause | '';
  /** Delayed knockout: seconds left (0 none), its duration and wound. */
  readonly koLeft?: number;
  readonly koDuration?: number;
  readonly koWound?: number;
  /** Zone / kind table overrides (Infinity as null). */
  readonly tables?: EncodedTables;
}

const clamp01 = (x: number): number => (x < 0 ? 0 : x > 1 ? 1 : x);
/** knockout: false: the stun a hit leaves is capped here (consciousness stays ≥ 0.2 × hypoperfusion > unconsciousAt). */
const NO_KO_STUN = 0.8;
const smooth = (a: number, b: number, x: number): number => { const t = clamp01((x - a) / (b - a)); return t * t * (3 - 2 * t); };

export class InjuryModel {
  readonly config: InjuryConfig;
  /** This model's zone and kind tables: ZONE_SPECS / KIND_SPECS deep-merged with the constructor's `tables` (the same
   *  frozen objects when there are no overrides). */
  readonly zones: Readonly<Record<Zone, ZoneSpec>>;
  readonly kinds: Readonly<Record<HitKind, KindSpec>>;
  /** The overrides given (for snapshots). */
  private readonly tables: InjuryTables;
  /** Open wounds, in order of infliction. */
  readonly wounds: Wound[] = [];
  /** Events since the last `drain()`. */
  readonly pending: InjuryEvent[] = [];
  time = 0;
  bloodLost = 0;
  pain = 0;
  /** A blunt wound exists: limbs are re-derived each advance (bruises recover). */
  private hasBruise = false;
  /** Pain level the pain decays to (sum of wound floors). */
  painFloorLevel = 0;
  stun = 0;
  knockoutLeft = 0;
  dead = false;
  deathCause = '';
  stage = STAGE_HEALTHY;
  /** Host pause: no bleeding, no decay (e.g. a scripted moment). */
  frozen = false;
  /** Derived each advance: consciousness 0..1, motor strength 0..1, per-limb capability 0..1 (LIMB_*). */
  consciousness = 1;
  strength = 1;
  readonly limb = new Float64Array(4).fill(1);
  /** Per joint (JOINT_SLOTS): capability 0..1 (can it drive), and the structural part of its loss 0..1 (nerve / bone:
   *  loose, no drive in any direction). The limb values above are the standing summary (load bearing). */
  readonly joint = new Float64Array(12).fill(1);
  readonly jointLoose = new Float64Array(12);
  private nextId = 1;
  private wasUnconscious = false;
  /** Scheduled death: pending, seconds left (counted down while not frozen), its wound and cause. */
  private deathPending = false;
  private deathLeft = 0;
  private deathWound = -1;
  private deathNext: DeathCause = 'mortal';
  /** Delayed knockout: seconds left (0: none), duration, wound. */
  private koLeft = 0;
  private koDuration = 0;
  private koWound = -1;

  constructor(config: Partial<InjuryConfig> = {}, tables: InjuryTables = {}) {
    for (const k of Object.keys(config)) if (!(k in INJURY_DEFAULTS)) throw new Error(`InjuryModel: unknown config key '${k}'`);
    this.config = { ...INJURY_DEFAULTS, ...config };
    this.zones = resolveZoneTable(tables.zones);
    this.kinds = resolveKindTable(tables.kinds);
    this.tables = decodeTables(encodeTables(tables)); // a private deep copy (the host may mutate its object)
  }

  /** Seconds until a scheduled death, or -1 when none is scheduled. */
  get deathIn(): number { return this.deathPending ? this.deathLeft : -1; }
  /** Seconds until a delayed knockout lands, or -1. */
  get knockoutIn(): number { return this.koLeft > 0 ? this.koLeft : -1; }

  get bloodLoss(): number { return this.bloodLost / this.config.bloodVolume; }
  get stageName(): InjuryStage { return INJURY_STAGES[this.stage]!; }
  /** Total current bleed rate (L/s). */
  get bleedRate(): number { let r = 0; for (const w of this.wounds) r += w.bleedRate; return r; }

  /** Severity 0..1 of a hit (host damage, else impulse / kind reference) with the default kind table. */
  static severityOf(hit: Pick<ResolvedHit, 'impulse' | 'kind' | 'damage'>): number {
    if (hit.damage !== undefined) return clamp01(hit.damage);
    return clamp01(hit.impulse / KIND_SPECS[hit.kind].refImpulse);
  }

  /** Severity 0..1 of a hit with this model's kind table. */
  severityOf(hit: Pick<ResolvedHit, 'impulse' | 'kind' | 'damage'>): number {
    if (hit.damage !== undefined) return clamp01(hit.damage);
    return clamp01(hit.impulse / this.kinds[hit.kind].refImpulse);
  }

  /** What `hit` on `zone` would do now, without changing anything (see HitAssessment). */
  describe(hit: ResolvedHit, zone: Zone, side: number): HitAssessment {
    if (!HIT_KINDS.includes(hit.kind)) throw new Error(`InjuryModel: unknown hit kind '${hit.kind}'`);
    if (!ZONES.includes(zone)) throw new Error(`InjuryModel: unknown zone '${zone}'`);
    const a = this.assess(hit, zone, side), z = this.zones[zone];
    return {
      zone, side, kind: hit.kind, severity: a.sev, wouldKill: a.lethal, wouldKnockOut: a.knock, knockoutDuration: a.knock ? a.knockDur : 0,
      knockoutDelay: a.knock ? Math.max(0, hit.knockoutDelay ?? 0) : 0, mortalDelay: a.lethal ? -1 : a.mortal,
      bleedRate: a.rate0, bleedClass: this.classOf(a.rate0 < this.config.bleedStopRate ? 0 : a.rate0), arterial: a.artery, damageType: a.dtype,
      stun: a.stunAdd, pain: z.pain * a.sev, limb: a.limb, impair: a.impair, lethalAt: z.lethal, knockoutAt: z.knockout,
    };
  }

  /** The numbers of a hit (shared by applyHit and describe; pure: the seeded draws read the next wound id). */
  private assess(hit: ResolvedHit, zone: Zone, side: number): { sev: number; limb: number; rate0: number; artery: Artery | null; dtype: DamageType; impair: number; stunAdd: number; knock: boolean; knockDur: number; lethal: boolean; mortal: number } {
    const c = this.config, z = this.zones[zone], k = this.kinds[hit.kind];
    const sev = this.severityOf(hit);
    const limb = limbOf(zone, side);
    // a blunt blow bleeds only when it splits the skin (severity ≥ bluntBleedMin); below that it is a bruise (pain, impairment)
    let rate0 = k.penetrating || sev >= c.bluntBleedMin ? z.bleed * k.bleed * sev * c.timeScale : 0;
    // an opened artery: by the hit point (seeded draw at a region's edge), or forced by the host
    let artery: Artery | null = null;
    const at = arteryAt(hit.part, zone, hit.local);
    if (at.artery) {
      const open = hit.arterial ?? (k.penetrating && sev >= c.arterialMinSeverity && (at.decide === 'yes' || (at.decide === 'maybe' && this.draw(hit.local) < c.arterialEdgeChance)));
      if (open) artery = at.artery;
    } else if (hit.arterial === true) artery = zone === 'neck' ? 'carotid' : zone === 'upperArm' || zone === 'shoulder' || zone === 'forearm' ? 'brachial' : 'femoral';
    if (artery) rate0 = Math.max(rate0, ARTERIES[artery] * Math.max(k.bleed, 0.5) * (0.5 + 0.5 * sev) * c.timeScale);
    const dtype: DamageType = hit.damageType ?? this.damageTypeOf(zone, hit.kind, sev, hit.local);
    if (!DAMAGE_TYPES.includes(dtype)) throw new Error(`InjuryModel: unknown damage type '${String(dtype)}'`);
    const knock = hit.knockout !== false && sev * k.stun >= z.knockout;
    const mortal = hit.mortal === undefined ? -1 : typeof hit.mortal === 'number' ? Math.max(0, hit.mortal) : this.mortalDraw(hit.mortal[0], hit.mortal[1]);
    const lethal = hit.lethal ?? (hit.mortal === undefined && c.instantKill && k.penetrating && sev >= z.lethal);
    return { sev, limb, rate0, artery, dtype, impair: clamp01(z.impair * sev), stunAdd: z.stun * k.stun * sev, knock, knockDur: c.knockoutTime * Math.min(2, sev * k.stun / z.knockout), lethal, mortal };
  }

  /** Inflict a wound. Returns it; events go to `pending`. A dead character still records wounds (the host draws them) but nothing else changes. */
  applyHit(hit: ResolvedHit, zone: Zone, side: number): Wound {
    if (!HIT_KINDS.includes(hit.kind)) throw new Error(`InjuryModel: unknown hit kind '${hit.kind}'`);
    if (!ZONES.includes(zone)) throw new Error(`InjuryModel: unknown zone '${zone}'`);
    const c = this.config, z = this.zones[zone], k = this.kinds[hit.kind];
    const a = this.assess(hit, zone, side);
    const sev = a.sev, limb = a.limb, rate0 = a.rate0, artery = a.artery, dtype = a.dtype;
    if (!k.penetrating) this.hasBruise = true;
    const w: Wound = {
      id: this.nextId++, time: this.time, part: hit.part, partIndex: hit.partIndex, zone, side, kind: hit.kind,
      local: [hit.local[0], hit.local[1], hit.local[2]], normal: [hit.normal[0], hit.normal[1], hit.normal[2]],
      impulse: hit.impulse, severity: sev, bleedRate0: rate0, bleedRate: this.dead ? 0 : rate0, bloodLost: 0,
      pressure: false, bandaged: false, limb, impair: a.impair, bleeding: false, arterial: artery, bleedClass: 'none', pressureHands: 0, damageType: dtype,
    };
    w.bleedClass = this.classOf(this.dead || rate0 < c.bleedStopRate ? 0 : rate0);
    this.wounds.push(w);
    const t = this.time;
    this.pending.push({ type: 'hit', time: t, woundId: w.id, part: w.part, zone, side, kind: w.kind, impulse: w.impulse, severity: sev, point: [...hit.point], direction: [...hit.direction] });
    this.pending.push({ type: 'wound', time: t, wound: { ...w } });
    if (this.dead) return w;
    // limb capability
    if (w.impair > 0 && limb !== -1) {
      const before = Float64Array.from(this.limb), jb = Float64Array.from(this.joint);
      this.updateLimbs();
      for (let i = 0; i < 4; i++) if (this.limb[i]! < before[i]! - 1e-9) this.pending.push({ type: 'limbImpaired', time: t, limb: LIMB_NAMES[i]!, capability: this.limb[i]!, woundId: w.id });
      for (let j = 0; j < 12; j++) if (this.joint[j]! < jb[j]! - 1e-9) this.pending.push({ type: 'jointImpaired', time: t, joint: JOINT_SLOTS[j]!, capability: this.joint[j]!, loose: this.jointLoose[j]!, woundId: w.id, damageType: dtype });
    }
    if (rate0 > c.bleedStopRate) {
      w.bleeding = true;
      this.pending.push({ type: 'bleedStart', time: t, woundId: w.id, part: w.part, zone, rate: rate0 });
    }
    // pain
    this.pain = clamp01(this.pain + z.pain * sev);
    this.painFloorLevel = clamp01(this.painFloorLevel + z.pain * sev * c.painFloor);
    // stun / knockout. A delayed knockout defers this hit's stun to when it lands (conscious meanwhile: the reaction
    // plays); knockout: false caps the stun this hit leaves at NO_KO_STUN (a saturated stun would knock out by itself).
    const stunAdd = a.stunAdd;
    const kd = a.knock ? hit.knockoutDelay ?? 0 : 0;
    if (stunAdd > 0.02 && !(kd > 0)) {
      const s1 = clamp01(this.stun + stunAdd);
      this.stun = hit.knockout === false ? Math.max(this.stun, Math.min(s1, NO_KO_STUN)) : s1;
      this.pending.push({ type: 'stun', time: t, level: this.stun, woundId: w.id });
    }
    if (a.knock) {
      if (kd > 0) {
        // the reaction first: the knockout lands kd s later (the longer of two pending ones, the earlier landing)
        if (this.koLeft === 0 || kd < this.koLeft) { this.koLeft = kd; this.koWound = w.id; }
        this.koDuration = Math.max(this.koDuration, a.knockDur);
      } else {
        this.knockoutLeft = Math.max(this.knockoutLeft, a.knockDur);
        this.stun = 1;
        this.pending.push({ type: 'knockout', time: t, duration: this.knockoutLeft, woundId: w.id });
      }
    }
    // instant kill, or a mortal wound (death later)
    if (a.lethal) this.die('instant', w.id);
    else if (a.mortal >= 0) this.scheduleDeath(a.mortal, { woundId: w.id, cause: 'mortal' });
    this.refresh();
    return w;
  }

  /** Host kill: dead now (cause 'host' unless given), one `dead` event. Does nothing for the dead. True when it killed. */
  kill(options: { woundId?: number; cause?: DeathCause } = {}): boolean {
    if (this.dead) return false;
    this.die(options.cause ?? 'host', options.woundId ?? -1);
    this.refresh();
    return true;
  }

  /**
   * Death in `delaySeconds` (model time, paused while frozen): a `mortal` event now, `dead` with `cause` (default
   * 'mortal') when it runs out. A death already scheduled keeps the earlier time. delay ≤ 0: dead now. Cancelled by
   * stabilise() or heal({ closeWounds | revive }); blood loss may kill first.
   */
  scheduleDeath(delaySeconds: number, options: { woundId?: number; cause?: DeathCause } = {}): void {
    if (this.dead) return;
    const wid = options.woundId ?? -1, cause = options.cause ?? 'mortal';
    if (!(delaySeconds > 0)) { this.die(cause, wid); this.refresh(); return; }
    if (this.deathPending && this.deathLeft <= delaySeconds) return;
    this.deathPending = true; this.deathLeft = delaySeconds; this.deathWound = wid; this.deathNext = cause;
    this.pending.push({ type: 'mortal', time: this.time, woundId: wid, delay: delaySeconds, cause });
  }

  /** Cancel a scheduled death (and a delayed knockout): a `stabilised` event. True when there was one. */
  stabilise(): boolean {
    this.koLeft = 0; this.koDuration = 0; this.koWound = -1;
    if (!this.deathPending) return false;
    this.deathPending = false; this.deathLeft = 0;
    this.pending.push({ type: 'stabilised', time: this.time, woundId: this.deathWound });
    this.deathWound = -1;
    return true;
  }

  /** Shift the model clock (and every stored time) by `dt` s: a restored character on a host clock that moved on. The
   *  wounds' ages are kept up to floating-point rounding (not bit-identical to an unshifted continuation). */
  shiftTime(dt: number): void {
    if (dt === 0) return;
    this.time += dt;
    for (const w of this.wounds) (w as { time: number }).time += dt;
  }

  /** Advance the physiology by dt seconds. */
  advance(dt: number): void {
    this.time += dt;
    if (this.frozen || this.dead) { this.refresh(); return; }
    const c = this.config;
    for (let i = 0; i < this.wounds.length; i++) {
      const w = this.wounds[i]!;
      const z = this.zones[w.zone];
      const age = this.time - w.time;
      // clotting (an opened artery does not clot). (No Infinity in a phi here: it boxed a number every step.)
      let r = w.bleedRate0;
      if (w.arterial === null) {
        const tau = this.kinds[w.kind].penetrating ? z.clotTau : Math.min(z.clotTau, c.bluntClotTau);
        if (tau - tau === 0) r *= Math.exp(-age / tau); // finite (Number.isFinite's call boxed tau every step)
      }
      if (w.pressure) r *= 1 - (w.pressureHands >= 2 ? c.pressureFactor2 : c.pressureFactor);
      if (w.bandaged) r *= 1 - c.bandageFactor;
      w.bleedRate = r;
      // inline (a call with a double argument boxes it: an allocation per step)
      const ml = r < c.bleedStopRate ? 0 : (1000 * r) / c.timeScale;
      const cls: BleedClass = !(ml > 0) ? 'none' : ml < c.trickleMax ? 'trickle' : ml < c.steadyMax ? 'steady' : ml < c.heavyMax ? 'heavy' : 'arterial';
      if (cls !== w.bleedClass) { this.pending.push({ type: 'bleedClass', time: this.time, woundId: w.id, from: w.bleedClass, to: cls }); w.bleedClass = cls; }
      w.bloodLost += r * dt;
      this.bloodLost += r * dt;
      if (w.bleeding && r < c.bleedStopRate) {
        w.bleeding = false;
        this.pending.push({ type: 'bleedStop', time: this.time, woundId: w.id, reason: w.bandaged ? 'bandaged' : 'clotted' });
      } else if (!w.bleeding && r >= c.bleedStopRate * 1.5 && !w.bandaged) {
        w.bleeding = true;
        this.pending.push({ type: 'bleedStart', time: this.time, woundId: w.id, part: w.part, zone: w.zone, rate: r });
      }
    }
    if (this.hasBruise) this.updateLimbs(); // bruises recover
    // pain decays toward its floor, stun recovers after the knockout time
    this.pain = this.painFloorLevel + (this.pain - this.painFloorLevel) * Math.exp(-dt / c.painTau);
    if (this.knockoutLeft > 0) this.knockoutLeft = Math.max(0, this.knockoutLeft - dt);
    else this.stun *= Math.exp(-dt / c.stunTau);
    if (this.koLeft > 0) this.landKnockout(dt);
    if (this.bloodLost / c.bloodVolume >= c.deathLoss) this.die('bloodLoss', -1); // (bloodLoss written out: the getter's double was boxed)
    if (this.deathPending && !this.dead) { this.deathLeft -= dt; if (this.deathLeft <= 1e-9) { this.deathPending = false; this.deathLeft = 0; this.die(this.deathNext, this.deathWound); } }
    this.refresh();
  }

  /** Change timeScale live: existing wounds' bleed rates are rescaled (a wound's rate is fixed at creation from the
   *  timeScale then; writing config.timeScale directly affects only later wounds). Clotting time is not scaled. */
  setTimeScale(k: number): void {
    const old = this.config.timeScale;
    if (!(k > 0) || k === old) return;
    const f = k / old;
    for (const w of this.wounds) { (w as { bleedRate0: number }).bleedRate0 *= f; w.bleedRate *= f; }
    (this.config as { timeScale: number }).timeScale = k;
  }

  /** Bleed class of a rate (L/s, timeScale included). */
  classOf(rate: number): BleedClass {
    if (!(rate > 0)) return 'none';
    const c = this.config, ml = (1000 * rate) / c.timeScale;
    return ml < c.trickleMax ? 'trickle' : ml < c.steadyMax ? 'steady' : ml < c.heavyMax ? 'heavy' : 'arterial';
  }

  /**
   * Default damage type (seeded, deterministic): blunt → pain, a heavy blunt blow (severity ≥ 0.8) on a long bone may
   * break it (bone, chance 0.5); a penetrating hit into the knee joint → bone (the joint itself); a penetrating hit on
   * a long bone at severity ≥ 0.9 → bone with chance 0.5; a blade on the forearm, hand or foot at severity ≥ 0.5
   * → nerve / tendon with chance 0.5; otherwise muscle.
   */
  damageTypeOf(zone: Zone, kind: HitKind, sev: number, local: ArrayLike<number>): DamageType {
    const zj = ZONE_JOINTS[zone];
    const pen = this.kinds[kind].penetrating;
    if (!zj) return pen ? 'muscle' : 'pain';
    const r = this.draw2(local);
    if (!pen) return zj.longBone && sev >= 0.8 && r < 0.5 ? 'bone' : 'pain';
    if (zone === 'knee') return 'bone';
    if (kind === 'blade' && (zone === 'forearm' || zone === 'hand' || zone === 'foot') && sev >= 0.5 && r < 0.5) return 'nerve';
    if (zj.longBone && sev >= 0.9 && r < 0.5) return 'bone';
    return 'muscle';
  }

  /** A second independent seeded draw (another salt than the arterial one). */
  private draw2(local: ArrayLike<number>): number {
    let h = (Math.imul((this.config.seed | 0) ^ 0x5bd1e995, 0x9e3779b1) ^ Math.imul(this.nextId + 101, 0x85ebca6b)) >>> 0;
    for (let i = 0; i < 3; i++) { h ^= Math.round(local[i]! * 1e4) | 0; h = Math.imul(h ^ (h >>> 16), 0x7feb352d) >>> 0; h = Math.imul(h ^ (h >>> 15), 0x846ca68b) >>> 0; }
    return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
  }

  /** Seeded draw in [0, 1) from the seed, the next wound id and the hit point (deterministic, no state). */
  private draw(local: readonly number[] | ArrayLike<number>): number {
    let h = (Math.imul(this.config.seed | 0, 0x9e3779b1) ^ Math.imul(this.nextId, 0x85ebca6b)) >>> 0;
    for (let i = 0; i < 3; i++) { h ^= Math.round(local[i]! * 1e4) | 0; h = Math.imul(h ^ (h >>> 16), 0x7feb352d) >>> 0; h = Math.imul(h ^ (h >>> 15), 0x846ca68b) >>> 0; }
    return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
  }

  /** Hand pressure on a wound (the director sets it from the reach). */
  setPressure(woundId: number, on: boolean, hands = 1): void {
    let w: Wound | undefined;
    for (let i = 0; i < this.wounds.length; i++) if (this.wounds[i]!.id === woundId) { w = this.wounds[i]; break; }
    const h = on ? (hands >= 2 ? 2 : 1) : 0;
    if (!w || (w.pressure === on && w.pressureHands === h)) return;
    w.pressure = on;
    w.pressureHands = h;
    this.pending.push({ type: 'pressure', time: this.time, woundId, on, hands: h });
  }

  /** Bandage a wound (bleed × (1 − bandageFactor)); all open wounds when no id is given. */
  bandage(woundId?: number): void {
    for (const w of this.wounds) if (woundId === undefined || w.id === woundId) w.bandaged = true;
  }

  /**
   * Host heal: remove `blood` litres of loss (transfusion / regeneration), and with `closeWounds` close every
   * wound (bleeding stops, limbs recover). The stage goes back down accordingly. Does nothing for the dead
   * unless `revive` is set.
   */
  heal(options: { blood?: number; closeWounds?: boolean; revive?: boolean; pain?: boolean } = {}): void {
    if (this.dead && !options.revive) return;
    if (options.closeWounds || options.revive) this.stabilise(); // a scheduled death / delayed knockout is cancelled
    if (options.revive) { this.dead = false; this.deathCause = ''; this.stun = 0; this.knockoutLeft = 0; }
    if (options.blood) this.bloodLost = Math.max(0, this.bloodLost - options.blood);
    if (options.closeWounds) {
      for (const w of this.wounds) if (w.bleeding) this.pending.push({ type: 'bleedStop', time: this.time, woundId: w.id, reason: 'healed' });
      this.wounds.length = 0;
      this.painFloorLevel = 0;
    }
    if (options.pain) { this.pain = 0; this.painFloorLevel = 0; }
    this.refresh();
  }

  /** Events since the last call (the array is reused: copy what you keep). */
  drain(out: InjuryEvent[]): void {
    const P = this.pending;
    for (let i = 0; i < P.length; i++) out.push(P[i]!);
    this.pending.length = 0;
  }

  snapshot(): InjurySnapshot {
    return {
      version: 1, config: { ...this.config }, time: this.time, nextId: this.nextId, wounds: this.wounds.map((w) => ({ ...w })),
      bloodLost: this.bloodLost, pain: this.pain, painFloorLevel: this.painFloorLevel, stun: this.stun, knockoutLeft: this.knockoutLeft,
      dead: this.dead, deathCause: this.deathCause, stage: this.stage, frozen: this.frozen,
      deathLeft: this.deathPending ? this.deathLeft : -1, deathWound: this.deathWound, deathNext: this.deathPending ? this.deathNext : '',
      koLeft: this.koLeft, koDuration: this.koDuration, koWound: this.koWound, tables: encodeTables(this.tables),
    };
  }

  static restore(s: InjurySnapshot): InjuryModel {
    if (s.version !== 1) throw new Error(`InjuryModel.restore: unsupported version ${String(s.version)}`);
    const m = new InjuryModel(s.config, decodeTables(s.tables));
    m.hasBruise = s.wounds.some((w) => !m.kinds[w.kind].penetrating);
    if (s.deathNext && (s.deathLeft ?? -1) >= 0) { m.deathPending = true; m.deathLeft = s.deathLeft!; m.deathNext = s.deathNext; m.deathWound = s.deathWound ?? -1; }
    m.koLeft = s.koLeft ?? 0; m.koDuration = s.koDuration ?? 0; m.koWound = s.koWound ?? -1;
    m.time = s.time; m.nextId = s.nextId; m.bloodLost = s.bloodLost; m.pain = s.pain; m.painFloorLevel = s.painFloorLevel;
    m.stun = s.stun; m.knockoutLeft = s.knockoutLeft; m.dead = s.dead; m.deathCause = s.deathCause; m.stage = s.stage; m.frozen = s.frozen;
    for (const w of s.wounds) m.wounds.push({ ...w, damageType: w.damageType ?? (m.kinds[w.kind].penetrating ? 'muscle' : 'pain'), arterial: w.arterial ?? null, pressureHands: w.pressureHands ?? (w.pressure ? 1 : 0), bleedClass: w.bleedClass ?? m.classOf(w.bleeding ? w.bleedRate : 0) }); // (older snapshots: no class / artery)
    m.wasUnconscious = m.stage >= STAGE_UNCONSCIOUS;
    m.updateLimbs();
    m.derive();
    return m;
  }

  // ---- internals ----

  private die(cause: DeathCause, woundId: number): void {
    if (this.dead) return;
    this.dead = true;
    this.deathCause = cause;
    this.deathPending = false; this.koLeft = 0;
    for (const w of this.wounds) w.bleedRate = 0;
    this.pending.push({ type: 'dead', time: this.time, cause, woundId });
  }

  /** Count a delayed knockout down; at 0 it lands like an immediate one. */
  private landKnockout(dt: number): void {
    this.koLeft -= dt;
    if (this.koLeft > 1e-9) return;
    this.koLeft = 0;
    this.knockoutLeft = Math.max(this.knockoutLeft, this.koDuration);
    this.stun = 1;
    this.pending.push({ type: 'knockout', time: this.time, duration: this.knockoutLeft, woundId: this.koWound });
    this.koDuration = 0; this.koWound = -1;
  }

  /** Seeded mortal delay in [a, b] (config seed, next wound id; another salt than the other draws). */
  private mortalDraw(a: number, b: number): number {
    let h = (Math.imul((this.config.seed | 0) ^ 0x27d4eb2f, 0x9e3779b1) ^ Math.imul(this.nextId + 7, 0x85ebca6b)) >>> 0;
    h = Math.imul(h ^ (h >>> 16), 0x7feb352d) >>> 0; h = Math.imul(h ^ (h >>> 15), 0x846ca68b) >>> 0;
    const u = ((h ^ (h >>> 16)) >>> 0) / 4294967296;
    return Math.max(0, a + (b - a) * u);
  }

  /** Limb (standing summary) and per-joint capabilities from the wounds. The limb rule is the original one (capability
   *  1 − Σ zone impair × severity, a bruise fading), lowered further only by a broken long bone (no load through it).
   *  Per joint: muscle / pain → the joint it moves loses the wound's impairment, the next one 0.4 of it; nerve → its
   *  joint is lost (2 × impairment, loose); bone → the joints at the ends of the bone lose 2.5 × severity (loose). */
  private updateLimbs(): void {
    this.limb.fill(1); this.joint.fill(1); this.jointLoose.fill(0);
    const c = this.config, J = this.joint, LO = this.jointLoose;
    for (let i = 0; i < this.wounds.length; i++) {
      const w = this.wounds[i]!;
      if (w.limb === -1 || w.impair <= 0) continue;
      const imp = this.kinds[w.kind].penetrating ? w.impair : w.impair * (c.bruiseResidual + (1 - c.bruiseResidual) * Math.exp(-(this.time - w.time) / c.bruiseTau));
      if (w.limb === -2) { this.limb[LIMB_LEG_L] = Math.max(0, this.limb[LIMB_LEG_L]! - 0.5 * imp); this.limb[LIMB_LEG_L + 1] = Math.max(0, this.limb[LIMB_LEG_L + 1]! - 0.5 * imp); }
      else this.limb[w.limb] = Math.max(0, this.limb[w.limb]! - imp);
      const zj = ZONE_JOINTS[w.zone];
      if (!zj) continue;
      const limbs0 = w.limb === -2 ? LIMB_LEG_L : w.limb, limbs1 = w.limb === -2 ? LIMB_LEG_L + 1 : w.limb;
      for (let lb = limbs0; lb <= limbs1; lb++) {
        const o = 3 * lb, f = w.limb === -2 ? 0.5 : 1;
        if (w.damageType === 'bone') {
          const loss = Math.min(1, 2.5 * w.severity) * f;
          for (let q = 0; q < zj.bone.length; q++) { const j = o + zj.bone[q]!; J[j] = Math.max(0, J[j]! - loss); LO[j] = Math.min(1, LO[j]! + loss); }
          // a broken long bone carries no load: the limb's standing summary follows its worst end
          if (zj.longBone) this.limb[lb] = Math.min(this.limb[lb]!, 1 - loss);
        } else if (w.damageType === 'nerve') {
          const loss = Math.min(1, 2 * imp) * f, j = o + zj.p;
          J[j] = Math.max(0, J[j]! - loss); LO[j] = Math.min(1, LO[j]! + loss);
        } else {
          const j = o + zj.p;
          J[j] = Math.max(0, J[j]! - imp * f);
          if (zj.s >= 0) { const s = o + zj.s; J[s] = Math.max(0, J[s]! - 0.4 * imp * f); }
        }
      }
    }
    void LIMB_ARM_L;
  }

  private derive(): void {
    const c = this.config, loss = this.bloodLost / c.bloodVolume;
    const hypo = 1 - clamp01((loss - c.hypoFull) / (c.hypoZero - c.hypoFull));
    const consc = this.dead ? 0 : clamp01(hypo * (1 - this.stun));
    // smooth(weakLoss / 2, downedLoss, loss) written out: the call's double result was boxed every step
    const wa = c.weakLoss * 0.5, wt = clamp01((loss - wa) / (c.downedLoss - wa)), weak = wt * wt * (3 - 2 * wt);
    this.consciousness = consc;
    this.strength = this.dead ? 0 : clamp01(Math.sqrt(consc) * (1 - 0.6 * weak) * (1 - 0.25 * this.pain));
  }

  private targetStage(): number {
    const c = this.config, loss = this.bloodLost / c.bloodVolume;
    if (this.dead) return STAGE_DEAD;
    if (this.consciousness <= c.unconsciousAt) return STAGE_UNCONSCIOUS;
    if (loss >= c.downedLoss) return STAGE_DOWNED;
    if (loss >= c.sinkLoss) return STAGE_SINKING;
    if (loss >= c.weakLoss) return STAGE_WEAKENING;
    return this.wounds.length > 0 ? STAGE_WOUNDED : STAGE_HEALTHY;
  }

  private refresh(): void {
    this.derive();
    const s = this.targetStage();
    const unc = s >= STAGE_UNCONSCIOUS;
    if (unc && !this.wasUnconscious && s === STAGE_UNCONSCIOUS) this.pending.push({ type: 'unconscious', time: this.time, cause: this.knockoutLeft > 0 || this.stun > 0.5 ? 'knockout' : 'bloodLoss' });
    if (!unc && this.wasUnconscious) this.pending.push({ type: 'conscious', time: this.time });
    this.wasUnconscious = unc;
    if (s !== this.stage) {
      const from = INJURY_STAGES[this.stage]!, to = INJURY_STAGES[s]!;
      // 'dead' is announced before its stage change, the others after (unconscious above)
      this.pending.push({ type: 'stageChanged', time: this.time, from, to, bloodLoss: this.bloodLoss });
      this.stage = s;
    }
  }
}
