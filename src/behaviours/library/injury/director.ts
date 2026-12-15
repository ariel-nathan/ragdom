/**
 * InjuryDirector: the host-facing object, one per character. It owns the InjuryModel (physiology) and drives
 * the body through behaviour layers on the character's stack:
 *   injuryCondition (PRIORITY.condition)  capability / strength / hit transients as torque and tone scales
 *   hitReaction     (PRIORITY.reactionHigh) location-specific active responses per hit
 *   armReach        (PRIORITY.upperBody + 5) hand to the worst wound, pressing (pressure reduces the bleed)
 *   limp            (PRIORITY.override)   placeholder for unconscious / dead until the falls behaviour exists
 * and, through bodyBalanceB's public params, a slow tired crouch while weakening (kneeBend).
 *
 * Usage:
 *   const injury = new InjuryDirector(character, { config: { timeScale: 10 } });
 *   injury.applyHit({ part: 'thigh_l', point, direction, impulse: 12, kind: 'bullet' });
 *   // every fixed step, after world.step():
 *   world.step(); injury.update();
 *   for (const e of injury.events) ...   // events of this update (hits applied since the last one included)
 *
 * Determinism: no randomness; same inputs → same outputs. Steady state (no events) does not allocate.
 */
import type { Vec3 } from '../../../core/types.js';
import type { Character } from '../../../world/types.js';
import type { LayerHandle } from '../../types.js';
import { PRIORITY } from '../../types.js';
import { partPointToWorld, partRestDirToWorld, worldDirToPartRest, worldToPartRest } from '../../bodyFrame.js';
import { projectLegacy, projectToSurface } from '../../bodySurface.js';
import { legacyBodiesOf } from '../../../rig/variants.js';
import { rigCache } from '../../rigCache.js';
import { armReach } from '../armReach.js';
import { limp } from '../limp.js';
import { bodyBalanceB, SINK_RATE } from '../balance2/index.js';
import { startDescent, startFall } from '../falls/index.js';
import { createHitReactionDef, createInjuryConditionDef, InjuryBodyState, S_ARM_IN_L, S_CONSC, S_GUARD_F, S_GUARD_L, S_NECK, S_STRENGTH, S_STUN, S_TRUNK, S_BUCKLE_L, S_LEG_LOOSE, S_LIFT_L, S_LIFT_R, S_LIFT_LOOSE } from './layers.js';
import { InjuryModel, STAGE_DEAD, STAGE_SINKING, STAGE_UNCONSCIOUS, type BleedClass, type HitAssessment, type InjuryConfig, type InjuryEvent, type InjurySnapshot, type InjuryStage, type ResolvedHit, type Wound } from './model.js';
import { JOINT_SLOT_RIG, KIND_SPECS, LIMB_ARM_L, LIMB_ARM_R, zoneOf, type DamageType, type HitKind, type KindOverrides, type Zone, type ZoneOverrides, type ZoneSpec, type KindSpec } from './zones.js';
import { weaponArterial, weaponLethal, weaponMortal, weaponSeverity, type WeaponSpec } from './weapons.js';
import { staggerImpulse, type StaggerOptions, type StaggerResult } from './stagger.js';

/** What the director needs of a walking controller (locomotion's CharacterController satisfies it; injury does not
 *  import locomotion): the condition it walks with. */
export interface InjuryLocomotionHandle {
  setCondition(c: { strength?: number; favourLeft?: number; favourRight?: number; holding?: boolean }): void;
  /** Optional, once per step after setCondition: the legs' capabilities (0..1, 1 = sound) before the favour rules (an
   *  animated walker limps on them). */
  setLegs?(left: number, right: number): void;
  /** Optional: a wound the hand will go to was just made. An animation-driven walker hands the body to physics here
   *  (a kinematic arm cannot reach); a physical walker needs nothing. */
  onWound?(): void;
}

const FIXED = 1 / 60;
/** A held hand reported 'unreachable' within this residual (m) of the wound keeps holding. */
const HELD_OFF_MAX = 0.08;
/** The held wound keeps the hand unless another wound's (unpressed) bleed score is this many times higher. */
const SWITCH_RATIO = 1.5;
/** Reach delay cap (s) for an arterial bleed (the clamp comes at once) and a heavy one. Measured: a faster hand (2.4 m/s)
 *  held worse (chest-back-25 hold share 2/10), and a heavy-bleed delay of 0.1–0.2 s (inside the hit reaction) cost the
 *  thigh-left-25 hold 2/10, so heavy keeps the default 0.3 s and the speed stays the reach's. */
const URGENT_DELAY_ARTERIAL = 0.1;
const URGENT_DELAY_HEAVY = 0.3;
/** bodyBalanceB has the `sink` param (half-squat with balance active). */
const HAS_SINK = 'sink' in (bodyBalanceB.params as Record<string, unknown>);
/** sink at the sinking threshold (weakening ramps to it), and the wait after sink reaches 1 before the descent (s). */
const SINK_WEAK = 0.5;
const SINK_SETTLE = 0.5;
/** bodyBalanceB applies `sink` at most this fast (1/s): balance2's exported SINK_RATE. */
const BAL_SINK_RATE = SINK_RATE;
/** bodyBalanceB has the single-support stance (`liftLeg`: 0 none, 1 left, 2 right; balance 955fce7). */
const HAS_LIFT_LEG = 'liftLeg' in (bodyBalanceB.params as Record<string, unknown>);
const HAS_STAGGER_FATIGUE = 'staggerFatigue' in (bodyBalanceB.params as Record<string, unknown>);
const HAS_HIPS_LOW = 'hipsLow' in (bodyBalanceB.params as Record<string, unknown>);
/** kill({ reaction: true }): the hit reaction plays this long (s) before the death lands (latency + rise + hold ≈ 0.4 s). */
const KILL_REACTION_DELAY = 0.4;

export interface HitInput {
  /** Part name or index. */
  readonly part: string | number;
  /** World point of entry; default: the surface point facing the incoming hit. */
  readonly point?: Vec3;
  /** World direction of travel (need not be unit). */
  readonly direction: Vec3;
  /** Physical impulse (N·s) delivered to the part. */
  readonly impulse: number;
  readonly kind?: HitKind;
  /** Severity 0..1 (default from impulse and kind). */
  readonly damage?: number;
  /** Force (true) or forbid (false) an instant kill. */
  readonly lethal?: boolean;
  /** Force (true) or forbid (false) an opened artery (default: from the hit point, seeded at a vessel region's edge). */
  readonly arterial?: boolean;
  /** Force the wound's damage type (muscle, nerve, bone, pain); default seeded (InjuryModel.damageTypeOf). */
  readonly damageType?: DamageType;
  /** Apply the impulse to the physics body (default true). Set false when the host's physics already did. */
  readonly applyImpulse?: boolean;
  /** A weapon profile (createWeaponProfile): kind, severity, lethal / mortal zones, knockout, arteries and stagger per
   *  weapon and zone. Fields given on the hit itself win. */
  readonly weapon?: WeaponSpec;
  /** A mortal wound: no instant kill (unless `lethal: true`), the full reaction, then death (cause 'mortal'). true: after
   *  a seeded delay in the director's `mortalDelay` range; seconds; or a [min, max] range (seeded by config `seed` and the
   *  wound id). Cancelled by stabilise() or heal({ closeWounds }). */
  readonly mortal?: boolean | number | readonly [number, number];
  /** false: this hit never knocks out (its stun is still added). */
  readonly knockout?: boolean;
  /** A knockout from this hit lands this many seconds later: the reaction plays first, then the body goes down. */
  readonly knockoutDelay?: number;
  /** After the hit, a trunk-snap stagger along its direction (staggerImpulse): strength 0..1 of the measured budget. */
  readonly stagger?: number;
}

/** What describeHit takes: the hit fields that decide the outcome (no point, no physics). */
export type DescribeHitOptions = Partial<Omit<HitInput, 'part' | 'point' | 'applyImpulse' | 'stagger'>>;

/** director.serialize(): plain JSON-safe data (versioned). See INJURY.md "Saving and restoring". */
export interface InjuryDirectorState {
  readonly format: 'ragdom.injury';
  readonly version: 1;
  /** The physiology (InjuryModel snapshot: wounds, blood, pain, stun, consciousness inputs, stage, scheduled death,
   *  delayed knockout, config, zone / kind overrides). */
  readonly model: InjurySnapshot;
  /** The director's own state: the hands, their back-offs and clutches, whether the body was down. */
  readonly director: {
    readonly reachDelay: number;
    readonly held: { readonly wound: number; readonly hand: string; readonly stack: boolean } | null;
    readonly second: { readonly wound: number; readonly hand: string } | null;
    readonly busy: readonly [boolean, boolean];
    readonly unreachable: readonly number[];
    readonly bothFailed: readonly number[];
    readonly clutchDone: readonly number[];
    readonly failedHands: readonly (readonly [number, number])[];
    readonly retryAt: readonly (readonly [number, number])[];
    readonly retryRound: readonly (readonly [number, number])[];
    readonly clutchEnd: readonly (readonly [number, number])[];
    readonly gutEnd: readonly (readonly [number, number])[];
    readonly r2RetryAt: readonly (readonly [number, number])[];
    readonly painAtLetGo: number;
    /** The body was down (a fall / descent layer had taken over), and the side the last descent went to. */
    readonly down: boolean;
    readonly fallSide: 'none' | 'left' | 'right';
  };
}

export interface InjuryDirectorOptions {
  readonly config?: Partial<InjuryConfig>;
  /** Hand to the wound (default true). */
  readonly reach?: boolean;
  /** Seconds after a hit before the hand sets off toward it (the reaction comes first). Default 0.3; reference systems
   *  range from 0.1–0.2 s to 0.5 s. A heavy bleed sets off within 0.3 s and an arterial one within 0.1 s whatever this
   *  is (the urgent clamp takes the smaller). Live: setReachDelay(). */
  readonly reachDelay?: number;
  /** Lowest severity that draws a hand. */
  readonly reachMinSeverity?: number;
  /** Seconds a reach may run without 'reached' or 'unreachable' before it is treated as lost (a 'hand' timeout event; the
   *  other hand tries if it can). Default 3. */
  readonly reachTimeout?: number;
  /** After 'lost' (knocked off by a step or a jolt), seconds to get back on before the hand counts as failed and the other
   *  hand takes over (default 1). */
  readonly reachLostGrace?: number;
  /** When every usable hand has failed on a wound: seconds before both are tried again (doubles per round, up to 4×).
   *  A conscious wounded body keeps going back to the wound until it goes down. Default 2. */
  readonly reachRetry?: number;
  /** A wound that does not bleed (a bruise, a clotted cut) is clutched from pain, then let go: hold time =
   *  clamp(2 + clutchGain × severity × (0.5 + 0.5 × pain), clutchMin, clutchMax) s from contact (defaults 16, 3, 20:
   *  a light blow ≈ 3–5 s, a heavy one 10–18 s). A 'hand' letGo event; a fresh hit or a pain rise of 0.15 brings it back. */
  readonly clutchGain?: number;
  readonly clutchMin?: number;
  readonly clutchMax?: number;
  /** Two-hand holds (default true): a heavy or arterial bleed on the neck, chest or abdomen gets both hands when both
   *  arms are free and capable (≥ 0.7); a second bleeding wound (steady or worse, severity ≥ 0.3) gets the other hand. */
  readonly twoHands?: boolean;
  /** Seeded spread of the contact press per wound (config `seed`, wound id): press = 0.6 ± variation/2 (default 0).
   *  Off by default: armReach's reach on some arm wounds has no margin for it yet (±0.05 costs arm-back 2/10). */
  readonly reachVariation?: number;
  /** A leg that cannot bear weight (capability < legGoneCap, e.g. a shattered shin, damage 1 → 0) while standing: the
   *  body staggers on the other leg for a seeded legGoneDelayMin..legGoneDelayMax s, then goes down under control
   *  (startDescent), the weight on the good leg (favour) so it goes down on that side. Default true, 0.15, 0.5..1 s.
   *  The stagger itself is the balance's (its own per-step leg weakening, `staggerFatigue`, when the host turns it on):
   *  the director only times it, and a balanceLost first is a startFall as always. */
  readonly legGone?: boolean;
  /** Balance give-ups for a wounded character (bodyBalanceB): `staggerFatigue` (leg strength lost per recovery step,
   *  default 0.15) and `hipsLow` (stop stepping once the knees buckle and the pelvis drops below this fraction of its
   *  standing height, default 0.8), set while any wound is open; `woundedFatigue` 'scaled' (default: × 0.5 +
   *  pain + 2 × blood loss, capped at 2) or 'fixed'. Healed (no wounds): `healthyStaggerFatigue` / `healthyHipsLow` (default 0 / 0,
   *  the balance's own defaults: the host's values). `woundedBalance` false: the director never touches them. */
  readonly woundedBalance?: boolean;
  readonly woundedStaggerFatigue?: number;
  readonly woundedHipsLow?: number;
  readonly woundedFatigue?: 'fixed' | 'scaled';
  readonly healthyStaggerFatigue?: number;
  readonly healthyHipsLow?: number;
  readonly legGoneCap?: number;
  readonly legGoneDelayMin?: number;
  readonly legGoneDelayMax?: number;
  /** legGone lifts the dead foot (bodyBalanceB `liftLeg`, when the balance has it) once the hit's transient has passed:
   *  both feet down, the horizontal COM speed under legGoneLiftQuietSpeed (m/s, default 0.05) and the capture point
   *  slower than legGoneLiftQuietCp (m/s, default 0.07) for legGoneLiftQuietTime s (default 2 steps). The body then stands on the good leg with the foot up for a seeded legGoneLiftDelayMin..Max s from
   *  the command (default 1.6..2.2; the foot leaves the ground ≈ 1.0-1.1 s after it), sets it down and descends over the
   *  good leg (a legGone 'lift' event, `delay` the hold). The lift may start until legGoneLiftWait s after the stagger
   *  start, or the seeded legGoneDelay if that is later (default 0: within the stagger as without the lift); not quiet by
   *  then: no lift, the descent comes at that moment (with the default, exactly as without the lift). When single
   *  support fails the balance gives up (balanceLost 'singleSupport') and the fall starts there. Default true; light hits
   *  only (legGoneLiftMaxImpulse). See INJURY.md for the measurements. */
  readonly legGoneLift?: boolean;
  readonly legGoneLiftDelayMin?: number;
  readonly legGoneLiftDelayMax?: number;
  readonly legGoneLiftQuietSpeed?: number;
  readonly legGoneLiftQuietCp?: number;
  readonly legGoneLiftQuietTime?: number;
  readonly legGoneLiftWait?: number;
  /** Lift only when no wound on the gone leg came from a hit above this impulse (N·s, default 5). Measured on shin hits
   *  (damage 1, seeds 1-10, both legs): up to 5 N·s the foot comes up every time; from 8 N·s single support fails while
   *  the weight goes over to the good leg, the foot never up, whether the lift is commanded at once or after the
   *  transient (a low shin hit at 12 N·s moves the COM only 0.04 m/s and still fails). */
  readonly legGoneLiftMaxImpulse?: number;
  /** Share of a lifted foot's ankle looseness once the foot is off the ground (0 held .. 1 fully loose; default 1). While
   *  the foot is still down the ankle is held: loose there, the body rolls onto that side and the weight shift fails. */
  readonly legGoneLiftLoose?: number;
  /** An ankle with a structural loss (nerve / bone: a broken shin) is loose while standing (default true; hip and knee
   *  keep the limb-wide weakness); once any bodyFall runs, bodyFall holds it through its per-joint capability. */
  readonly looseLegs?: boolean;
  /** World time at which this director starts: the model clock (and every event's `time`) starts here (default 0). */
  readonly timeOrigin?: number;
  /** Spare an injured leg through the balance layer's favourLeft / favourRight: favour = min(favourMax, favourGain ×
   *  lost capability) per leg (default true, 0.6, 1.5: a 10 N·s thigh bullet (capability 0.67) → 0.5, a visible limp;
   *  ≥ 0.4 lost → 0.6, the balance owner's tested maximum). */
  readonly legFavour?: boolean;
  readonly favourMax?: number;
  readonly favourGain?: number;
  /** Sustained guarding (hunch over a torso wound, an unusable arm held in): default true. */
  readonly guard?: boolean;
  /** armReach params for the hold (defaults: press 0.6, speed 1.6). */
  readonly reachParams?: Readonly<Record<string, number | boolean | string>>;
  /** Placeholder until the falls behaviour exists: go limp when unconscious / dead (default true). */
  readonly limpWhenUnconscious?: boolean;
  /** How the body goes down: 'falls' (default) hands over to the falls module (bodyFall): startDescent from the half-squat
   *  when sinking, startFall at balanceLost or on losing consciousness, strength / consciousness updated live;
   *  'limp' = the old placeholder (limp at unconscious / dead, no descent); 'none' = the host does it. */
  readonly collapse?: 'falls' | 'limp' | 'none';
  /** Tired sinking while weakening (default true): bodyBalanceB `sink` (0..1, half-squat with balance active) ramps to
   *  sinkWeak at the sinking threshold, then 1; a balance without `sink` gets kneeBend from baseKneeBend to sinkKneeBend. */
  readonly sinkCrouch?: boolean;
  readonly baseKneeBend?: number;
  readonly sinkKneeBend?: number;
  /** Behaviour id of the balance layer whose params the director drives. */
  readonly balanceId?: string;
  readonly reactionParams?: Readonly<Record<string, number>>;
  readonly conditionParams?: Readonly<Record<string, number>>;
  /** Called for every event, in order, as update() drains them. */
  readonly onEvent?: (e: InjuryEvent) => void;
  /** A walking controller to drive (see InjuryLocomotionHandle; also setLocomotion()). */
  readonly locomotion?: InjuryLocomotionHandle;
  /** Per-instance zone / kind tables: ZONE_SPECS / KIND_SPECS deep-merged with these (validated; the frozen defaults
   *  are not touched). E.g. `{ zones: { chest: { lethal: 0.6 } }, kinds: { bullet: { refImpulse: 18 } } }`. */
  readonly zones?: ZoneOverrides;
  readonly kinds?: KindOverrides;
  /** Delay range (s) of a mortal wound given as `mortal: true` (seeded per wound). Default [2, 4]. */
  readonly mortalDelay?: readonly [number, number];
}

const clamp01 = (x: number): number => (x < 0 ? 0 : x > 1 ? 1 : x);

export class InjuryDirector {
  readonly model: InjuryModel;
  readonly state = new InjuryBodyState();
  /** Events drained by the last update() (hits applied since the previous update included). */
  readonly events: InjuryEvent[] = [];
  readonly condition: LayerHandle;
  readonly reaction: LayerHandle;
  private reachLayer: LayerHandle | null = null;
  private reachWound = -1;
  private reachHand = '';
  /** The two-hand hold is stacked (armReach stack). */
  private reachStack = false;
  private readonly unreachable = new Set<number>();
  /** Wound id → model time of the next try after every usable hand failed, and the round count (back-off). */
  private readonly retryAt = new Map<number, number>();
  private readonly retryRound = new Map<number, number>();
  /** Non-bleeding wounds: model time the clutch ends (set at contact), and the ones let go. */
  private readonly clutchEnd = new Map<number, number>();
  private readonly clutchDone = new Set<number>();
  private painAtLetGo = 0;
  /** Hands of the primary reach that report 'reached' (bit 1 left, 2 right), and the hand that reached first. */
  private reachedMask = 0;
  private reachResolved = '';
  /** Wounds where 'both' failed for a hand: one hand from then on. */
  private readonly bothFailed = new Set<number>();
  /** Host: hands busy (holding something): never used for a wound; a hold on that hand moves to the other one. */
  private busyL = false;
  private busyR = false;
  /** The second hand on a second wound. */
  private r2Layer: LayerHandle | null = null;
  private r2Wound = -1;
  private r2Hand = '';
  private r2Start = 0;
  private r2Reached = false;
  private readonly r2RetryAt = new Map<number, number>();
  /** Blunt blows to the gut / groin: doubled over, both forearms across the belly, until this time (wound id → end). */
  private readonly gutEnd = new Map<number, number>();
  private gutActive = false;
  /** Hands that failed per wound id: bit 1 left, bit 2 right. */
  private readonly failedHands = new Map<number, number>();
  private reachStart = 0;
  /** A wound out of a person's reach (behind the back, armReach 'unreachable' with outOfReach): the hand stays at the nearest
   *  point it gets to (no pressure) until this model time, then lets go; -1 none. */
  private oorEnd = -1;
  private reachReached = false;
  private limpLayer: LayerHandle | null = null;
  private limpDead = false;
  private kneeCmd = Number.NaN;
  private sinkCmd = 0;
  /** Model time at which sink 1 was commanded (NaN: not yet). */
  private sinkFullAt = Number.NaN;
  private fallLayer: LayerHandle | null = null;
  private fallStrength = -1;
  private fallConsc = -1;
  /** Limb capabilities last passed to the fall layer, the ones to pass now, and per joint (JOINT_SLOTS) last passed. */
  private readonly fallCaps = new Float64Array(4);
  private readonly fallCapsNow = new Float64Array(4);
  private readonly fallJointCaps = new Float64Array(12).fill(1);
  /** Rig joint indices per JOINT_SLOTS entry (the clavicle with the shoulder). */
  private readonly slotJoints: readonly Int32Array[];
  private loco: InjuryLocomotionHandle | null = null;
  private readonly locoCond = { strength: 1, favourLeft: 0, favourRight: 0, holding: false };
  /** Why the fall started: '' none, 'descent', 'legGone', 'balanceLost', 'unconscious'. */
  private fallCause = '';
  private favourCmdL = 0;
  private favourCmdR = 0;
  /** Balance give-ups last commanded, and to which balance layer (a restarted balance gets them again). NaN: never set. */
  private fatigueCmd = Number.NaN;
  private hipsLowCmd = Number.NaN;
  private balGuardLayer = -1;
  /** A leg that cannot bear weight: 2 left, 3 right (limb index), -1 none; the stagger's end (model time). */
  private legGoneLimb = -1;
  private legGoneEnd = 0;
  private legGoneDelay = 0;
  /** The lift is waiting for the transient to pass; quiet since quietFrom (model time) while quietOn; the stagger's
   *  worst wound (seed of the hold). */
  private liftPending = false;
  private quietOn = false;
  private quietFrom = 0;
  private legGoneWid = 0;
  /** Capture point (x, z) and model time of the last pending step (its speed); cpHave once there is one. */
  private cpHave = false;
  private cpX = 0;
  private cpZ = 0;
  private cpT = 0;
  /** The gone leg of the last legGone descent (limb index), and the side the last descent went down to. */
  private legGoneSide = -1;
  /** liftLeg last sent to the balance (0 none) and that layer's id. */
  private liftCmd = 0;
  private liftLayer = -1;
  private fallSide: 'none' | 'left' | 'right' = 'none';
  /** Restored from a state taken while down: the body is put down again (descent or fall) at the first update. */
  private restoreDown = false;
  private readonly mortalRange: readonly [number, number];
  private readonly opts: Required<Omit<InjuryDirectorOptions, 'config' | 'onEvent' | 'reachParams' | 'reactionParams' | 'conditionParams' | 'locomotion' | 'zones' | 'kinds' | 'mortalDelay'>>;
  private readonly V = new Float64Array(12);

  constructor(readonly character: Character, private readonly options: InjuryDirectorOptions = {}) {
    this.model = new InjuryModel(options.config, { ...(options.zones ? { zones: options.zones } : {}), ...(options.kinds ? { kinds: options.kinds } : {}) });
    this.model.time = options.timeOrigin ?? 0;
    const md = options.mortalDelay ?? [2, 4];
    if (!(md.length === 2 && md[0] >= 0 && md[1] >= md[0])) throw new Error('InjuryDirector: mortalDelay must be [min, max] with 0 ≤ min ≤ max');
    this.mortalRange = [md[0], md[1]];
    this.opts = {
      reach: options.reach ?? true, reachDelay: options.reachDelay ?? 0.3, reachMinSeverity: options.reachMinSeverity ?? 0.1,
      reachTimeout: options.reachTimeout ?? 3, reachLostGrace: options.reachLostGrace ?? 1, reachRetry: options.reachRetry ?? 2, timeOrigin: options.timeOrigin ?? 0, twoHands: options.twoHands ?? true, reachVariation: options.reachVariation ?? 0,
      legGone: options.legGone ?? true, woundedBalance: options.woundedBalance ?? true, woundedStaggerFatigue: options.woundedStaggerFatigue ?? 0.15,
      woundedHipsLow: options.woundedHipsLow ?? 0.8, woundedFatigue: options.woundedFatigue ?? 'scaled', healthyStaggerFatigue: options.healthyStaggerFatigue ?? 0,
      healthyHipsLow: options.healthyHipsLow ?? 0, legGoneCap: options.legGoneCap ?? 0.15, legGoneDelayMin: options.legGoneDelayMin ?? 0.5, legGoneDelayMax: options.legGoneDelayMax ?? 1, legGoneLift: options.legGoneLift ?? true, legGoneLiftDelayMin: options.legGoneLiftDelayMin ?? 1.6, legGoneLiftDelayMax: options.legGoneLiftDelayMax ?? 2.2, legGoneLiftLoose: options.legGoneLiftLoose ?? 1,
      legGoneLiftQuietSpeed: options.legGoneLiftQuietSpeed ?? 0.05, legGoneLiftQuietCp: options.legGoneLiftQuietCp ?? 0.07, legGoneLiftQuietTime: options.legGoneLiftQuietTime ?? 2 / 60, legGoneLiftWait: options.legGoneLiftWait ?? 0, legGoneLiftMaxImpulse: options.legGoneLiftMaxImpulse ?? 5, looseLegs: options.looseLegs ?? true,
      clutchGain: options.clutchGain ?? 16, clutchMin: options.clutchMin ?? 3, clutchMax: options.clutchMax ?? 20, guard: options.guard ?? true,
      legFavour: options.legFavour ?? true, favourMax: options.favourMax ?? 0.6, favourGain: options.favourGain ?? 1.5,
      collapse: options.collapse ?? (options.limpWhenUnconscious === false ? 'none' : 'falls'),
      limpWhenUnconscious: options.limpWhenUnconscious ?? true, sinkCrouch: options.sinkCrouch ?? true,
      baseKneeBend: options.baseKneeBend ?? 8, sinkKneeBend: options.sinkKneeBend ?? 30, balanceId: options.balanceId ?? 'bodyBalanceB',
    };
    this.slotJoints = JOINT_SLOT_RIG.map((names) => Int32Array.from(names.map((n) => character.rig.jointIndex(n)).filter((j) => j >= 0)));
    this.loco = options.locomotion ?? null;
    const st = character.behaviours;
    this.condition = st.start(createInjuryConditionDef(this.state), (options.conditionParams ?? {}) as never, { priority: PRIORITY.condition, fadeIn: 0 });
    this.reaction = st.start(createHitReactionDef(this.state), (options.reactionParams ?? {}) as never, { priority: PRIORITY.reactionHigh, fadeIn: 0 });
  }

  get stage(): InjuryStage { return this.model.stageName; }
  get consciousness(): number { return this.model.consciousness; }
  get strength(): number { return this.model.strength; }
  get bloodLoss(): number { return this.model.bloodLoss; }
  get wounds(): readonly Wound[] { return this.model.wounds; }
  /** Wound the hand is on (or going to), -1 for none. */
  get heldWound(): number { return this.reachLayer ? this.reachWound : -1; }
  /** The wound under the second hand (two different wounds held), or -1. */
  get secondWound(): number { return this.r2Layer ? this.r2Wound : -1; }
  get secondHand(): string { return this.r2Layer ? this.r2Hand : ''; }
  /** Mark hands busy (e.g. holding a weapon): a busy hand is never sent to a wound; a hold on it moves to the other hand
   *  (a two-hand hold goes on with one hand without lifting it). */
  setHandsBusy(left: boolean, right: boolean): void { this.busyL = left; this.busyR = right; }
  /** Host: the walking controller to drive (strength and leg favour, once per step); null to detach. */
  setLocomotion(handle: InjuryLocomotionHandle | null): void { this.loco = handle; }
  /** Per-joint capability 0..1 (JOINT_SLOTS order: shoulder, elbow, wrist L, then R; hip, knee, ankle L, then R). */
  get jointCapabilities(): Float64Array { return this.model.joint; }
  /** Host: the delay before the hand sets off toward a new wound (s, clamped to 0..2; see the reachDelay option). Takes
   *  effect for wounds not yet reached for. */
  setReachDelay(seconds: number): void { (this.opts as { reachDelay: number }).reachDelay = Math.min(2, Math.max(0, seconds)); }
  get reachDelaySeconds(): number { return this.opts.reachDelay; }
  get heldHand(): string { return this.reachLayer ? this.reachHand : ''; }
  /** The two-hand hold ('both') is stacked: one hand on the wound, the other on its back. */
  get heldStacked(): boolean { return !!this.reachLayer && this.reachHand === 'both' && this.reachStack; }

  /** World position of a wound's surface point now (out). */
  woundWorldPoint(w: Wound, out: Float64Array): Float64Array {
    partPointToWorld(this.character.rig, this.character.sensors.states, w.partIndex, w.local, out);
    return out;
  }

  /** Inflict a hit: wound record, physics impulse, reaction. Returns the wound. */
  applyHit(hit: HitInput): Wound {
    const c = this.character, rig = c.rig, st = c.sensors.states, V = this.V;
    let part = typeof hit.part === 'number' ? hit.part : rig.partIndex(hit.part);
    if (part < 0 || part >= rig.partCount) throw new Error(`InjuryDirector.applyHit: unknown part ${String(hit.part)}`);
    const kind = hit.kind ?? hit.weapon?.kind ?? 'bullet';
    if (!(kind in KIND_SPECS)) throw new Error(`InjuryDirector.applyHit: unknown kind '${kind}'`);
    const dl = Math.hypot(hit.direction[0], hit.direction[1], hit.direction[2]);
    if (!(dl > 1e-9)) throw new Error('InjuryDirector.applyHit: direction must be non-zero');
    const d: [number, number, number] = [hit.direction[0] / dl, hit.direction[1] / dl, hit.direction[2] / dl];
    const imp = Math.max(0, hit.impulse);
    // surface point and normal in the part's rest axes
    const local = new Float64Array(3), normal = new Float64Array(3);
    if (hit.point) {
      worldToPartRest(rig, st, part, hit.point, V);
      const rp = rig.partRestPosition;
      V[0] = V[0]! - rp[3 * part]!; V[1] = V[1]! - rp[3 * part + 1]!; V[2] = V[2]! - rp[3 * part + 2]!;
    } else {
      worldDirToPartRest(rig, st, part, d, V);
      V[0] = -V[0]!; V[1] = -V[1]!; V[2] = -V[2]!;
    }
    // spine4 variant: a hit named on today's spine_lower / spine_upper by direction lands where it lands on today's body,
    // on whichever half holds that point (bodySurface projectLegacy); everything else (and today's rig) as named
    if (!hit.point && typeof hit.part === 'string' && legacyBodiesOf(rig.def, hit.part).length === 2) part = projectLegacy(rig, hit.part, V, local, normal);
    else projectToSurface(rig, part, V, local, normal);
    const world = new Float64Array(3);
    partPointToWorld(rig, st, part, local, world);
    const point: [number, number, number] = hit.point ? [hit.point[0], hit.point[1], hit.point[2]] : [world[0]!, world[1]!, world[2]!];
    const name = rig.partNames[part]!;
    const { zone, side } = zoneOf(name, local);
    const wasDead = this.model.dead;
    const lp: [number, number, number] = [local[0]!, local[1]!, local[2]!];
    const w = this.model.applyHit({
      part: name, partIndex: part, local: lp, normal: [normal[0]!, normal[1]!, normal[2]!], point, direction: d,
      impulse: imp, kind, ...this.hitFields(hit, kind, imp, name, zone, side, lp),
    }, zone, side);
    if (hit.applyImpulse !== false && imp > 0) c.applyImpulse(part, [d[0] * imp, d[1] * imp, d[2] * imp], point);
    if (!wasDead && !this.model.dead) this.react(zone, side, kind, imp, d, point, w.severity);
    const stg = hit.stagger ?? hit.weapon?.stagger;
    if (stg !== undefined && stg > 0 && !this.model.dead) staggerImpulse(c, { direction: d, strength: stg });
    if (this.loco?.onWound && this.opts.reach && w.severity >= this.opts.reachMinSeverity) this.loco.onWound();
    this.writeState();
    return w;
  }

  /** The optional ResolvedHit fields of a hit (host fields first, then the weapon profile); only the defined ones. */
  private hitFields(hit: DescribeHitOptions, kind: HitKind, imp: number, name: string, zone: Zone, side: number, local: readonly [number, number, number]): Partial<ResolvedHit> {
    const wp = hit.weapon;
    let damage = hit.damage;
    if (damage === undefined && wp) damage = weaponSeverity(wp, { zone, side, part: name, impulse: imp, kind, local });
    let lethal = hit.lethal;
    if (lethal === undefined && wp) lethal = weaponLethal(wp, zone, this.model.severityOf({ impulse: imp, kind, ...(damage !== undefined ? { damage } : {}) }));
    const mIn = hit.mortal ?? (wp ? weaponMortal(wp, zone) : undefined);
    const mortal = mIn === true ? this.mortalRange : mIn === false ? undefined : mIn;
    const knockout = hit.knockout ?? wp?.knockout;
    const knockoutDelay = hit.knockoutDelay ?? wp?.knockoutDelay;
    const arterial = hit.arterial ?? (wp ? weaponArterial(wp, zone) : undefined);
    return {
      ...(damage !== undefined ? { damage } : {}), ...(lethal !== undefined ? { lethal } : {}),
      ...(arterial !== undefined ? { arterial } : {}),
      ...(hit.damageType !== undefined ? { damageType: hit.damageType } : {}),
      ...(mortal !== undefined ? { mortal } : {}), ...(knockout !== undefined ? { knockout } : {}), ...(knockoutDelay !== undefined ? { knockoutDelay } : {}),
    };
  }

  /**
   * Dry run: what a hit at `localPoint` on `part` (the part's rest axes from its centre of mass, as Wound.local; used as
   * given, not projected onto the surface) would do now, with the same options as applyHit (weapon, damage, impulse,
   * kind, lethal, mortal, knockout, ...). Changes nothing. Seeded outcomes (an artery in a region's edge band, the damage
   * type, a seeded mortal delay) are exact for the next hit only.
   */
  describeHit(part: string | number, localPoint: Vec3, hit: DescribeHitOptions = {}): HitAssessment & { readonly part: string } {
    const rig = this.character.rig;
    const pi = typeof part === 'number' ? part : rig.partIndex(part);
    if (pi < 0 || pi >= rig.partCount) throw new Error(`InjuryDirector.describeHit: unknown part ${String(part)}`);
    const kind = hit.kind ?? hit.weapon?.kind ?? 'bullet';
    if (!(kind in KIND_SPECS)) throw new Error(`InjuryDirector.describeHit: unknown kind '${kind}'`);
    const name = rig.partNames[pi]!, imp = Math.max(0, hit.impulse ?? 0);
    const lp: [number, number, number] = [localPoint[0], localPoint[1], localPoint[2]];
    const { zone, side } = zoneOf(name, lp);
    const a = this.model.describe({
      part: name, partIndex: pi, local: lp, normal: [0, 0, 0], point: [0, 0, 0], direction: hit.direction ? [hit.direction[0], hit.direction[1], hit.direction[2]] : [0, 0, -1],
      impulse: imp, kind, ...this.hitFields(hit, kind, imp, name, zone, side, lp),
    }, zone, side);
    return { ...a, part: name };
  }

  /** This director's zone and kind tables (defaults deep-merged with the `zones` / `kinds` options). */
  get zoneTable(): Readonly<Record<Zone, ZoneSpec>> { return this.model.zones; }
  get kindTable(): Readonly<Record<HitKind, KindSpec>> { return this.model.kinds; }

  /**
   * Host kill: dead now, cause 'host' (one `dead` event; the body goes down through the collapse). `reaction: true`: the
   * hit reaction of the wound (`woundId`, default the latest) plays first and death lands `delay` s later (default 0.4;
   * a `mortal` event now). Does nothing for the dead.
   */
  kill(options: { woundId?: number; reaction?: boolean; delay?: number } = {}): void {
    const m = this.model;
    if (m.dead) return;
    if (options.reaction) {
      let w: Wound | undefined;
      if (options.woundId !== undefined) { for (const x of m.wounds) if (x.id === options.woundId) w = x; } else w = m.wounds[m.wounds.length - 1];
      if (w) {
        this.replay(w);
        m.scheduleDeath(options.delay ?? KILL_REACTION_DELAY, { woundId: w.id, cause: 'host' });
        this.writeState();
        return;
      }
    }
    m.kill({ cause: 'host', ...(options.woundId !== undefined ? { woundId: options.woundId } : {}) });
    this.writeState();
  }

  /** Death in `delaySeconds` (see InjuryModel.scheduleDeath): cause 'mortal' unless given; an earlier one is kept. */
  scheduleDeath(delaySeconds: number, options: { woundId?: number; cause?: 'mortal' | 'host' } = {}): void {
    this.model.scheduleDeath(delaySeconds, options);
    this.writeState();
  }

  /** Cancel a scheduled death and a delayed knockout (a `stabilised` event). True when a death was pending. */
  stabilise(): boolean { return this.model.stabilise(); }
  /** Seconds until a scheduled death, or -1. */
  get deathIn(): number { return this.model.deathIn; }

  /** A trunk-snap stagger on this character (staggerImpulse with the measured budget). */
  stagger(options: StaggerOptions): StaggerResult { return staggerImpulse(this.character, options); }

  /** The hit reaction of an existing wound again (kill with reaction): its zone, side, kind and impulse, along the
   *  inward normal at its surface point. */
  private replay(w: Wound): void {
    const c = this.character, V = this.V;
    partRestDirToWorld(c.rig, c.sensors.states, w.partIndex, w.normal, V);
    const nl = Math.hypot(V[0]!, V[1]!, V[2]!);
    const d: [number, number, number] = nl > 1e-9 ? [-V[0]! / nl, -V[1]! / nl, -V[2]! / nl] : [0, 0, -1];
    const p = this.woundWorldPoint(w, new Float64Array(3));
    this.react(w.zone, w.side, w.kind, w.impulse, d, [p[0]!, p[1]!, p[2]!], w.severity);
  }

  /** Plain JSON-safe state (versioned): restore it with InjuryDirector.restore on a freshly spawned character. */
  serialize(): InjuryDirectorState {
    const pairs = (m: Map<number, number>): [number, number][] => [...m.entries()];
    const st: InjuryDirectorState = {
      format: 'ragdom.injury', version: 1, model: this.model.snapshot(),
      director: {
        reachDelay: this.opts.reachDelay,
        held: this.reachLayer ? { wound: this.reachWound, hand: this.reachHand, stack: this.reachStack } : null,
        second: this.r2Layer ? { wound: this.r2Wound, hand: this.r2Hand } : null,
        busy: [this.busyL, this.busyR], unreachable: [...this.unreachable], bothFailed: [...this.bothFailed], clutchDone: [...this.clutchDone],
        failedHands: pairs(this.failedHands), retryAt: pairs(this.retryAt), retryRound: pairs(this.retryRound), clutchEnd: pairs(this.clutchEnd),
        gutEnd: pairs(this.gutEnd), r2RetryAt: pairs(this.r2RetryAt), painAtLetGo: this.painAtLetGo,
        down: this.fallLayer !== null || this.restoreDown, fallSide: this.fallSide,
      },
    };
    return JSON.parse(JSON.stringify(st)) as InjuryDirectorState;
  }

  /**
   * A director for `character` (freshly spawned, standing on its balance) continuing `state` (from serialize()). The
   * physiology (model) continues exactly; the body does not (see INJURY.md "Saving and restoring"): a held wound gets
   * the hand again (its pressure kept while the hand travels), a body that was down is put down again, the balance
   * commands (sink, favour, give-ups, lift) are issued afresh. `options` as for the constructor (callbacks, locomotion,
   * reach settings); the config and the zone / kind tables come from the state. `timeOrigin`: shift the model clock to
   * this time (a host clock that moved on; ages then match up to rounding).
   */
  static restore(character: Character, state: InjuryDirectorState, options: InjuryDirectorOptions = {}): InjuryDirector {
    if (!state || state.format !== 'ragdom.injury') throw new Error('InjuryDirector.restore: not an injury state');
    if (state.version !== 1) throw new Error(`InjuryDirector.restore: unsupported version ${String(state.version)}`);
    const { zones: _z, kinds: _k, timeOrigin, ...rest } = options;
    void _z; void _k;
    const d = new InjuryDirector(character, { ...rest, config: state.model.config });
    const m = InjuryModel.restore(state.model);
    (d as { model: InjuryModel }).model = m;
    const s = state.director;
    const shift = timeOrigin !== undefined ? timeOrigin - m.time : 0;
    m.shiftTime(shift);
    const map = (xs: readonly (readonly [number, number])[], into: Map<number, number>, t: boolean): void => { for (const [k, v] of xs) into.set(k, t ? v + shift : v); };
    (d.opts as { reachDelay: number }).reachDelay = s.reachDelay;
    d.busyL = s.busy[0]; d.busyR = s.busy[1];
    for (const x of s.unreachable) d.unreachable.add(x);
    for (const x of s.bothFailed) d.bothFailed.add(x);
    for (const x of s.clutchDone) d.clutchDone.add(x);
    map(s.failedHands, d.failedHands, false); map(s.retryRound, d.retryRound, false);
    map(s.retryAt, d.retryAt, true); map(s.clutchEnd, d.clutchEnd, true); map(s.gutEnd, d.gutEnd, true); map(s.r2RetryAt, d.r2RetryAt, true);
    d.painAtLetGo = s.painAtLetGo;
    d.fallSide = s.fallSide;
    d.restoreDown = s.down && d.opts.collapse === 'falls';
    const find = (id: number): Wound | undefined => { for (const w of m.wounds) if (w.id === id) return w; return undefined; };
    const canHold = d.opts.reach && !d.restoreDown && m.stage < STAGE_UNCONSCIOUS;
    const hw = s.held ? find(s.held.wound) : undefined;
    if (canHold && s.held && hw) {
      // the hand goes back to the wound it held; the wound keeps its pressure while it travels ('reached' confirms it)
      const press = (d.options.reachParams as { press?: number } | undefined)?.press ?? 0.6 + d.opts.reachVariation * (d.vary(hw.id) - 0.5);
      d.reachLayer = character.behaviours.start(armReach, { speed: 1.6, ...(d.options.reachParams ?? {}), target: 'part', part: hw.part, x: hw.local[0], y: hw.local[1], z: hw.local[2], hand: s.held.hand, press, stack: s.held.stack } as never, { priority: PRIORITY.upperBody + 5 });
      d.reachWound = hw.id; d.reachHand = s.held.hand; d.reachStack = s.held.stack; d.reachStart = m.time; d.reachReached = false; d.reachedMask = 0; d.reachResolved = '';
    } else if (hw) m.setPressure(hw.id, false);
    const sw = s.second ? find(s.second.wound) : undefined;
    if (canHold && s.second && sw && d.reachLayer) {
      const press = (d.options.reachParams as { press?: number } | undefined)?.press ?? 0.6 + d.opts.reachVariation * (d.vary(sw.id) - 0.5);
      d.r2Layer = character.behaviours.start(armReach, { speed: 1.6, ...(d.options.reachParams ?? {}), press, target: 'part', part: sw.part, x: sw.local[0], y: sw.local[1], z: sw.local[2], hand: s.second.hand, trunk: 0 } as never, { priority: PRIORITY.upperBody + 5 });
      d.r2Wound = sw.id; d.r2Hand = s.second.hand; d.r2Start = m.time; d.r2Reached = false;
    } else if (sw) m.setPressure(sw.id, false);
    m.pending.length = 0; // (a released pressure above: restoring is silent)
    d.writeState();
    return d;
  }

  /** Advance one fixed step (call after world.step()). */
  update(dt = FIXED): void {
    this.events.length = 0;
    this.handleStackEvents();
    this.model.advance(dt);
    this.model.drain(this.events);
    this.writeState();
    this.manageClutch();
    this.manageGut();
    this.manageReach();
    this.manageSecondHand();
    this.manageCollapse();
    this.manageCrouch();
    this.manageFavour();
    this.manageBalanceGuard();
    this.state.S[S_LEG_LOOSE] = this.legLooseGate(); // a fall started this step
    const cb = this.options.onEvent;
    if (cb) for (let i = 0; i < this.events.length; i++) cb(this.events[i]!);
  }

  /** Host: bandage (all wounds, or one). */
  bandage(woundId?: number): void { this.model.bandage(woundId); }
  /** Host: heal (see InjuryModel.heal). */
  heal(options: Parameters<InjuryModel['heal']>[0] = {}): void {
    this.model.heal(options);
    this.unreachable.clear(); this.failedHands.clear(); this.retryAt.clear(); this.retryRound.clear(); this.clutchEnd.clear(); this.clutchDone.clear(); // the arms may be usable again
    this.writeState();
  }
  /** Host: freeze / unfreeze the physiology (no bleeding, no recovery). */
  setFrozen(on: boolean): void { this.model.frozen = on; }
  snapshot(): ReturnType<InjuryModel['snapshot']> { return this.model.snapshot(); }

  /** Remove the director's layers (the model stays readable). */
  dispose(): void {
    for (const l of [this.condition, this.reaction, this.reachLayer, this.r2Layer, this.limpLayer]) l?.stop(0.2);
    this.setLift(0); // a lifted foot goes back down
    this.reachLayer = null; this.r2Layer = null; this.limpLayer = null; this.fallLayer = null;
  }

  // ---- internals ----

  private react(zone: Zone, side: number, kind: HitKind, impulse: number, d: readonly number[], point: readonly number[], severity: number): void {
    const c = this.character, rig = c.rig, st = c.sensors.states, V = this.V;
    const I = clamp01(this.model.kinds[kind].reaction * (0.25 + impulse / 40));
    const chest = rig.chest;
    worldDirToPartRest(rig, st, chest, d, V);
    const dx = V[0]!, dy = V[1]!, dz = V[2]!;
    worldToPartRest(rig, st, chest, point, V);
    const an = rigCache(rig).anchor, lj = rig.jointIndex('lumbar');
    const rx = V[0]! - (lj >= 0 ? an[3 * lj]! : 0), ry = V[1]! - (lj >= 0 ? an[3 * lj + 1]! : 1), rz = V[2]! - (lj >= 0 ? an[3 * lj + 2]! : 0);
    let mx = ry * dz - rz * dy, my = rz * dx - rx * dz, mz = rx * dy - ry * dx;
    const ml = Math.hypot(mx, my, mz);
    // normalise by a 0.3 m lever: a hit through the spine axis gives a small moment, an off-centre one up to 1
    const k = 1 / Math.max(0.3, ml);
    mx *= k; my *= k; mz *= k;
    V[3] = dx; V[4] = dy; V[5] = dz; V[6] = mx; V[7] = my; V[8] = mz;
    this.state.trigger(I, zone, side, V.subarray(3, 6), V.subarray(6, 9));
    const S = this.state.S;
    const z = this.model.zones[zone];
    if (zone === 'thigh' || zone === 'knee' || zone === 'shin' || zone === 'foot') {
      // (not the buttock, pelvis or lower back: their reactions are active hip / trunk moves a buckle would cancel)
      // pain inhibition: the leg gives under the load for a moment, more for a worse wound
      const buck = clamp01(0.5 + severity);
      if (side >= 0) S[S_BUCKLE_L] = Math.max(S[S_BUCKLE_L]!, buck);
      if (side <= 0) S[S_BUCKLE_L + 1] = Math.max(S[S_BUCKLE_L + 1]!, buck);
    }
    if (zone === 'head' || zone === 'neck') S[S_NECK] = 1;
    else if (z.limb !== 'arm') S[S_TRUNK] = Math.max(S[S_TRUNK]!, I);
  }

  private writeState(): void {
    const m = this.model, S = this.state.S;
    S[S_STRENGTH] = m.strength;
    S[S_CONSC] = m.consciousness;
    S[S_STUN] = m.stun;
    this.state.limb.set(m.limb);
    this.state.loose.set(m.jointLoose);
    this.state.joint.set(m.joint);
    this.state.S[S_LEG_LOOSE] = this.legLooseGate();
    // sustained guarding targets from the open wounds (no allocation): hunch over the trunk wounds, lean toward their side,
    // an arm too weak to use held in against the body. Gone when unconscious (the collapse owns the body).
    let gf = 0, gl = 0;
    const on = this.opts.guard && m.stage < STAGE_UNCONSCIOUS;
    if (on) {
      const ws = m.wounds;
      for (let i = 0; i < ws.length; i++) {
        const w = ws[i]!, sv = w.severity, z = w.zone;
        const f = z === 'abdomen' || z === 'pelvis' ? 9 : z === 'chest' ? 5 : z === 'upperBack' || z === 'lowerBack' || z === 'buttock' ? 3 : 0;
        if (f === 0) continue;
        // a wound that no longer bleeds (a bruise): the hunch fades on the bruise clock
        const fade = this.pressWorthy(w) ? 1 : Math.exp(-(m.time - w.time) / m.config.bruiseTau);
        gf += f * sv * fade;
        gl += 4 * sv * w.side * fade;
      }
    }
    const DEGR = Math.PI / 180, cg = Math.min(1, m.strength + 0.3);
    S[S_GUARD_F] = Math.min(12, gf) * DEGR * cg;
    S[S_GUARD_L] = Math.max(-6, Math.min(6, gl)) * DEGR * cg;
    let inL = 0, inR = 0;
    if (on && this.gutActive) { inL = 1; inR = 1; gf += 9; }
    if (on) {
      // a wound on the arm itself: that arm is brought in against the body, presenting the wound to the other hand
      const ws = m.wounds;
      for (let i = 0; i < ws.length; i++) {
        const w = ws[i]!;
        // (not while a reach is on it: armReach presents the target arm itself, and this additive layer sits above it)
        // fallback only: while the hands back off from it (retry pending) or it is given up
        if (w.severity < this.opts.reachMinSeverity || !(this.retryAt.has(w.id) || this.unreachable.has(w.id))) continue;
        if (w.limb === LIMB_ARM_L) inL = 1; else if (w.limb === LIMB_ARM_R) inR = 1;
      }
    }
    for (let k = 0; k < 2; k++) {
      const cap = m.limb[k]!;
      const weak = cap < 0.3 ? 1 - cap / 0.3 : 0;
      S[S_ARM_IN_L + k] = on ? Math.max(weak, k === 0 ? inL : inR) * cg : 0;
    }
  }

  private handEvent(woundId: number, hand: string, state: 'start' | 'reached' | 'lost' | 'unreachable' | 'timeout' | 'released' | 'letGo'): void {
    this.events.push({ type: 'hand', time: this.model.time, woundId, hand, state });
  }

  private handleStackEvents(): void {
    const rl = this.reachLayer;
    if (!rl) return;
    const evs = this.character.behaviours.events;
    const wid = this.reachWound;
    for (let i = 0; i < evs.length; i++) {
      const e = evs[i]!;
      if (e.layer !== rl.id) continue;
      const hand = String((e.data as { hand?: string } | undefined)?.hand ?? this.reachHand);
      const bit = hand === 'left' ? 1 : hand === 'right' ? 2 : 0;
      if (e.type === 'reached') {
        this.reachedMask |= bit;
        if (this.reachResolved === '' && bit !== 0) this.reachResolved = hand;
        this.model.setPressure(wid, true, this.reachedMask === 3 ? 2 : 1);
        this.reachReached = true;
        this.handEvent(wid, hand, 'reached');
      } else if (e.type === 'lost') {
        // knocked off (a step, a jolt): pressure off; the reach keeps going and normally reports 'reached' again. If it is
        // not back on within reachLostGrace the hand counts as failed (a 'timeout' hand event) and the other one goes.
        // With two hands on it, the other keeps pressing.
        this.reachedMask &= ~bit;
        this.handEvent(wid, hand, 'lost');
        if (this.reachedMask !== 0) { this.model.setPressure(wid, true, 1); continue; }
        this.model.setPressure(wid, false);
        this.reachResolved = '';
        this.reachReached = false;
        this.reachStart = this.model.time - Math.max(0, this.opts.reachTimeout - this.opts.reachLostGrace);
      } else if (e.type === 'unreachable' || e.type === 'assistNeeded') {
        // after it got there, 'unreachable' with a small residual means the held hand sits a little off the exact point
        // (armReach's held-off timer; measured residual 2.6 cm on a back-of-thigh hold): keep the hold, do not switch
        const res = Number((e.data as { residual?: number } | undefined)?.residual ?? 1);
        if (e.type === 'unreachable' && (e.data as { outOfReach?: boolean } | undefined)?.outOfReach === true) {
          // out of a person's reach (between the shoulder blades, say): no other hand gets it and it is not tried again
          // until healed; the hand stays as near as it gets, a while (the clutch time), then lets go
          this.unreachable.add(wid);
          this.handEvent(wid, hand, 'unreachable');
          if (this.oorEnd < 0) {
            let sev = 0.5;
            for (let k = 0; k < this.model.wounds.length; k++) if (this.model.wounds[k]!.id === wid) sev = this.model.wounds[k]!.severity;
            const o = this.opts;
            this.oorEnd = this.model.time + Math.min(o.clutchMax, Math.max(o.clutchMin, 2 + o.clutchGain * sev * (0.5 + 0.5 * this.model.pain)));
          }
          continue;
        }
        if ((this.reachedMask & bit) !== 0 && res < HELD_OFF_MAX) continue;
        if (this.reachReached && res < HELD_OFF_MAX && bit === 0) continue;
        // two hands: one cannot get there → go on with the other (no lift); the wound gets one hand from now on
        if (this.reachHand === 'both' && (this.reachedMask & ~bit) !== 0) { this.bothFailed.add(wid); this.handEvent(wid, hand, 'unreachable'); continue; }
        this.failHand(wid, hand, 'unreachable');
        return;
      }
    }
    if (rl.status === 'failed' || rl.status === 'stopped') { this.model.setPressure(wid, false); this.reachLayer = null; this.oorEnd = -1; this.handEvent(wid, this.reachHand, 'released'); return; }
    if (this.oorEnd >= 0) {
      if (this.model.time >= this.oorEnd) { const hand = this.reachHand; this.stopReach(); this.handEvent(wid, hand, 'letGo'); }
      return;
    }
    // no terminal event in time: treated as lost (the reach may be stuck without saying so)
    if (!this.reachReached && this.model.time - this.reachStart >= this.opts.reachTimeout) this.failHand(wid, this.reachHand, 'timeout');
  }

  /** The hand on `woundId` failed: mark it; the other hand gets the wound next (manageReach), or the wound is given up. */
  private failHand(woundId: number, hand: string, why: 'unreachable' | 'timeout'): void {
    this.model.setPressure(woundId, false);
    this.handEvent(woundId, hand, why);
    const bits = hand === 'left' ? 1 : hand === 'right' ? 2 : 3;
    const f = (this.failedHands.get(woundId) ?? 0) | bits;
    this.failedHands.set(woundId, f);
    if (f === 3) this.backOff(woundId);
    this.stopReach();
  }

  /** Bleed class of a wound's unpressed rate (what it would bleed without the hand; 'none' when not bleeding): the
   *  model's classOf written out. The unpressed rate itself is written out where it is used (a method returning a double
   *  boxed it on every call). */
  private rawClass(w: Wound): BleedClass {
    if (!w.bleeding) return 'none';
    const c = this.model.config;
    const rate = w.pressure ? w.bleedRate / (1 - (w.pressureHands >= 2 ? c.pressureFactor2 : c.pressureFactor)) : w.bleedRate;
    if (!(rate > 0)) return 'none';
    const ml = (1000 * rate) / c.timeScale;
    return ml < c.trickleMax ? 'trickle' : ml < c.steadyMax ? 'steady' : ml < c.heavyMax ? 'heavy' : 'arterial';
  }

  /** The hold follows the bleed class (unpressed): steady or worse is pressed while it bleeds; a trickle or none is a
   *  pain clutch (held a while, then let go). Blunt seep under bluntBleedMin does not bleed at all. */
  private pressWorthy(w: Wound): boolean {
    if (!w.bleeding) return false;
    const c = this.rawClass(w);
    return c === 'steady' || c === 'heavy' || c === 'arterial';
  }

  /** The hand on a wound that does not bleed: clutched for a time from contact, then let go (the arm eases back). */
  private manageClutch(): void {
    const m = this.model;
    if (this.clutchDone.size > 0 && m.pain > this.painAtLetGo + 0.15) { this.clutchDone.clear(); this.clutchEnd.clear(); } // a pain spike
    if (!this.reachLayer || !this.reachReached) return;
    const id = this.reachWound;
    let w: Wound | undefined;
    for (let i = 0; i < m.wounds.length; i++) if (m.wounds[i]!.id === id) { w = m.wounds[i]; break; }
    if (!w || this.pressWorthy(w)) return;
    let end = this.clutchEnd.get(id);
    if (end === undefined) {
      const o = this.opts;
      end = m.time + Math.min(o.clutchMax, Math.max(o.clutchMin, 2 + o.clutchGain * w.severity * (0.5 + 0.5 * m.pain)));
      this.clutchEnd.set(id, end);
    }
    if (m.time < end) return;
    this.clutchDone.add(id);
    this.painAtLetGo = m.pain;
    const hand = this.reachHand;
    this.stopReach();
    this.handEvent(id, hand, 'letGo');
  }

  /** Every usable hand failed on this wound: try again (both hands) after reachRetry × 2^round, round capped at 2. */
  private backOff(woundId: number): void {
    const n = this.retryRound.get(woundId) ?? 0;
    this.retryAt.set(woundId, this.model.time + this.opts.reachRetry * (1 << Math.min(n, 2)));
    this.retryRound.set(woundId, n + 1);
  }

  private stopReach(): void {
    if (this.reachLayer) { this.reachLayer.stop(0.4); this.model.setPressure(this.reachWound, false); }
    this.oorEnd = -1;
    this.reachLayer = null;
    this.reachWound = -1;
    this.reachedMask = 0;
    this.reachResolved = '';
  }

  /** Choose the wound to hold and the hand, start / retarget / stop the reach. */
  private manageReach(): void {
    const m = this.model;
    if (!this.opts.reach) return;
    // falling / lying: the fall layer owns every joint (no hand to the wound until a get-up exists)
    if (this.fallLayer) return;
    // a leg gone: no hand to a wound while the body staggers on the other leg (bending over would lose the stance)
    if (this.legGoneLimb >= 0) { if (this.reachLayer) { const w = this.reachWound; this.stopReach(); this.handEvent(w, this.reachHand, 'released'); } return; }
    if (m.stage >= STAGE_UNCONSCIOUS) { if (this.reachLayer) { const w = this.reachWound; this.stopReach(); this.handEvent(w, this.reachHand, 'released'); } return; }
    let best: Wound | null = null, bestScore = 0;
    const mw = m.wounds;
    for (let i = 0; i < mw.length; i++) {
      const w = mw[i]!;
      // a heavy / arterial bleed is clamped sooner (reachDelay capped by class)
      const cls = this.rawClass(w);
      const delay = cls === 'arterial' ? Math.min(URGENT_DELAY_ARTERIAL, this.opts.reachDelay) : cls === 'heavy' ? Math.min(URGENT_DELAY_HEAVY, this.opts.reachDelay) : this.opts.reachDelay;
      if (this.unreachable.has(w.id) || w.severity < this.opts.reachMinSeverity || m.time < w.time + delay) continue;
      if (!this.pressWorthy(w) && this.clutchDone.has(w.id)) continue; // a bruise / trickle already clutched and let go
      if (this.gutEnd.has(w.id)) continue; // a blunt blow to the gut: doubled over (manageGut), no reach
      const ra = this.retryAt.get(w.id);
      if (ra !== undefined) { if (m.time < ra) continue; this.retryAt.delete(w.id); this.failedHands.delete(w.id); }
      // judged on the rate the wound would bleed WITHOUT the hand: the held wound's own pressure must not make the other
      // one look worse (that flipped the hand between two torso wounds every ~35 steps, pressing one frame in 35)
      const pc = m.config, raw = w.pressure ? w.bleedRate / (1 - (w.pressureHands >= 2 ? pc.pressureFactor2 : pc.pressureFactor)) : w.bleedRate;
      let score = 1000 * raw + w.severity;
      // hysteresis: the wound being held keeps the hand unless another bleeds clearly more
      if (w.id === this.reachWound && this.reachLayer) score *= SWITCH_RATIO;
      if (score > bestScore) { bestScore = score; best = w; }
    }
    if (!best) return;
    // the hand: not the arm the wound is on, not an arm too weak to use (capability < 0.3), not a hand that already failed on
    // this wound; both free and untried: 'auto' (armReach picks the nearer one and switches itself if that one is blocked)
    const L = m.limb, failed = this.failedHands.get(best.id) ?? 0;
    const okL = !this.busyL && L[LIMB_ARM_L]! >= 0.3 && best.limb !== LIMB_ARM_L && (failed & 1) === 0;
    const okR = !this.busyR && L[LIMB_ARM_R]! >= 0.3 && best.limb !== LIMB_ARM_R && (failed & 2) === 0;
    // both hands stacked: a heavy / arterial bleed on the midline, both arms free and capable
    const z = best.zone, cls = this.rawClass(best);
    const both = this.opts.twoHands && okL && okR && (z === 'neck' || z === 'chest' || z === 'abdomen') && (cls === 'heavy' || cls === 'arterial')
      && L[LIMB_ARM_L]! >= 0.7 && L[LIMB_ARM_R]! >= 0.7 && !this.bothFailed.has(best.id)
      // on the front (within 45° of straight ahead): a wound on the flank or the back gets one hand
      && best.local[2]! > 0 && best.local[2]! >= Math.abs(best.local[0]!)
      // another bleeding wound gets the second hand instead (one hand each), unless this one is arterial
      && (cls === 'arterial' || !this.otherBleeder(best.id));
    let hand = both ? 'both' : okL && okR ? 'auto' : okL ? 'left' : okR ? 'right' : '';
    // a hold that loses one of its hands goes on with the hand already pressing (no lift, no new 'start')
    if (this.reachLayer && this.reachWound === best.id && hand !== this.reachHand && hand !== '' && hand !== 'both') {
      const keep = this.reachedMask & ((okL ? 1 : 0) | (okR ? 2 : 0));
      if (keep !== 0) {
        const h = keep & 1 ? 'left' : 'right';
        if (this.reachHand === h) return;
        this.reachLayer.setParams?.({ hand: h, stack: false } as never);
        this.reachStack = false;
        this.reachHand = h; this.reachedMask = keep; this.reachResolved = h;
        this.model.setPressure(best.id, true, 1);
        return;
      }
      if (hand === 'auto' && this.reachHand !== 'both') hand = this.reachHand; // keep a working single hand
    }
    if (hand === '') {
      if (this.reachLayer && this.reachWound === best.id) { this.stopReach(); this.handEvent(best.id, this.reachHand, 'released'); }
      // the usable hands have failed: back off and try again; no usable hand at all: unreachable until healed
      if (failed !== 0) this.backOff(best.id); else this.unreachable.add(best.id);
      return;
    }
    if (this.reachLayer && this.reachWound === best.id && this.reachHand === hand) return;
    // seeded variation per wound (character seed × wound id): identical hits do not give identical holds
    const hostPress = (this.options.reachParams as { press?: number } | undefined)?.press;
    const press = hostPress ?? 0.6 + this.opts.reachVariation * (this.vary(best.id) - 0.5);
    // two hands on the chest or belly: stacked (one on the wound, the other palm on its back, pressing through it); on the
    // neck side by side (stacked on the throat measured worse: p4-zone-neck-front 10 -> 8/10, see INJURY.md)
    const stack = hand === 'both' && (z === 'chest' || z === 'abdomen');
    const p = { target: 'part', part: best.part, x: best.local[0], y: best.local[1], z: best.local[2], hand, press, stack };
    if (this.reachLayer && this.reachLayer.status === 'running' && this.reachLayer.setParams) {
      this.model.setPressure(this.reachWound, false);
      this.reachLayer.setParams(p as never);
    } else {
      this.reachLayer = this.character.behaviours.start(armReach, { speed: 1.6, ...(this.options.reachParams ?? {}), ...p } as never, { priority: PRIORITY.upperBody + 5 });
    }
    this.reachWound = best.id;
    this.reachHand = hand;
    this.reachStack = stack;
    this.reachStart = m.time;
    this.oorEnd = -1;
    this.reachReached = false;
    this.reachedMask = 0;
    this.reachResolved = '';
    this.handEvent(best.id, hand, 'start');
  }

  /** Another wound (not `id`) that bleeds enough for a hand (steady or worse, severity ≥ 0.3). */
  private otherBleeder(id: number): boolean {
    const ws = this.model.wounds;
    for (let i = 0; i < ws.length; i++) { const w = ws[i]!; if (w.id !== id && w.severity >= 0.3 && this.pressWorthy(w) && !this.unreachable.has(w.id)) return true; }
    return false;
  }

  /** Seeded value in [0, 1) per wound (config seed, wound id). */
  private vary(id: number): number {
    let h = (Math.imul((this.model.config.seed | 0) + 0x632be5ab, 0x9e3779b1) ^ Math.imul(id + 1, 0x85ebca6b)) >>> 0;
    h = Math.imul(h ^ (h >>> 16), 0x7feb352d) >>> 0; h = Math.imul(h ^ (h >>> 15), 0x846ca68b) >>> 0;
    return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
  }

  /** The second hand on the second-worst bleeding wound (steady or worse, severity ≥ 0.3) while the first hand holds
   *  one wound alone: one hand each instead of one hand flipping between them. */
  private manageSecondHand(): void {
    const m = this.model;
    const r2 = this.r2Layer;
    // its events
    if (r2) {
      const evs = this.character.behaviours.events;
      for (let i = 0; i < evs.length; i++) {
        const e = evs[i]!;
        if (e.layer !== r2.id) continue;
        if (e.type === 'reached') { this.r2Reached = true; this.model.setPressure(this.r2Wound, true, 1); this.handEvent(this.r2Wound, this.r2Hand, 'reached'); }
        else if (e.type === 'lost') { this.r2Reached = false; this.r2Start = m.time - Math.max(0, this.opts.reachTimeout - this.opts.reachLostGrace); this.model.setPressure(this.r2Wound, false); this.handEvent(this.r2Wound, this.r2Hand, 'lost'); }
        else if (e.type === 'unreachable' || e.type === 'assistNeeded') {
          const res = Number((e.data as { residual?: number } | undefined)?.residual ?? 1);
          if (this.r2Reached && res < HELD_OFF_MAX) continue;
          // (out of a person's reach: not tried again until healed)
          if ((e.data as { outOfReach?: boolean } | undefined)?.outOfReach === true) this.unreachable.add(this.r2Wound);
          this.handEvent(this.r2Wound, this.r2Hand, 'unreachable');
          this.r2RetryAt.set(this.r2Wound, m.time + 2 * this.opts.reachRetry);
          this.stopSecond(false);
          return;
        }
      }
      if (r2.status === 'failed' || r2.status === 'stopped') { this.stopSecond(true); return; }
      if (!this.r2Reached && m.time - this.r2Start >= this.opts.reachTimeout) {
        this.handEvent(this.r2Wound, this.r2Hand, 'timeout');
        this.r2RetryAt.set(this.r2Wound, m.time + 2 * this.opts.reachRetry);
        this.stopSecond(false);
        return;
      }
    }
    // who gets the second hand
    const first = this.reachLayer && this.reachReached && this.reachHand !== 'both' ? this.reachResolved : '';
    const other = first === 'left' ? 'right' : first === 'right' ? 'left' : '';
    let best: Wound | null = null, bestScore = 0;
    if (this.opts.twoHands && other !== '' && !this.fallLayer && m.stage < STAGE_UNCONSCIOUS) {
      const k = other === 'left' ? LIMB_ARM_L : LIMB_ARM_R;
      const free = !(other === 'left' ? this.busyL : this.busyR) && m.limb[k]! >= 0.3;
      if (free) {
        const mw = m.wounds;
        for (let i = 0; i < mw.length; i++) {
          const w = mw[i]!;
          if (w.id === this.reachWound || w.limb === k || w.severity < 0.3 || this.unreachable.has(w.id) || m.time < w.time + this.opts.reachDelay) continue;
          if (!this.pressWorthy(w)) continue;
          const ra = this.r2RetryAt.get(w.id);
          if (ra !== undefined && m.time < ra) continue;
          const pc = m.config, raw = w.pressure ? w.bleedRate / (1 - (w.pressureHands >= 2 ? pc.pressureFactor2 : pc.pressureFactor)) : w.bleedRate;
          let score = 1000 * raw + w.severity;
          if (w.id === this.r2Wound && this.r2Layer) score *= SWITCH_RATIO;
          if (score > bestScore) { bestScore = score; best = w; }
        }
      }
    }
    if (!best) { if (this.r2Layer) this.stopSecond(true); return; }
    if (this.r2Layer && this.r2Wound === best.id && this.r2Hand === other) return;
    if (this.r2Layer) this.stopSecond(true);
    const press = (this.options.reachParams as { press?: number } | undefined)?.press ?? 0.6 + this.opts.reachVariation * (this.vary(best.id) - 0.5);
    this.r2Layer = this.character.behaviours.start(armReach, {
      speed: 1.6, ...(this.options.reachParams ?? {}), press, target: 'part', part: best.part, x: best.local[0], y: best.local[1], z: best.local[2], hand: other, trunk: 0,
    } as never, { priority: PRIORITY.upperBody + 5 });
    this.r2Wound = best.id; this.r2Hand = other; this.r2Start = m.time; this.r2Reached = false;
    this.handEvent(best.id, other, 'start');
  }

  private stopSecond(released: boolean): void {
    if (this.r2Layer) { this.r2Layer.stop(0.4); this.model.setPressure(this.r2Wound, false); if (released) this.handEvent(this.r2Wound, this.r2Hand, 'released'); }
    this.r2Layer = null; this.r2Wound = -1; this.r2Reached = false;
  }

  /** A blunt blow to the gut or groin that does not bleed: doubled over, both forearms across the belly, for the clutch
   *  time; then it eases off (the hunch fades on the bruise clock). */
  private manageGut(): void {
    const m = this.model;
    let active = false;
    for (let i = 0; i < m.wounds.length; i++) {
      const w = m.wounds[i]!;
      if ((w.zone !== 'abdomen' && w.zone !== 'pelvis') || this.model.kinds[w.kind].penetrating || this.pressWorthy(w) || w.severity < 0.3) continue;
      let end = this.gutEnd.get(w.id);
      if (end === undefined) {
        if (m.stage >= STAGE_UNCONSCIOUS || this.fallLayer) continue;
        const o = this.opts;
        end = w.time + Math.min(o.clutchMax, Math.max(o.clutchMin, 2 + o.clutchGain * w.severity * (0.5 + 0.5 * m.pain)));
        this.gutEnd.set(w.id, end);
        this.handEvent(w.id, 'both', 'start');
      }
      if (end > m.time) {
        if (m.stage >= STAGE_UNCONSCIOUS || this.fallLayer) { this.gutEnd.set(w.id, m.time); this.handEvent(w.id, 'both', 'released'); continue; }
        active = true;
      } else if (end > m.time - FIXED * 0.5) this.handEvent(w.id, 'both', 'letGo');
    }
    this.gutActive = active;
  }

  /** The fall layer (bodyFall) once the director handed over, else null. */
  get fall(): LayerHandle | null { return this.fallLayer; }
  /** The side the last descent was sent toward (descendSide): the good leg's side, or 'none'. */
  get descentSide(): 'none' | 'left' | 'right' { return this.fallSide; }

  /** Going down. 'falls': half-squat (sink) → startDescent when sinking; startFall at balanceLost or unconsciousness;
   *  strength / consciousness passed on live. 'limp': limp at unconscious / dead (placeholder). */
  private manageCollapse(): void {
    const mode = this.opts.collapse;
    if (mode === 'none') return;
    const m = this.model;
    if (mode === 'limp') { this.manageLimp(); return; }
    const c = this.character;
    if (this.fallLayer && (this.fallLayer.status === 'stopped' || this.fallLayer.status === 'failed')) this.fallLayer = null;
    const consc = m.stage >= STAGE_UNCONSCIOUS ? 0 : m.consciousness, str = m.strength;
    // adopt a fall someone else started (an interrupted get-up): the director then feeds it strength / consciousness
    if (!this.fallLayer) {
      const ls = c.behaviours.layers;
      for (let i = 0; i < ls.length; i++) if (ls[i]!.behaviour === 'bodyFall' && ls[i]!.status === 'running') { this.fallLayer = startFall(c); break; }
    }
    if (!this.fallLayer) {
      let cause = '';
      const evs = c.behaviours.events;
      for (let i = 0; i < evs.length; i++) if (evs[i]!.type === 'balanceLost') { cause = 'balanceLost'; break; }
      if (cause === '' && m.stage >= STAGE_UNCONSCIOUS) cause = 'unconscious';
      if (cause === '' && m.stage >= STAGE_SINKING && this.sinkReady()) cause = 'descent';
      if (cause === '' && this.restoreDown) cause = 'descent'; // restored from a state taken while down: down again
      if (this.opts.legGone) {
        const lg = this.legGoneStep(cause !== '');
        if (cause === '' && lg) cause = 'legGone';
      }
      if (cause !== '') {
        const L = this.fallLimbCaps();
        // limb capabilities (0..1): the fall layer resists motion in an impaired limb in proportion to 1 − cap
        const p = { strength: str, consciousness: consc, capArmL: L[0]!, capArmR: L[1]!, capLegL: L[2]!, capLegR: L[3]! };
        this.fallCaps.set(L);
        // knocked out / killed while standing: startFall with consciousness 0 (fully passive: a loose neck stays loose)
        if (cause === 'descent' || cause === 'legGone') {
          // down over the good leg: legGone's other leg; a bleed-out descent the clearly stronger leg (Δ ≥ 0.1), else straight
          const ll = m.limb[2]!, lr = m.limb[3]!;
          const side = this.restoreDown ? this.fallSide : cause === 'legGone' ? (this.legGoneSide === 2 ? 'right' : 'left') : ll - lr >= 0.1 ? 'left' : lr - ll >= 0.1 ? 'right' : 'none';
          this.fallSide = side;
          this.fallLayer = startDescent(c, { ...p, descendSide: side });
        } else this.fallLayer = startFall(c, p);
        this.fallJointCaps.fill(1);
        this.passJointCaps();
        this.fallCause = cause;
        this.restoreDown = false;
        this.fallStrength = str; this.fallConsc = consc;
        if (this.reachLayer) { const w = this.reachWound; this.stopReach(); this.handEvent(w, this.reachHand, 'released'); }
      }
      return;
    }
    // live: in steps of 0.02 (consciousness 0 exactly: fully passive); limb capabilities likewise (bruises recover).
    // Through startFall again (idempotent on a running bodyFall: passes the params on and cuts any remaining fade-in),
    // the falls owner's call for live updates. Only the group that moved is sent (tone or caps). Only while the fall
    // layer runs: once it has finished (at rest, 'succeeded') startFall would start a new fall.
    if (this.fallLayer.status !== 'running') return;
    if (Math.abs(str - this.fallStrength) >= 0.02 || Math.abs(consc - this.fallConsc) >= 0.02 || (consc === 0 && this.fallConsc !== 0)) {
      this.fallLayer = startFall(c, { strength: str, consciousness: consc });
      this.fallStrength = str; this.fallConsc = consc;
    }
    const L = this.fallLimbCaps(), F = this.fallCaps;
    if (Math.abs(L[0]! - F[0]!) >= 0.02 || Math.abs(L[1]! - F[1]!) >= 0.02 || Math.abs(L[2]! - F[2]!) >= 0.02 || Math.abs(L[3]! - F[3]!) >= 0.02) {
      this.fallLayer = startFall(c, { capArmL: L[0]!, capArmR: L[1]!, capLegL: L[2]!, capLegR: L[3]! });
      F.set(L);
    }
    this.passJointCaps();
  }

  /** Leg looseness gate for the condition layer: 1 while standing, 0 once any bodyFall layer is on the character (the
   *  director's or a host's / scenario's own): bodyFall holds an impaired joint with tone, which a loose joint would zero. */
  private legLooseGate(): number {
    if (!this.opts.looseLegs || this.fallLayer) return 0;
    const ls = this.character.behaviours.layers;
    for (let i = 0; i < ls.length; i++) { const l = ls[i]!; if (l.behaviour === 'bodyFall' && l.status === 'running') return 0; }
    return 1;
  }

  /** The running balance layer (opts.balanceId), else null. A plain loop: find() with an arrow allocates a closure per call. */
  private runningBalance(): LayerHandle | null {
    const ls = this.character.behaviours.layers, id = this.opts.balanceId;
    for (let i = 0; i < ls.length; i++) { const l = ls[i]!; if (l.behaviour === id && l.status === 'running') return l; }
    return null;
  }

  /** The fall layer can take per-joint capabilities (bodyFall.setJointCapability reachable from its handle). */
  private fallPerJoint(): boolean {
    return typeof (this.fallLayer as unknown as { setJointCapability?: unknown } | null)?.setJointCapability === 'function';
  }

  /** Limb capabilities for the fall layer. Per joint available: the standing summary (each joint then gets its own via
   *  setJointCapability; the fall takes min(limb, joint)). Otherwise the limb's weakest joint, so a joint that cannot
   *  drive (a knee shot through) is never driven by the fall: the whole limb is as weak as that joint. */
  private fallLimbCaps(): Float64Array {
    const m = this.model, J = m.joint, out = this.fallCapsNow, per = this.fallPerJoint();
    for (let lb = 0; lb < 4; lb++) {
      const o = 3 * lb;
      out[lb] = per ? m.limb[lb]! : Math.min(m.limb[lb]!, J[o]!, J[o + 1]!, J[o + 2]!);
    }
    return out;
  }

  /** Per-joint capabilities to the fall layer (when it takes them), in steps of 0.02. */
  private passJointCaps(): void {
    if (!this.fallLayer || !this.fallPerJoint()) return;
    const set = (this.fallLayer as unknown as { setJointCapability(j: number, cap: number): void });
    const J = this.model.joint, F = this.fallJointCaps;
    for (let s = 0; s < 12; s++) {
      if (Math.abs(J[s]! - F[s]!) < 0.02) continue;
      const rj = this.slotJoints[s]!;
      for (let i = 0; i < rj.length; i++) set.setJointCapability(rj[i]!, J[s]!);
      F[s] = J[s]!;
    }
  }

  /** A leg that cannot bear weight while standing: start / time / cancel the stagger. True when it is over (go down).
   *  `other`: the body goes down another way this step (balanceLost, unconscious, sinking). */
  private legGoneStep(other: boolean): boolean {
    const m = this.model, L = m.limb, cap = this.opts.legGoneCap;
    const limb = L[2]! < cap && L[2]! <= L[3]! ? 2 : L[3]! < cap ? 3 : -1;
    if (this.legGoneLimb >= 0 && (limb < 0 || other || m.stage >= STAGE_UNCONSCIOUS)) {
      this.events.push({ type: 'legGone', time: m.time, limb: this.legGoneLimb === 2 ? 'legL' : 'legR', phase: 'cancelled', delay: this.legGoneDelay });
      this.legGoneLimb = -1;
      this.liftPending = false;
      this.setLift(0);
      return false;
    }
    if (limb < 0 || other || m.stage >= STAGE_UNCONSCIOUS) return false;
    if (this.legGoneLimb < 0) {
      // standing: the balance layer runs
      let standing = false;
      const ls = this.character.behaviours.layers;
      for (let i = 0; i < ls.length; i++) if (ls[i]!.behaviour === this.opts.balanceId && ls[i]!.status === 'running') { standing = true; break; }
      if (!standing) return false;
      // seeded by the worst wound on that leg
      let wid = 0, worst = -1, imp = 0;
      for (let i = 0; i < m.wounds.length; i++) { const w = m.wounds[i]!; if (w.limb === limb) { if (w.severity > worst) { worst = w.severity; wid = w.id; } if (w.impulse > imp) imp = w.impulse; } }
      const o = this.opts, lift = o.legGoneLift && HAS_LIFT_LEG && imp <= o.legGoneLiftMaxImpulse;
      this.legGoneLimb = limb;
      this.legGoneDelay = o.legGoneDelayMin + (o.legGoneDelayMax - o.legGoneDelayMin) * this.vary(wid + 7919);
      // with the lift: wait for the transient (a lift commanded at the hit fails single support on a 12-15 N·s hit)
      this.legGoneEnd = m.time + (lift ? Math.max(this.legGoneDelay, o.legGoneLiftWait) : this.legGoneDelay);
      this.liftPending = lift; this.quietOn = false; this.cpHave = false; this.legGoneWid = wid;
      this.events.push({ type: 'legGone', time: m.time, limb: limb === 2 ? 'legL' : 'legR', phase: 'stagger', delay: this.legGoneDelay });
      return false;
    }
    if (this.liftPending && m.time < this.legGoneEnd) {
      // quiet: both feet down, horizontal COM speed under legGoneLiftQuietSpeed, for legGoneLiftQuietTime
      // and the capture point nearly still (at the turn of a sway the COM speed passes through 0, the capture point does not)
      const s = this.character.sensors, vx = s.comVel[0]!, vz = s.comVel[2]!, q = this.opts.legGoneLiftQuietSpeed;
      const cx = s.capturePoint[0]!, cz = s.capturePoint[2]!, dtc = m.time - this.cpT, qc = this.opts.legGoneLiftQuietCp * dtc;
      const cpStill = this.cpHave && dtc > 0 && (cx - this.cpX) * (cx - this.cpX) + (cz - this.cpZ) * (cz - this.cpZ) < qc * qc;
      this.cpHave = true; this.cpX = cx; this.cpZ = cz; this.cpT = m.time;
      if (cpStill && s.footL.contact && s.footR.contact && vx * vx + vz * vz < q * q) {
        if (!this.quietOn) { this.quietOn = true; this.quietFrom = m.time; }
      } else this.quietOn = false;
      if (this.quietOn && m.time - this.quietFrom >= this.opts.legGoneLiftQuietTime - 1e-9) {
        const o = this.opts, gl = this.legGoneLimb;
        const hold = o.legGoneLiftDelayMin + (o.legGoneLiftDelayMax - o.legGoneLiftDelayMin) * this.vary(this.legGoneWid + 104729);
        this.liftPending = false;
        this.legGoneEnd = m.time + hold;
        this.setLift(gl === 2 ? 1 : 2);
        this.events.push({ type: 'legGone', time: m.time, limb: gl === 2 ? 'legL' : 'legR', phase: 'lift', delay: hold });
        return false;
      }
    }
    if (m.time < this.legGoneEnd) return false;
    this.liftPending = false;
    this.events.push({ type: 'legGone', time: m.time, limb: this.legGoneLimb === 2 ? 'legL' : 'legR', phase: 'descent', delay: this.legGoneDelay });
    this.legGoneSide = this.legGoneLimb;
    this.legGoneLimb = -1;
    this.setLift(0); // the foot goes down before the descent (the staged descent waits for the body at rest over both feet)
    return true;
  }

  /** bodyBalanceB liftLeg (0 none, 1 left, 2 right): on change, or again on a new balance layer while lifted. */
  private setLift(v: number): void {
    if (!HAS_LIFT_LEG || (v === 0 && this.liftCmd === 0)) return;
    const ls = this.character.behaviours.layers;
    let bal: LayerHandle | null = null;
    for (let i = 0; i < ls.length; i++) if (ls[i]!.behaviour === this.opts.balanceId && ls[i]!.status === 'running') { bal = ls[i]!; break; }
    if (!bal?.setParams) { this.liftCmd = 0; this.state.S[S_LIFT_L] = 0; this.state.S[S_LIFT_R] = 0; return; }
    if (v === this.liftCmd && bal.id === this.liftLayer) return;
    bal.setParams({ liftLeg: v } as never);
    this.liftCmd = v; this.liftLayer = bal.id;
    this.state.S[S_LIFT_L] = v === 1 ? 1 : 0; this.state.S[S_LIFT_R] = v === 2 ? 1 : 0; this.state.S[S_LIFT_LOOSE] = this.opts.legGoneLiftLoose;
  }

  /** Sink has had time to reach 1 (the balance applies it at ≤ BAL_SINK_RATE / s), or the balance has no sink. */
  private sinkReady(): boolean {
    if (!this.opts.sinkCrouch || !HAS_SINK) return true;
    return !Number.isNaN(this.sinkFullAt) && this.model.time - this.sinkFullAt >= SINK_SETTLE;
  }

  /** Placeholder collapse: limp at unconscious / dead; tone back after a knockout. */
  private manageLimp(): void {
    if (!this.opts.limpWhenUnconscious) return;
    const m = this.model;
    if (m.stage >= STAGE_UNCONSCIOUS) {
      const dead = m.stage === STAGE_DEAD;
      if (!this.limpLayer || (dead && !this.limpDead)) {
        this.limpLayer?.stop(0);
        this.limpLayer = this.character.behaviours.start(limp, { rampTime: dead ? 0.3 : 0.6, curve: 'smooth' }, { priority: PRIORITY.override, fadeIn: 0 });
        this.limpDead = dead;
      }
    } else if (this.limpLayer) {
      this.limpLayer.stop(1.0);
      this.limpLayer = null;
      this.limpDead = false;
    }
  }

  /** Spare injured legs through the balance layer (favourLeft / favourRight; it glides to the value at 0.5 / s).
   *  Commanded in steps of 0.05, only on change; off (0) once unconscious (the collapse owns the legs). */
  private manageFavour(): void {
    if (!this.opts.legFavour) return;
    const m = this.model, on = m.stage < STAGE_UNCONSCIOUS;
    // (inline, no closure: a per-call closure and its double results allocated ~400 B / step)
    const fMax = this.opts.favourMax, fGain = this.opts.favourGain;
    let fl = on ? Math.round(20 * Math.min(fMax, fGain * (1 - m.limb[2]!))) / 20 : 0;
    let fr = on ? Math.round(20 * Math.min(fMax, fGain * (1 - m.limb[3]!))) / 20 : 0;
    // a wound below the knee that a hand will go to: no favour on that leg. The reach bends the body over it (armReach's
    // leg assist); with the weight shifted off it too the stance is lost (measured: 15 N·s shin hit, favour 0.6:
    // notCapturable 10/10; without favour 10/10 stand, see p4-zone-shin-front).
    if (this.legGoneLimb >= 0) {
      // a leg gone: all the weight on the good leg (no reach now, so the below-knee rule does not apply)
      if (this.legGoneLimb === 2) { fl = this.opts.favourMax; fr = 0; } else { fr = this.opts.favourMax; fl = 0; }
    } else if (this.opts.reach) {
      const ws = m.wounds;
      for (let i = 0; i < ws.length; i++) {
        const w = ws[i]!;
        if (!(w.zone === 'knee' || w.zone === 'shin' || w.zone === 'foot') || w.severity < this.opts.reachMinSeverity || this.unreachable.has(w.id)) continue;
        if (w.side > 0) fl = 0; else if (w.side < 0) fr = 0;
      }
    }
    // the walking controller: the same strength and favour, once per step (no allocation: one reused object)
    if (this.loco) {
      const k = this.locoCond;
      k.strength = m.strength; k.favourLeft = fl; k.favourRight = fr; k.holding = this.reachWound >= 0;
      this.loco.setCondition(k);
      this.loco.setLegs?.(on ? m.limb[2]! : 1, on ? m.limb[3]! : 1);
    }
    if (fl === this.favourCmdL && fr === this.favourCmdR) return;
    const bal = this.runningBalance();
    if (!bal?.setParams) return;
    bal.setParams({ favourLeft: fl, favourRight: fr } as never);
    this.favourCmdL = fl; this.favourCmdR = fr;
  }

  /** Balance give-ups for a wounded character: staggerFatigue and hipsLow while any wound is open (scaled with pain and
   *  blood loss with woundedFatigue 'scaled'), the healthy values once healed. In whole 0.01 steps, only on change or
   *  when the balance layer is a new one. Nothing until the first wound (a healthy character keeps the host's values). */
  private manageBalanceGuard(): void {
    const o = this.opts;
    if (!o.woundedBalance || (!HAS_STAGGER_FATIGUE && !HAS_HIPS_LOW) || this.fallLayer) return;
    const m = this.model, wounded = m.wounds.length > 0;
    const fc = this.fatigueCmd;
    if (!wounded && fc !== fc) return; // (NaN: hands off; not Number.isNaN, whose call boxed the double each step)
    let bal: LayerHandle | null = null;
    const ls = this.character.behaviours.layers;
    for (let i = 0; i < ls.length; i++) if (ls[i]!.behaviour === o.balanceId && ls[i]!.status === 'running') { bal = ls[i]!; break; }
    if (!bal?.setParams) return;
    let fat = o.healthyStaggerFatigue, hips = o.healthyHipsLow;
    if (wounded) {
      const k = o.woundedFatigue === 'scaled' ? Math.min(2, 0.5 + m.pain + 2 * (m.bloodLost / m.config.bloodVolume)) : 1;
      fat = Math.min(1, Math.round(100 * o.woundedStaggerFatigue * k) / 100);
      // sinking: the director lowers the hips on purpose (sink 1) and the descent follows at sinkReady; a hipsLow give-up
      // there would turn the planned descent into a balanceLost fall (p4-walk-bleed-thigh seed 6 lost it one step early)
      hips = m.stage >= STAGE_SINKING ? 0 : o.woundedHipsLow;
    }
    if (fat === this.fatigueCmd && hips === this.hipsLowCmd && bal.id === this.balGuardLayer) return;
    if (HAS_STAGGER_FATIGUE && HAS_HIPS_LOW) bal.setParams({ staggerFatigue: fat, hipsLow: hips } as never);
    else if (HAS_STAGGER_FATIGUE) bal.setParams({ staggerFatigue: fat } as never);
    else bal.setParams({ hipsLow: hips } as never);
    this.fatigueCmd = fat; this.hipsLowCmd = hips; this.balGuardLayer = bal.id;
    if (!wounded) { this.fatigueCmd = Number.NaN; this.hipsLowCmd = Number.NaN; } // healed: back to the host's, hands off
  }

  /** Weakening: the balance layer's `sink` ramps with blood loss to SINK_WEAK at the sinking threshold, then 1 (whole
   *  0.05 steps, only on change). A balance without `sink`: kneeBend from baseKneeBend to sinkKneeBend instead. */
  private manageCrouch(): void {
    if (!this.opts.sinkCrouch || this.fallLayer) return;
    const m = this.model, c = m.config;
    const kc = this.kneeCmd;
    if (m.stage < 2 && this.sinkCmd === 0 && kc !== kc) return; // (kc NaN: never set; see manageBalanceGuard)
    const bal = this.runningBalance();
    if (!bal?.setParams) return;
    const loss = m.bloodLost / c.bloodVolume; // (m.bloodLoss written out: the getter's double was boxed)
    const u = clamp01((loss - c.weakLoss) / (c.sinkLoss - c.weakLoss));
    if (HAS_SINK) {
      const want = m.stage >= STAGE_SINKING && m.stage < STAGE_UNCONSCIOUS ? 1 : m.stage >= 2 ? Math.round(20 * SINK_WEAK * u) / 20 : 0;
      if (want === this.sinkCmd) return;
      bal.setParams({ sink: want } as never);
      // time from the last command to full sink at the balance's rate
      if (want === 1) this.sinkFullAt = m.time + (1 - this.sinkCmd) / BAL_SINK_RATE; else this.sinkFullAt = Number.NaN;
      this.sinkCmd = want;
      return;
    }
    const w2 = clamp01((loss - c.weakLoss) / (c.downedLoss - c.weakLoss));
    const want = Math.round(this.opts.baseKneeBend + (this.opts.sinkKneeBend - this.opts.baseKneeBend) * (m.stage >= STAGE_SINKING ? w2 : 0.5 * w2));
    if (want === this.kneeCmd) return;
    bal.setParams({ kneeBend: want } as never);
    this.kneeCmd = want;
    if (m.stage >= STAGE_SINKING && Number.isNaN(this.sinkFullAt)) this.sinkFullAt = m.time;
  }

}
