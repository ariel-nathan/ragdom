/**
 * AnimatedLocomotion: animation-driven walking with a physical take-over.
 *
 *   const anim = new AnimatedLocomotion(world, character);      // nothing changes yet (off)
 *   anim.enable();                                               // blend into animation from the standing body
 *   loop:
 *     anim.setVelocity(vx, vz); anim.setFacing(NaN);             // or anim.setCommand(speed, turnRate)
 *     world.step();
 *     anim.update();                                             // after the step: triggers, next kinematic targets
 *     for (const e of anim.events) ...                           // takeover / flinch / animated / fallen
 *
 * Modes:
 *  - 'off': nothing is touched (the simulation is exactly that of a world without this object).
 *  - 'animated': every part is KINEMATIC and moved with moveKinematic to the pose solver's targets (animPose.ts) from the
 *    pose source (default: the built-in animatedGait.ts; a host passes its own GaitPoseSource). Exact: the body is where
 *    the animation says, to float precision. The parts stay in the physics world: rays and shots hit them, dynamic
 *    bodies are pushed by them (with infinite mass), and with the backend's setKinematicContacts the world's contacts
 *    with static ground and walls are reported (never solved), so the sensors see the feet on the ground.
 *  - 'physical': every part dynamic, bodyBalanceB started warm (no settling window, a step planned at once), so the
 *    existing balance / reaction / fall / injury behaviours run as on a standing character.
 *  - 'blending': kinematic, pose-space blend from the measured body to the animation (returnBlend s), feet planted.
 *  - 'fallen': physical and given up (balanceLost → startFall, or a fall / limp layer someone else started). Stays
 *    there until the host calls resumeAnimation() (e.g. after a get-up).
 *  - 'clip': kinematic like 'animated', but the part targets come from a KinematicClipProvider the host passed to
 *    playClip() (the get-up: getup/animatedGetUp.ts) instead of the gait solver. Same take-over triggers (walkable ground
 *    under any part is not a wall here: the body lies on it), same flinch (the provider applies the additive layer). A
 *    take-over before the provider reports `standing` hands the body to the fall behaviour (startFall, 'fallen'); after,
 *    to the balancer. At the clip's end: 'animate' blends into the gait (as resumeAnimation), 'physics' hands the
 *    standing body to bodyBalanceB (warm, a 'takeover' event with reason 'handover').
 *
 * Take-over triggers (animated / blending → physical, all in the same step, with per-part velocities):
 *  - an impulse on a part (Character.applyImpulse, which this object wraps while it exists) at or above the part's
 *    threshold (AnimParams takeoverImpulse × region scale, or partImpulse[name]); smaller ones give an additive flinch;
 *  - a dynamic body (prop, physical character) hitting a part with an estimated impulse m_other · closing speed above
 *    contactImpulse (the share contactShare of it is applied to the body at the switch); a contact closing slower than
 *    bumpSpeed is not a hit (default 0: every contact counts);
 *  - a part penetrating a static / kinematic body by more than wallDepth, foot-on-walkable-ground excepted (a wall);
 *  - another animated character's body (its kinematic shadow), by the policy `shadowContacts` (see below);
 *  - a foot touching down with no ground within stepDownMax (a ledge), or ground under a planted foot steeper than
 *    maxSlope;
 *  - a fall or limp layer started by someone else, a condition strength below stopStrength, or the host (takeOver()).
 * Part velocities at the switch: from the last two animation poses (the pose before and the pose the body is in now: the
 * kinematic velocity of the last step), linear relative to the pelvis capped at maxRelSpeed, angular capped at
 * maxAngSpeed. The switch itself changes no velocity (before the caps).
 *
 * Reactions while moving ('animated' mode: walking / running; docs/MOVING-REACTIONS-NOTES.md):
 *  - Hits are graded by impulse and region (params gradeLight / gradeHeavy, measured on the physical body): light → the
 *    additive flinch; medium → a stagger layered on the animation (moveReact.ts: the hit's momentum moves the root, the
 *    trunk bends and twists by the hit's moment, a head hit snaps the neck and slows, a leg hit buckles that leg in its
 *    next stance; then back to the commanded speed); heavy → the take-over above. Seeded (options.seed): two identical
 *    hits do not give identical reactions.
 *  - A wound the hand goes to (an armReach layer, e.g. the InjuryDirector's) does not take the body over: the reaching
 *    arm's joints follow armReach's own joint pose (the muscles' last control frame), eased in and out over armReturn,
 *    while the legs and the other arm stay on the animation. Kinematic like the rest of the body: a muscle-driven
 *    (dynamic) arm was tried and lags the moving wound (a swinging thigh: reached, then held 2-5 % of the time).
 *  - A wounded leg (setCondition favour, setLegs) limps: shorter stance on it, a pelvis dip, a speed cap (a
 *    severe one cannot run). A leg below legGoneCap hands the body to physics.
 *  - Bleeding out (setCondition strength): the speed cap falls, staggers come at a rising rate, and below stopStrength
 *    the existing take-over ('weak') hands the body to the balance and the injury director's slow collapse.
 *
 * Contacts between characters (docs/EXTERNAL-POSE-NOTES.md, measured there): the backend cannot switch collision off
 * between two characters (each character is its own collision group), so the shadows still touch; what this object
 * controls is whether a touch hands a body to physics.
 *  - `shadowContacts` (option, live property), for a contact with another character's kinematic shadow:
 *    'pair' (default): a FIRST touch between the two (they were not touching the step before) while their pelvises
 *    close at shadowBumpSpeed or more hands BOTH bodies to physics in the same step (reason 'shadow'), so neither is
 *    shoved by the other's infinite mass; slower touches and overlaps that persist are ignored (two walkers brushing
 *    past or bumping: the host's own avoidance keeps them apart).
 *    'wall': the old rule (a part more than wallDepth inside another shadow hands this body over like a wall; the other
 *    stays kinematic and shoves it). 'ignore': never.
 *  - `AnimatedLocomotion.ignoreContacts(world, a, b)`: contacts between characters a and b never hand either over, in
 *    any mode of either (a host that keeps two characters apart itself, a rider and a mount, a carried body).
 *
 * External pose (externalPose.ts): a source with plantFeet false puts the solver in follow mode (the body is the
 * source's pose, animPose.ts); a source's takeDiscontinuity() places the bodies at the new pose (setBodyPose) instead of
 * moving them there, and shifts the solver's planted feet with the root.
 *
 * Allocation: none per step in 'animated' (events and mode switches allocate a little).
 */
import { hypot2 } from '../../../../core/math.js';
import type { Vec3 } from '../../../../core/types.js';
import { FIXED_DT, STATE_STRIDE } from '../../../../core/types.js';
import type { Character, World } from '../../../../world/types.js';
import type { LayerHandle } from '../../../types.js';
import { PRIORITY } from '../../../types.js';
import { defineBehaviour } from '../../../params.js';
import { bodyBalanceB } from '../../balance2/index.js';
import { startFall } from '../../falls/index.js';
import { createGaitSample, type GaitPoseSource, type GaitSample } from '../gaitSource.js';
import { createAnimatedGait } from './animatedGait.js';
import { AnimPoseSolver } from './animPose.js';
import { ANIM_PARAMS, type AnimParams } from './params.js';
import { MoveReactions, ZONE_ARM, ZONE_HEAD, ZONE_LEG_L, ZONE_LEG_R, ZONE_TRUNK, type MoveReactParams } from './moveReact.js';
import { slerpInto } from '../../../quat.js';
import { clampJointToLimits } from '../../../pose.js';
import type { PoseArray } from '../../../../rig/types.js';
import { partPointToWorld } from '../../../bodyFrame.js';
import { handContactPoint } from '../../../ik/arm.js';

export type AnimMode = 'off' | 'animated' | 'blending' | 'physical' | 'fallen' | 'clip';
export type TakeoverReason = 'impulse' | 'contact' | 'wall' | 'ledge' | 'slope' | 'host' | 'fall' | 'weak' | 'handover' | 'wound' | 'shadow';
/** What a contact with another animated character's kinematic shadow does (AnimatedLocomotion.shadowContacts). */
export type ShadowContactPolicy = 'pair' | 'wall' | 'ignore';

export type AnimEvent =
  | { type: 'takeover'; reason: TakeoverReason; part: string; time: number;
      /** Largest per-part position change at the switch (m; 0: the bodies are not moved). */
      posJump: number;
      /** Largest |v_set − v_anim| over the parts (m/s): what the velocity caps removed. */
      velClamp: number;
      /** Pelvis speed handed over (m/s). */
      pelvisSpeed: number }
  | { type: 'flinch'; part: string; impulse: number; time: number }
  /** A medium hit while walking: a stagger over the animation (a 'flinch' event comes with it). grade 0..1 in the band. */
  | { type: 'stagger'; part: string; impulse: number; grade: number; time: number }
  | { type: 'blendStart'; time: number }
  | { type: 'animated'; time: number }
  | { type: 'fallen'; reason: string; time: number }
  | { type: 'balanceRecovered'; time: number }
  | { type: 'clipStart'; name: string; time: number }
  | { type: 'clipEnd'; name: string; time: number };

/**
 * A kinematic motion played by AnimatedLocomotion.playClip (the get-up player is one). Per step it gives the world
 * targets of every part (7 floats per part: position, rotation xyzw) and the joint pose the muscles hold (4 floats per
 * joint), so that a take-over leaves the body on muscles that already want this pose.
 */
export interface KinematicClipProvider {
  readonly name: string;
  /** Called by playClip with the measured part states (STATE_STRIDE per part) of the body it starts from. */
  begin(states: Float32Array): void;
  /** Advance by dt and fill targets / pose. False once finished (the targets are then the final pose). */
  step(dt: number): boolean;
  readonly targets: Float64Array;
  readonly pose: Float32Array;
  /** True once the body stands on its feet: a take-over then goes to the balancer, before it to the fall behaviour. */
  readonly standing: boolean;
  /** Set by AnimatedLocomotion: the additive (flinch) layer, to apply to `pose` before computing the targets. */
  additive: ((pose: Float32Array) => void) | null;
}

export interface AnimatedLocomotionOptions {
  /** Pose source; default the built-in createAnimatedGait(rig). */
  readonly source?: GaitPoseSource;
  readonly params?: Partial<AnimParams>;
  /** balanceLost of the physical balance → startFall (default true). */
  readonly handleFalls?: boolean;
  /** Blend back to animation by itself once the balance stands quietly (default true). */
  readonly autoReturn?: boolean;
  /** Below this condition strength the body is handed to physics and not returned (default 0.45). */
  readonly stopStrength?: number;
  /** Params for every bodyBalanceB this object starts (merged under the saved params of a balance it stopped). */
  readonly balanceParams?: Record<string, unknown>;
  /** Seed of the reactions' variation (default 1): give each character its own. */
  readonly seed?: number;
  /** Params of the reactions while moving (moveReact.ts MOVE_REACT_PARAMS). */
  readonly moveReact?: Partial<MoveReactParams>;
  /** Contacts with another animated character's shadow (see the header). Default 'pair'. */
  readonly shadowContacts?: ShadowContactPolicy;
}

/** Grade of the last hit while animated ('light' | 'medium' | 'heavy'), for a host's readout. */
export interface AnimHitGrade { grade: '' | 'light' | 'medium' | 'heavy'; part: string; impulse: number; time: number }

const ANIM_LAYER_ID = 'animPose';
const FALL_LAYERS: readonly string[] = ['bodyFall', 'limp'];
/** Kinematic bodies of every animated character, per world (contacts with them are treated as static). Per world: body
 *  ids are small integers that every world reuses, so one set for all worlds made a body of another (or a disposed) world
 *  count as an animated shadow here. */
const kinematicByWorld = new WeakMap<World, Set<number>>();
function kinematicSetOf(world: World): Set<number> {
  let s = kinematicByWorld.get(world);
  if (s === undefined) { s = new Set<number>(); kinematicByWorld.set(world, s); }
  return s;
}
/** Per world: the AnimatedLocomotion owning each character body (a 'pair' shadow contact takes the other over too). */
const ownerByWorld = new WeakMap<World, Map<number, AnimatedLocomotion>>();
/** Per world: character id pairs whose contacts never hand a body over (key: lo · 2^20 + hi). */
const ignoredByWorld = new WeakMap<World, Set<number>>();
const pairKey = (a: number, b: number): number => (a < b ? a * 1048576 + b : b * 1048576 + a);
/** A gait without a flight phase for this long (s) is a walk: the limp's uneven clock applies (see advance). */
const LIMP_WALK_TIME = 0.5;
const PS = 7;
const SPECULATIVE = 0.001;

export class AnimatedLocomotion {
  readonly character: Character;
  readonly source: GaitPoseSource;
  readonly solver: AnimPoseSolver;
  readonly params: AnimParams;
  /** Events of the last update() (impulse take-overs / flinches between updates included). */
  readonly events: AnimEvent[] = [];
  /** Pelvis target position / velocity of the last step (m, m/s) and the time in the current mode (s). */
  readonly pelvis = new Float64Array(6);
  private _mode: AnimMode = 'off';
  private modeT = 0;
  private readonly world: World;
  /** This world's set of animated (kinematic) character bodies. */
  private readonly kinematicBodies: Set<number>;
  private readonly owners: Map<number, AnimatedLocomotion>;
  /** Policy for contacts with another character's kinematic shadow (header). Live. */
  shadowContacts: ShadowContactPolicy;
  /** Other characters' ids this one touched (non-speculative) in the last checked step / this step ('pair'). */
  private touchPrev = new Set<number>();
  private touchNow = new Set<number>();
  private readonly otherChar = new Map<number, number>();
  private readonly sample: GaitSample;
  private readonly states: Float32Array;
  private readonly bodyPart = new Map<number, number>();
  private readonly origImpulse: Character['applyImpulse'];
  private readonly queued: AnimEvent[] = [];
  private animLayer: LayerHandle | null = null;
  private balLayer: LayerHandle | null = null;
  private balParams: Record<string, unknown>;
  private readonly handleFalls: boolean;
  private readonly autoReturn: boolean;
  private holding = false;
  private readonly stopStrength: number;
  private strength = 1;
  private favour = Float64Array.of(0, 0);
  private clock = 0;
  // command: [speed, turnRate] direct, or world velocity + facing
  private readonly cmd = Float64Array.of(0, 0, 0, Number.NaN);
  private cmdDirect = false;
  private direct = Float64Array.of(0, 0);
  // physical-mode bookkeeping
  private recoveredAt = -1;
  private quietT = 0;
  private balStepInFlight = false;
  // body roles (static / dynamic mass), rebuilt when the world's bodies change
  private rolesVersion = -1;
  private readonly otherMass = new Map<number, number>();
  // flinch
  private readonly flinchW: Float64Array;
  private readonly flinchV = new Float64Array(3);
  private flinchT0 = -1;
  private readonly qa = new Float64Array(4);
  private readonly pos: [number, number, number] = [0, 0, 0];
  private readonly rot: [number, number, number, number] = [0, 0, 0, 1];
  private readonly lin: [number, number, number] = [0, 0, 0];
  private readonly ang: [number, number, number] = [0, 0, 0];
  private readonly jv: [number, number, number] = [0, 0, 0];
  private readonly jp: [number, number, number] = [0, 0, 0];
  private readonly jT = { trunk: [] as number[], head: [] as number[], armL: [] as number[], armR: [] as number[] };
  private disposed = false;
  private clipProv: KinematicClipProvider | null = null;
  private clipAfter: 'animate' | 'physics' = 'animate';
  // ---- reactions while moving ----
  /** Stagger / limp / bleed-out layer (moveReact.ts). */
  readonly react: MoveReactions;
  /** The last graded hit while animated. */
  readonly lastHit: AnimHitGrade = { grade: '', part: '', impulse: 0, time: -1 };
  /** Leg capabilities from the condition (left, right; 1 = sound). */
  private readonly legCap = Float64Array.of(1, 1);
  private readonly reactTrunkJ: Int32Array;
  private readonly reactTrunkW: Float32Array;
  private readonly reactTwistW: Float32Array;
  private readonly reactHeadJ: Int32Array;
  private readonly reactHeadW: Float32Array;
  /** Flinch variation of the current flinch (gain, time factor), seeded per hit. */
  private flinchTimeK = 1;
  // ---- the arm on a wound: armReach's arm pose over the animation ----
  /** Per arm (left, right): following armReach's joint pose (1), and the follow weight (0..1, eased over armReturn). */
  readonly armFollow = new Uint8Array(2);
  private readonly armFollowW = new Float64Array(2);
  /** Time since the gait last had no foot planted (s). */
  private sinceFlight = 0;
  /** armReach layers whose press this object set to 0 while walking, and their press. */
  private readonly pressSaved = new Map<LayerHandle, number>();
  /** 'auto' reach layers: layer id → the hand that reached (1 left, 2 right). */
  private readonly reachHand = new Map<number, number>();
  private readonly tq = new Float64Array(12);
  private readonly armP = new Float64Array(3);
  private readonly armQ = new Float64Array(3);

  constructor(world: World, character: Character, options: AnimatedLocomotionOptions = {}) {
    this.world = world;
    this.kinematicBodies = kinematicSetOf(world);
    let own = ownerByWorld.get(world);
    if (own === undefined) { own = new Map(); ownerByWorld.set(world, own); }
    this.owners = own;
    for (let i = 0; i < character.bodies.length; i++) own.set(character.bodies[i]!, this);
    this.shadowContacts = options.shadowContacts ?? 'pair';
    this.character = character;
    const rig = character.rig;
    this.params = { ...ANIM_PARAMS, ...(options.params ?? {}) };
    this.source = options.source ?? createAnimatedGait(rig);
    this.sample = createGaitSample(rig);
    this.solver = new AnimPoseSolver(rig, world, this.params);
    this.solver.follow = this.source.plantFeet === false;
    this.states = new Float32Array(STATE_STRIDE * rig.partCount);
    for (let i = 0; i < character.bodies.length; i++) this.bodyPart.set(character.bodies[i]!, i);
    this.handleFalls = options.handleFalls ?? true;
    this.autoReturn = options.autoReturn ?? true;
    this.stopStrength = options.stopStrength ?? 0.45;
    this.balParams = { ...(options.balanceParams ?? {}) };
    this.flinchW = new Float64Array(rig.jointCount);
    const j = (n: string): number => rig.jointIndex(n);
    // flinch profiles: [joint, weight] pairs
    const pairs = (...a: [string, number][]): number[] => a.flatMap(([n, w]) => (j(n) >= 0 ? [j(n), w] : []));
    this.jT.trunk = pairs(['lumbar', 0.4], ['thoracic', 0.4], ['neck', 0.15], ['head', 0.05]);
    this.jT.head = pairs(['thoracic', 0.2], ['neck', 0.5], ['head', 0.5]);
    this.jT.armL = pairs(['shoulder_l', 1], ['clavicle_l', 0.3], ['thoracic', 0.15]);
    this.jT.armR = pairs(['shoulder_r', 1], ['clavicle_r', 0.3], ['thoracic', 0.15]);
    this.react = new MoveReactions(options.seed ?? 1, options.moveReact ?? {});
    const jw = (a: [string, number, number][]): { j: Int32Array; w: Float32Array; t: Float32Array } => {
      const ok = a.filter(([n]) => j(n) >= 0);
      return { j: Int32Array.from(ok.map(([n]) => j(n))), w: Float32Array.from(ok.map(([, w]) => w)), t: Float32Array.from(ok.map(([, , t]) => t)) };
    };
    // trunk: bend share, twist share (the neck turns a little back: the gaze stays nearer the path)
    const tr = jw([['lumbar', 0.45, 0.4], ['thoracic', 0.45, 0.6], ['neck', 0.1, -0.25]]);
    this.reactTrunkJ = tr.j; this.reactTrunkW = tr.w; this.reactTwistW = tr.t;
    const hd = jw([['neck', 0.5, 0], ['head', 0.5, 0]]);
    this.reactHeadJ = hd.j; this.reactHeadW = hd.w;
    this.solver.additive = (pose, qh) => {
      this.applyFlinch(pose, qh);
      if (this._mode === 'animated') {
        this.react.applyAdditive(pose, this.reactTrunkJ, this.reactTrunkW, this.reactTwistW, this.reactHeadJ, this.reactHeadW);
        this.applyArmFollow(pose);
      } else { this.armFollowW[0] = 0; this.armFollowW[1] = 0; }
    };
    // wrap applyImpulse on the instance (restored by dispose)
    this.origImpulse = character.applyImpulse;
    const self = this;
    (character as { applyImpulse: Character['applyImpulse'] }).applyImpulse = function (part, impulse, point) {
      self.onImpulse(part, impulse, point);
    };
  }

  get mode(): AnimMode { return this._mode; }
  /** Seconds in the current mode. */
  get modeTime(): number { return this.modeT; }
  /** Animation heading (rad, 0 = +Z). */
  get heading(): number { return this.solver.root[2]!; }
  /** Speed cap of the last animated step (m/s): strength and limp (the stagger's dip not included). */
  speedCap = Infinity;

  setParams(p: Partial<AnimParams>): void { Object.assign(this.params, p); }

  /**
   * Contacts between characters a and b never hand either of them to physics (any AnimatedLocomotion of this world, any
   * mode); `ignore` false restores the policy. The contacts themselves still happen: kinematic shadows push dynamic
   * bodies, two dynamic bodies collide (the backend has no collision filter between two characters).
   */
  static ignoreContacts(world: World, a: Character, b: Character, ignore = true): void {
    let s = ignoredByWorld.get(world);
    if (s === undefined) { s = new Set(); ignoredByWorld.set(world, s); }
    if (ignore) s.add(pairKey(a.id, b.id)); else s.delete(pairKey(a.id, b.id));
  }

  /** Desired horizontal velocity (world, m/s). The animation turns toward it (or toward setFacing) and walks forward. */
  setVelocity(vx: number, vz: number): void { this.cmd[0] = vx; this.cmd[1] = vz; this.cmdDirect = false; }
  /** Desired heading (rad); NaN = the direction of travel. */
  setFacing(heading: number): void { this.cmd[3] = heading; this.cmdDirect = false; }
  /** Direct root-motion command: forward speed (m/s) and turn rate (rad/s, + toward +X). */
  setCommand(speed: number, turnRate: number): void { this.direct[0] = speed; this.direct[1] = turnRate; this.cmdDirect = true; }

  /** Injury / health condition (InjuryLocomotionHandle). Strength caps the speed; below stopStrength → physics. */
  setCondition(c: { strength?: number; favourLeft?: number; favourRight?: number; holding?: boolean }): void {
    if (c.holding !== undefined) this.holding = c.holding;
    if (c.strength !== undefined) this.strength = Math.max(0, Math.min(1, c.strength));
    if (c.favourLeft !== undefined) this.favour[0] = c.favourLeft;
    if (c.favourRight !== undefined) this.favour[1] = c.favourRight;
  }

  /** The legs' capabilities (InjuryLocomotionHandle.setLegs; 0..1, 1 = sound): a weak leg limps, one below legGoneCap
   *  cannot carry the walk. */
  setLegs(left: number, right: number): void {
    this.legCap[0] = left; this.legCap[1] = right;
  }

  /** Enter animation from the current (physical, standing) body: a pose blend of `blend` s (default returnBlend). */
  enable(blend = this.params.returnBlend): void {
    if (this._mode === 'animated' || this._mode === 'blending') return;
    // a balance layer the host runs is stopped (its params kept for the take-over)
    for (const l of this.character.behaviours.layers) {
      if (l.status === 'running' && l.behaviour === bodyBalanceB.id) { this.saveBalanceParams(l); l.stop(0); }
    }
    this.startBlend(blend);
  }

  /** Hand the body to physics now (host request). */
  takeOver(reason: TakeoverReason = 'host'): void {
    if (this._mode === 'animated' || this._mode === 'blending' || this._mode === 'clip') this.switchToPhysics(reason, this.character.rig.pelvis, true);
  }

  /** InjuryLocomotionHandle: a wound the hand will go to. Walking ('animated', 'blending'): nothing here, the reaching
   *  arm becomes dynamic over the animation when the reach starts (updateArms). A clip (get-up): physics takes the body. */
  onWound(): void { if (this._mode === 'clip') this.takeOver('wound'); }

  /** Back to animation from a standing physical body (after a get-up, or any time the host knows it stands). */
  resumeAnimation(blend = this.params.returnBlend): void {
    if (this._mode === 'physical' || this._mode === 'fallen' || this._mode === 'off') {
      this.stopBalance();
      this.startBlend(blend);
    }
  }

  /**
   * Play a kinematic clip from wherever the body is (lying, kneeling, standing): every part kinematic, the balance and
   * fall / limp layers stopped, the provider started from the measured states. At its end: 'animate' → blend into the
   * gait (animated mode), 'physics' → bodyBalanceB (physical mode). See the class comment for take-overs.
   */
  playClip(provider: KinematicClipProvider, after: 'animate' | 'physics' = 'animate'): void {
    const c = this.character, be = this.world.backend;
    this.stopBalance();
    for (const l of c.behaviours.layers) {
      if (l.status !== 'running') continue;
      if (l.behaviour === bodyBalanceB.id) { this.saveBalanceParams(l); l.stop(0); }
      else if (FALL_LAYERS.includes(l.behaviour)) l.stop(0);
    }
    this.makeKinematic();
    this.clipProv = provider;
    this.clipAfter = after;
    this.flinchT0 = -1;
    provider.additive = (pose) => this.applyFlinch(pose, this.qa);
    provider.begin(this.states);
    // hold the measured pose for the step until the first clip targets (a kinematic body keeps its velocity otherwise)
    const P = c.rig.partCount, hold = new Float64Array(PS * P);
    for (let i = 0; i < P; i++) for (let k = 0; k < PS; k++) hold[PS * i + k] = this.states[STATE_STRIDE * i + k]!;
    this.issueTargets(FIXED_DT, hold);
    const ps = STATE_STRIDE * c.rig.pelvis;
    for (let k = 0; k < 3; k++) { this.pelvis[k] = this.states[ps + k]!; this.pelvis[3 + k] = this.states[ps + 7 + k]!; }
    if (!this.animLayer || this.animLayer.status !== 'running') {
      this.animLayer = c.behaviours.start(this.animDef, {}, { priority: PRIORITY.locomotion });
    }
    this.setMode('clip');
    this.emit({ type: 'clipStart', name: provider.name, time: this.world.time });
  }

  /** The clip being played (null outside 'clip'). */
  get clip(): KinematicClipProvider | null { return this.clipProv; }

  /** Back to off: every part dynamic, no balance started; applyImpulse restored. */
  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    if (this._mode === 'animated' || this._mode === 'blending' || this._mode === 'clip') this.setDynamic();
    for (let i = 0; i < this.character.bodies.length; i++) {
      const b = this.character.bodies[i]!;
      if (this.owners.get(b) === this) this.owners.delete(b);
    }
    this.animLayer?.stop(0);
    (this.character as { applyImpulse: Character['applyImpulse'] }).applyImpulse = this.origImpulse;
    this._mode = 'off';
  }

  /** Call once after every world.step(). */
  update(): void {
    this.events.length = 0;
    for (let i = 0; i < this.queued.length; i++) this.events.push(this.queued[i]!);
    this.queued.length = 0;
    this.updating = true;
    try { this.step(); } finally { this.updating = false; }
  }

  private step(): void {
    const dt = FIXED_DT;
    this.modeT += dt;
    const m = this._mode;
    if (m === 'off' || m === 'fallen') return;
    if (m === 'physical') { this.updatePhysical(dt); return; }
    if (m === 'clip') { this.stepClip(dt); return; }
    // ---- animated / blending ----
    const c = this.character, layers = c.behaviours.layers;
    for (let i = 0; i < layers.length; i++) {
      const l = layers[i]!;
      if (l.status === 'running' && FALL_LAYERS.includes(l.behaviour)) { this.switchToPhysics('fall', c.rig.pelvis, false); this.setFallen('fall'); return; }
    }
    if (this.strength < this.stopStrength) { this.switchToPhysics('weak', c.rig.pelvis, true); return; }
    // a leg that cannot bear weight: physics (the injury director's leg-gone stagger and descent need the balance)
    if (m === 'animated' && (this.legCap[0]! < this.params.legGoneCap || this.legCap[1]! < this.params.legGoneCap)) { this.switchToPhysics('wound', this.legCap[0]! < this.legCap[1]! ? c.rig.footL : c.rig.footR, true); return; }
    if (this.checkContacts()) return;
    this.updateArms();
    this.advance(dt);
  }

  // ---------------------------------------------------------------------------------------------------------------

  private advance(dt: number): void {
    const p = this.params, s = this.sample;
    // command → source
    let speed: number, turn: number;
    const blending = this._mode === 'blending';
    if (this.cmdDirect) { speed = this.direct[0]!; turn = this.direct[1]!; }
    else {
      const vx = this.cmd[0]!, vz = this.cmd[1]!, sp = hypot2(vx, vz);
      const f = this.cmd[3]!;
      const h = this.solver.root[2]!;
      const want = f === f ? f : sp > 0.05 ? Math.atan2(vx, vz) : h;
      let err = want - h;
      err -= 2 * Math.PI * Math.floor((err + Math.PI) / (2 * Math.PI));
      turn = Math.max(-p.turnRateMax, Math.min(p.turnRateMax, p.turnGain * err));
      speed = sp * Math.max(0, Math.cos(err));
    }
    // reactions while moving: limp favour from the condition, the stagger / limp / bleed-out channels
    const rc = this.react, animated = this._mode === 'animated';
    const fl = Math.max(this.favour[0]!, Math.min(0.6, 1.5 * (1 - this.legCap[0]!))), fr = Math.max(this.favour[1]!, Math.min(0.6, 1.5 * (1 - this.legCap[1]!)));
    rc.setFavour(animated ? fl : 0, animated ? fr : 0);
    // the limp walks: it fades in once the gait is a walk (no flight phase for limpWalkTime s: a run slowing down through
    // the run-to-walk switch is the source's own transition; an uneven clock on top of it, in flight, moved the pelvis by
    // up to 2.4 m/s in one step, measured) at the speed cap, and out when the walk stops
    const vNow = Math.hypot(s.rootVelocity[0]!, s.rootVelocity[2]!);
    this.sinceFlight = this.solver.planted[0] === 0 && this.solver.planted[1] === 0 ? 0 : this.sinceFlight + dt;
    const walking = speed > 0.3 && vNow < this.speedCap + 0.1 && this.sinceFlight >= LIMP_WALK_TIME;
    rc.step(dt, s.phase, this.solver.planted[0] === 1, this.solver.planted[1] === 1, animated && walking, animated ? this.strength : 1, this.stopStrength);
    const cap = Math.min(p.maxSpeed * Math.sqrt(Math.max(0, (this.strength - this.stopStrength) / (1 - this.stopStrength))), rc.limpCap(p.maxSpeed));
    if (speed > cap) speed = cap;
    this.speedCap = cap;
    if (animated) speed = rc.dipped(speed);
    if (blending) { speed = 0; turn = 0; }
    this.source.setCommand?.(speed, turn);
    const rate = animated ? rc.clockRate : 1;
    this.clock += dt * rate;
    this.source.sample(this.clock, s);
    // a jump of the source (teleport): the solver's world state moves with the root, the bodies are placed (not moved)
    const jump = this.source.takeDiscontinuity?.() === true;
    if (jump) {
      const an = s.anchor, sv0 = this.solver, ppos = s.pelvisPosition;
      if (an !== undefined && an[0] === an[0]) {
        const y = an[1]! === an[1]! && ppos !== undefined && ppos[1]! === ppos[1]! ? an[1]! + ppos[1]! - sv0.pelvisPos[1]! : 0;
        sv0.shift(an[0]! - sv0.root[0]!, y, an[2]! - sv0.root[1]!);
      }
    }
    // the limp's uneven clock carries the root motion with it (planted feet stay planted); the stagger moves the root
    if (rate !== 1) { s.rootVelocity[0] = s.rootVelocity[0]! * rate; s.rootVelocity[2] = s.rootVelocity[2]! * rate; }
    const sv = this.solver;
    if (animated) {
      const h = sv.root[2]!, ch = Math.cos(h), sh = Math.sin(h), lx = rc.velX, lz = rc.velZ;
      sv.rootOffset[0] = ch * lx + sh * lz; sv.rootOffset[1] = -sh * lx + ch * lz;
      sv.extraDrop = rc.pelvisDrop;
    } else { sv.rootOffset[0] = 0; sv.rootOffset[1] = 0; sv.extraDrop = 0; }
    const pv = this.pelvis;
    const px = pv[0]!, py = pv[1]!, pz = pv[2]!;
    this.solver.step(s, dt);
    const pp = this.solver.pelvisPos;
    pv[0] = pp[0]!; pv[1] = pp[1]!; pv[2] = pp[2]!;
    if (jump) { pv[3] = 0; pv[4] = 0; pv[5] = 0; }
    else { pv[3] = (pp[0]! - px) / dt; pv[4] = (pp[1]! - py) / dt; pv[5] = (pp[2]! - pz) / dt; }
    if (this.solver.groundLost) { this.switchToPhysics('ledge', this.character.rig.footL, true); return; }
    if (this.solver.slopeTooSteep) { this.switchToPhysics('slope', this.character.rig.footL, true); return; }
    this.issueTargets(dt, this.solver.targets, jump);
    if (blending && !this.solver.blending) { this.setMode('animated'); this.emit({ type: 'animated', time: this.world.time }); }
  }

  /** One step of 'clip': take-over checks on the last physics step, then the provider's next targets. */
  private stepClip(dt: number): void {
    const c = this.character, prov = this.clipProv!, layers = c.behaviours.layers;
    for (let i = 0; i < layers.length; i++) {
      const l = layers[i]!;
      if (l.status === 'running' && FALL_LAYERS.includes(l.behaviour)) { this.switchToPhysics('fall', c.rig.pelvis, false); return; }
    }
    if (this.checkContacts()) return;
    this.clock += dt;
    const more = prov.step(dt);
    const t = prov.targets, pv = this.pelvis, o = PS * c.rig.pelvis;
    pv[3] = (t[o]! - pv[0]!) / dt; pv[4] = (t[o + 1]! - pv[1]!) / dt; pv[5] = (t[o + 2]! - pv[2]!) / dt;
    pv[0] = t[o]!; pv[1] = t[o + 1]!; pv[2] = t[o + 2]!;
    this.issueTargets(dt, t);
    if (more) return;
    this.emit({ type: 'clipEnd', name: prov.name, time: this.world.time });
    if (this.clipAfter === 'physics') { this.switchToPhysics('handover', c.rig.pelvis, true); return; }
    prov.additive = null;
    this.clipProv = null;
    this.startBlend(this.params.returnBlend);
  }

  /** Kinematic targets for the next step; `place`: put the bodies there first (a teleport: no velocity across it). */
  private issueTargets(dt: number, t: Float64Array = this.solver.targets, place = false): void {
    const be = this.world.backend, bodies = this.character.bodies;
    const pos = this.pos, rot = this.rot;
    for (let i = 0; i < bodies.length; i++) {
      const o = PS * i;
      pos[0] = t[o]!; pos[1] = t[o + 1]!; pos[2] = t[o + 2]!;
      rot[0] = t[o + 3]!; rot[1] = t[o + 4]!; rot[2] = t[o + 5]!; rot[3] = t[o + 6]!;
      if (place) be.setBodyPose(bodies[i]!, pos, rot);
      be.moveKinematic(bodies[i]!, pos, rot, dt);
    }
  }

  /**
   * The arms over the animation: an arm an armReach layer drives (its `hand`; 'auto' as armReach picks it, then the hand
   * that reports 'reached') follows armReach's joint pose (kinematic: the walking body moves the wound faster than a
   * muscle-driven arm follows it, measured in docs/MOVING-REACTIONS-NOTES.md); one no layer drives eases back to the
   * animation.
   */
  private updateArms(): void {
    const c = this.character, ls = c.behaviours.layers, evs = c.behaviours.events;
    for (let i = 0; i < evs.length; i++) {
      const e = evs[i]!;
      if (e.type !== 'reached' || e.behaviour !== 'armReach') continue;
      const h = (e.data as { hand?: string } | undefined)?.hand;
      const lid = e.layer;
      // the hand that got there is the one that reaches (armReach's 'auto' may have switched hands)
      if (lid !== undefined && (h === 'left' || h === 'right')) this.reachHand.set(lid, h === 'left' ? 1 : 2);
    }
    let want = 0;
    for (let i = 0; i < ls.length; i++) {
      const l = ls[i]!;
      if (l.behaviour !== 'armReach' || l.status === 'stopped') continue;
      const pr = (l as unknown as { params?: { hand?: string; press?: number; target?: string; part?: string } }).params;
      // the arm follows armReach's pose kinematically: no contact stops the hand at the skin, so it aims at the surface
      // (press 0) instead of press × 3 cm inside it; the press is given back when the body is physical again
      if (pr && typeof pr.press === 'number' && pr.press !== 0 && l.setParams) {
        if (!this.pressSaved.has(l)) this.pressSaved.set(l, pr.press);
        l.setParams({ press: 0 } as never);
      }
      const hand = pr?.hand;
      let m = 3;
      if (hand === 'left') m = 1;
      else if (hand === 'right') m = 2;
      else if (hand === 'auto') {
        let r = this.reachHand.get(l.id);
        if (r === undefined || r === 3) { r = r === 3 ? 3 : this.autoHand(l); this.reachHand.set(l.id, r); }
        m = r;
      }
      want |= m;
      // a target on an arm: armReach presents that arm to the hand (its joints are in armReach's pose too); it follows as
      // well (left on the animation's swing it moved through the holding hand, 5.7 cm deep at 2 m/s, measured)
      const tp = pr?.target === 'part' && typeof pr.part === 'string' ? c.rig.partIndex(pr.part) : -1;
      const treg = tp >= 0 ? c.rig.partRegion[tp] : undefined;
      if (treg === 'arm_l') want |= 1; else if (treg === 'arm_r') want |= 2;
    }
    if (want === 0 && this.reachHand.size > 0) this.reachHand.clear();
    if (want === 0 && this.pressSaved.size > 0) this.pressSaved.clear();
    this.armFollow[0] = want & 1 ? 1 : 0; this.armFollow[1] = want & 2 ? 1 : 0;
  }

  /** Arms following armReach's joint pose (kinematic, see updateArms): the arm's joints of the pose go to the muscles'
   *  last control pose (c.control: armReach's output for that arm) with a weight that ramps over armReturn. */
  private applyArmFollow(pose: PoseArray): void {
    const fw = this.armFollowW, rate = FIXED_DT / Math.max(1e-6, this.params.armReturn);
    for (let k = 0; k < 2; k++) fw[k] = Math.max(0, Math.min(1, fw[k]! + (this.armFollow[k] ? rate : -rate)));
    if (fw[0] === 0 && fw[1] === 0) return;
    const cp = this.character.control.pose, jr = this.character.rig.jointRegion, J = this.character.rig.jointCount;
    for (let j = 0; j < J; j++) {
      const r = jr[j];
      const k = r === 'arm_l' ? 0 : r === 'arm_r' ? 1 : -1;
      if (k < 0 || fw[k] === 0) continue;
      const x = fw[k]!, u = x * x * (3 - 2 * x);
      slerpInto(pose, 4 * j, pose, 4 * j, cp, 4 * j, u);
      // within the joint's limits (the muscles' targets may lie beyond them: a muscle-driven arm stops at the limit)
      clampJointToLimits(this.character.rig, pose, j);
    }
  }

  /** The hand armReach's 'auto' sends to a body point (1 left, 2 right; its rule, armReach.ts chooseHands): a target on
   *  an arm → the other hand; below the knee → the opposite hand; else the hand on the target's side of the midline, near
   *  it the nearer hand. */
  private autoHand(l: LayerHandle): number {
    const pr = (l as unknown as { params?: { target?: string; part?: string; x?: number; y?: number; z?: number; site?: string } }).params;
    const rig = this.character.rig;
    if (!pr || pr.target !== 'part' || typeof pr.part !== 'string') return 3;
    const part = rig.partIndex(pr.part);
    if (part < 0) return 3;
    const reg = rig.partRegion[part];
    if (reg === 'arm_l') return 2;
    if (reg === 'arm_r') return 1;
    const nm = rig.partNames[part] ?? '';
    if (nm.startsWith('shin') || nm.startsWith('foot')) return reg === 'leg_l' ? 2 : 1;
    const st = this.states, q = this.tq;
    this.world.backend.readStates(this.character.bodies, st);
    q[0] = pr.x ?? 0; q[1] = pr.y ?? 0; q[2] = pr.z ?? 0;
    partPointToWorld(rig, st, part, q, this.armP);
    const h = this.solver.root[2]!, ch = Math.cos(h), sh = Math.sin(h), pv = STATE_STRIDE * rig.pelvis;
    const lat = ch * (this.armP[0]! - st[pv]!) - sh * (this.armP[2]! - st[pv + 2]!);
    if (lat > 0.04) return 1;
    if (lat < -0.04) return 2;
    handContactPoint(rig, 'left', st, 0, this.armQ);
    const dl = (this.armQ[0]! - this.armP[0]!) ** 2 + (this.armQ[1]! - this.armP[1]!) ** 2 + (this.armQ[2]! - this.armP[2]!) ** 2;
    handContactPoint(rig, 'right', st, 0, this.armQ);
    const dr = (this.armQ[0]! - this.armP[0]!) ** 2 + (this.armQ[1]! - this.armP[1]!) ** 2 + (this.armQ[2]! - this.armP[2]!) ** 2;
    return dl <= dr ? 1 : 2;
  }

  /** Read the states, then every part kinematic with kinematic contacts (shared by the blend and the clip). */
  private makeKinematic(): void {
    const c = this.character, be = this.world.backend;
    be.readStates(c.bodies, this.states);
    for (let i = 0; i < c.bodies.length; i++) {
      const b = c.bodies[i]!;
      be.setMotionType(b, 'kinematic');
      be.setKinematicContacts?.(b, true);
      this.kinematicBodies.add(b);
    }
  }

  private setMode(m: AnimMode): void { this._mode = m; this.modeT = 0; this.touchPrev.clear(); }

  /** All parts kinematic (contacts on), the blend from the measured body started, the anim layer running. */
  private startBlend(blend: number): void {
    const c = this.character;
    this.makeKinematic();
    this.source.reset?.(0, 0);
    this.source.setCommand?.(0, 0);
    this.source.sample(this.clock, this.sample);
    this.solver.initFromBody(this.states, c.sensors.heading, this.sample);
    this.solver.startBlend(this.states, Math.max(blend, 1e-6));
    const pp = this.solver.pelvisPos;
    this.pelvis[0] = pp[0]!; this.pelvis[1] = pp[1]!; this.pelvis[2] = pp[2]!;
    const ps = STATE_STRIDE * c.rig.pelvis;
    this.pelvis[3] = this.states[ps + 7]!; this.pelvis[4] = this.states[ps + 8]!; this.pelvis[5] = this.states[ps + 9]!;
    this.flinchT0 = -1;
    if (!this.animLayer || this.animLayer.status !== 'running') {
      this.animLayer = c.behaviours.start(this.animDef, {}, { priority: PRIORITY.locomotion });
    }
    this.setMode('blending');
    this.emit({ type: 'blendStart', time: this.world.time });
  }

  /** The behaviour layer that keeps the muscles' targets on the animation pose (so the switch to dynamic is smooth). */
  private readonly animDef = defineBehaviour({
    id: ANIM_LAYER_ID,
    doc: 'Animated locomotion: the muscle targets follow the animation pose (the body is kinematic meanwhile).',
    params: {},
    create: () => ({
      update: (ctx) => {
        ctx.out.pose.set(this.clipProv !== null ? this.clipProv.pose : this.solver.pose);
        ctx.out.poseWeight.fill(1);
        return 'running';
      },
    }),
  });

  private setDynamic(): void {
    const c = this.character, be = this.world.backend;
    this.armFollow[0] = 0; this.armFollow[1] = 0;
    this.react.reset();
    for (const [l, press] of this.pressSaved) if (l.status !== 'stopped') l.setParams?.({ press } as never);
    this.pressSaved.clear();
    for (let i = 0; i < c.bodies.length; i++) {
      const b = c.bodies[i]!;
      be.setKinematicContacts?.(b, false);
      be.setMotionType(b, 'dynamic');
      this.kinematicBodies.delete(b);
    }
  }

  /**
   * Every part dynamic in this step, with the velocity of the animation over its last two poses: the pose before and the
   * pose the body is in now (the kinematic velocity moveKinematic gave each body for the last step, read from the
   * states), so the switch changes no velocity; linear capped relative to the pelvis at maxRelSpeed, angular at
   * maxAngSpeed.
   */
  private switchToPhysics(reason: TakeoverReason, part: number, balance: boolean): void {
    const c = this.character, be = this.world.backend, p = this.params;
    // from a clip: to the balancer only once the body stands, else to the fall behaviour
    const clip = this._mode === 'clip' ? this.clipProv : null;
    if (clip) { balance = balance && clip.standing; clip.additive = null; this.clipProv = null; }
    const st = this.states, P = c.rig.partCount;
    be.readStates(c.bodies, st);
    const pl = STATE_STRIDE * c.rig.pelvis;
    const pvx = st[pl + 7]!, pvy = st[pl + 8]!, pvz = st[pl + 9]!;
    let velClamp = 0;
    this.setDynamic();
    for (let i = 0; i < P; i++) {
      const o = STATE_STRIDE * i;
      let vx = st[o + 7]!, vy = st[o + 8]!, vz = st[o + 9]!;
      const rx = vx - pvx, ry = vy - pvy, rz = vz - pvz, r = Math.hypot(rx, ry, rz);
      if (r > p.maxRelSpeed) {
        const k = p.maxRelSpeed / r;
        const nx = pvx + rx * k, ny = pvy + ry * k, nz = pvz + rz * k;
        velClamp = Math.max(velClamp, Math.hypot(vx - nx, vy - ny, vz - nz));
        vx = nx; vy = ny; vz = nz;
      }
      let wx = st[o + 10]!, wy = st[o + 11]!, wz = st[o + 12]!;
      const wm = Math.hypot(wx, wy, wz);
      if (wm > p.maxAngSpeed) { const k = p.maxAngSpeed / wm; wx *= k; wy *= k; wz *= k; }
      this.lin[0] = vx; this.lin[1] = vy; this.lin[2] = vz;
      this.ang[0] = wx; this.ang[1] = wy; this.ang[2] = wz;
      be.setBodyVelocity(c.bodies[i]!, this.lin, this.ang);
    }
    if (this.animLayer && this.animLayer.status === 'running') this.animLayer.stop(p.handoverFade);
    this.animLayer = null;
    if (balance) this.startBalance();
    this.recoveredAt = -1; this.quietT = 0;
    this.setMode('physical');
    this.emit({ type: 'takeover', reason, part: c.rig.partNames[part] ?? String(part), time: this.world.time, posJump: 0, velClamp, pelvisSpeed: Math.hypot(pvx, pvy, pvz) });
    if (clip && !balance) {
      // interrupted before standing: the fall behaviour takes the body (unless a fall layer already runs)
      if (reason !== 'fall' && this.handleFalls) startFall(c, { start: 'direct' });
      this.setFallen(reason === 'fall' ? 'fall' : 'interrupted');
    }
  }

  private updating = false;
  /** Events raised inside update() are delivered with it; others (impulses, enable) with the next update(). */
  private emit(e: AnimEvent): void { (this.updating ? this.events : this.queued).push(e); }

  private startBalance(): void {
    // movingStart: a body taken over at speed runs out to a stop (bodyBalanceB params.movingStart; it implies warmStart)
    const prm = { ...this.balParams, favourLeft: this.favour[0], favourRight: this.favour[1], warmStart: true, movingStart: true };
    this.balLayer = this.character.behaviours.start(bodyBalanceB, prm as never, { fadeIn: 0 });
    this.balStepInFlight = false;
  }

  private stopBalance(): void {
    const l = this.balLayer;
    if (l && l.status === 'running') { this.saveBalanceParams(l); l.stop(0); }
    this.balLayer = null;
  }

  private saveBalanceParams(l: LayerHandle): void {
    const p = (l as unknown as { params?: Record<string, unknown> }).params;
    if (!p || typeof p !== 'object') return;
    const out: Record<string, unknown> = {};
    for (const k in p) if (k in bodyBalanceB.params && k !== 'warmStart' && k !== 'movingStart') out[k] = p[k];
    this.balParams = out;
  }

  private setFallen(reason: string): void {
    this.balLayer = null;
    this.setMode('fallen');
    this.emit({ type: 'fallen', reason, time: this.world.time });
  }

  private updatePhysical(dt: number): void {
    const c = this.character, p = this.params;
    for (const l of c.behaviours.layers) {
      if (l.status === 'running' && FALL_LAYERS.includes(l.behaviour)) { this.setFallen('fall'); return; }
    }
    let lost = '';
    const bal = this.balLayer;
    for (const e of c.behaviours.events) {
      if (!bal || e.layer !== bal.id) continue;
      if (e.type === 'balanceLost') lost = String(e.data?.reason ?? 'lost');
      else if (e.type === 'balanceRecovered') { this.recoveredAt = this.modeT; this.emit({ type: 'balanceRecovered', time: this.world.time }); }
      else if (e.type === 'step') this.balStepInFlight = true;
      else if (e.type === 'footDown') this.balStepInFlight = false;
    }
    if (bal && bal.status === 'stopped' && lost === '') { this.setFallen('balanceStopped'); return; }
    if (lost !== '') {
      if (this.handleFalls) startFall(c);
      this.setFallen(lost);
      return;
    }
    if (!this.autoReturn || this.strength < this.stopStrength + 0.1) { this.quietT = 0; return; }
    // a leg that cannot carry the walk stays on physics (the injury director's leg-gone handling)
    if (this.legCap[0]! < p.legGoneCap || this.legCap[1]! < p.legGoneCap) { this.quietT = 0; return; }
    // a hand on a wound keeps the standing body physical (a kinematic arm cannot hold); a walk command returns as usual
    if (this.holding && (this.cmdDirect ? this.direct[0]! : hypot2(this.cmd[0]!, this.cmd[1]!)) < 0.05) { this.quietT = 0; return; }
    const s = c.sensors;
    const v = Math.hypot(s.comVel[0]!, s.comVel[2]!);
    const quiet = v < p.returnSpeed && s.footL.contact && s.footR.contact && !this.balStepInFlight && s.posture === 'upright';
    this.quietT = quiet ? this.quietT + dt : 0;
    const need = this.recoveredAt >= 0 ? p.returnQuiet : p.returnQuietNoEvent;
    if (this.modeT > p.minPhysical && this.quietT > need) {
      this.stopBalance();
      this.startBlend(p.returnBlend);
      this.advance(dt);
    }
  }

  /** Contacts of the last physics step: a hit by a dynamic body, or a part inside a wall. True when it took over. */
  private checkContacts(): boolean {
    const be = this.world.backend, p = this.params, c = be.contacts, d = c.data, sep = c.separation, cls = c.closingSpeed;
    this.syncRoles();
    let bestJ = 0, bestI = -1, bestPart = -1, bestSign = 1;
    let wallPart = -1;
    let pairV = 0, pairPart = -1, pairBody = -1;
    const fl = this.character.rig.footL, fr = this.character.rig.footR;
    const lying = this._mode === 'clip';
    const ign = ignoredByWorld.get(this.world), myId = this.character.id, pol = this.shadowContacts;
    const touch = this.touchNow;
    touch.clear();
    for (let i = 0; i < c.count; i++) {
      const a = c.bodyA[i]!, b = c.bodyB[i]!;
      const pa = this.bodyPart.get(a), pb = this.bodyPart.get(b);
      if ((pa === undefined) === (pb === undefined)) continue; // neither, or a self contact
      const part = pa !== undefined ? pa : pb!;
      const other = pa !== undefined ? b : a;
      const sign = pa !== undefined ? 1 : -1;
      const s = sep !== undefined ? sep[i]! : -d[9 * i + 6]!;
      const oc = this.otherChar.get(other);
      if (oc !== undefined && ign !== undefined && ign.size > 0 && ign.has(pairKey(myId, oc))) continue;
      const kin = this.kinematicBodies.has(other);
      if (kin && oc !== undefined && pol !== 'wall') {
        // another animated character's shadow
        if (pol === 'ignore' || s > SPECULATIVE) continue;
        if (touch.has(oc)) continue;
        touch.add(oc);
        if (this.touchPrev.has(oc)) continue;
        // a first touch: how fast the two bodies close (pelvis velocities, horizontal, along the line between the pelvises;
        // the touching limbs' own speed says little: a forearm swinging past closes at 3.5 m/s, measured)
        const vc = this.pelvisClosing(this.owners.get(other));
        if (vc >= p.shadowBumpSpeed && vc > pairV) { pairV = vc; pairPart = part; pairBody = other; }
        continue;
      }
      const mOther = kin ? 0 : (this.otherMass.get(other) ?? 0);
      if (mOther > 0) {
        if (s > SPECULATIVE) continue;
        const vc = cls !== undefined ? cls[i]! : d[9 * i + 7]!;
        if (vc < p.bumpSpeed) continue; // a slow bump (bumpSpeed 0: never)
        const J = mOther * (vc > 0 ? vc : 0);
        if (J > bestJ) { bestJ = J; bestI = i; bestPart = part; bestSign = sign; }
        continue;
      }
      const ny = sign * d[9 * i + 4]!;
      // predicted separation after the next step (a kinematic part keeps moving at its closing speed): hand over before
      // a fast part is driven deep into a wall
      const v = cls !== undefined ? cls[i]! : 0;
      const sp = s - (v > 0 ? v : 0) * FIXED_DT;
      if (part === fl || part === fr) {
        // feet: walkable ground and step edges (a heel or toe on a nosing) never count; a riser or wall does, deeper
        if (ny >= p.groundCos || sp > -2 * p.wallDepth) continue;
      } else if (lying && ny >= p.groundCos) continue; // a clip (get-up) lies and kneels on the ground with any part
      else if (sp > -p.wallDepth) continue;
      wallPart = part;
    }
    const tp = this.touchPrev; this.touchPrev = touch; this.touchNow = tp;
    if (bestJ > p.contactImpulse && bestI >= 0) {
      const o = 9 * bestI, k = p.contactShare * bestJ * bestSign;
      this.jv[0] = d[o + 3]! * k; this.jv[1] = d[o + 4]! * k; this.jv[2] = d[o + 5]! * k;
      this.jp[0] = d[o]!; this.jp[1] = d[o + 1]!; this.jp[2] = d[o + 2]!;
      this.switchToPhysics('contact', bestPart, true);
      this.origImpulse.call(this.character, bestPart, this.jv, this.jp);
      return true;
    }
    if (pairPart >= 0) {
      // both shadows go physical in this step: neither shoves the other with an infinite mass
      const partner = this.owners.get(pairBody);
      this.switchToPhysics('shadow', pairPart, true);
      if (partner !== undefined && partner !== this) partner.shadowTakeover(pairBody);
      return true;
    }
    if (wallPart >= 0) {
      this.switchToPhysics('wall', wallPart, true);
      return true;
    }
    return false;
  }

  /** Horizontal closing speed (m/s, > 0 approaching) of this pelvis and another animated character's (last targets). */
  private pelvisClosing(o: AnimatedLocomotion | undefined): number {
    if (o === undefined) return 0;
    const a = this.pelvis, b = o.pelvis;
    const dx = b[0]! - a[0]!, dz = b[2]! - a[2]!, l = Math.hypot(dx, dz);
    if (l < 1e-6) return 0;
    return ((a[3]! - b[3]!) * dx + (a[5]! - b[5]!) * dz) / l;
  }

  /** The other side of a 'pair' shadow contact: physical now (its touched body `body`). */
  private shadowTakeover(body: number): void {
    const m = this._mode;
    if (m !== 'animated' && m !== 'blending' && m !== 'clip') return;
    this.switchToPhysics('shadow', this.bodyPart.get(body) ?? this.character.rig.pelvis, true);
  }

  private syncRoles(): void {
    const w = this.world;
    if (w.bodiesVersion === this.rolesVersion) return;
    this.rolesVersion = w.bodiesVersion;
    this.otherMass.clear();
    this.otherChar.clear();
    for (const v of w.bodyViews) {
      if (v.role !== 'static') this.otherMass.set(v.body as number, v.mass);
      if (v.role === 'character' && v.character >= 0) this.otherChar.set(v.body as number, v.character);
    }
  }

  /** Character.applyImpulse while this object exists. */
  private onImpulse(part: number | string, impulse: Vec3, point?: Vec3): void {
    const m = this._mode;
    if (m !== 'animated' && m !== 'blending' && m !== 'clip') { this.origImpulse.call(this.character, part, impulse, point); return; }
    const rig = this.character.rig;
    const i = typeof part === 'number' ? part : rig.partIndex(part);
    const mag = Math.hypot(impulse[0], impulse[1], impulse[2]);
    if (m === 'animated') { this.gradedHit(part, i, impulse, mag, point); return; }
    if (mag >= this.threshold(i)) {
      this.switchToPhysics('impulse', i, true);
      this.origImpulse.call(this.character, part, impulse, point);
      return;
    }
    if (mag > 0) this.flinch(i, impulse, mag);
  }

  /** Region index of part i for the grades: 0 trunk, 1 head / neck, 2 arm, 3 leg. */
  private regionIndex(i: number): number {
    const r = this.character.rig.partRegion[i];
    return r === 'head' || r === 'neck' ? 1 : r === 'arm_l' || r === 'arm_r' ? 2 : r === 'leg_l' || r === 'leg_r' ? 3 : 0;
  }

  /** Grade boundaries (N·s) of part i while walking: light / medium, and medium / heavy (take-over; partImpulse wins). */
  gradeLightOf(i: number): number { return this.params.gradeLight[this.regionIndex(i)]!; }
  gradeHeavyOf(i: number): number {
    const own = this.params.partImpulse[this.character.rig.partNames[i] ?? ''];
    return own !== undefined ? own : this.params.gradeHeavy[this.regionIndex(i)]!;
  }

  /** A hit while walking ('animated'): heavy → take-over; medium → stagger + flinch; light → flinch. */
  private gradedHit(part: number | string, i: number, impulse: Vec3, mag: number, point?: Vec3): void {
    const rig = this.character.rig, heavy = this.gradeHeavyOf(i), light = Math.min(heavy, this.gradeLightOf(i)), lh = this.lastHit;
    const name = rig.partNames[i] ?? String(i);
    if (mag >= heavy) {
      lh.grade = 'heavy'; lh.part = name; lh.impulse = mag; lh.time = this.world.time;
      this.switchToPhysics('impulse', i, true);
      this.origImpulse.call(this.character, part, impulse, point);
      return;
    }
    if (!(mag > 0)) return;
    this.flinch(i, impulse, mag);
    lh.part = name; lh.impulse = mag; lh.time = this.world.time;
    if (mag < light) { lh.grade = 'light'; return; }
    lh.grade = 'medium';
    // the hit in the heading frame (x left, z forward), its point relative to the trunk axis (above the pelvis)
    const h = this.solver.root[2]!, ch = Math.cos(h), sh = Math.sin(h);
    const lx = ch * impulse[0] - sh * impulse[2], lz = sh * impulse[0] + ch * impulse[2];
    const t = this.solver.targets, o = PS * i, pp = this.solver.pelvisPos;
    const px = (point ? point[0] : t[o]!) - pp[0]!, pz = (point ? point[2] : t[o + 2]!) - pp[2]!;
    const rx = ch * px - sh * pz, rz = sh * px + ch * pz;
    const r = rig.partRegion[i];
    const zone = r === 'head' || r === 'neck' ? ZONE_HEAD : r === 'arm_l' || r === 'arm_r' ? ZONE_ARM : r === 'leg_l' ? ZONE_LEG_L : r === 'leg_r' ? ZONE_LEG_R : ZONE_TRUNK;
    const grade = heavy > light ? (mag - light) / (heavy - light) : 1;
    this.react.stagger(lx, lz, rx, rz, rig.totalMass, grade, zone);
    this.emit({ type: 'stagger', part: name, impulse: mag, grade, time: this.world.time });
  }

  /** Take-over impulse (N·s) of part i outside walking (blending, clips). */
  threshold(i: number): number {
    const p = this.params, rig = this.character.rig;
    const name = rig.partNames[i] ?? '';
    const own = p.partImpulse[name];
    if (own !== undefined) return own;
    const r = rig.partRegion[i];
    const k = r === 'head' || r === 'neck' ? p.headScale : r === 'arm_l' || r === 'arm_r' ? p.armScale : r === 'leg_l' || r === 'leg_r' ? p.legScale : 1;
    return p.takeoverImpulse * k;
  }

  private flinch(i: number, impulse: Vec3, mag: number): void {
    const p = this.params, rig = this.character.rig;
    const h = this.solver.root[2]!, ch = Math.cos(h), sh = Math.sin(h);
    // impulse direction in the heading frame (x left, z forward); world = R(h)·local
    const lx = ch * impulse[0] - sh * impulse[2], lz = sh * impulse[0] + ch * impulse[2];
    const hl = Math.hypot(lx, lz);
    if (hl < 1e-9) return;
    // walking: seeded spread of the size and timing (two identical hits do not look identical)
    const walk = this._mode === 'animated', rv = walk ? 1 + this.react.params.variation * (2 * this.react.rand() - 1) : 1;
    const th = Math.min(p.flinchMax, p.flinchGain * mag) * rv;
    // bend toward the push: rotate +Y toward d about (y × d) = (dz, 0, −dx)
    const ax = lz / hl, az = -lx / hl;
    // replace a weaker running flinch
    const cur = this.flinchT0 >= 0 ? Math.hypot(this.flinchV[0]!, this.flinchV[2]!) * this.envelope() : 0;
    if (th < cur) return;
    this.flinchV[0] = ax * th; this.flinchV[1] = 0; this.flinchV[2] = az * th;
    this.flinchT0 = this.clock;
    this.flinchTimeK = walk ? 1 + this.react.params.variation * (2 * this.react.rand() - 1) : 1;
    const r = rig.partRegion[i];
    const prof = r === 'head' || r === 'neck' ? this.jT.head : r === 'arm_l' ? this.jT.armL : r === 'arm_r' ? this.jT.armR : this.jT.trunk;
    this.flinchW.fill(0);
    const legK = r === 'leg_l' || r === 'leg_r' ? 0.4 : 1;
    for (let k = 0; k < prof.length; k += 2) this.flinchW[prof[k]!] = prof[k + 1]! * legK;
    this.emit({ type: 'flinch', part: rig.partNames[i] ?? String(i), impulse: mag, time: this.world.time });
  }

  private envelope(): number {
    const t = (this.clock - this.flinchT0) / (this.params.flinchTime * this.flinchTimeK);
    if (t < 0) return 0;
    if (t > 8) { this.flinchT0 = -1; return 0; }
    return t * Math.exp(1 - t);
  }

  private applyFlinch(pose: Float32Array, _qh: Float64Array): void {
    if (this.flinchT0 < 0) return;
    const e = this.envelope();
    if (e <= 0) return;
    const fx = this.flinchV[0]!, fz = this.flinchV[2]!, th = Math.hypot(fx, fz);
    if (th < 1e-9) return;
    const ux = fx / th, uz = fz / th, qa = this.qa;
    const W = this.flinchW;
    for (let j = 0; j < W.length; j++) {
      const w = W[j]!;
      if (w === 0) continue;
      const a = 0.5 * th * e * w, s = Math.sin(a);
      qa[0] = ux * s; qa[1] = 0; qa[2] = uz * s; qa[3] = Math.cos(a);
      const o = 4 * j;
      const bx = pose[o]!, by = pose[o + 1]!, bz = pose[o + 2]!, bw = pose[o + 3]!;
      pose[o] = qa[3]! * bx + qa[0]! * bw + qa[1]! * bz - qa[2]! * by;
      pose[o + 1] = qa[3]! * by - qa[0]! * bz + qa[1]! * bw + qa[2]! * bx;
      pose[o + 2] = qa[3]! * bz + qa[0]! * by - qa[1]! * bx + qa[2]! * bw;
      pose[o + 3] = qa[3]! * bw - qa[0]! * bx - qa[1]! * by - qa[2]! * bz;
    }
  }
}

export { ANIM_LAYER_ID };
