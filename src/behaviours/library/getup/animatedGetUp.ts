/**
 * AnimatedGetUp: the animation-driven get-up (off by default: nothing happens unless a host creates one and calls update).
 *
 *   const gu = new AnimatedGetUp(world, character, { anim });   // anim: the host's AnimatedLocomotion, optional
 *   // each step, after world.step() (and after anim.update() when the host has one):
 *   gu.update();
 *   for (const e of gu.events) ...                              // getUpStart / getUp / getUpHandover / ...
 *
 * Flow. The controller is ARMED by a fall (bodyFall's atRest, the AnimatedLocomotion entering 'fallen') or by request().
 * Armed, it waits for the body to settle (every part slower than settleSpeed for settleTime, then delay s), checks the
 * condition (refusals below), classifies how the body lies and ranks the clips (select.ts), aligns the best one to the
 * body and the ground (ray under the pelvis: height and slope), sweeps it through the world (blocked space: the next
 * candidate; all blocked → getUpBlocked, wait blockedWait s, try again), and plays it with GetUpPlayer through
 * AnimatedLocomotion.playClip — the one kinematic mechanism of the animated locomotion (same take-over triggers, same
 * flinch, same blend back). Without a host AnimatedLocomotion the controller makes a private one for the get-up only
 * (handleFalls on, autoReturn off) and disposes it at the end.
 *
 * End: with the host's AnimatedLocomotion the clip blends into its gait (animated idle); with a private one the standing
 * body goes to bodyBalanceB (warm) and the controller watches it: balanceLost → bodyFall, and the next rest arms it again.
 * Interruption: a take-over during the clip (impulse / contact over the animated-mode thresholds, a fall layer started by
 * someone) hands the body to physics with the velocities of the last two kinematic poses; before standTime the fall
 * behaviour takes it (getUpInterrupted), after it the balancer (getUpHandover early). Light hits flinch.
 *
 * Refusals (getUpRefused {reason}; re-checked every step, a new event when the reason changes; e.g. a knockout that wears
 * off): 'dying', 'bleeding', 'unconscious' (consciousness < minConsciousness), 'weak' (strength < minStrength),
 * 'legsDisabled' (both legs below minLegCap), 'legDisabled' (one leg below minInjuredLegCap), 'armsDisabled' (both arms
 * below minArmCap). One leg between minInjuredLegCap and minLegCap: the clip that steps (and rises) with the good leg,
 * and the balancer favours it after. One arm below minArmCap: held in a guard pose, never bears weight; clips that need it
 * are ranked down.
 *
 * Variety: among the clips that fit the way the body lies about equally well, one is drawn at random (select.ts
 * varyOrder; seeded from options.seed, the character, the attempt count and where the body lies, so a run replays
 * exactly), avoiding the clip played last time; a 'fit' clip only for a strong uninjured character, a 'tired' one more
 * likely for a weakened one; never a clip on ground steeper than its maxSlope, and no draw on ground steeper than 5 deg
 * (the best match first, as on the judged slopes). options.forceClips / excludeClips (or setClipChoice) let the host pick or ban clips by name.
 *
 * Events (this.events, cleared every update): getUpStart {pose, clip, cost, rank (in cost order), choice ('forced' |
 * 'drawn' | 'next'), near (how many clips were in the draw), sweptBlocked}, getUp {stage}, getUpBlocked {clip, part,
 * time}, getUpRefused {reason}, getUpInterrupted {reason, stage}, getUpHandover {clip, time}, getUpFailed {reason}.
 */
import { FIXED_DT, STATE_STRIDE } from '../../../core/types.js';
import type { QueryFilter, QueryHit } from '../../../backend/types.js';
import type { Character, World } from '../../../world/types.js';
import { AnimatedLocomotion, type AnimEvent } from '../locomotion/animated/animatedLocomotion.js';
import { startFall } from '../falls/index.js';
import type { GetUpPose } from './classify.js';
import type { GetUpPoseSource } from './clip.js';
import { GetUpPlayer, type GetUpPlayerParams } from './player.js';
import { builtinLibrary, GetUpSelector, libraryOf, sweepClip, varyOrder, VARY_MARGIN, type GetUpCandidate } from './select.js';

export interface GetUpCondition {
  consciousness?: number;
  strength?: number;
  capArmL?: number;
  capArmR?: number;
  capLegL?: number;
  capLegR?: number;
  dying?: boolean;
  bleeding?: boolean;
}

export interface AnimatedGetUpParams {
  settleSpeed: number;
  settleTime: number;
  delay: number;
  minConsciousness: number;
  minStrength: number;
  minLegCap: number;
  minInjuredLegCap: number;
  minArmCap: number;
  /** Wait after a blocked attempt before trying again (s). */
  blockedWait: number;
  /** Candidates swept per attempt. */
  maxCandidates: number;
  /** Arm on bodyFall's atRest / the animated locomotion's 'fallen' (false: only request()). */
  auto: boolean;
}

export const ANIMATED_GETUP_PARAMS: AnimatedGetUpParams = {
  settleSpeed: 0.2, settleTime: 0.4, delay: 0.15, minConsciousness: 0.6, minStrength: 0.5, minLegCap: 0.6, minInjuredLegCap: 0.35,
  minArmCap: 0.6, blockedWait: 1, maxCandidates: 4, auto: true,
};

export interface AnimatedGetUpOptions {
  /** The host's AnimatedLocomotion: the get-up ends in its animated idle. Without: a private one, ending on bodyBalanceB. */
  readonly anim?: AnimatedLocomotion;
  /** Host clips (each with its mirror image unless mirror = false). Default: the built-in procedural clips. */
  readonly clips?: readonly GetUpPoseSource[];
  readonly mirror?: boolean;
  readonly params?: Partial<AnimatedGetUpParams>;
  readonly player?: Partial<GetUpPlayerParams>;
  /** Params of the bodyBalanceB of a private AnimatedLocomotion (take-over / hand-over). */
  readonly balanceParams?: Record<string, unknown>;
  /**
   * Without a host AnimatedLocomotion: start bodyFall when the balancer reports balanceLost after a get-up (default true).
   * False when another owner starts the falls (e.g. an injury director), so a fall is never started twice.
   */
  readonly handleFalls?: boolean;
  /** Called every update: the character's condition. */
  readonly condition?: () => GetUpCondition;
  /** Seed of the clip draw (default 1); see Variety. */
  readonly seed?: number;
  /** Clip names to play when they fit the way the body lies ('supineSit' also covers 'supineSit~m'). */
  readonly forceClips?: readonly string[];
  /** Clip names never to play. */
  readonly excludeClips?: readonly string[];
}

export type GetUpState = 'idle' | 'settling' | 'refused' | 'blocked' | 'playing' | 'standing';

export interface GetUpEvent {
  readonly type: 'getUpStart' | 'getUp' | 'getUpBlocked' | 'getUpRefused' | 'getUpInterrupted' | 'getUpHandover' | 'getUpFailed';
  readonly time: number;
  readonly [k: string]: string | number | boolean;
}

export class AnimatedGetUp {
  readonly world: World;
  readonly character: Character;
  readonly params: AnimatedGetUpParams;
  readonly player: GetUpPlayer;
  readonly selector: GetUpSelector;
  readonly library: GetUpPoseSource[];
  readonly events: GetUpEvent[] = [];
  readonly counts = { started: 0, handovers: 0, interrupted: 0, refused: 0, blocked: 0, fallsAfterStanding: 0 };
  state: GetUpState = 'idle';
  /** Pose class and clip of the last attempt; the last refusal reason. */
  lastPose: GetUpPose = 'other';
  lastClip = '';
  refusal = '';
  /** Ranked candidates of the last attempt (debug). */
  candidates: GetUpCandidate[] = [];
  /** Time of the last getUpStart / getUpHandover (NaN before). */
  startTime = Number.NaN;
  handoverTime = Number.NaN;
  private readonly hostAnim: AnimatedLocomotion | null;
  private anim: AnimatedLocomotion | null = null;
  private readonly options: AnimatedGetUpOptions;
  private quietT = 0;
  private waitT = 0;
  private stage = -1;
  private readonly states: Float32Array;
  private readonly hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  private readonly filter: QueryFilter = { layers: ['world', 'prop'] };
  private disabled = false;
  private force: readonly string[] | undefined;
  private exclude: readonly string[] | undefined;

  constructor(world: World, character: Character, options: AnimatedGetUpOptions = {}) {
    this.world = world;
    this.character = character;
    this.options = options;
    this.params = { ...ANIMATED_GETUP_PARAMS, ...(options.params ?? {}) };
    this.hostAnim = options.anim ?? null;
    this.player = new GetUpPlayer(character.rig, world, options.player);
    this.selector = new GetUpSelector(character.rig);
    this.library = options.clips ? libraryOf(character.rig, options.clips, options.mirror ?? true) : builtinLibrary(character.rig);
    this.states = new Float32Array(STATE_STRIDE * character.rig.partCount);
    this.force = options.forceClips;
    this.exclude = options.excludeClips;
  }

  /** Replace the forced / excluded clip names (undefined = none); applies from the next attempt. */
  setClipChoice(force?: readonly string[], exclude?: readonly string[]): void { this.force = force; this.exclude = exclude; }

  /** The AnimatedLocomotion playing the clip (the host's or the private one; null between get-ups without a host one). */
  get locomotion(): AnimatedLocomotion | null { return this.hostAnim ?? this.anim; }

  /** Arm now (the body is down; the get-up starts once it has settled). */
  request(): void { if (this.state === 'idle' || this.state === 'standing') this.arm(); }

  /** Off: an attempt in progress is handed to physics (the fall behaviour) and nothing new starts until enable(). */
  disable(): void {
    this.disabled = true;
    const a = this.locomotion;
    if (this.state === 'playing' && a && a.mode === 'clip') a.takeOver('host');
    this.releasePrivate();
    this.state = 'idle';
  }

  enable(): void { this.disabled = false; }

  /** Release the private AnimatedLocomotion (restores applyImpulse). */
  dispose(): void { this.releasePrivate(); this.state = 'idle'; }

  update(): void {
    this.events.length = 0;
    const c = this.character, p = this.params;
    const a = this.locomotion;
    if (this.anim) this.anim.update();
    const aev = a ? a.events : NO_EVENTS;
    if (this.disabled) return;
    // fall / rest notifications arm the controller
    if (p.auto && this.state !== 'playing') {
      const ev = c.behaviours.events;
      for (let i = 0; i < ev.length; i++) {
        const e = ev[i]!;
        // 'lowered' (trunk on the ground) arms early: the settle below then decides, without waiting for the fall's own rest dwell
        if ((e.type === 'atRest' || e.type === 'lowered') && e.behaviour === 'bodyFall' && (this.state === 'idle' || this.state === 'standing')) this.arm();
        if (e.type === 'balanceLost' && this.state === 'standing' && !this.hostAnim) {
          this.counts.fallsAfterStanding++;
          if (this.options.handleFalls ?? true) startFall(c);
          this.state = 'idle';
        }
      }
      if (this.hostAnim && this.state !== 'settling') {
        for (const e of aev) if (e.type === 'fallen' && (this.state === 'idle' || this.state === 'standing')) this.arm();
      }
    }
    switch (this.state) {
      case 'settling':
      case 'refused':
      case 'blocked':
        this.updateDown();
        break;
      case 'playing':
        this.updatePlaying(aev);
        break;
      default:
        break;
    }
  }

  private arm(): void {
    this.state = 'settling';
    this.quietT = 0;
    this.waitT = 0;
  }

  private emit(type: GetUpEvent['type'], data: Record<string, string | number | boolean> = {}): void {
    this.events.push({ type, time: this.world.time, ...data });
  }

  private updateDown(): void {
    const c = this.character, p = this.params, dt = FIXED_DT;
    // settle
    if (c.sensors.maxPartSpeed < p.settleSpeed) this.quietT += dt; else this.quietT = 0;
    if (this.quietT < p.settleTime + p.delay) return;
    if (this.state === 'blocked') { this.waitT -= dt; if (this.waitT > 0) return; }
    // condition
    const cond = this.options.condition?.() ?? {};
    const reason = this.refuse(cond);
    if (reason) {
      if (this.state !== 'refused' || reason !== this.refusal) { this.counts.refused++; this.emit('getUpRefused', { reason }); }
      this.refusal = reason;
      this.state = 'refused';
      return;
    }
    this.refusal = '';
    this.attempt(cond);
  }

  /** The refusal reason for this condition ('' = may get up). */
  refuse(cond: GetUpCondition): string {
    const p = this.params;
    if (cond.dying) return 'dying';
    if (cond.bleeding) return 'bleeding';
    if ((cond.consciousness ?? 1) < p.minConsciousness) return 'unconscious';
    if ((cond.strength ?? 1) < p.minStrength) return 'weak';
    const ll = cond.capLegL ?? 1, lr = cond.capLegR ?? 1;
    if (ll < p.minLegCap && lr < p.minLegCap) return 'legsDisabled';
    if (Math.min(ll, lr) < p.minInjuredLegCap) return 'legDisabled';
    if ((cond.capArmL ?? 1) < p.minArmCap && (cond.capArmR ?? 1) < p.minArmCap) return 'armsDisabled';
    return '';
  }

  private attempt(cond: GetUpCondition): void {
    const c = this.character, p = this.params, rig = c.rig;
    this.world.backend.readStates(c.bodies, this.states);
    const ll = cond.capLegL ?? 1, lr = cond.capLegR ?? 1;
    const disabledLeg = ll < p.minLegCap ? 0 : lr < p.minLegCap ? 1 : -1;
    const disabledArm = (cond.capArmL ?? 1) < p.minArmCap ? 0 : (cond.capArmR ?? 1) < p.minArmCap ? 1 : -1;
    // ground under the pelvis
    const ps = STATE_STRIDE * rig.pelvis;
    const px = this.states[ps]!, py = this.states[ps + 1]!, pz = this.states[ps + 2]!;
    let gy = c.sensors.groundHeight, nx = 0, ny = 1, nz = 0;
    if (this.world.raycast([px, py + 0.5, pz], DOWN, 3, this.hit, this.filter)) {
      gy = this.hit.point[1]; nx = this.hit.normal[0]; ny = this.hit.normal[1]; nz = this.hit.normal[2];
    }
    const vigour = Math.min(cond.strength ?? 1, cond.capArmL ?? 1, cond.capArmR ?? 1, ll, lr);
    const ranked = this.selector.rank(this.states, c.sensors.partForce, gy, this.library, { disabledLeg, disabledArm, vigour });
    this.candidates = ranked;
    this.lastPose = this.selector.pose;
    // the draw's seed: options.seed, the character, the attempt and where the pelvis lies (mm)
    let seed = Math.imul((this.options.seed ?? 1) ^ 0x9e3779b9, 0x85ebca6b) ^ Math.imul(c.id + 1, 0xc2b2ae35) ^ Math.imul(this.counts.started + this.counts.blocked + 1, 0x27d4eb2f);
    seed ^= Math.imul(Math.round(px * 1000), 0x165667b1) ^ Math.imul(Math.round(pz * 1000), 0x9e3779b1);
    // on a slope no draw: the best first, as judged (phase 5 slopes); the varied clips are for level ground (maxSlope)
    const slope = Math.acos(Math.min(1, Math.max(-1, ny))) * 180 / Math.PI;
    const order = varyOrder(ranked, { seed: seed >>> 0, last: this.lastClip, vigour, force: this.force, exclude: this.exclude, draw: slope <= DRAW_MAX_SLOPE });
    const near = ranked.length > 0 ? ranked.filter((r) => r.cost <= ranked[0]!.cost + VARY_MARGIN).length : 0;
    const pl = this.player.placement;
    pl.normal[0] = nx; pl.normal[1] = ny; pl.normal[2] = nz;
    pl.disabledArm = disabledArm;
    pl.holdAt = Number.POSITIVE_INFINITY;
    let chosen: GetUpCandidate | null = null, rank = -1, how = '';
    let block = { part: '', time: 0, clip: '' };
    // never: a clip stepping with (or rising on) a disabled leg, a clip on ground steeper than its maxSlope
    const usable = order.filter(({ cand }) => !(disabledLeg >= 0 && (cand.source.stepLeg === null || cand.source.stepLeg === (disabledLeg === 0 ? 'l' : 'r')))
      && !(slope > (cand.source.maxSlope ?? 90)));
    const n = Math.min(p.maxCandidates, usable.length);
    for (let k = 0; k < n; k++) {
      const { cand, costRank } = usable[k]!;
      pl.source = cand.source; pl.yaw = cand.yaw; pl.ox = cand.ox; pl.oz = cand.oz;
      pl.groundY = gy - (nx * (cand.ox - px) + nz * (cand.oz - pz)) / Math.max(0.2, ny);
      const sw = sweepClip(rig, this.world.backend, pl);
      if (!sw.blocked) { chosen = cand; rank = costRank; how = usable[k]!.how; break; }
      if (!block.clip) block = { part: sw.part, time: sw.time, clip: cand.source.name };
    }
    if (!chosen) {
      this.counts.blocked++;
      this.emit('getUpBlocked', { clip: block.clip, part: block.part, clipTime: block.time, pose: this.lastPose });
      this.state = 'blocked';
      this.waitT = p.blockedWait;
      return;
    }
    // play
    const a = this.hostAnim ?? this.makePrivate();
    if (disabledLeg >= 0) a.setCondition({ favourLeft: disabledLeg === 0 ? 1 : 0, favourRight: disabledLeg === 1 ? 1 : 0 });
    this.lastClip = chosen.source.name;
    this.stage = -1;
    this.counts.started++;
    this.startTime = this.world.time;
    this.emit('getUpStart', { pose: this.lastPose, clip: chosen.source.name, cost: chosen.cost, rank, choice: how, near, sweptBlocked: block.clip });
    a.playClip(this.player, this.hostAnim ? 'animate' : 'physics');
    this.state = 'playing';
  }

  private makePrivate(): AnimatedLocomotion {
    if (!this.anim) {
      this.anim = new AnimatedLocomotion(this.world, this.character, {
        handleFalls: true, autoReturn: false, balanceParams: this.options.balanceParams,
      });
    }
    return this.anim;
  }

  private releasePrivate(): void {
    if (this.anim) { this.anim.dispose(); this.anim = null; }
  }

  private updatePlaying(aev: readonly AnimEvent[]): void {
    const pl = this.player;
    if (pl.stage !== this.stage && pl.stage >= 0) {
      this.stage = pl.stage;
      this.emit('getUp', { stage: pl.placement.source.stages[pl.stage]?.name ?? String(pl.stage), clip: this.lastClip });
    }
    for (const e of aev) {
      if (e.type === 'takeover') {
        const stage = pl.placement.source.stages[Math.max(0, pl.stage)]?.name ?? '';
        if (e.reason === 'handover' || pl.standing) {
          this.handover(e.reason === 'handover' ? 'end' : e.reason);
        } else {
          this.counts.interrupted++;
          this.emit('getUpInterrupted', { reason: e.reason, part: e.part, stage, clipTime: pl.t });
          // The body must never be left without an owner: with handleFalls off the host starts falls on balanceLost, but an
          // interrupted clip has no balance to lose (seen: a stiff body in the rest pose). Idempotent on a running fall.
          startFall(this.character);
          this.releasePrivate();
          this.state = 'idle';
        }
        return;
      }
      if (e.type === 'clipEnd' && this.hostAnim) { this.handover('end'); return; }
    }
    if (this.hostAnim && this.hostAnim.mode !== 'clip' && this.state === 'playing') {
      // the host's AnimatedLocomotion left clip mode without telling (e.g. the host called enable / dispose)
      this.emit('getUpFailed', { reason: 'host' });
      this.state = 'idle';
    }
  }

  private handover(how: string): void {
    this.counts.handovers++;
    this.handoverTime = this.world.time;
    this.emit('getUpHandover', { clip: this.lastClip, how, duration: this.world.time - this.startTime });
    this.releasePrivate();
    this.state = 'standing';
  }
}

const DOWN: [number, number, number] = [0, -1, 0];
/** Steepest ground (deg) on which the clip is drawn (above it: cost order). */
const DRAW_MAX_SLOPE = 5;
const NO_EVENTS: readonly AnimEvent[] = [];
