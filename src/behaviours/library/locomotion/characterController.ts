/**
 * CharacterController: the host-facing locomotion API for one character, and the arbiter between the standing
 * balance controller (bodyBalanceB), the `locomotion` layer and the fall (bodyFall).
 *
 *   const cc = new CharacterController(character);           // starts bodyBalanceB if no balance layer runs
 *   // every frame, before world.step():
 *   cc.setVelocity(vx, vz);                                    // world m/s (camera-relative WASD → world in the host)
 *   cc.setFacing(Number.NaN);                                  // NaN = face the travel direction; or a heading (aiming)
 *   cc.setGait(GAIT_AUTO);                                     // or GAIT_WALK / GAIT_JOG / GAIT_RUN
 *   world.step();
 *   cc.update();                                               // after the step: arbitration, events, state
 *   for (const e of cc.events) if (e.type === 'footstep') playStep(e.foot, e.x, e.y, e.z, e.strength);
 *   cc.state.gait, cc.state.speed, cc.state.mode, cc.state.phase, cc.state.contactL ...
 *
 * Arbitration (hand-over rules):
 *  - idle → moving: a command above 0.05 m/s stops the balance layer (fade 0.15 s) and starts the locomotion layer
 *    (fade-in 0.15 s) at PRIORITY.locomotion; the locomotion layer begins in double support from the planted feet.
 *  - moving → idle: the locomotion layer reports 'standing' (no command, body at rest, capture point between the
 *    feet for 0.3 s): bodyBalanceB is started fresh (fade-in 0.3 s; it reads the planted feet; with the params of the
 *    bodyBalanceB stopped at the start of the walk, so a host's tuning survives, plus favour) and the locomotion
 *    layer stopped (fade 0.3 s).
 *  - moving → recovering: the locomotion layer reports 'recover' (the capture point beyond what the gait can catch):
 *    bodyBalanceB takes over at once (fade 0.1 s) and does its recovery stepping; when it reports
 *    balanceRecovered and a command is still held, walking resumes.
 *  - any → fallen: 'balanceLost' from either layer → startFall (which stops the balance layers; this controller
 *    stops the locomotion layer). No automatic get-up yet.
 *  - any → fallen at once: a layer in TAKEOVER_LAYER_IDS (bodyFall) is running that someone else started (startFall /
 *    startDescent stop the priority 0–29 band, the locomotion layer included; this controller then starts nothing,
 *    neither balance nor locomotion, until resume()).
 *  - any → yielded: something else takes the body. stop() (the host or another director asks: the locomotion layer
 *    and the controller's own bodyBalanceB are stopped) or the locomotion layer was stopped from outside (e.g. a fall
 *    director or the host stopping it). A yielded controller writes nothing and starts nothing until
 *    resume() (which adopts a running bodyBalanceB, or starts one, and is idle again).
 *
 * Condition (the injury side): setCondition({ strength, favourLeft, favourRight }).
 *  - strength 0..1 caps the speed (the tone / torque loss itself comes from the injury condition layer below, which
 *    every layer multiplies in; the locomotion layer's own `strength` param is left to the host):
 *    v ≤ walkSpeedCap · sqrt((strength − stopStrength) / (1 − stopStrength)) (1.4 m/s at full strength).
 *  - favourLeft / favourRight 0..1 spare that leg: the swing of the other leg is up to 30 % quicker (less time on the
 *    favoured leg, a shorter step while standing on it: a limp) and the speed cap blends to 0.5 − 0.3 f m/s by f = 1/3.
 *    Also passed to every bodyBalanceB this controller starts (its own favourLeft / favourRight).
 *  - strength below stopStrength (0.45): the walk decelerates (as for a zero command) and below 0.35 m/s hands to
 *    bodyBalanceB (warm start, without waiting for a full stop), where the
 *    injury director's sink / descent act; walking is allowed again above stopStrength + 0.1.
 * Tracked gait (options.tracked, off by default): above upSpeed (0.8 m/s) the walk is animation-driven: the gaitTrack
 * layer (tracker.ts) makes the physical body follow a kinematic gait reference (the procedural walk / jog of
 * proceduralGait.ts, or a host GaitPoseSource). Hand-overs happen at a touchdown so both layers agree on which foot
 * supports, and cross-fade over TRACK_FADE:
 *  - physical walker → tracked gait: the walker's acceleration-limited command reaches upSpeed (and the body moves at
 *    upSpeed − 0.15 or faster): at its next footstep the tracker starts from that foot, the walker's command and heading.
 *  - tracked gait → physical walker: the tracker's command falls to downSpeed (0.6): at its next footstep the walker
 *    starts warm (warmStart: no gait initiation; the other foot swings first) and walks on or stops as before.
 *  - tracked gait → recovering: the tracker's 'recover' (a push or hit: velocity error, momentum jump or capture-point
 *    error beyond its thresholds) starts bodyBalanceB warm on the moving body, as the walker's does; walking resumes
 *    through the physical walker (it hands up again once fast enough).
 * Off must be off: nothing here runs unless a CharacterController is created, and nothing of the tracked gait unless
 * options.tracked.enabled.
 */
import type { Character } from '../../../world/types.js';
import type { LayerHandle } from '../../types.js';
import { PRIORITY } from '../../types.js';
import { defineBehaviour } from '../../params.js';
import { bodyBalanceB } from '../balance2/index.js';
import { startFall } from '../falls/index.js';
import { CMD_FACING, CMD_GAIT, CMD_VX, CMD_VZ, createLocomotionController, PHASE_SWING, type LocomotionController, type LocomotionParams } from './controller.js';
import { GAIT_RUN, JOG_TO_RUN_LABEL } from './gait.js';
import { LOCOMOTION_PARAMS } from './params.js';
import type { LocomotionReference } from './reference.js';
import type { GaitPoseSource } from './gaitSource.js';
import { createGaitTracker, TRACK_LAYER_ID, type GaitTracker, type TrackParams } from './tracker.js';
import { TRACK_PARAMS } from './trackerParams.js';

/** Behaviour id of the locomotion layer (stable: hosts and other directors match layers by it). */
export const LOCOMOTION_LAYER_ID = 'locomotion';
/** Behaviour ids treated as the standing balance layer. Exact ids, not /balance/i: armsCounterbalance matches that
 *  pattern, and adopting it as "the balance layer" stopped the arms instead of balance at the hand-over to walking
 *  (bodyBalanceB then kept running under the locomotion layer at the same priority). */
export const BALANCE_LAYER_IDS: readonly string[] = [bodyBalanceB.id, 'bodyBalance'];

/** Behaviour ids of layers that take the whole body (a fall / descent): one of them running means yield. */
export const TAKEOVER_LAYER_IDS: readonly string[] = ['bodyFall'];

export const GAIT_AUTO = -1;
export const GAIT_WALK_CMD = 0;
export const GAIT_JOG_CMD = 1;
export const GAIT_RUN_CMD = 2;

export type LocomotionMode = 'idle' | 'moving' | 'stopping' | 'turning' | 'recovering' | 'fallen' | 'yielded';

/** What the injury / health side tells the walker (see the header). */
export interface LocomotionCondition {
  strength: number;
  favourLeft: number;
  favourRight: number;
}
export type GaitName = 'stand' | 'walk' | 'jog' | 'run';

export interface LocomotionState {
  mode: LocomotionMode;
  gait: GaitName;
  /** Horizontal COM speed (m/s). */
  speed: number;
  /** Stride phase 0..1 (0 = left touchdown, 0.5 = right touchdown). */
  phase: number;
  /** Heading (rad, 0 = +Z, positive toward +X). */
  heading: number;
  contactL: boolean;
  contactR: boolean;
  /** Assist applied by the locomotion layer this step (0 when off, standing on balance, fallen): |force| / body weight,
   *  and the force on the pelvis (world N). Show it: every assisted number must say so. */
  assist: number;
  readonly assistForce: Float64Array;
  /** The tracked gait (animation-driven walk) has the body. */
  tracked: boolean;
}

/** Optional bounded assists (fractions of body weight; all 0 = pure physics, the default). See LOCOMOTION_PARAMS. */
export interface LocomotionAssist {
  forward: number;
  lateral: number;
  upright: number;
  lift: number;
  max: number;
}

export type LocomotionEvent =
  | { type: 'footstep'; foot: 'l' | 'r'; x: number; y: number; z: number; strength: number; time: number }
  | { type: 'gaitChanged'; gait: GaitName; time: number }
  | { type: 'modeChanged'; mode: LocomotionMode; time: number }
  | { type: 'balanceLost'; reason: string; time: number };

export interface CharacterControllerOptions {
  /** Params of the locomotion layer (see LOCOMOTION_PARAMS). */
  readonly params?: Partial<LocomotionParams>;
  /** Reference-pose source (default: the built-in procedural gait). */
  readonly reference?: LocomotionReference;
  /** Start bodyBalanceB if no balance layer is running (default true). */
  readonly startBalance?: boolean;
  /** Hand over to the fall on balanceLost (default true). */
  readonly handleFalls?: boolean;
  /** Below this condition strength the character stops walking and stands on bodyBalanceB (default 0.45: above the injury model's sinking threshold, so balance owns the body before the director's sink / descent). */
  readonly stopStrength?: number;
  /** Speed cap at full strength (m/s, default 1.4: the walk; raise it once jogging works). */
  readonly walkSpeedCap?: number;
  /** Rate at which applied favour follows setCondition's favour (1/s, default 0.6: 0 → 0.6 over 1 s, about a stride
   *  at the limp speeds). A step change mid-stride is not passed on as a step. Infinity = at once. */
  readonly favourRate?: number;
  /** Tracked gait above upSpeed (default: off). See the header. */
  readonly tracked?: TrackedGaitOptions;
}

export interface TrackedGaitOptions {
  readonly enabled?: boolean;
  /** Hand up to the tracked gait at this commanded speed (m/s, default 0.8). */
  readonly upSpeed?: number;
  /** Hand back to the physical walker at this commanded speed (m/s, default 0.6). */
  readonly downSpeed?: number;
  /** Params of the gaitTrack layer (TRACK_PARAMS). */
  readonly params?: Partial<TrackParams>;
  /** Pose source (default: the procedural walk / jog). */
  readonly source?: GaitPoseSource;
}

/** Speed cap while favouring a leg by f ≥ 1/3: LIMP_SPEED − LIMP_SPEED_DROP·f (m/s; 0.4 at 1/3, 0.32 at 0.6, 0.2 at 1).
 *  Measured (viewer stack, natural arms): favour alone holds 0.6 at 0.41 m/s and 1 at 0.35, but with the injury
 *  condition layer weakening the favoured leg (femoral hit, inner left thigh, favour 0.6 stepped in) 0.4 m/s fell 4/6
 *  in 15 s and 0.3 / 0.2 m/s held 4/4; a cap of 0.45 at favour 1 fell 3/3. */
const LIMP_SPEED = 0.5, LIMP_SPEED_DROP = 0.3;
/** Too weak to walk: hand to bodyBalanceB (warm) once the COM is slower than this (m/s). */
const WEAK_HANDOVER_SPEED = 0.35;
const LOCO_FADE_IN = 0.15, LOCO_FADE_OUT = 0.3, BAL_FADE_OUT = 0.15, BAL_FADE_IN = 0.3;
/** Cross-fade between the physical walker and the tracked gait (s). */
const TRACK_FADE = 0.25;

export class CharacterController {
  readonly state: LocomotionState = { mode: 'idle', gait: 'stand', speed: 0, phase: 0, heading: 0, contactL: true, contactR: true, assist: 0, assistForce: new Float64Array(3), tracked: false };
  /** Events of the last update() (new array each update; host-side, not on the physics hot path). */
  events: LocomotionEvent[] = [];
  /** bodyBalanceB has announced a step that has not landed yet (no hand-over to walking until it lands). */
  private balStepInFlight = false;
  /** The live locomotion controller while moving (debug), else null. */
  loco: LocomotionController | null = null;
  private locoLayer: LayerHandle | null = null;
  private balLayer: LayerHandle | null = null;
  private readonly cmd = new Float64Array([0, 0, Number.NaN, GAIT_AUTO]);
  private readonly def;
  private reference: LocomotionReference | null;
  private readonly handleFalls: boolean;
  private lastGait: GaitName = 'stand';
  /** The command as sent to the layer (speed-capped by the condition). */
  private readonly cmdOut = new Float64Array([0, 0, Number.NaN, GAIT_AUTO]);
  readonly condition: LocomotionCondition = { strength: 1, favourLeft: 0, favourRight: 0 };
  private readonly stopStrength: number;
  private readonly walkSpeedCap: number;
  /** Too weak to walk (hysteresis: set below stopStrength, cleared above stopStrength + 0.1). */
  private tooWeak = false;
  private readonly favourRate: number;
  /** Favour as applied (left, right): follows condition.favour* at favourRate. */
  readonly favourApplied = new Float64Array(2);
  /** The live tracked-gait layer while it has the body (debug), else null. */
  tracker: GaitTracker | null = null;
  private trackLayer: LayerHandle | null = null;
  private readonly trackDef;
  private readonly trackOpts: { enabled: boolean; up: number; down: number; params: Partial<TrackParams>; source: GaitPoseSource | null };
  private readonly trackInit = new Float64Array(4);

  constructor(readonly character: Character, options: CharacterControllerOptions = {}) {
    this.reference = options.reference ?? null;
    this.handleFalls = options.handleFalls ?? true;
    this.stopStrength = options.stopStrength ?? 0.45;
    const tr = options.tracked;
    this.trackOpts = { enabled: tr?.enabled ?? false, up: tr?.upSpeed ?? 0.8, down: tr?.downSpeed ?? 0.6, params: { ...(tr?.params ?? {}) }, source: tr?.source ?? null };
    this.walkSpeedCap = options.walkSpeedCap ?? (this.trackOpts.enabled ? 3.5 : 1.4);
    this.favourRate = options.favourRate ?? 0.6;
    const self = this;
    this.def = defineBehaviour({
      id: LOCOMOTION_LAYER_ID,
      doc: 'Walking/running: capture-point foot placement, stance support force, swing to the foothold, procedural or host reference pose.',
      params: LOCOMOTION_PARAMS,
      create(params, rig) {
        const c = createLocomotionController(params, rig);
        if (self.reference) c.setReference(self.reference);
        self.loco = c;
        return c;
      },
    });
    this.trackDef = defineBehaviour({
      id: TRACK_LAYER_ID,
      doc: 'Tracked gait: the physical body follows a kinematic gait reference (procedural walk / jog or a host animation) with stiff muscles; hands disturbances to the balancer.',
      params: TRACK_PARAMS,
      create(params, rig) {
        const t = createGaitTracker(params, rig);
        if (self.trackOpts.source) t.setSource(self.trackOpts.source);
        const i = self.trackInit;
        t.init(i[0]!, i[1]!, i[2]!, i[3]!);
        self.tracker = t;
        return t;
      },
    });
    this.params = { ...(options.params ?? {}) };
    for (const l of character.behaviours.layers) if (BALANCE_LAYER_IDS.includes(l.behaviour) && l.status === 'running') this.balLayer = l;
    if (!this.balLayer && (options.startBalance ?? true)) { this.balLayer = character.behaviours.start(bodyBalanceB); this.ownBalance = true; }
  }

  private readonly params: Partial<LocomotionParams>;
  /** Params of the last bodyBalanceB this controller stopped (the host's tuning, the injury director's sink …), reused
   *  when it starts bodyBalanceB again. Read from the stack's layer object (duck-typed: not part of LayerHandle). */
  private balParams: Record<string, unknown> = {};
  /** The current balLayer was started by this controller (stop() stops it; host layers are left alone). */
  private ownBalance = false;

  /** Desired horizontal velocity (world m/s). */
  setVelocity(vx: number, vz: number): void { this.cmd[CMD_VX] = vx; this.cmd[CMD_VZ] = vz; this.sync(); }
  /** Desired heading (rad); NaN = face the direction of travel. */
  setFacing(heading: number): void { this.cmd[CMD_FACING] = heading; this.sync(); }
  /** GAIT_AUTO (from speed), GAIT_WALK_CMD, GAIT_JOG_CMD, GAIT_RUN_CMD (layer: -1 auto, 0 walk, >= 1 run mechanics). */
  setGait(g: number): void { this.cmd[CMD_GAIT] = g; this.sync(); }
  private sync(): void {
    if (this.loco) { this.capCommand(); this.loco.command.set(this.cmdOut); }
    if (this.tracker) { this.capCommand(); this.tracker.command.set(this.cmdOut); }
  }

  /** Injury / health condition (partial: missing keys keep their values). Live: the locomotion layer and the
   *  controller's own bodyBalanceB get strength / favour at once. */
  setCondition(c: Partial<LocomotionCondition>): void {
    const k = this.condition;
    if (c.strength !== undefined) k.strength = clamp01(c.strength);
    if (c.favourLeft !== undefined) k.favourLeft = clamp01(c.favourLeft);
    if (c.favourRight !== undefined) k.favourRight = clamp01(c.favourRight);
    // strength is NOT passed to the layer's own tone: the injury condition layer below already scales tone / torque by
    // it (passing it too counted it twice and made the weakened stop fall); it caps the speed and gates walking here.
    // Favour reaches the layers through rampFavour (update), at favourRate.
    if (!(this.favourRate < Infinity)) this.rampFavour(0);
    this.sync();
  }

  /** Move the applied favour toward the condition's by at most favourRate·dt and pass it on when it changed. */
  private rampFavour(dt: number): void {
    const a = this.favourApplied, k = this.condition, m = this.favourRate * dt;
    const tl = k.favourLeft, tr = k.favourRight;
    const l = this.favourRate < Infinity ? a[0]! + Math.max(-m, Math.min(m, tl - a[0]!)) : tl;
    const r = this.favourRate < Infinity ? a[1]! + Math.max(-m, Math.min(m, tr - a[1]!)) : tr;
    if (l === a[0] && r === a[1]) return;
    a[0] = l; a[1] = r;
    const pp = this.params as { -readonly [K in keyof LocomotionParams]?: LocomotionParams[K] };
    pp.favourLeft = l; pp.favourRight = r;
    this.locoLayer?.setParams?.({ favourLeft: l, favourRight: r } as never);
    if (this.ownBalance) this.balLayer?.setParams?.({ favourLeft: l, favourRight: r } as never);
  }

  /** Assists (partial, live). Off by default; { forward: 0, lateral: 0, upright: 0, lift: 0 } switches them off. */
  setAssist(a: Partial<LocomotionAssist>): void {
    const pp = this.params as { -readonly [K in keyof LocomotionParams]?: LocomotionParams[K] };
    const q: Partial<LocomotionParams> = {};
    const w = q as { -readonly [K in keyof LocomotionParams]?: LocomotionParams[K] };
    if (a.forward !== undefined) w.assistForward = a.forward;
    if (a.lateral !== undefined) w.assistLateral = a.lateral;
    if (a.upright !== undefined) w.assistUpright = a.upright;
    if (a.lift !== undefined) w.assistLift = a.lift;
    if (a.max !== undefined) w.assistMax = a.max;
    Object.assign(pp, q);
    this.locoLayer?.setParams?.(q as never);
  }

  /** Speed cap from the condition (m/s). */
  get speedCap(): number {
    const k = this.condition, u = (k.strength - this.stopStrength) / (1 - this.stopStrength);
    const f = Math.max(this.favourApplied[0]!, this.favourApplied[1]!), base = this.walkSpeedCap * Math.sqrt(clamp01(u)), w = Math.min(1, 3 * f);
    return Math.min(base, (1 - w) * base + w * (LIMP_SPEED - LIMP_SPEED_DROP * f));
  }

  private capCommand(): void {
    const o = this.cmdOut;
    o.set(this.cmd);
    const sp = Math.hypot(o[CMD_VX]!, o[CMD_VZ]!), cap = this.speedCap;
    if (this.tooWeak) { o[CMD_VX] = 0; o[CMD_VZ] = 0; }
    else if (sp > cap) { o[CMD_VX] = o[CMD_VX]! * cap / sp; o[CMD_VZ] = o[CMD_VZ]! * cap / sp; }
  }

  /** Something else takes the body (a fall, a scripted act): stop the locomotion layer and this controller's own
   *  bodyBalanceB (fade, s) and do nothing until resume(). Layers the host started are left alone. */
  stop(fade = 0.1, mode: LocomotionMode = 'yielded'): void {
    this.dropLoco(fade);
    this.dropTrack(fade);
    if (this.ownBalance && this.balLayer && this.balLayer.status === 'running') { this.saveBalanceParams(this.balLayer); this.balLayer.stop(fade); }
    this.locoLayer = null; this.loco = null; this.balLayer = null; this.ownBalance = false;
    this.setMode(mode, this.character.sensors.time);
    this.state.assist = 0; this.state.assistForce.fill(0);
  }

  /** Stop the locomotion layer; its assists end at once, not with its fade (a fall stays a real fall). */
  private dropLoco(fade: number): void {
    const l = this.locoLayer;
    if (!l || l.status !== 'running') return;
    l.setParams?.({ assistForward: 0, assistLateral: 0, assistUpright: 0, assistLift: 0 } as never);
    l.stop(fade);
  }

  /** Stop the tracked-gait layer; its root assist ends at once. */
  private dropTrack(fade: number): void {
    const l = this.trackLayer;
    this.trackLayer = null; this.tracker = null;
    if (!l || l.status !== 'running') return;
    l.setParams?.({ rootAssistMax: 0 } as never);
    l.stop(fade);
  }

  /** Physical walker → tracked gait at a touchdown of foot `landed` (0 left, 1 right). */
  private startTrack(landed: number): void {
    const d = this.loco?.debug, s = this.character.sensors, i = this.trackInit;
    // velocity continuity: the tracker's command starts at the body's speed, along the walker's commanded direction
    const sp = Math.hypot(s.comVel[0]!, s.comVel[2]!), cx = d ? d.vCmd[0]! : s.comVel[0]!, cz = d ? d.vCmd[1]! : s.comVel[2]!, cl = Math.hypot(cx, cz);
    i[0] = landed; i[1] = cl > 1e-6 ? cx * sp / cl : 0; i[2] = cl > 1e-6 ? cz * sp / cl : 0; i[3] = d ? d.heading : s.heading;
    this.trackLayer = this.character.behaviours.start(this.trackDef, this.trackOpts.params as never, { priority: PRIORITY.locomotion, fadeIn: TRACK_FADE, fadeOut: TRACK_FADE });
    this.dropLoco(TRACK_FADE);
    this.locoLayer = null; this.loco = null;
    this.sync();
  }

  /** Tracked gait → physical walker (warm) at a touchdown of foot `landed`: the other foot swings first. */
  private startWalkWarm(landed: number): void {
    const p = { ...this.params, warmStart: 1, firstFoot: landed === 0 ? 1 : 0 };
    this.locoLayer = this.character.behaviours.start(this.def, p as never, { priority: PRIORITY.locomotion, fadeIn: TRACK_FADE, fadeOut: LOCO_FADE_OUT });
    this.dropTrack(TRACK_FADE);
    this.sync();
  }

  /** After stop() / a takeover: stand again on a running bodyBalanceB (adopted) or a fresh one, idle. */
  resume(): void {
    if (this.state.mode !== 'yielded' && this.state.mode !== 'fallen') return;
    this.balLayer = null; this.ownBalance = false;
    for (const l of this.character.behaviours.layers) if (BALANCE_LAYER_IDS.includes(l.behaviour) && l.status === 'running') this.balLayer = l;
    if (!this.balLayer) this.startBalance(BAL_FADE_IN);
    this.balStepInFlight = false;
    this.setMode('idle', this.character.sensors.time);
  }
  setReference(ref: LocomotionReference | null): void { this.reference = ref; this.loco?.setReference(ref); }

  private emit(e: LocomotionEvent): void { this.events.push(e); }

  private setMode(m: LocomotionMode, t: number): void {
    if (this.state.mode === m) return;
    this.state.mode = m;
    this.emit({ type: 'modeChanged', mode: m, time: t });
  }

  private startLoco(): void {
    // every running standing-balance layer (the host may have started its own), and only those
    for (const l of this.character.behaviours.layers) {
      if (!BALANCE_LAYER_IDS.includes(l.behaviour) || l.status !== 'running') continue;
      this.saveBalanceParams(l);
      l.stop(BAL_FADE_OUT);
    }
    this.balLayer = null; this.ownBalance = false;
    this.locoLayer = this.character.behaviours.start(this.def, this.params as never, { priority: PRIORITY.locomotion, fadeIn: LOCO_FADE_IN, fadeOut: LOCO_FADE_OUT });
  }

  /** Start a fresh bodyBalanceB. warm: on a moving body (hand-over from walking): no settling window, a step planned
   *  on the first frame, and no fade-in (a warm restart collapses while its legs fade in). */
  private startBalance(fadeIn: number, warm = false): void {
    const p = { ...this.balParams, favourLeft: this.favourApplied[0], favourRight: this.favourApplied[1], warmStart: warm };
    this.balLayer = this.character.behaviours.start(bodyBalanceB, p as never, { fadeIn: warm ? 0 : fadeIn });
    this.ownBalance = true;
    this.balStepInFlight = false;
    this.dropLoco(LOCO_FADE_OUT);
    this.dropTrack(0.1);
    this.locoLayer = null;
    this.loco = null;
  }

  /** Call once after every world.step(). */
  update(): void {
    this.events.length = 0;
    const c = this.character, t = c.sensors.time;
    this.rampFavour(1 / 60);
    if (this.state.mode === 'yielded') { this.readState(); return; }
    // a fall layer started by someone else (the injury director's startFall / startDescent while walking): fallen at
    // once, nothing restarted under it; the locomotion layer stopped by someone else (no fall): yielded
    if (this.state.mode !== 'fallen' && this.takenOver()) { this.stop(0.1, 'fallen'); this.readState(); return; }
    if (this.locoLayer?.status === 'stopped' || this.trackLayer?.status === 'stopped') { this.stop(); this.readState(); return; }
    if (this.state.mode === 'fallen') { this.readState(); return; } // nothing is started under a fall
    const str = this.condition.strength;
    if (!this.tooWeak && str < this.stopStrength) this.tooWeak = true;
    else if (this.tooWeak && str > this.stopStrength + 0.1) this.tooWeak = false;
    const want = !this.tooWeak && (Math.hypot(this.cmd[CMD_VX]!, this.cmd[CMD_VZ]!) > 0.05 || (this.params.stepInPlace ?? 0) > 0.5);
    // forward the (capped) command to the live layer (the same Float64Array slots)
    this.sync();
    let lost = '', standing = false, recover = false, recovered = false, locoStep = -1, trackStep = -1;
    for (const e of c.behaviours.events) {
      const fromTrack = this.trackLayer !== null && e.layer === this.trackLayer.id;
      if (fromTrack) {
        if (e.type === 'balanceLost') lost = String(e.data?.reason ?? '');
        else if (e.type === 'recover') recover = true;
        else if (e.type === 'footstep') {
          const d = e.data!;
          trackStep = d.foot === 'r' ? 1 : 0;
          this.emit({ type: 'footstep', foot: d.foot === 'r' ? 'r' : 'l', x: Number(d.x), y: Number(d.y), z: Number(d.z), strength: Number(d.strength), time: t });
        }
        continue;
      }
      const fromLoco = this.locoLayer !== null && e.layer === this.locoLayer.id;
      const fromBal = this.balLayer !== null && e.layer === this.balLayer.id;
      if (e.type === 'balanceLost' && (fromLoco || fromBal)) lost = String(e.data?.reason ?? '');
      else if (fromLoco && e.type === 'standing') standing = true;
      else if (fromLoco && e.type === 'recover') recover = true;
      else if (fromBal && e.type === 'balanceRecovered') recovered = true;
      else if (fromBal && e.type === 'step') this.balStepInFlight = true;
      else if (fromBal && e.type === 'footDown') this.balStepInFlight = false;
      else if (fromLoco && e.type === 'footstep') {
        const d = e.data!;
        locoStep = d.foot === 'r' ? 1 : 0;
        this.emit({ type: 'footstep', foot: d.foot === 'r' ? 'r' : 'l', x: Number(d.x), y: Number(d.y), z: Number(d.z), strength: Number(d.strength), time: t });
      }
    }
    if (lost !== '') {
      this.emit({ type: 'balanceLost', reason: lost, time: t });
      this.dropLoco(0.1);
      this.dropTrack(0.1);
      this.locoLayer = null; this.loco = null;
      if (this.handleFalls) startFall(c);
      this.balLayer = null; this.ownBalance = false;
      this.setMode('fallen', t);
    } else if (this.state.mode === 'idle') {
      if (want && !this.balStepInFlight) { this.startLoco(); this.setMode('moving', t); }
    } else if (this.state.mode === 'moving' || this.state.mode === 'stopping' || this.state.mode === 'turning') {
      if (recover) { this.startBalance(0, true); this.setMode('recovering', t); }
      // too weak to walk: do not wait for a full stop on weakening legs; once slow, balance takes over warm
      else if (this.tooWeak && this.state.speed < WEAK_HANDOVER_SPEED) { this.startBalance(0, true); this.setMode('idle', t); }
      else if (standing && !want) { this.startBalance(BAL_FADE_IN); this.setMode('idle', t); }
      else if (this.tracker) {
        const d = this.tracker.debug;
        // down to the walker at a footstep once the command and the body have both slowed to downSpeed (+ 0.1)
        if (trackStep >= 0 && d.speedCmd <= this.trackOpts.down && this.state.speed <= this.trackOpts.down + 0.1) this.startWalkWarm(trackStep);
        const m: LocomotionMode = !want ? 'stopping' : Math.abs(d.turnRate) > 0.6 ? 'turning' : 'moving';
        this.setMode(m, t);
      } else if (this.loco) {
        const d = this.loco.debug;
        const m: LocomotionMode = !want ? 'stopping' : Math.abs(d.turnRate) > 0.6 ? 'turning' : 'moving';
        const up = this.trackOpts.up;
        if (this.trackOpts.enabled && want && locoStep >= 0 && Math.hypot(d.vCmd[0]!, d.vCmd[1]!) >= up && this.state.speed >= up - 0.15) this.startTrack(locoStep);
        this.setMode(m, t);
      }
    } else if (this.state.mode === 'recovering') {
      if (recovered && !this.balStepInFlight) { if (want) { this.startLoco(); this.setMode('moving', t); } else this.setMode('idle', t); }
    }
    this.readState();
  }

  private saveBalanceParams(l: LayerHandle): void {
    if (l.behaviour !== bodyBalanceB.id) return; // another balance implementation's params do not fit bodyBalanceB
    const p = (l as unknown as { params?: Record<string, unknown> }).params;
    if (!p || typeof p !== 'object') return;
    const out: Record<string, unknown> = {};
    for (const k in p) if (k in bodyBalanceB.params) out[k] = p[k];
    this.balParams = out;
  }

  private takenOver(): boolean {
    const ls = this.character.behaviours.layers;
    for (let i = 0; i < ls.length; i++) if (ls[i]!.status === 'running' && TAKEOVER_LAYER_IDS.includes(ls[i]!.behaviour)) return true;
    return false;
  }

  private readState(): void {
    const s = this.character.sensors;
    const want = !this.tooWeak && Math.hypot(this.cmd[CMD_VX]!, this.cmd[CMD_VZ]!) > 0.05;
    this.state.speed = Math.hypot(s.comVel[0]!, s.comVel[2]!);
    const tk = this.tracker;
    this.state.tracked = tk !== null;
    this.state.heading = tk ? tk.debug.heading : this.loco ? this.loco.debug.heading : s.heading;
    this.state.phase = tk ? tk.debug.phase : this.loco ? this.loco.debug.stridePhase : 0;
    this.state.contactL = s.footL.contact; this.state.contactR = s.footR.contact;
    const d = this.loco?.debug, lw = this.locoLayer?.weight ?? 0;
    this.state.assist = d ? d.assistFrac * lw : 0;
    for (let i = 0; i < 3; i++) this.state.assistForce[i] = d ? d.assistF[i]! * lw : 0;
    if (tk) {
      const tw = this.trackLayer?.weight ?? 0;
      this.state.assist += tk.debug.assistFrac * tw;
      for (let i = 0; i < 3; i++) this.state.assistForce[i] = this.state.assistForce[i]! + tk.debug.assistF[i]! * tw;
    }
    let g: GaitName = 'stand';
    if (tk) g = tk.debug.speedCmd > 2.1 ? (this.state.speed > JOG_TO_RUN_LABEL ? 'run' : 'jog') : 'walk';
    else if (this.loco && (want || this.loco.debug.phase === PHASE_SWING)) {
      const run = this.loco.debug.gait === GAIT_RUN;
      g = run ? (this.state.speed > JOG_TO_RUN_LABEL ? 'run' : 'jog') : 'walk';
    }
    this.state.gait = g;
    if (g !== this.lastGait) { this.lastGait = g; this.emit({ type: 'gaitChanged', gait: g, time: s.time }); }
  }
}

function clamp01(x: number): number { return x < 0 ? 0 : x > 1 ? 1 : x; }
