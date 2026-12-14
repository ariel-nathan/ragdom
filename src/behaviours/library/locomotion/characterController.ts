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
 *    feet for 0.3 s): bodyBalanceB is started fresh (fade-in 0.3 s; it reads the planted feet) and the locomotion
 *    layer stopped (fade 0.3 s).
 *  - moving → recovering: the locomotion layer reports 'recover' (the capture point beyond what the gait can catch):
 *    bodyBalanceB takes over at once (fade 0.1 s) and does its recovery stepping; when it reports
 *    balanceRecovered and a command is still held, walking resumes.
 *  - any → fallen: 'balanceLost' from either layer → startFall (which stops the balance layers; this controller
 *    stops the locomotion layer). No automatic get-up yet.
 * Off must be off: nothing here runs unless a CharacterController is created.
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

export const GAIT_AUTO = -1;
export const GAIT_WALK_CMD = 0;
export const GAIT_JOG_CMD = 1;
export const GAIT_RUN_CMD = 2;

export type LocomotionMode = 'idle' | 'moving' | 'stopping' | 'turning' | 'recovering' | 'fallen';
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
}

const LOCO_FADE_IN = 0.15, LOCO_FADE_OUT = 0.3, BAL_FADE_OUT = 0.15, BAL_FADE_IN = 0.3;

export class CharacterController {
  readonly state: LocomotionState = { mode: 'idle', gait: 'stand', speed: 0, phase: 0, heading: 0, contactL: true, contactR: true };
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

  constructor(readonly character: Character, options: CharacterControllerOptions = {}) {
    this.reference = options.reference ?? null;
    this.handleFalls = options.handleFalls ?? true;
    const self = this;
    this.def = defineBehaviour({
      id: 'locomotion',
      doc: 'Walking/running: capture-point foot placement, stance support force, swing to the foothold, procedural or host reference pose.',
      params: LOCOMOTION_PARAMS,
      create(params, rig) {
        const c = createLocomotionController(params, rig);
        if (self.reference) c.setReference(self.reference);
        self.loco = c;
        return c;
      },
    });
    this.params = { ...(options.params ?? {}) };
    for (const l of character.behaviours.layers) if (/balance/i.test(l.behaviour) && l.status === 'running') this.balLayer = l;
    if (!this.balLayer && (options.startBalance ?? true)) this.balLayer = character.behaviours.start(bodyBalanceB);
  }

  private readonly params: Partial<LocomotionParams>;

  /** Desired horizontal velocity (world m/s). */
  setVelocity(vx: number, vz: number): void { this.cmd[CMD_VX] = vx; this.cmd[CMD_VZ] = vz; this.sync(); }
  /** Desired heading (rad); NaN = face the direction of travel. */
  setFacing(heading: number): void { this.cmd[CMD_FACING] = heading; this.sync(); }
  /** GAIT_AUTO (from speed), GAIT_WALK_CMD, GAIT_JOG_CMD, GAIT_RUN_CMD (layer: -1 auto, 0 walk, >= 1 run mechanics). */
  setGait(g: number): void { this.cmd[CMD_GAIT] = g; this.sync(); }
  private sync(): void { if (this.loco) this.loco.command.set(this.cmd); }
  setReference(ref: LocomotionReference | null): void { this.reference = ref; this.loco?.setReference(ref); }

  private emit(e: LocomotionEvent): void { this.events.push(e); }

  private setMode(m: LocomotionMode, t: number): void {
    if (this.state.mode === m) return;
    this.state.mode = m;
    this.emit({ type: 'modeChanged', mode: m, time: t });
  }

  private startLoco(): void {
    if (this.balLayer && this.balLayer.status === 'running') this.balLayer.stop(BAL_FADE_OUT);
    this.balLayer = null;
    this.locoLayer = this.character.behaviours.start(this.def, this.params as never, { priority: PRIORITY.locomotion, fadeIn: LOCO_FADE_IN, fadeOut: LOCO_FADE_OUT });
  }

  /** Start a fresh bodyBalanceB. warm: on a moving body (hand-over from walking): no settling window, a step planned
   *  on the first frame, and no fade-in (a warm restart collapses while its legs fade in). */
  private startBalance(fadeIn: number, warm = false): void {
    this.balLayer = warm
      ? this.character.behaviours.start(bodyBalanceB, { warmStart: true }, { fadeIn: 0 })
      : this.character.behaviours.start(bodyBalanceB, {}, { fadeIn });
    this.balStepInFlight = false;
    if (this.locoLayer && this.locoLayer.status === 'running') this.locoLayer.stop(LOCO_FADE_OUT);
    this.locoLayer = null;
    this.loco = null;
  }

  /** Call once after every world.step(). */
  update(): void {
    this.events.length = 0;
    const c = this.character, t = c.sensors.time;
    const want = Math.hypot(this.cmd[CMD_VX]!, this.cmd[CMD_VZ]!) > 0.05 || (this.params.stepInPlace ?? 0) > 0.5;
    // forward the command to the live layer (the same Float64Array slots)
    if (this.loco) this.loco.command.set(this.cmd);
    let lost = '', standing = false, recover = false, recovered = false;
    for (const e of c.behaviours.events) {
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
        this.emit({ type: 'footstep', foot: d.foot === 'r' ? 'r' : 'l', x: Number(d.x), y: Number(d.y), z: Number(d.z), strength: Number(d.strength), time: t });
      }
    }
    if (lost !== '' && this.state.mode !== 'fallen') {
      this.emit({ type: 'balanceLost', reason: lost, time: t });
      if (this.locoLayer && this.locoLayer.status === 'running') this.locoLayer.stop(0.1);
      this.locoLayer = null; this.loco = null;
      if (this.handleFalls) startFall(c);
      this.balLayer = null;
      this.setMode('fallen', t);
    } else if (this.state.mode === 'idle') {
      if (want && !this.balStepInFlight) { this.startLoco(); this.setMode('moving', t); }
    } else if (this.state.mode === 'moving' || this.state.mode === 'stopping' || this.state.mode === 'turning') {
      if (recover) { this.startBalance(0, true); this.setMode('recovering', t); }
      else if (standing && !want) { this.startBalance(BAL_FADE_IN); this.setMode('idle', t); }
      else if (this.loco) {
        const d = this.loco.debug;
        const m: LocomotionMode = !want ? 'stopping' : Math.abs(d.turnRate) > 0.6 ? 'turning' : 'moving';
        this.setMode(m, t);
      }
    } else if (this.state.mode === 'recovering') {
      if (recovered && !this.balStepInFlight) { if (want) { this.startLoco(); this.setMode('moving', t); } else this.setMode('idle', t); }
    }
    // readable state
    const s = c.sensors;
    this.state.speed = Math.hypot(s.comVel[0]!, s.comVel[2]!);
    this.state.heading = this.loco ? this.loco.debug.heading : s.heading;
    this.state.phase = this.loco ? this.loco.debug.stridePhase : 0;
    this.state.contactL = s.footL.contact; this.state.contactR = s.footR.contact;
    let g: GaitName = 'stand';
    if (this.loco && (want || this.loco.debug.phase === PHASE_SWING)) {
      const run = this.loco.debug.gait === GAIT_RUN;
      g = run ? (this.state.speed > JOG_TO_RUN_LABEL ? 'run' : 'jog') : 'walk';
    }
    this.state.gait = g;
    if (g !== this.lastGait) { this.lastGait = g; this.emit({ type: 'gaitChanged', gait: g, time: t }); }
  }
}
