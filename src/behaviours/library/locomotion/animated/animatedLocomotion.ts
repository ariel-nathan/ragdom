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
 *    contactImpulse (the share contactShare of it is applied to the body at the switch);
 *  - a part penetrating a static / kinematic body by more than wallDepth, foot-on-walkable-ground excepted (a wall);
 *  - a foot touching down with no ground within stepDownMax (a ledge), or ground under a planted foot steeper than
 *    maxSlope;
 *  - a fall or limp layer started by someone else, a condition strength below stopStrength, or the host (takeOver()).
 * Part velocities at the switch: from the last two animation poses (the pose before and the pose the body is in now: the
 * kinematic velocity of the last step), linear relative to the pelvis capped at maxRelSpeed, angular capped at
 * maxAngSpeed. The switch itself changes no velocity (before the caps).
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

export type AnimMode = 'off' | 'animated' | 'blending' | 'physical' | 'fallen' | 'clip';
export type TakeoverReason = 'impulse' | 'contact' | 'wall' | 'ledge' | 'slope' | 'host' | 'fall' | 'weak' | 'handover' | 'wound';

export type AnimEvent =
  | { type: 'takeover'; reason: TakeoverReason; part: string; time: number;
      /** Largest per-part position change at the switch (m; 0: the bodies are not moved). */
      posJump: number;
      /** Largest |v_set − v_anim| over the parts (m/s): what the velocity caps removed. */
      velClamp: number;
      /** Pelvis speed handed over (m/s). */
      pelvisSpeed: number }
  | { type: 'flinch'; part: string; impulse: number; time: number }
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
}

const ANIM_LAYER_ID = 'animPose';
const FALL_LAYERS: readonly string[] = ['bodyFall', 'limp'];
/** Kinematic bodies of every animated character (contacts with them are treated as static). */
const kinematicBodies = new Set<number>();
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

  constructor(world: World, character: Character, options: AnimatedLocomotionOptions = {}) {
    this.world = world;
    this.character = character;
    const rig = character.rig;
    this.params = { ...ANIM_PARAMS, ...(options.params ?? {}) };
    this.source = options.source ?? createAnimatedGait(rig);
    this.sample = createGaitSample(rig);
    this.solver = new AnimPoseSolver(rig, world, this.params);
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
    this.solver.additive = (pose, qh) => this.applyFlinch(pose, qh);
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

  setParams(p: Partial<AnimParams>): void { Object.assign(this.params, p); }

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

  /** InjuryLocomotionHandle: a wound the hand will go to. Physics takes the body so the arm can reach; the usual return
   *  blends back to animation once it stands quietly. */
  onWound(): void { this.takeOver('wound'); }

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
    if (this.checkContacts()) return;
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
    const cap = p.maxSpeed * Math.sqrt(Math.max(0, (this.strength - this.stopStrength) / (1 - this.stopStrength)));
    if (speed > cap) speed = cap;
    if (blending) { speed = 0; turn = 0; }
    this.source.setCommand?.(speed, turn);
    this.clock += dt;
    this.source.sample(this.clock, s);
    const pv = this.pelvis;
    const px = pv[0]!, py = pv[1]!, pz = pv[2]!;
    this.solver.step(s, dt);
    const pp = this.solver.pelvisPos;
    pv[0] = pp[0]!; pv[1] = pp[1]!; pv[2] = pp[2]!;
    pv[3] = (pp[0]! - px) / dt; pv[4] = (pp[1]! - py) / dt; pv[5] = (pp[2]! - pz) / dt;
    if (this.solver.groundLost) { this.switchToPhysics('ledge', this.character.rig.footL, true); return; }
    if (this.solver.slopeTooSteep) { this.switchToPhysics('slope', this.character.rig.footL, true); return; }
    this.issueTargets(dt);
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

  private issueTargets(dt: number, t: Float64Array = this.solver.targets): void {
    const be = this.world.backend, bodies = this.character.bodies;
    const pos = this.pos, rot = this.rot;
    for (let i = 0; i < bodies.length; i++) {
      const o = PS * i;
      pos[0] = t[o]!; pos[1] = t[o + 1]!; pos[2] = t[o + 2]!;
      rot[0] = t[o + 3]!; rot[1] = t[o + 4]!; rot[2] = t[o + 5]!; rot[3] = t[o + 6]!;
      be.moveKinematic(bodies[i]!, pos, rot, dt);
    }
  }

  /** Read the states, then every part kinematic with kinematic contacts (shared by the blend and the clip). */
  private makeKinematic(): void {
    const c = this.character, be = this.world.backend;
    be.readStates(c.bodies, this.states);
    for (let i = 0; i < c.bodies.length; i++) {
      const b = c.bodies[i]!;
      be.setMotionType(b, 'kinematic');
      be.setKinematicContacts?.(b, true);
      kinematicBodies.add(b);
    }
  }

  private setMode(m: AnimMode): void { this._mode = m; this.modeT = 0; }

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
    for (let i = 0; i < c.bodies.length; i++) {
      const b = c.bodies[i]!;
      be.setKinematicContacts?.(b, false);
      be.setMotionType(b, 'dynamic');
      kinematicBodies.delete(b);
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
    const fl = this.character.rig.footL, fr = this.character.rig.footR;
    const lying = this._mode === 'clip';
    for (let i = 0; i < c.count; i++) {
      const a = c.bodyA[i]!, b = c.bodyB[i]!;
      const pa = this.bodyPart.get(a), pb = this.bodyPart.get(b);
      if ((pa === undefined) === (pb === undefined)) continue; // neither, or a self contact
      const part = pa !== undefined ? pa : pb!;
      const other = pa !== undefined ? b : a;
      const sign = pa !== undefined ? 1 : -1;
      const s = sep !== undefined ? sep[i]! : -d[9 * i + 6]!;
      const mOther = kinematicBodies.has(other) ? 0 : (this.otherMass.get(other) ?? 0);
      if (mOther > 0) {
        if (s > SPECULATIVE) continue;
        const vc = cls !== undefined ? cls[i]! : d[9 * i + 7]!;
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
    if (bestJ > p.contactImpulse && bestI >= 0) {
      const o = 9 * bestI, k = p.contactShare * bestJ * bestSign;
      this.jv[0] = d[o + 3]! * k; this.jv[1] = d[o + 4]! * k; this.jv[2] = d[o + 5]! * k;
      this.jp[0] = d[o]!; this.jp[1] = d[o + 1]!; this.jp[2] = d[o + 2]!;
      this.switchToPhysics('contact', bestPart, true);
      this.origImpulse.call(this.character, bestPart, this.jv, this.jp);
      return true;
    }
    if (wallPart >= 0) {
      this.switchToPhysics('wall', wallPart, true);
      return true;
    }
    return false;
  }

  private syncRoles(): void {
    const w = this.world;
    if (w.bodiesVersion === this.rolesVersion) return;
    this.rolesVersion = w.bodiesVersion;
    this.otherMass.clear();
    for (const v of w.bodyViews) if (v.role !== 'static') this.otherMass.set(v.body as number, v.mass);
  }

  /** Character.applyImpulse while this object exists. */
  private onImpulse(part: number | string, impulse: Vec3, point?: Vec3): void {
    const m = this._mode;
    if (m !== 'animated' && m !== 'blending' && m !== 'clip') { this.origImpulse.call(this.character, part, impulse, point); return; }
    const rig = this.character.rig;
    const i = typeof part === 'number' ? part : rig.partIndex(part);
    const mag = Math.hypot(impulse[0], impulse[1], impulse[2]);
    if (mag >= this.threshold(i)) {
      this.switchToPhysics('impulse', i, true);
      this.origImpulse.call(this.character, part, impulse, point);
      return;
    }
    if (mag > 0) this.flinch(i, impulse, mag);
  }

  /** Take-over impulse (N·s) of part i. */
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
    const th = Math.min(p.flinchMax, p.flinchGain * mag);
    // bend toward the push: rotate +Y toward d about (y × d) = (dz, 0, −dx)
    const ax = lz / hl, az = -lx / hl;
    // replace a weaker running flinch
    const cur = this.flinchT0 >= 0 ? Math.hypot(this.flinchV[0]!, this.flinchV[2]!) * this.envelope() : 0;
    if (th < cur) return;
    this.flinchV[0] = ax * th; this.flinchV[1] = 0; this.flinchV[2] = az * th;
    this.flinchT0 = this.clock;
    const r = rig.partRegion[i];
    const prof = r === 'head' || r === 'neck' ? this.jT.head : r === 'arm_l' ? this.jT.armL : r === 'arm_r' ? this.jT.armR : this.jT.trunk;
    this.flinchW.fill(0);
    const legK = r === 'leg_l' || r === 'leg_r' ? 0.4 : 1;
    for (let k = 0; k < prof.length; k += 2) this.flinchW[prof[k]!] = prof[k + 1]! * legK;
    this.emit({ type: 'flinch', part: rig.partNames[i] ?? String(i), impulse: mag, time: this.world.time });
  }

  private envelope(): number {
    const t = (this.clock - this.flinchT0) / this.params.flinchTime;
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
