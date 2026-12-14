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
 * Part velocities at the switch: from the last two issued animation poses (the body's pose now and the target it was
 * being moved to), linear relative to the pelvis capped at maxRelSpeed, angular capped at maxAngSpeed.
 *
 * Allocation: none per step in 'animated' (events and mode switches allocate a little).
 */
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

export type AnimMode = 'off' | 'animated' | 'blending' | 'physical' | 'fallen';
export type TakeoverReason = 'impulse' | 'contact' | 'wall' | 'ledge' | 'slope' | 'host' | 'fall' | 'weak';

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
  | { type: 'balanceRecovered'; time: number };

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
  setCondition(c: { strength?: number; favourLeft?: number; favourRight?: number }): void {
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
    if (this._mode === 'animated' || this._mode === 'blending') this.switchToPhysics(reason, this.character.rig.pelvis, true);
  }

  /** Back to animation from a standing physical body (after a get-up, or any time the host knows it stands). */
  resumeAnimation(blend = this.params.returnBlend): void {
    if (this._mode === 'physical' || this._mode === 'fallen' || this._mode === 'off') {
      this.stopBalance();
      this.startBlend(blend);
    }
  }

  /** Back to off: every part dynamic, no balance started; applyImpulse restored. */
  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    if (this._mode === 'animated' || this._mode === 'blending') this.setDynamic();
    this.animLayer?.stop(0);
    (this.character as { applyImpulse: Character['applyImpulse'] }).applyImpulse = this.origImpulse;
    this._mode = 'off';
  }

  /** Call once after every world.step(). */
  update(): void {
    this.events.length = 0;
    for (const e of this.queued) this.events.push(e);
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
    // ---- animated / blending ----
    const c = this.character;
    for (const l of c.behaviours.layers) {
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
      const vx = this.cmd[0]!, vz = this.cmd[1]!, sp = Math.hypot(vx, vz);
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

  private issueTargets(dt: number): void {
    const be = this.world.backend, t = this.solver.targets, bodies = this.character.bodies;
    const pos = this.pos, rot = this.rot;
    for (let i = 0; i < bodies.length; i++) {
      const o = PS * i;
      pos[0] = t[o]!; pos[1] = t[o + 1]!; pos[2] = t[o + 2]!;
      rot[0] = t[o + 3]!; rot[1] = t[o + 4]!; rot[2] = t[o + 5]!; rot[3] = t[o + 6]!;
      be.moveKinematic(bodies[i]!, pos, rot, dt);
    }
  }

  private setMode(m: AnimMode): void { this._mode = m; this.modeT = 0; }

  /** All parts kinematic (contacts on), the blend from the measured body started, the anim layer running. */
  private startBlend(blend: number): void {
    const c = this.character, be = this.world.backend;
    be.readStates(c.bodies, this.states);
    for (let i = 0; i < c.bodies.length; i++) {
      const b = c.bodies[i]!;
      be.setMotionType(b, 'kinematic');
      be.setKinematicContacts?.(b, true);
      kinematicBodies.add(b);
    }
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
        ctx.out.pose.set(this.solver.pose);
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
   * Every part dynamic in this step, with the velocity of the animation: from the body's current pose (the last target
   * reached) to the solver's latest targets (the next pose of the animation).
   */
  private switchToPhysics(reason: TakeoverReason, part: number, balance: boolean): void {
    const c = this.character, be = this.world.backend, p = this.params, dt = FIXED_DT;
    const st = this.states, t = this.solver.targets, P = c.rig.partCount;
    be.readStates(c.bodies, st);
    const pl = c.rig.pelvis;
    const pvx = (t[PS * pl]! - st[STATE_STRIDE * pl]!) / dt;
    const pvy = (t[PS * pl + 1]! - st[STATE_STRIDE * pl + 1]!) / dt;
    const pvz = (t[PS * pl + 2]! - st[STATE_STRIDE * pl + 2]!) / dt;
    let velClamp = 0;
    this.setDynamic();
    for (let i = 0; i < P; i++) {
      const o = STATE_STRIDE * i, q = PS * i;
      let vx = (t[q]! - st[o]!) / dt, vy = (t[q + 1]! - st[o + 1]!) / dt, vz = (t[q + 2]! - st[o + 2]!) / dt;
      const rx = vx - pvx, ry = vy - pvy, rz = vz - pvz, r = Math.hypot(rx, ry, rz);
      if (r > p.maxRelSpeed) {
        const k = p.maxRelSpeed / r;
        const nx = pvx + rx * k, ny = pvy + ry * k, nz = pvz + rz * k;
        velClamp = Math.max(velClamp, Math.hypot(vx - nx, vy - ny, vz - nz));
        vx = nx; vy = ny; vz = nz;
      }
      // angular: q_t · conj(q_c) → axis-angle / dt
      const ax = -st[o + 3]!, ay = -st[o + 4]!, az = -st[o + 5]!, aw = st[o + 6]!;
      const bx = t[q + 3]!, by = t[q + 4]!, bz = t[q + 5]!, bw = t[q + 6]!;
      let x = bw * ax + bx * aw + by * az - bz * ay;
      let y = bw * ay - bx * az + by * aw + bz * ax;
      let z = bw * az + bx * ay - by * ax + bz * aw;
      let w = bw * aw - bx * ax - by * ay - bz * az;
      if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
      const sn = Math.hypot(x, y, z);
      let wx = 0, wy = 0, wz = 0;
      if (sn > 1e-9) {
        const ang = 2 * Math.atan2(sn, w) / dt;
        const a = Math.min(ang, p.maxAngSpeed);
        wx = (x / sn) * a; wy = (y / sn) * a; wz = (z / sn) * a;
      }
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
  }

  private updating = false;
  /** Events raised inside update() are delivered with it; others (impulses, enable) with the next update(). */
  private emit(e: AnimEvent): void { (this.updating ? this.events : this.queued).push(e); }

  private startBalance(): void {
    const prm = { ...this.balParams, favourLeft: this.favour[0], favourRight: this.favour[1], warmStart: true };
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
    for (const k in p) if (k in bodyBalanceB.params && k !== 'warmStart') out[k] = p[k];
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
        const v = cls !== undefined ? cls[i]! : d[9 * i + 7]!;
        const J = mOther * (v > 0 ? v : 0);
        if (J > bestJ) { bestJ = J; bestI = i; bestPart = part; bestSign = sign; }
        continue;
      }
      if (s > -p.wallDepth) continue;
      const ny = sign * d[9 * i + 4]!;
      if ((part === fl || part === fr) && ny >= p.groundCos) continue;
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
    if (m !== 'animated' && m !== 'blending') { this.origImpulse.call(this.character, part, impulse, point); return; }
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
