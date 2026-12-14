/**
 * bodyGetUp (phase 5, in development): stands a resting body up with muscle targets and tone only (no teleporting, no
 * kinematic snapping, no external forces: the assist buffer and frictionScale are never used).
 *
 * Modes:
 *   WAIT     transparent (weights 0: the fall layer below keeps the rest). Waits until the body is settled (every part slower
 *            than settleSpeed for settleTime, then `delay`) and able (consciousness, strength, both legs and both arms above
 *            their minimum, not dying); while unable it keeps waiting (reason in getUpRefused, emitted when it changes), so a
 *            knocked-out body gets up once consciousness returns.
 *   ACT      classifies the measured pose (classify.ts), picks a plan (plans.ts) and a side, releases the fall layer
 *            (hostRelease, set by startGetUp) and runs the stages: each blends from the measured pose to its target over
 *            its blend time (minimum-jerk), optionally holds the hands planted (arm IK) and adds centre-of-mass feedback,
 *            and ends on its completion test measured on the body (from minTime on). A timeout (maxTime) or the chest
 *            going down (fallY) fails the stage: relax (low tone, the measured pose), settle, classify again and start over
 *            (`retries` times), else relax and report getUpFailed (status failed: the host hands back to bodyFall).
 *   handover the last stage's test (standing: feet carry the weight, pelvis high, trunk upright, COM inside the feet, slow)
 *            emits getUpHandover and the layer succeeds; the host starts bodyBalanceB (warmStart).
 *   interrupted  a horizontal COM acceleration above interruptAccel (a hit, a shove) while acting: getUpInterrupted, status
 *            failed at once (the host starts bodyFall, start 'direct').
 *
 * Events: getUpStart {pose, plan, side}, getUp {stage, index, plan, attempt}, getUpStageFailed {stage, reason},
 * getUpRefused {reason}, getUpInterrupted {stage}, getUpFailed {stage}, getUpHandover {time}.
 * No allocation per step (tables are compiled at create; events only on transitions).
 */
import { STATE_STRIDE } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import type { Behaviour, BehaviourContext, BehaviourStatus } from '../../types.js';
import { writeJointDofs } from '../../anatomy.js';
import { ArmSolver, ARM_DOFS } from '../../ik/armSolver.js';
import { measurePose } from '../falls/fall.js';
import { mirrorSpec, type FallPoseSpec } from '../falls/poses.js';
import { classifyFeatures, classifyParts, makeFeatures, measureFeatures, type ClassifyParts, type GetUpPose, type PoseFeatures } from './classify.js';
import { PRONE_FROM_ALLFOURS, PRONE_FROM_KNEELING, PRONE_PLAN, RELAX_STAGE, ROLL_PLAN, SEATED_PLAN, SIDE_PLAN, type DoneTest, type FbSpec, type StageSpec } from './plans.js';
import type { GETUP_PARAMS } from './params.js';

type Spec = typeof GETUP_PARAMS;
export type GetUpParams = {
  -readonly [K in keyof Spec]: Spec[K]['default'] extends boolean ? boolean : Spec[K]['default'] extends string ? string : number;
};

const DEG = Math.PI / 180;
const MAX_FB = 40 * DEG;
const G = 9.81;
/** A completion test must hold this long (s). */
const DONE_HOLD = 0.1;
/** Steps over which the interruption test measures the COM velocity change. */
const ACC_WINDOW = 6;

export const MODE_WAIT = 0;
export const MODE_ACT = 1;
export const MODE_DONE = 2;
export const MODE_FAILED = 3;

export const PLAN_PRONE = 0;
export const PLAN_ROLL = 1;
export const PLAN_SIDE = 2;
export const PLAN_SEATED = 3;
export const PLAN_NAMES = ['prone', 'roll', 'side', 'seated'] as const;

const DONE_IDS: Record<DoneTest, number> = {
  handsDown: 0, raised: 1, kneelSit: 2, trunkUp: 3, highKneel: 4, shifted: 5, swingFree: 6, swingHigh: 7, footDown: 8, halfKneel: 9,
  risen: 10, standing: 11, seatedUp: 12, allFours: 13, time: 14, proneDown: 15, onSide: 16,
};

/** One compiled stage for one side. */
interface Stage {
  readonly spec: StageSpec;
  readonly name: string;
  readonly pose: Float32Array; // 4 per joint
  readonly tone: Float32Array; // per joint
  readonly done: number;
  readonly plant: boolean;
  readonly relax: boolean;
  /** feedback: ref parts, joint, dof, gain (rad per m), axis (0 fwd, 1 lat) */
  readonly fbRef: Int32Array;
  readonly fbJoint: Int32Array;
  readonly fbDof: Int32Array;
  readonly fbGain: Float64Array;
  readonly fbAxis: Uint8Array;
  readonly fbOff: number;
  readonly fbLatOff: number;
  readonly fbVel: number;
}

/** Debug state (read by the phase-5 harness through the layer's impl). */
export interface GetUpDebug {
  mode: number;
  plan: number;
  side: number;
  stage: number;
  stageName: string;
  attempt: number;
  pose: GetUpPose;
  /** Simulation time the get-up started acting (NaN before). */
  actTime: number;
  /** Furthest stage index reached in PRONE_PLAN terms (-1 none). */
  furthest: number;
  furthestName: string;
  refused: string;
  fbErr: number;
  fbLat: number;
  /** Largest windowed horizontal COM acceleration while acting (m/s^2; for tuning interruptAccel). */
  maxAccel: number;
}

export class BodyGetUp implements Behaviour<GetUpParams> {
  /** Set by startGetUp: called once when the get-up starts acting (stops the fall layer). */
  hostRelease?: () => void;
  readonly debug: GetUpDebug = {
    mode: MODE_WAIT, plan: -1, side: 0, stage: -1, stageName: '', attempt: 0, pose: 'other', actTime: Number.NaN,
    furthest: -1, furthestName: '', refused: '', fbErr: 0, fbLat: 0, maxAccel: 0,
  };

  private readonly J: number;
  private readonly parts: ClassifyParts;
  private readonly feat: PoseFeatures = makeFeatures();
  /** plans[plan][side] = stages */
  private readonly plans: Stage[][][];
  private readonly relaxStage: Stage;
  private readonly start: Float32Array;
  private readonly scratch: Float32Array;
  private readonly saved: Float32Array;
  private readonly v3 = new Float64Array(3);
  private readonly solvers: [ArmSolver, ArmSolver];
  private readonly q: [Float64Array, Float64Array] = [new Float64Array(ARM_DOFS), new Float64Array(ARM_DOFS)];
  private readonly qRef: [Float64Array, Float64Array] = [new Float64Array(ARM_DOFS), new Float64Array(ARM_DOFS)];
  private readonly qW = new Float64Array(ARM_DOFS).fill(0.02);
  private readonly plantP = new Float64Array(6);
  private readonly down = new Float64Array([0, -1, 0]);
  private readonly target3 = new Float64Array(3);
  private readonly mg: number;
  private readonly legParts: Int32Array; // shinL, thighL, footL, shinR, thighR, footR

  private mode = MODE_WAIT;
  private settled = 0;
  private plan = -1;
  private side = 0;
  private stageIdx = -1;
  private stageT = 0;
  private relaxing = false;
  private actT = 0;
  private failedRetries = 0;
  private fallT = 0;
  private doneT = 0;
  private hx = 0;
  private hz = 1;
  private readonly velHist = new Float64Array(2 * ACC_WINDOW);
  private velIdx = 0;
  private velN = 0;
  private refusedCode = -1;

  constructor(private readonly params: GetUpParams, private readonly rig: RigInfo) {
    this.J = rig.jointCount;
    this.parts = classifyParts(rig);
    this.start = new Float32Array(4 * this.J);
    this.scratch = new Float32Array(4 * this.J);
    this.saved = new Float32Array(4 * this.J);
    this.solvers = [new ArmSolver(rig, 'left'), new ArmSolver(rig, 'right')];
    this.mg = rig.totalMass * G;
    const pi = (n: string): number => rig.partNames.indexOf(n);
    this.legParts = Int32Array.from([pi('shin_l'), pi('thigh_l'), pi('foot_l'), pi('shin_r'), pi('thigh_r'), pi('foot_r')]);
    const src = [PRONE_PLAN, ROLL_PLAN, SIDE_PLAN, SEATED_PLAN];
    this.plans = src.map((p) => [p.map((s) => this.compile(s, false)), p.map((s) => this.compile(s, true))]);
    this.relaxStage = this.compile(RELAX_STAGE, false);
  }

  private compile(spec: StageSpec, mirror: boolean): Stage {
    const rig = this.rig, J = this.J;
    const ps = (mirror ? mirrorSpec(spec.pose as FallPoseSpec) : spec.pose) as Readonly<Record<string, readonly number[]>>;
    const pose = new Float32Array(4 * J), tone = new Float32Array(J), v = new Float64Array(3);
    for (let j = 0; j < J; j++) {
      const a = ps[rig.jointNames[j]!];
      v[0] = (a?.[0] ?? 0) * DEG; v[1] = (a?.[1] ?? 0) * DEG; v[2] = (a?.[2] ?? 0) * DEG;
      writeJointDofs(rig, pose, j, v, true);
      const r = rig.jointRegion[j];
      tone[j] = r === 'arm_l' || r === 'arm_r' ? spec.tone.arm : r === 'leg_l' || r === 'leg_r' ? spec.tone.leg : r === 'spine' ? spec.tone.spine : spec.tone.neck;
    }
    const fb = spec.fb;
    const sw = (n: string): string => (!mirror ? n : n.endsWith('_l') ? `${n.slice(0, -2)}_r` : n.endsWith('_r') ? `${n.slice(0, -2)}_l` : n);
    const refs: number[] = [], js: number[] = [], ds: number[] = [], gs: number[] = [], ax: number[] = [];
    if (fb) {
      for (const n of fb.ref) {
        const i = rig.partNames.indexOf(sw(n));
        if (i < 0) throw new Error(`getup: unknown fb ref part ${n}`);
        refs.push(i);
      }
      const add = (m: FbSpec['fwd'], axis: 0 | 1): void => {
        for (const [n, g] of Object.entries(m ?? {})) {
          const j = rig.jointNames.indexOf(sw(n));
          if (j < 0) throw new Error(`getup: unknown fb joint ${n}`);
          const dof = axis === 0 ? 0 : 1;
          const spine = !(n.endsWith('_l') || n.endsWith('_r'));
          // mirrored: the lateral error changes sign; spine lateral bend / rotation dofs change sign
          const s = !mirror ? 1 : (axis === 1 ? -1 : 1) * (spine && dof > 0 ? -1 : 1);
          js.push(j); ds.push(dof); gs.push(g * DEG * s); ax.push(axis);
        }
      };
      add(fb.fwd, 0);
      add(fb.lat, 1);
    }
    return {
      spec, name: spec.name, pose, tone, done: DONE_IDS[spec.done], plant: !!spec.plant, relax: spec === RELAX_STAGE,
      fbRef: Int32Array.from(refs), fbJoint: Int32Array.from(js), fbDof: Int32Array.from(ds), fbGain: Float64Array.from(gs), fbAxis: Uint8Array.from(ax),
      fbOff: fb?.off ?? 0, fbLatOff: (fb?.latOff ?? 0) * (mirror ? -1 : 1), fbVel: fb?.vel ?? 0,
    };
  }

  // ------------------------------------------------------------------------------------------------------------------

  update(ctx: BehaviourContext): BehaviourStatus {
    const s = ctx.sensors, p = this.params;
    // horizontal COM acceleration (interruption)
    const vx = s.comVel[0]!, vz = s.comVel[2]!;
    // horizontal COM velocity change over the last ACC_WINDOW steps / that time (a shove changes it at once, the
    // get-up's own motion only gradually)
    const k = this.velIdx, W = ACC_WINDOW;
    const acc = this.velN >= W ? len2(vx - this.velHist[2 * k]!, vz - this.velHist[2 * k + 1]!) / (W * ctx.dt) : 0;
    this.velHist[2 * k] = vx; this.velHist[2 * k + 1] = vz;
    this.velIdx = (k + 1) % W; if (this.velN < W) this.velN++;
    if (this.mode === MODE_ACT && !this.relaxing && acc > this.debug.maxAccel) this.debug.maxAccel = acc;

    if (this.mode === MODE_WAIT) return this.waitUpdate(ctx);
    if (this.mode === MODE_DONE) { this.hold(ctx, 1); return 'succeeded'; }
    if (this.mode === MODE_FAILED) { this.hold(ctx, 1); return 'failed'; }

    // ACT
    if (acc > p.interruptAccel && !this.relaxing) {
      ctx.emit('getUpInterrupted', { stage: this.debug.stageName, accel: Math.round(acc) });
      this.mode = MODE_FAILED; this.debug.mode = MODE_FAILED;
      this.hold(ctx, 1);
      return 'failed';
    }
    this.actT += ctx.dt;
    this.stageT += ctx.dt;
    const st = this.relaxing ? this.relaxStage : this.plans[this.plan]![this.side]![this.stageIdx]!;
    const ts = p.timeScale;

    // stage end?
    if (this.relaxing) {
      if (this.stageT >= RELAX_STAGE.minTime * ts && s.maxPartSpeed < p.settleSpeed) {
        this.relaxing = false;
        if (this.failedRetries > p.retries) {
          ctx.emit('getUpFailed', { stage: this.debug.stageName });
          this.mode = MODE_FAILED; this.debug.mode = MODE_FAILED;
          this.hold(ctx, 1);
          return 'failed';
        }
        this.begin(ctx);
        return this.run(ctx);
      }
      if (this.stageT >= RELAX_STAGE.maxTime * ts) {
        ctx.emit('getUpFailed', { stage: this.debug.stageName });
        this.mode = MODE_FAILED; this.debug.mode = MODE_FAILED;
        this.hold(ctx, 1);
        return 'failed';
      }
      return this.run(ctx);
    }
    const chestY = s.states[this.parts.chest * STATE_STRIDE + 1]! - this.ground(ctx);
    if (st.spec.fallY !== undefined && chestY < st.spec.fallY) this.fallT += ctx.dt; else this.fallT = 0;
    if (this.fallT > 0.3) return this.fail(ctx, 'down');
    if (this.stageT >= st.spec.minTime * ts && this.doneTest(ctx, st)) this.doneT += ctx.dt; else this.doneT = 0;
    if (this.doneT >= DONE_HOLD) {
      const plan = this.plans[this.plan]![this.side]!;
      const stopAt = p.stopAt;
      if ((stopAt === 'kneel' && st.name === 'kneel') || (stopAt === 'halfKneel' && st.name === 'halfKneel')) return this.run(ctx); // hold
      if (st.done === DONE_IDS.standing) {
        ctx.emit('getUpHandover', { time: Math.round(this.actT * 100) / 100 });
        this.mode = MODE_DONE; this.debug.mode = MODE_DONE;
        this.run(ctx);
        return 'succeeded';
      }
      if (this.stageIdx + 1 < plan.length) this.enterStage(ctx, this.stageIdx + 1);
      else this.nextPlan(ctx);
      return this.run(ctx);
    }
    if (this.stageT >= st.spec.maxTime * ts) {
      if (p.stopAt !== 'none' && (st.name === 'kneel' || st.name === 'halfKneel')) return this.run(ctx);
      return this.fail(ctx, 'timeout');
    }
    return this.run(ctx);
  }

  /** Transparent while waiting; activate once settled and able. */
  private waitUpdate(ctx: BehaviourContext): BehaviourStatus {
    const p = this.params, s = ctx.sensors;
    const code = p.dying ? 1 : p.consciousness < p.minConsciousness ? 2 : p.strength < p.minStrength ? 3
      : Math.min(p.capLegL, p.capLegR) < p.minLegCap ? 4 : Math.min(p.capArmL, p.capArmR) < p.minArmCap ? 5 : 0;
    if (code !== this.refusedCode) {
      this.refusedCode = code;
      const reason = REFUSED[code]!;
      this.debug.refused = reason;
      if (code !== 0) ctx.emit('getUpRefused', { reason });
    }
    if (s.maxPartSpeed < p.settleSpeed) this.settled += ctx.dt; else this.settled = 0;
    if (code !== 0 || this.settled < p.settleTime + p.delay) return 'running';
    // act
    this.mode = MODE_ACT; this.debug.mode = MODE_ACT;
    this.debug.actTime = ctx.time;
    this.actT = 0;
    this.hostRelease?.();
    this.begin(ctx);
    return this.run(ctx);
  }

  /** Classify the measured pose and start the matching plan. */
  private begin(ctx: BehaviourContext): void {
    const s = ctx.sensors, p = this.params;
    measureFeatures(this.parts, this.rig.partRestRotation, s.states, s.partForce, this.ground(ctx), this.feat);
    const cls = classifyFeatures(this.feat);
    this.debug.pose = cls;
    // stepping side: the stronger leg stays down (stance); default left steps (right stance)
    let side = p.side === 'right' ? 1 : 0;
    if (p.side === 'auto') side = p.capLegR < p.capLegL ? 1 : 0;
    let plan = PLAN_PRONE, first = 0;
    if (cls === 'supine') {
      plan = PLAN_ROLL;
      // roll toward the side the chest already leans to (left axis pointing down = rolling onto the left side)
      side = p.side === 'auto' ? (this.feat.chestLeftY <= 0 ? 0 : 1) : side;
    } else if (cls === 'side_l' || cls === 'side_r') {
      plan = PLAN_SIDE;
      side = cls === 'side_l' ? 0 : 1;
    } else if (cls === 'seated') {
      plan = PLAN_SEATED;
    } else if (cls === 'allFours') {
      first = PRONE_FROM_ALLFOURS;
    } else if (cls === 'kneeling') {
      first = PRONE_FROM_KNEELING;
    } else if (cls === 'standing') {
      first = PRONE_PLAN.length - 1;
    }
    this.plan = plan; this.side = side;
    this.debug.plan = plan; this.debug.side = side;
    ctx.emit('getUpStart', { pose: cls, plan: PLAN_NAMES[plan]!, side: side === 0 ? 'left' : 'right', attempt: this.debug.attempt });
    this.enterStage(ctx, first);
  }

  /** After a roll / side / seated plan: continue with the prone plan (re-measuring the heading). */
  private nextPlan(ctx: BehaviourContext): void {
    if (this.plan === PLAN_PRONE) { this.fail(ctx, 'planEnd'); return; }
    const p = this.params;
    this.plan = PLAN_PRONE;
    this.side = p.side === 'right' ? 1 : p.side === 'left' ? 0 : p.capLegR < p.capLegL ? 1 : 0;
    this.debug.plan = PLAN_PRONE; this.debug.side = this.side;
    const cls = classifyFeatures(this.feat); // measured by the last done test
    this.enterStage(ctx, cls === 'allFours' ? PRONE_FROM_ALLFOURS : cls === 'kneeling' ? PRONE_FROM_KNEELING : 0);
  }

  private enterStage(ctx: BehaviourContext, idx: number): void {
    this.stageIdx = idx;
    this.stageT = 0;
    this.fallT = 0;
    this.doneT = 0;
    const st = this.plans[this.plan]![this.side]![idx]!;
    measurePose(this.rig, ctx.sensors.states, this.start);
    this.heading(ctx);
    this.debug.stage = idx; this.debug.stageName = st.name;
    if (this.plan === PLAN_PRONE && idx > this.debug.furthest) { this.debug.furthest = idx; this.debug.furthestName = st.name; }
    if (st.plant) this.setPlant(ctx, st);
    ctx.emit('getUp', { stage: st.name, index: idx, plan: PLAN_NAMES[this.plan]!, attempt: this.debug.attempt });
  }

  private fail(ctx: BehaviourContext, reason: string): BehaviourStatus {
    ctx.emit('getUpStageFailed', { stage: this.debug.stageName, reason });
    this.failedRetries++;
    this.debug.attempt++;
    this.relaxing = true;
    this.stageT = 0;
    measurePose(this.rig, ctx.sensors.states, this.start);
    return this.run(ctx);
  }

  /** Body heading: the pelvis forward axis projected, or (lying prone / supine) the pelvis-to-head direction. */
  private heading(ctx: BehaviourContext): void {
    const s = ctx.sensors;
    let x = s.pelvisForward[0]!, z = s.pelvisForward[2]!;
    if (len2(x, z) < 0.5) {
      const st = s.states, ph = this.parts.head * STATE_STRIDE, pp = this.parts.pelvis * STATE_STRIDE;
      x = st[ph]! - st[pp]!; z = st[ph + 2]! - st[pp + 2]!;
    }
    const l = len2(x, z);
    if (l > 1e-6) { this.hx = x / l; this.hz = z / l; }
  }

  private ground(ctx: BehaviourContext): number {
    const g = ctx.sensors.groundHeight;
    return Number.isFinite(g) ? g : 0;
  }

  private setPlant(ctx: BehaviourContext, st: Stage): void {
    const S = ctx.sensors.states, g = this.ground(ctx);
    for (let a = 0; a < 2; a++) {
      const sv = this.solvers[a]!, h = sv.chain.hand * STATE_STRIDE;
      const fwd = st.spec.plantFwd ?? 0;
      this.plantP[3 * a] = S[h]! + fwd * this.hx; this.plantP[3 * a + 1] = g - 0.03; this.plantP[3 * a + 2] = S[h + 2]! + fwd * this.hz;
      sv.readPose(this.start, this.q[a]!);
    }
  }

  // ------------------------------------------------------------------------------------------------------------------

  private legLoad(ctx: BehaviourContext, side: number): number {
    const f = ctx.sensors.partForce;
    if (!f) return 0;
    const o = side === 0 ? 0 : 3;
    return (f[this.legParts[o]!] ?? 0) + (f[this.legParts[o + 1]!] ?? 0) + (f[this.legParts[o + 2]!] ?? 0);
  }

  private partLoad(ctx: BehaviourContext, idx: number): number {
    return ctx.sensors.partForce?.[this.legParts[idx]!] ?? 0;
  }

  private doneTest(ctx: BehaviourContext, st: Stage): boolean {
    const s = ctx.sensors, f = this.feat, mg = this.mg;
    measureFeatures(this.parts, this.rig.partRestRotation, s.states, s.partForce, this.ground(ctx), f);
    const v = s.maxPartSpeed;
    const swing = this.side, stance = 1 - this.side; // left steps in the unmirrored plan
    switch (st.done) {
      case 0: return f.hands > 60;
      case 1: return f.pelvisY > 0.3 && f.hands > 0.1 * mg && f.knees + f.feet > 0.2 * mg && v < 1.5;
      case 2: return f.knees + f.feet + this.thighs(ctx) > 0.45 * mg && f.pelvisY < 0.55 && f.chestY > 0.4 && v < 0.8;
      case 3: return f.spineUp > 0.85 && f.hands < 40 && v < 0.6;
      case 4: return f.pelvisY > 0.45 && f.spineUp > 0.8 && v < 0.5;
      case 5: { const a = this.legLoad(ctx, stance), b = this.legLoad(ctx, swing); return a / Math.max(1, a + b) >= 0.7; }
      case 6: return this.legLoad(ctx, swing) < 30;
      case 7: return this.legLoad(ctx, swing) < 30 && this.stageT >= st.spec.minTime * this.params.timeScale;
      case 8: return this.partLoad(ctx, swing === 0 ? 2 : 5) > 120;
      case 9: return this.partLoad(ctx, swing === 0 ? 2 : 5) > 0.25 * mg && this.partLoad(ctx, stance === 0 ? 0 : 3) > 0.15 * mg && f.spineUp > 0.75 && v < 0.6;
      case 10: return f.pelvisY > 0.7 && f.feet > 0.85 * mg && f.knees < 30 && f.hands < 30;
      case 11: return f.pelvisY > 0.8 && f.feet > 0.9 * mg && f.spineUp > 0.85 && len2(s.comVel[0]!, s.comVel[2]!) < 0.3 && s.comMargin > 0.02 && f.knees < 10 && f.hands < 10;
      case 12: return f.spineUp > 0.55 && v < 1.0;
      case 13: return f.hands > 0.1 * mg && f.knees + f.feet > 0.2 * mg && f.chestFwdY < -0.3 && v < 1.0;
      case 15: return f.chestFwdY < -0.6 && v < 1.0;
      case 16: return (this.side === 0 ? f.chestLeftY < -0.6 : f.chestLeftY > 0.6) && v < 1.0;
      default: return true;
    }
  }

  private thighs(ctx: BehaviourContext): number {
    return this.partLoad(ctx, 1) + this.partLoad(ctx, 4);
  }

  // ------------------------------------------------------------------------------------------------------------------

  /** Write the current stage's output (or the relax pose). */
  private run(ctx: BehaviourContext): BehaviourStatus {
    const p = this.params, o = ctx.out, J = this.J;
    const st = this.relaxing ? this.relaxStage : this.plans[this.plan]![this.side]![this.stageIdx]!;
    const T = st.relax ? this.start : st.pose, S0 = this.start;
    const blend = Math.max(1e-3, st.spec.blend * p.timeScale);
    const x = Math.min(1, this.stageT / blend), u = x * x * x * (10 - 15 * x + 6 * x * x);
    const w = p.fadeIn > 0 ? Math.min(1, this.actT / p.fadeIn) : 1;
    const toneK = p.toneScale * Math.min(1, Math.max(0, p.strength));
    for (let j = 0; j < J; j++) {
      const q = 4 * j;
      const d = S0[q]! * T[q]! + S0[q + 1]! * T[q + 1]! + S0[q + 2]! * T[q + 2]! + S0[q + 3]! * T[q + 3]!;
      const sg = d < 0 ? -1 : 1;
      const a = S0[q]! + (sg * T[q]! - S0[q]!) * u, b = S0[q + 1]! + (sg * T[q + 1]! - S0[q + 1]!) * u;
      const c = S0[q + 2]! + (sg * T[q + 2]! - S0[q + 2]!) * u, e = S0[q + 3]! + (sg * T[q + 3]! - S0[q + 3]!) * u;
      const l = Math.sqrt(a * a + b * b + c * c + e * e) || 1;
      o.pose[q] = a / l; o.pose[q + 1] = b / l; o.pose[q + 2] = c / l; o.pose[q + 3] = e / l;
      o.poseWeight[j] = w;
      o.tone[j] = st.tone[j]! * toneK;
      o.toneWeight[j] = w;
      o.dampingRatio[j] = st.spec.zeta ?? 1.2;
    }
    if (!this.relaxing && st.fbJoint.length > 0) this.feedback(ctx, st);
    if (!this.relaxing && st.plant) this.plantHands(ctx, st);
    return 'running';
  }

  private feedback(ctx: BehaviourContext, st: Stage): void {
    const s = ctx.sensors, S = s.states, o = ctx.out;
    let rx = 0, rz = 0;
    for (let i = 0; i < st.fbRef.length; i++) { const k = st.fbRef[i]! * STATE_STRIDE; rx += S[k]!; rz += S[k + 2]!; }
    rx /= st.fbRef.length; rz /= st.fbRef.length;
    const ex = s.com[0]! + s.comVel[0]! * st.fbVel - rx, ez = s.com[2]! + s.comVel[2]! * st.fbVel - rz;
    const ef = ex * this.hx + ez * this.hz - st.fbOff;
    const el = ex * this.hz - ez * this.hx - st.fbLatOff;
    this.debug.fbErr = ef; this.debug.fbLat = el;
    const F = this.scratch, v = this.v3;
    for (let i = 0; i < st.fbJoint.length; i++) {
      const j = st.fbJoint[i]!, err = st.fbAxis[i] === 0 ? ef : el;
      v[0] = 0; v[1] = 0; v[2] = 0;
      const a = st.fbGain[i]! * err;
      v[st.fbDof[i]!] = a > MAX_FB ? MAX_FB : a < -MAX_FB ? -MAX_FB : a;
      writeJointDofs(this.rig, F, j, v, false);
      const q = 4 * j, P = o.pose;
      const ax = P[q]!, ay = P[q + 1]!, az = P[q + 2]!, aw = P[q + 3]!, bx = F[q]!, by = F[q + 1]!, bz = F[q + 2]!, bw = F[q + 3]!;
      P[q] = aw * bx + ax * bw + ay * bz - az * by;
      P[q + 1] = aw * by - ax * bz + ay * bw + az * bx;
      P[q + 2] = aw * bz + ax * by - ay * bx + az * bw;
      P[q + 3] = aw * bw - ax * bx - ay * by - az * bz;
    }
  }

  private plantHands(ctx: BehaviourContext, st: Stage): void {
    const S = ctx.sensors.states, t = this.target3, P = ctx.out.pose;
    const pt = st.spec.plantTime;
    const k = pt === undefined ? 0 : Math.min(1, Math.max(0, (this.stageT - pt * this.params.timeScale) / 0.4));
    if (k >= 1) return;
    if (k > 0) this.saved.set(P);
    for (let a = 0; a < 2; a++) {
      const sv = this.solvers[a]!;
      t[0] = this.plantP[3 * a]!; t[1] = this.plantP[3 * a + 1]!; t[2] = this.plantP[3 * a + 2]!;
      sv.setTarget(S, t, this.down);
      this.qRef[a]!.set(this.q[a]!);
      sv.solve(this.q[a]!, this.qRef[a]!, this.qW, 6);
      sv.writePose(this.q[a]!, P);
    }
    if (k > 0) {
      const sv = this.saved, J = this.J;
      for (let j = 0; j < J; j++) {
        const q = 4 * j;
        if (P[q] === sv[q] && P[q + 1] === sv[q + 1] && P[q + 2] === sv[q + 2] && P[q + 3] === sv[q + 3]) continue;
        const d = P[q]! * sv[q]! + P[q + 1]! * sv[q + 1]! + P[q + 2]! * sv[q + 2]! + P[q + 3]! * sv[q + 3]! < 0 ? -1 : 1;
        const a = P[q]! + (d * sv[q]! - P[q]!) * k, b = P[q + 1]! + (d * sv[q + 1]! - P[q + 1]!) * k;
        const c = P[q + 2]! + (d * sv[q + 2]! - P[q + 2]!) * k, e = P[q + 3]! + (d * sv[q + 3]! - P[q + 3]!) * k;
        const l = Math.sqrt(a * a + b * b + c * c + e * e) || 1;
        P[q] = a / l; P[q + 1] = b / l; P[q + 2] = c / l; P[q + 3] = e / l;
      }
    }
  }

  /** Hold the measured pose at entry with low tone (after a failure / at the end). */
  private hold(ctx: BehaviourContext, w: number): void {
    const o = ctx.out, J = this.J;
    for (let j = 0; j < J; j++) {
      const q = 4 * j;
      o.pose[q] = this.start[q]!; o.pose[q + 1] = this.start[q + 1]!; o.pose[q + 2] = this.start[q + 2]!; o.pose[q + 3] = this.start[q + 3]!;
      o.poseWeight[j] = w; o.tone[j] = 0.3; o.toneWeight[j] = w; o.dampingRatio[j] = 1.2;
    }
  }
}

const REFUSED = ['', 'dying', 'unconscious', 'weak', 'legDisabled', 'armDisabled'];

/** sqrt(x*x + z*z) (the variadic hypot allocates in V8 when it is not inlined). */
function len2(x: number, z: number): number {
  return Math.sqrt(x * x + z * z);
}

export function createBodyGetUp(params: GetUpParams, rig: RigInfo): BodyGetUp {
  return new BodyGetUp(params, rig);
}
