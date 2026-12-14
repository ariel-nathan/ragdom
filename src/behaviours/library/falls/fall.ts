/**
 * bodyFall — a protective fall: takes over from the balance layer at `balanceLost` (see `startFall`) or is started directly
 * (thrown, shot, collapse), protects the head and trunk on the way down, absorbs the impact, settles and lies still.
 *
 * Regions: all joints (pose and tone, weight 1). Recommended priority FALL_PRIORITY (45): above balance (0), upper body
 * (10-20) and reactions (30-40), below overrides such as limp / death (100).
 *
 * Phases (state.phase):
 *  0 PROTECT  before the first impact. The fall is classified every step (see `classifyFall`) and the protective pose is a
 *             blend of the direction poses (poses.ts) weighted by the classification, smoothed (0.08 s) so it can change while
 *             the body is still deciding where it goes. Tensed: arms braceTone, neck/head headTone, spine trunkTone; legs
 *             legTone so they give way into the kneel / sit / fold.
 *  1 IMPACT   from the first non-foot contact that takes load (> 40 N) for yieldTime: the classification is frozen, arms drop
 *             to yieldTone and spine/legs to trunkYieldTone with damping ratio yieldDamping (a yielding, energy-absorbing
 *             brace: elbows bend, no bounce, no rigid plank); the neck keeps headTone (the head stays off the ground).
 *  2 ROLL     same commands; residual momentum carries the body round.
 *  3 SETTLE   once the COM is slower than settleSpeed (after settleDelay) or at settleTimeout: pose and tones blend over
 *             relaxTime to the lying rest pose of the current lying class (prone / supine / side) at restTone, restNeckTone,
 *             restDamping.
 *  4 REST     after the blend, once the sensors report restDwell s at rest: `atRest` is emitted (once) with the
 *             `describeRest` description; the layer keeps holding the relaxed pose and runs until stopped (a get-up takes over).
 * Consciousness c: every tone is passive + c·(active − passive) and the pose weight is scaled by c. Injured limbs: passive
 * tone and pose weight 0.
 * Events: 'fallStart' {start, direction, speed, timeToImpact}, 'fallDirection' {direction} (dominant class changed before
 * impact), 'impact' {part, speed, direction}, 'settling' {posture}, 'atRest' {...RestDescription}.
 */
import type { RigInfo } from '../../../rig/types.js';
import { jointDofs, writeJointDofs } from '../../anatomy.js';
import type { BehaviourContext, BehaviourStatus } from '../../types.js';
import { BACKWARD, COLLAPSE, FORWARD, REST_PRONE, REST_SIDE_LEFT, REST_SIDE_RIGHT, REST_SUPINE, SIDE_LEFT, SIDE_RIGHT, SPIN, type FallPoseSpec } from './poses.js';
import { describeRest } from './rest.js';
import { ArmSolver, ARM_DOFS } from '../../ik/armSolver.js';
import type { QueryHit } from '../../../backend/types.js';

const DEG = Math.PI / 180;
const STRIDE = 13;
/** Pendulum frequency used to turn the chest-over-feet velocity into a distance (sqrt(g / 0.9 m)). */
const OMEGA = 3.3;
const IMPACT_N = 40;

/** Reaction classes (index into the weight vector). */
export const FALL_CLASSES = ['forward', 'backward', 'left', 'right', 'collapse', 'spin'] as const;
export type FallClass = (typeof FALL_CLASSES)[number];
const NCLS = 6;
const REST_CLASSES = ['prone', 'supine', 'side_l', 'side_r'] as const;

export const PHASE_PROTECT = 0, PHASE_IMPACT = 1, PHASE_ROLL = 2, PHASE_SETTLE = 3, PHASE_REST = 4;

export interface FallParams {
  consciousness: number; passiveTone: number; start: 'balanceLost' | 'direct' | 'descend'; reactTime: number;
  strength: number; descendTime: number; descendTone: number; descendFallDistance: number;
  braceTone: number; headTone: number; trunkTone: number; legTone: number;
  yieldTone: number; yieldDamping: number; trunkYieldTone: number; yieldTime: number;
  settleDelay: number; settleSpeed: number; settleTimeout: number; relaxTime: number;
  restTone: number; restNeckTone: number; restDamping: number; restDwell: number; lowerTime: number; holdSpeed: number; fallSubsteps: number;
  stallHeadN: number; stallTime: number;
  reach: number; reachDrop: number; reachLateral: number; reachLead: number; reachMinElbow: number; reachIterations: number;
  impactBraceTone: number; impactBraceTime: number; yieldRamp: number;
  injuredArmL: boolean; injuredArmR: boolean; injuredLegL: boolean; injuredLegR: boolean;
}

/** Live, read-only view of the fall state (for tools and tests). */
export interface FallDebug {
  phase: number;
  /** Smoothed class weights (FALL_CLASSES order). */
  readonly weights: Float64Array;
  /** Dominant class index, horizontal fall vector magnitude (m), min time to impact (s). */
  dominant: number;
  magnitude: number;
  timeToImpact: number;
  /** Time of the first impact since the layer started (s; NaN before) and the rest class index (REST_CLASSES; -1 before settle). */
  impactAt: number;
  restClass: number;
}

const R_ARM = 0, R_LEG = 1, R_SPINE = 2, R_NECK = 3;

function buildTable(rig: RigInfo, spec: FallPoseSpec): Float64Array {
  const J = rig.jointCount;
  const t = new Float64Array(J * 3);
  for (let j = 0; j < J; j++) {
    const v = spec[rig.jointNames[j]!];
    if (!v) continue;
    const n = jointDofs(rig, j).length;
    for (let d = 0; d < n; d++) t[3 * j + d] = (v[d] ?? 0) * DEG;
  }
  return t;
}

const minJerk = (x: number): number => {
  const u = x <= 0 ? 0 : x >= 1 ? 1 : x;
  return u * u * u * (10 - 15 * u + 6 * u * u);
};

export class BodyFall {
  readonly debug: FallDebug;
  private readonly J: number;
  private readonly cls: Float64Array[];
  private readonly rest: Float64Array[];
  private readonly region: Int8Array;
  private readonly side: Int8Array; // 0 left, 1 right, -1 midline
  private readonly isLimbArm: Uint8Array;
  private readonly isFoot: Uint8Array;
  private readonly dofCount: Int8Array;
  private readonly tmp = new Float64Array(3);
  private readonly wt = new Float64Array(NCLS);
  private readonly w = new Float64Array(NCLS);
  /** 10 hold-candidate time; 0 t since start, 1 impact time, 2 phase start time, 3 settle blend 0..1, 4 started flag, 5 announced rest, 6 restClass, 7 restCandTime, 8 restCand, 9 headRotSign */
  private readonly S = new Float64Array(14);
  private readonly spL: number;
  private readonly spU: number;
  /** Measured pose captured at the REST hold (4 floats per joint). */
  private readonly hold: Float32Array;
  /** start=descend: the measured pose at the start, blended toward the descent pose (4 floats per joint). */
  private readonly startPose: Float32Array;
  private readonly feet: Int32Array;
  private readonly chest: number;
  // ---- reach to contact (per arm: 0 left, 1 right)
  private readonly solvers: ArmSolver[];
  private readonly rq: Float64Array[];
  private readonly rref: Float64Array[];
  private readonly rw = new Float64Array(ARM_DOFS);
  /** arm joint indices (clavicle, shoulder, elbow, wrist) per side */
  private readonly armJ: Int32Array[];
  private readonly hands: Int32Array;
  private readonly forearms: Int32Array;
  /** per arm: 1 = IK solution valid; time of the hand's first contact (NaN before) */
  private readonly rOn = new Uint8Array(2);
  private readonly handT0 = new Float64Array(2);
  private readonly target = new Float64Array(3);
  private readonly normal = new Float64Array(3);
  private readonly rayO: [number, number, number] = [0, 0, 0];
  private readonly rayD: [number, number, number] = [0, -1, 0];
  private readonly hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  private dirX = 0;
  private dirZ = 1;

  constructor(private readonly params: FallParams, private readonly rig: RigInfo) {
    const J = rig.jointCount;
    this.J = J;
    this.hold = new Float32Array(J * 4);
    this.startPose = new Float32Array(J * 4);
    this.cls = [FORWARD, BACKWARD, SIDE_LEFT, SIDE_RIGHT, COLLAPSE, SPIN].map((s) => buildTable(rig, s));
    this.rest = [REST_PRONE, REST_SUPINE, REST_SIDE_LEFT, REST_SIDE_RIGHT].map((s) => buildTable(rig, s));
    this.region = new Int8Array(J);
    this.side = new Int8Array(J);
    this.isLimbArm = new Uint8Array(J);
    this.dofCount = new Int8Array(J);
    for (let j = 0; j < J; j++) {
      const r = rig.jointRegion[j];
      this.region[j] = r === 'arm_l' || r === 'arm_r' ? R_ARM : r === 'leg_l' || r === 'leg_r' ? R_LEG : r === 'spine' ? R_SPINE : R_NECK;
      this.side[j] = r === 'arm_l' || r === 'leg_l' ? 0 : r === 'arm_r' || r === 'leg_r' ? 1 : -1;
      this.isLimbArm[j] = r === 'arm_l' || r === 'arm_r' ? 1 : 0;
      this.dofCount[j] = jointDofs(rig, j).length;
    }
    this.solvers = [new ArmSolver(rig, 'left'), new ArmSolver(rig, 'right')];
    this.rq = [new Float64Array(ARM_DOFS), new Float64Array(ARM_DOFS)];
    this.rref = [new Float64Array(ARM_DOFS), new Float64Array(ARM_DOFS)];
    this.armJ = this.solvers.map((sv) => Int32Array.of(sv.chain.clavicle, sv.chain.shoulder, sv.chain.elbow, sv.chain.wrist));
    this.hands = Int32Array.of(this.solvers[0]!.chain.hand, this.solvers[1]!.chain.hand);
    this.forearms = Int32Array.of(rig.jointChild[this.solvers[0]!.chain.elbow]!, rig.jointChild[this.solvers[1]!.chain.elbow]!);
    for (const sv of this.solvers) {
      // elbow kept bent (never a locked straight arm): limit the hinge's box away from full extension
      const lo = sv.lo[6]!, hi = sv.hi[6]!, m = params.reachMinElbow * DEG;
      if (hi > -lo) sv.lo[6] = Math.max(lo, m); else sv.hi[6] = Math.min(hi, -m);
    }
    this.isFoot = new Uint8Array(rig.partCount);
    this.isFoot[rig.footL] = 1;
    this.isFoot[rig.footR] = 1;
    this.feet = Int32Array.of(rig.footL, rig.footR);
    this.chest = rig.chest;
    this.spL = rig.partNames.indexOf('spine_lower');
    this.headPart = rig.partNames.indexOf('head');
    this.pelvisPart = rig.partNames.indexOf('pelvis');
    this.spU = rig.partNames.indexOf('spine_upper');
    this.debug = { phase: PHASE_PROTECT, weights: this.w, dominant: 4, magnitude: 0, timeToImpact: Infinity, impactAt: Number.NaN, restClass: -1 };
  }

  onStart(ctx: BehaviourContext): void {
    const S = this.S;
    S.fill(0);
    S[1] = Number.NaN;
    S[6] = -1;
    S[8] = -1;
    S[9] = ctx.rng.next() < 0.5 ? 1 : -1;
    this.w.fill(0);
    this.rOn.fill(0);
    if (this.params.start === 'descend') measurePose(this.rig, ctx.sensors.states, this.startPose);
    this.dropK = 0;
    this.stallT = 0;
    this.stallAt = -1;
    {
      const st = ctx.sensors.states, fl = this.feet[0]! * STRIDE, fr = this.feet[1]! * STRIDE;
      this.rayO[0] = 0.5 * (st[fl]! + st[fr]!); this.rayO[1] = Math.max(st[fl + 1]!, st[fr + 1]!) + 0.3; this.rayO[2] = 0.5 * (st[fl + 2]! + st[fr + 2]!);
      this.groundY0 = ctx.world.raycast(this.rayO, this.rayD, 2, this.hit) ? this.hit.point[1] : Math.min(st[fl + 1]!, st[fr + 1]!) - 0.05;
    }
    this.handT0.fill(Number.NaN);
    for (let a = 0; a < 2; a++) { this.solvers[a]!.readPose(ctx.out.pose, this.rq[a]!); }
    this.debug.phase = PHASE_PROTECT;
    this.classify(ctx);
    this.w.set(this.wt);
    S[4] = 1;
  }

  /** Classification: target class weights from the chest's motion relative to the feet (capture-point-like). */
  private classify(ctx: BehaviourContext): void {
    const s = ctx.sensors;
    const st = s.states;
    const fl = this.feet[0]! * STRIDE, fr = this.feet[1]! * STRIDE, c = this.chest * STRIDE;
    const px = st[c]! - 0.5 * (st[fl]! + st[fr]!), pz = st[c + 2]! - 0.5 * (st[fl + 2]! + st[fr + 2]!);
    const vx = st[c + 7]! - 0.5 * (st[fl + 7]! + st[fr + 7]!), vz = st[c + 9]! - 0.5 * (st[fl + 9]! + st[fr + 9]!);
    const dx = px + vx / OMEGA, dz = pz + vz / OMEGA;
    // heading: the sensor's facing while the trunk is within ~30 deg of upright, then held. The facing of a trunk tipped past
    // horizontal flips (its forward axis points back), which would turn a backward fall into a "forward" one mid-air.
    const S = this.S;
    if ((S[12] === 0 && S[13] === 0) || (Math.abs(s.chestForward[1]!) < 0.5 && Math.abs(s.chestLeft[1]!) < 0.5)) {
      S[12] = s.facing[0]!; S[13] = s.facing[2]!;
    }
    const fx = S[12]!, fz = S[13]!;
    const a = dx * fx + dz * fz; // forward component
    const b = dx * fz - dz * fx; // toward the character's left (left = (fz, -fx))
    const mag = Math.sqrt(dx * dx + dz * dz);
    if (mag > 0.05) { this.dirX = dx / mag; this.dirZ = dz / mag; } else { this.dirX = fx; this.dirZ = fz; }
    const wt = this.wt;
    const n = mag > 1e-6 ? 1 / mag : 0;
    const cf = a * n, cl = b * n;
    const sp = Math.min(1, Math.max(0, (mag - 0.1) / 0.2));
    const spin = Math.min(1, Math.max(0, (Math.abs(s.trunkAngVel[1]!) - 3) / 2));
    const dirW = sp * (1 - spin);
    let F = Math.max(0, cf), B = Math.max(0, -cf), L = Math.max(0, cl), R = Math.max(0, -cl);
    const sum = F + B + L + R;
    if (sum > 0) { F /= sum; B /= sum; L /= sum; R /= sum; }
    wt[0] = dirW * F; wt[1] = dirW * B; wt[2] = dirW * L; wt[3] = dirW * R;
    wt[4] = (1 - sp) * (1 - spin);
    wt[5] = spin;
    if (this.params.start === 'descend' && mag < this.params.descendFallDistance) { wt.fill(0); wt[4] = 1; }
    this.debug.magnitude = mag;
    const tti = s.timeToImpact;
    this.debug.timeToImpact = Math.min(tti[0]!, tti[1]!, tti[2]!);
  }

  /**
   * Reach to contact: each hand's target is on the actual surface where the body is predicted to land: from the chest,
   * along the fall direction, at chest + v·tti + reachLead·dir, reachLateral to its side, dropped onto the terrain with a
   * raycast. Solved with the arm IK (clavicle, shoulder, elbow kept >= reachMinElbow, wrist; palm toward the surface),
   * warm-started from the previous step. Allocation-free.
   */
  private reachUpdate(ctx: BehaviourContext): void {
    const s = ctx.sensors, st = s.states, p = this.params;
    const c = this.chest * STRIDE;
    const tti0 = Math.min(s.timeToImpact[0]!, s.timeToImpact[1]!, s.timeToImpact[2]!);
    const tti = Number.isFinite(tti0) ? Math.min(0.5, Math.max(0, tti0)) : 0.3;
    const dx = this.dirX, dz = this.dirZ;
    const lx = dz, lz = -dx; // left of the fall direction
    const cx = st[c]! + st[c + 7]! * tti + dx * p.reachLead, cz = st[c + 2]! + st[c + 9]! * tti + dz * p.reachLead;
    // a backward fall: the hands go behind; "left" of the fall direction is then the character's right
    const back = this.w[1]! > 0.5 ? -1 : 1;
    const feetY = this.groundY0;
    let drop = -Infinity;
    for (let a = 0; a < 2; a++) {
      if ((a === 0 && p.injuredArmL) || (a === 1 && p.injuredArmR)) { this.rOn[a] = 0; continue; }
      const sg = (a === 0 ? 1 : -1) * back;
      const x = cx + sg * lx * p.reachLateral, z = cz + sg * lz * p.reachLateral;
      this.rayO[0] = x; this.rayO[1] = st[c + 1]! + 0.3; this.rayO[2] = z;
      if (!ctx.world.raycast(this.rayO, this.rayD, 4, this.hit)) { this.rOn[a] = 0; continue; }
      this.target[0] = x; this.target[1] = this.hit.point[1]; this.target[2] = z;
      drop = Math.max(drop, feetY - this.hit.point[1]);
      if (a === 1 || (a === 0 && p.injuredArmR)) this.dropK = Math.min(1, Math.max(this.dropK, (drop - p.reachDrop) / 0.2));
      if (this.reachShare() <= 0.1 && a === 1) { this.rOn[a] = 0; this.rOn[0] = 0; continue; }
      this.normal[0] = -this.hit.normal[0]; this.normal[1] = -this.hit.normal[1]; this.normal[2] = -this.hit.normal[2];
      const sv = this.solvers[a]!, q = this.rq[a]!, ref = this.rref[a]!;
      sv.setTarget(st, this.target, this.normal);
      ref.set(q);
      this.rw.fill(0.02);
      sv.solve(q, ref, this.rw, p.reachIterations);
      this.rOn[a] = 1;
    }
  }

  /** Share of the classes that reach: forward, plus collapse unless this is a voluntary descent. */
  private reachShare(): number {
    return Math.max(this.dropK, this.w[0]! + (this.params.start === 'descend' ? 0 : this.w[4]!));
  }
  /** 0..1: how far the landing surface lies below the feet (0 at reachDrop, 1 at reachDrop + 0.2 m): reach in every direction. */
  private dropK = 0;
  private stallT = 0;
  private stallAt = -1;
  private readonly headPart: number;
  private readonly pelvisPart: number;
  /** Ground height under the feet when the layer started (the level the body falls from). */
  private groundY0 = 0;

  private dominant(): number {
    let k = 0;
    for (let i = 1; i < NCLS; i++) if (this.w[i]! > this.w[k]!) k = i;
    return k;
  }

  private restClassNow(ctx: BehaviourContext): number {
    const p = ctx.sensors.posture;
    for (let i = 0; i < 4; i++) if (p === REST_CLASSES[i]) return i;
    const s = ctx.sensors;
    const cf = s.chestForward[1]!, cl = s.chestLeft[1]!;
    // the chest's forward axis pointing down = face down; its left axis pointing down = lying on the left side
    if (Math.abs(cf) >= Math.abs(cl)) return cf < 0 ? 0 : 1;
    return cl < 0 ? 2 : 3;
  }

  update(ctx: BehaviourContext): BehaviourStatus {
    const S = this.S, p = this.params, s = ctx.sensors, dt = ctx.dt;
    if (S[4] !== 1) this.onStart(ctx);
    S[0] = ctx.elapsed;
    const t = ctx.elapsed;
    let phase = this.debug.phase;
    // ---- impact detection ----
    if (phase === PHASE_PROTECT) {
      this.classify(ctx);
      const k = Math.min(1, dt / 0.08);
      const d0 = this.dominant();
      for (let i = 0; i < NCLS; i++) this.w[i] = this.w[i]! + (this.wt[i]! - this.w[i]!) * k;
      const d1 = this.dominant();
      if (t <= dt + 1e-9) ctx.emit('fallStart', { start: p.start, direction: FALL_CLASSES[d1]!, speed: this.debug.magnitude * OMEGA, timeToImpact: Number.isFinite(this.debug.timeToImpact) ? this.debug.timeToImpact : -1 });
      else if (d1 !== d0) ctx.emit('fallDirection', { direction: FALL_CLASSES[d1]! });
      const f = s.partForce;
      for (let i = 0; i < this.rig.partCount; i++) {
        if (this.isFoot[i] === 1 || s.partContact[i] !== 1) continue;
        if ((f ? f[i]! : 0) > IMPACT_N || s.partImpactSpeed[i]! > 1.5) {
          phase = PHASE_IMPACT;
          S[1] = t;
          S[2] = t;
          this.debug.impactAt = t;
          ctx.emit('impact', { part: this.rig.partNames[i]!, speed: s.partImpactSpeed[i]!, direction: FALL_CLASSES[d1]! });
          break;
        }
      }
    } else if (phase === PHASE_IMPACT) {
      if (t - S[2]! >= p.yieldTime) { phase = PHASE_ROLL; S[2] = t; }
    }
    // stall on the head (a backward fall that ends on the shoulders and head with the legs up): once the head carries more
    // than stallHeadN for stallTime while the pelvis is above the chest, switch to the side pose (side from the rng sign) with
    // firm legs and trunk so the body tips over onto its side instead of balancing on the head
    if (phase !== PHASE_PROTECT && phase !== PHASE_REST && p.stallHeadN > 0 && this.stallAt < 0) {
      const hf = s.partForce ? s.partForce[this.headPart]! : 0;
      const inverted = s.states[this.pelvisPart * STRIDE + 1]! > s.states[this.chest * STRIDE + 1]! + 0.05;
      this.stallT = hf > p.stallHeadN && inverted ? this.stallT + dt : 0;
      if (this.stallT >= p.stallTime) {
        this.stallAt = t;
        const side = S[9]! > 0 ? 2 : 3;
        this.w.fill(0); this.w[side] = 1;
        if (phase >= PHASE_SETTLE) { phase = PHASE_ROLL; S[2] = t; S[1] = t; }
        ctx.emit('unstall', { side: side === 2 ? 'left' : 'right' });
      }
    }
    if (phase === PHASE_IMPACT || phase === PHASE_ROLL) {
      const since = t - S[1]!;
      const v = s.comVel;
      const speed = Math.sqrt(v[0]! * v[0]! + v[1]! * v[1]! + v[2]! * v[2]!);
      if ((since >= p.settleDelay && speed < p.settleSpeed) || since >= p.settleTimeout) {
        phase = PHASE_SETTLE;
        S[2] = t;
        S[3] = 0;
        S[11] = 0;
        S[6] = this.restClassNow(ctx);
        this.debug.restClass = S[6]!;
        ctx.emit('settling', { posture: REST_CLASSES[S[6]!]! });
      }
    }
    if (phase === PHASE_SETTLE || phase === PHASE_REST) {
      // the relax blend runs at 1/relaxTime once the trunk lies on the ground; while the body is still propped up (on hands,
      // knees, elbows) it runs at 1/lowerTime, so the arms let it down slowly instead of dropping the face onto the ground.
      // The neck's own blend (S[11]) waits for the trunk: the head stays held until the chest is down.
      const trunkDown = s.partContact[this.spL] === 1 || s.partContact[this.spU] === 1;
      S[3] = Math.min(1, S[3]! + dt / (trunkDown ? p.relaxTime : p.lowerTime));
      if (trunkDown) S[11] = Math.min(1, S[11]! + dt / p.relaxTime);
      // follow a change of lying class once it has held 0.3 s
      const rc = this.restClassNow(ctx);
      if (rc !== S[6]) {
        if (rc === S[8]) S[7] = S[7]! + dt; else { S[8] = rc; S[7] = dt; }
        if (S[7]! >= 0.3) { S[6] = rc; this.debug.restClass = rc; S[7] = 0; }
      } else S[7] = 0;
      // hold what you have: once the blend is done and the body is nearly still, the measured pose becomes the target
      // (no PD error left to make the limbs creep or chatter against the ground)
      if (phase === PHASE_SETTLE && S[3]! >= 1 && (S[11]! >= 1 || t - S[2]! > p.lowerTime + p.relaxTime)) {
        if (s.maxPartSpeed < p.holdSpeed) S[10] = S[10]! + dt; else S[10] = 0;
        if (S[10]! >= 0.2) {
          phase = PHASE_REST;
          measurePose(this.rig, s.states, this.hold);
        }
      }
      if (phase === PHASE_REST && S[5] !== 1 && s.restTime >= p.restDwell) {
        S[5] = 1;
        ctx.emit('atRest', describeRest(this.rig, s) as unknown as Readonly<Record<string, number | string | boolean>>);
      }
    }
    this.debug.phase = phase;
    this.debug.dominant = this.dominant();
    // hands: first contact time per arm (starts the timed brace), and reach to the predicted contact while falling
    for (let a = 0; a < 2; a++) {
      if (Number.isNaN(this.handT0[a]!) && (s.partContact[this.hands[a]!] === 1 || s.partContact[this.forearms[a]!] === 1)) this.handT0[a] = t;
    }
    // reach is used for forward falls (forward class weight; the side and backward tables measured better: v8 notes)
    if (phase === PHASE_PROTECT && p.reach > 0) this.reachUpdate(ctx);
    this.write(ctx, phase);
    ctx.out.minSubsteps = phase < PHASE_SETTLE ? p.fallSubsteps : 0;
    return 'running';
  }

  private readonly saved = new Float64Array(16);
  /** Save the table pose of the 4 arm joints (before the IK overwrites them). */
  private tablePose(js: Int32Array, pose: ArrayLike<number>): void {
    for (let i = 0; i < 4; i++) for (let k = 0; k < 4; k++) this.saved[4 * i + k] = pose[4 * js[i]! + k]!;
  }
  /** pose[joint] = normalize(lerp(pose, saved, u)) for the 4 arm joints (sign-aligned). */
  private nlerpBack(js: Int32Array, pose: Float32Array | Float64Array | number[], u: number): void {
    for (let i = 0; i < 4; i++) {
      const o = 4 * js[i]!, b = 4 * i, S = this.saved;
      const d = pose[o]! * S[b]! + pose[o + 1]! * S[b + 1]! + pose[o + 2]! * S[b + 2]! + pose[o + 3]! * S[b + 3]!;
      const sg = d < 0 ? -1 : 1;
      let x = pose[o]! + (sg * S[b]! - pose[o]!) * u, y = pose[o + 1]! + (sg * S[b + 1]! - pose[o + 1]!) * u;
      let z = pose[o + 2]! + (sg * S[b + 2]! - pose[o + 2]!) * u, w = pose[o + 3]! + (sg * S[b + 3]! - pose[o + 3]!) * u;
      const l = Math.sqrt(x * x + y * y + z * z + w * w) || 1;
      x /= l; y /= l; z /= l; w /= l;
      pose[o] = x; pose[o + 1] = y; pose[o + 2] = z; pose[o + 3] = w;
    }
  }

  private write(ctx: BehaviourContext, phase: number): void {
    const p = this.params, out = ctx.out, J = this.J, w = this.w, tmp = this.tmp;
    const c = Math.min(1, Math.max(0, p.consciousness));
    // voluntary descent: the collapse pose is blended in over descendTime from the standing pose below (slow, tired going down)
    const rampTime = p.start === 'descend' ? p.descendTime : p.reactTime;
    const ramp = rampTime > 0 ? minJerk(ctx.elapsed / rampTime) : 1;
    const str = Math.min(1, Math.max(0, p.strength));
    const rBody = phase >= PHASE_SETTLE ? minJerk(this.S[3]!) : 0;
    const rNeck = phase >= PHASE_SETTLE ? minJerk(this.S[11]!) : 0;
    const rest = phase >= PHASE_SETTLE ? this.rest[this.S[6]!]! : this.rest[0]!;
    const impact = phase >= PHASE_IMPACT;
    const descending = p.start === 'descend' && !impact;
    const headRot = this.S[9]!;
    for (let j = 0; j < J; j++) {
      const n = this.dofCount[j]!;
      if (n === 0) continue;
      const r = this.region[j] === R_NECK ? rNeck : rBody;
      for (let d = 0; d < 3; d++) {
        let v = 0;
        if (d < n) {
          for (let k = 0; k < NCLS; k++) v += w[k]! * this.cls[k]![3 * j + d]!;
          v = (1 - r) * v + r * rest[3 * j + d]!;
        }
        tmp[d] = v;
      }
      // forward: the head is also turned to one side (face away from the ground)
      if (this.region[j] === R_NECK && n === 3) tmp[2] = tmp[2]! + (1 - r) * w[0]! * headRot * 20 * DEG;
      if (phase === PHASE_REST) {
        const o = 4 * j;
        out.pose[o] = this.hold[o]!; out.pose[o + 1] = this.hold[o + 1]!; out.pose[o + 2] = this.hold[o + 2]!; out.pose[o + 3] = this.hold[o + 3]!;
      } else {
        writeJointDofs(this.rig, out.pose, j, tmp, true);
        // descend: from the measured start pose (the balance's half squat) toward the table pose, at full pose weight (the
        // stack's own rest pose below is standing: blending against it by weight lifted the body ~0.3 m at the hand-over)
        if (p.start === 'descend' && ramp < 1) {
          const o = 4 * j, SP = this.startPose;
          const d = out.pose[o]! * SP[o]! + out.pose[o + 1]! * SP[o + 1]! + out.pose[o + 2]! * SP[o + 2]! + out.pose[o + 3]! * SP[o + 3]!;
          const sg = d < 0 ? -1 : 1;
          let x = sg * SP[o]! + (out.pose[o]! - sg * SP[o]!) * ramp, y = sg * SP[o + 1]! + (out.pose[o + 1]! - sg * SP[o + 1]!) * ramp;
          let z = sg * SP[o + 2]! + (out.pose[o + 2]! - sg * SP[o + 2]!) * ramp, w4 = sg * SP[o + 3]! + (out.pose[o + 3]! - sg * SP[o + 3]!) * ramp;
          const l = Math.sqrt(x * x + y * y + z * z + w4 * w4) || 1;
          x /= l; y /= l; z /= l; w4 /= l;
          out.pose[o] = x; out.pose[o + 1] = y; out.pose[o + 2] = z; out.pose[o + 3] = w4;
        }
      }
      const reg = this.region[j]!;
      const sd = this.side[j]!;
      const injured = (reg === R_ARM && ((sd === 0 && p.injuredArmL) || (sd === 1 && p.injuredArmR)))
        || (reg === R_LEG && ((sd === 0 && p.injuredLegL) || (sd === 1 && p.injuredLegR)));
      let tone: number, zeta: number;
      if (reg === R_ARM) {
        // timed brace: braceTone until this hand touches (at most 0.4 s past the first impact), then impactBraceTone for
        // impactBraceTime, then down to yieldTone over yieldRamp (strong first, then the elbows give and absorb)
        const h0 = sd >= 0 ? this.handT0[sd]! : Number.NaN;
        const t = ctx.elapsed;
        if (!Number.isNaN(h0)) {
          const u = (t - h0 - p.impactBraceTime) / Math.max(1e-3, p.yieldRamp);
          tone = u <= 0 ? p.impactBraceTone : u >= 1 ? p.yieldTone : p.impactBraceTone + (p.yieldTone - p.impactBraceTone) * u;
          zeta = u <= 0 ? 1.2 : p.yieldDamping;
        } else if (impact && t - this.S[1]! > 0.4) { tone = p.yieldTone; zeta = p.yieldDamping; }
        else { tone = p.braceTone; zeta = 1.2; }
      }
      else if (reg === R_NECK) { tone = p.headTone; zeta = 1.5; }
      else if (reg === R_SPINE) { tone = impact ? p.trunkYieldTone : p.trunkTone; zeta = impact ? p.yieldDamping : 1.2; }
      else { tone = impact ? p.trunkYieldTone : p.legTone; zeta = impact ? p.yieldDamping : 1.2; }
      // descending: legs and trunk carry the body down at descendTone (strong, well damped), not the fall's giving-way tone
      if (descending && (reg === R_LEG || reg === R_SPINE)) { tone = p.descendTone; zeta = 1.5; }
      if (this.stallAt >= 0 && ctx.elapsed - this.stallAt < 0.6 && (reg === R_LEG || reg === R_SPINE)) { tone = Math.max(tone, 1.2); zeta = 1.2; }
      if (r > 0) {
        const rt = reg === R_NECK ? p.restNeckTone : p.restTone;
        tone = tone + (rt - tone) * r;
        zeta = zeta + (p.restDamping - zeta) * r;
      }
      const passive = p.passiveTone;
      // consciousness and strength both scale the active part of the tone; at consciousness 0 nothing is stiffened (a loose
      // neck from a knockout stays loose)
      out.tone[j] = injured ? passive : passive + c * str * (tone - passive);
      out.toneWeight[j] = 1;
      out.dampingRatio[j] = zeta;
      out.poseWeight[j] = injured ? 0 : (p.start === 'descend' ? 1 : ramp) * c;
    }
    // reach to contact: the IK arm pose replaces the table arm pose (weight reach), faded out with the settle blend
    if (p.reach > 0 && phase < PHASE_REST) {
      // weight: reach × forward-class share (frozen at impact with the class weights) × (1 - settle blend)
      const k = p.reach * Math.min(1, this.reachShare() / 0.6) * (1 - rBody);
      if (k > 0) {
        for (let a = 0; a < 2; a++) {
          if (this.rOn[a] !== 1) continue;
          const sv = this.solvers[a]!, js = this.armJ[a]!;
          // write the IK pose into the frame, then nlerp each joint back toward the table pose by (1 - k)
          this.tablePose(js, out.pose);
          sv.writePose(this.rq[a]!, out.pose);
          if (k < 1) this.nlerpBack(js, out.pose, 1 - k);
        }
      }
    }
  }
}

/**
 * Measured joint deltas (the pose convention of ControlFrame.pose) from part states: D = Rp0 · qp⁻¹ · qc · Rc0⁻¹, with qp / qc
 * the parent's / child's world orientations and Rp0 / Rc0 their rest orientations. Allocation-free.
 */
export function measurePose(rig: RigInfo, st: ArrayLike<number>, out: Float32Array): void {
  const R = rig.partRestRotation;
  for (let j = 0; j < rig.jointCount; j++) {
    const c = rig.jointChild[j]!, pp = rig.partParent[c]!;
    const op = pp * STRIDE + 3, oc = c * STRIDE + 3;
    const px = -st[op]!, py = -st[op + 1]!, pz = -st[op + 2]!, pw = st[op + 3]!;
    const cx = st[oc]!, cy = st[oc + 1]!, cz = st[oc + 2]!, cw = st[oc + 3]!;
    const ax = pw * cx + px * cw + py * cz - pz * cy, ay = pw * cy - px * cz + py * cw + pz * cx;
    const az = pw * cz + px * cy - py * cx + pz * cw, aw = pw * cw - px * cx - py * cy - pz * cz;
    const rx = R[pp * 4]!, ry = R[pp * 4 + 1]!, rz = R[pp * 4 + 2]!, rw = R[pp * 4 + 3]!;
    const bx = rw * ax + rx * aw + ry * az - rz * ay, by = rw * ay - rx * az + ry * aw + rz * ax;
    const bz = rw * az + rx * ay - ry * ax + rz * aw, bw = rw * aw - rx * ax - ry * ay - rz * az;
    const sx = -R[c * 4]!, sy = -R[c * 4 + 1]!, sz = -R[c * 4 + 2]!, sw = R[c * 4 + 3]!;
    let dx = bw * sx + bx * sw + by * sz - bz * sy, dy = bw * sy - bx * sz + by * sw + bz * sx;
    let dz = bw * sz + bx * sy - by * sx + bz * sw, dw = bw * sw - bx * sx - by * sy - bz * sz;
    if (dw < 0) { dx = -dx; dy = -dy; dz = -dz; dw = -dw; }
    const o = 4 * j;
    out[o] = dx; out[o + 1] = dy; out[o + 2] = dz; out[o + 3] = dw;
  }
}

export function createBodyFall(params: FallParams, rig: RigInfo): BodyFall {
  return new BodyFall(params, rig);
}
