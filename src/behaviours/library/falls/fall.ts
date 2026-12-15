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
 *             restEase > 0 (10 by default): after the hold blend the hold eases over restEaseTime to the same pose with
 *             every joint restEase deg off its limits (ease.ts; those joints at restEaseTone), then the measured pose is
 *             held again once still. Impaired joints stay passive (the capability blend pulls their target to the measured pose).
 * Consciousness c: every tone is passive + c·(active − passive) and the pose weight is scaled by c. Injured limbs: passive
 * tone and pose weight 0. koRelease (on by default): at consciousness 0 the layer lets go entirely, a plain ragdoll from that
 * step (any staged descent abandoned, its wait included; passive tone; a constant command so a body at rest can sleep; no extra
 * substeps). Measured on the knockout family: the same settle as stopping every layer and starting the library `limp` at that instant.
 * Events: 'fallStart' {start, direction, speed, timeToImpact}, 'fallDirection' {direction} (dominant class changed before
 * impact), 'impact' {part, speed, approach, direction} (speed: contact approach speed, or the part's speed when it was already
 * touching), 'settling' {posture} (the relax blend starts: the body may still be propped on hands / knees), 'lowered'
 * {posture} (once: the trunk is on the ground: "down" for a host), 'atRest' {...RestDescription}; start=descend also
 * 'descentStage' {stage}, 'descentAbandoned' {error} (or {reason: 'unconscious'} with koRelease) and, with descendAssist > 0, 'descentAssist' {share, maxN} (once).
 * 'rollDone' {posture, after} (once): after the first impact every part stayed below rollDoneSpeed for rollDoneTime (the roll
 * has finished: a trigger for a get-up).
 */
import type { RigInfo } from '../../../rig/types.js';
import { chestPointInto, spineSplitOf } from '../../../rig/variants.js';
import { legRatio } from '../../rigScale.js';
import { jointDofs, writeJointDofs } from '../../anatomy.js';
import type { BehaviourContext, BehaviourStatus } from '../../types.js';
import { BACKWARD, COLLAPSE, DESCEND_CROUCH, DESCEND_LIE, DESCEND_QUAD, DESCEND_REACH, DESCEND_SIT, DESCEND_SIT_SIDE_LEFT, DESCEND_SIT_SIDE_RIGHT, DESCEND_FOREARM_SIDE_LEFT, DESCEND_FOREARM_SIDE_RIGHT, DESCEND_FOREARM_LIE_LEFT, DESCEND_FOREARM_LIE_RIGHT, FORWARD, REST_PRONE, REST_SIDE_LEFT, REST_SIDE_RIGHT, REST_SUPINE, SIDE_LEFT, SIDE_RIGHT, SPIN, REST_VARIANTS, type FallPoseSpec } from './poses.js';
import { describeRest } from './rest.js';
import { ArmSolver, ARM_DOFS } from '../../ik/armSolver.js';
import type { QueryHit } from '../../../backend/types.js';
import { hypot2 } from '../../../core/math.js';
import { easeModes, easePose } from './ease.js';
import { AirborneStage } from './airborne.js';

const DEG = Math.PI / 180;
const STRIDE = 13;
/** Pendulum frequency used to turn the chest-over-feet velocity into a distance (sqrt(g / 0.9 m)), on the stock leg; per rig
 *  divided by sqrt(leg length / stock leg length) (rigScale.legRatio: exactly OMEGA on the stock body). */
const OMEGA = 3.3;
const IMPACT_N = 40;

/** Reaction classes (index into the weight vector). */
export const FALL_CLASSES = ['forward', 'backward', 'left', 'right', 'collapse', 'spin'] as const;
export type FallClass = (typeof FALL_CLASSES)[number];
const NCLS = 6;
const REST_CLASSES = ['prone', 'supine', 'side_l', 'side_r'] as const;

export const PHASE_PROTECT = 0, PHASE_IMPACT = 1, PHASE_ROLL = 2, PHASE_SETTLE = 3, PHASE_REST = 4;

export interface FallParams {
  consciousness: number; passiveTone: number; koRelease: boolean; start: 'balanceLost' | 'direct' | 'descend'; reactTime: number;
  strength: number; descendTime: number; descendTone: number; descendFallDistance: number;
  descendFeedback: number; descendAnkleGain: number; descendHipGain: number; descendLateralGain: number; descendLead: number;
  descendTolerance: number; descendKneelTime: number; descendLoadN: number; descendHold: number; descendHandLead: number; descendWait: number; descendBeginTolerance: number; descendBeginSpeed: number; descendBeginTime: number; descendIntegral: number; descendHandShare: number; descendToeLead: number; descendHandTouchN: number; descendLeanTime: number; descendHandWeightN: number; descendRoute: 'kneel' | 'sit'; descendSitLetGoY: number; descendSitHandBack: number; descendLieTime: number; descendSitSideReach: number; descendSinkSpeed: number; descendSitSideBack: number; descendSitTouchY: number; descendForearm: number; descendForearmY: number; descendForearmTime: number; descendHeadSpeed: number; descendForearmShare: number; descendForearmYield: number; descendArmYield: number; descendArmYieldTone: number; descendArmYieldDamping: number; descendArmYieldSet: number; descendFootFriction: number; descendAssist: number; descendSide: 'none' | 'left' | 'right' | 'auto'; descendPreset: 'auto' | 'none'; descendSideSitStrength: number; descendSideShift: number; descendSideAbd: number; rollDoneSpeed: number; rollDoneTime: number;
  braceTone: number; headTone: number; trunkTone: number; legTone: number;
  yieldTone: number; yieldDamping: number; trunkYieldTone: number; yieldTime: number; rollArmTone: number; rollArmLower: boolean; rollArmTime: number;
  settleDelay: number; settleSpeed: number; settleTimeout: number; relaxTime: number;
  restPose: 'relaxed' | 'supine' | 'template'; restTrunk: boolean; restVariantSpeed: number; restMaxSlope: number; restVariety: number; restKeep: number; restTone: number; restNeckTone: number; restDamping: number; restDwell: number; lowerTime: number; holdSpeed: number; holdBlend: number; restEase: number; restEaseTime: number; restEaseTone: number; restUnload: boolean; unloadLoad: number; unloadLockDeg: number; unloadTime: number; unloadYieldTone: number; unloadLift: number; unloadFoldDeg: number; unloadArmTone: number; unloadUnder: boolean; fallSubsteps: number;
  stallHeadN: number; stallTime: number;
  reach: number; reachDrop: number; reachLateral: number; reachLead: number; reachMinElbow: number; reachIterations: number;
  impactBraceTone: number; impactBraceTime: number; yieldRamp: number;
  injuredArmL: boolean; injuredArmR: boolean; injuredLegL: boolean; injuredLegR: boolean;
  capArmL: number; capArmR: number; capLegL: number; capLegR: number; impairedTone: number; impairedDamping: number;
  air: boolean; airDelay: number; airMinFlight: number; airLongFlight: number; airFadeIn: number; airFlail: number; airFlailFreq: number; airBraceTime: number; airLead: number; airLegTone: number;
  airSmallSpeed: number; airHighSpeed: number; airRecover: boolean; airRecoverSpeed: number; airStandTime: number; airQuietSpeed: number; airQuietTime: number; airLandTone: number; airLandDamping: number;
  airAbsorbTone: number; airHipTone: number; airAbsorbTime: number; airCrumpleTone: number;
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
  /** restPose relaxed: the variant picked per group (armL, armR, legL, legR, spine, neck; -1 before the settle). */
  readonly restPick: Int8Array;
}

const R_ARM = 0, R_LEG = 1, R_SPINE = 2, R_NECK = 3;
/** restPose relaxed: variant groups (REST_VARIANTS keys) in order. */
const RV_GROUPS = ['armL', 'armR', 'legL', 'legR', 'spine', 'neck'] as const;
/** restPose relaxed: pick temperature (rad): a variant is drawn with probability ∝ exp(-d / RV_TEMP), d its summed joint angle
 *  to the measured limb (Gumbel-max with a seeded draw): the nearest is the most likely, not the only one. */
const RV_TEMP = 1.5;
/** restPose relaxed: added to d (rad) when the opposite limb already took the same variant (the two sides differ more often). */
const RV_SAME = 0.4;
/** restPose relaxed: a hand or foot this far (m) or more above the ground as the variant is picked is held up: that limb goes
 *  the whole way to its variant (no limb left propped in the air). */
const RV_RAISED = 0.25;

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

// minimum-jerk blend, written out where it is used (a double through a call V8 does not inline is boxed):
//   q = clamp(x, 0, 1); q·q·q·(10 - 15·q + 6·q·q)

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
  /** split spine only: the two extra trunk bodies (-1 on a rig without the split). */
  private readonly spX: number;
  private readonly spY: number;
  /** Measured pose captured at the REST hold (4 floats per joint). */
  private readonly hold: Float32Array;
  /** koRelease: 1 while knocked out (consciousness 0), and the pose held as the constant target from the knockout on. */
  private ko = 0;
  private readonly koPose: Float32Array;
  /** restEase: per-joint ease mode (ease.ts), the ease target (4 floats per joint), the state (0 none, 1 easing from the
   *  hold to the ease target, 2 blending from the ease target to the re-measured hold), its start time and the still time. */
  private readonly easeMode: Int8Array;
  private readonly easeP: Float32Array;
  private readonly easeJ: Uint8Array;
  /** restUnload, per arm (0 left, 1 right): state (0 watching, 1 unloading, 2 done), kind (1 propped on a locked elbow,
   *  2 jammed: elbow or wrist at a limit), start time, detection time, the arm load at the start; joint → arm (-1 none);
   *  scratch: measured pose, its 1 deg ease and moved mask; the upper-arm parts; the assist force. */
  private readonly unSt = new Int8Array(2);
  private readonly unKind = new Int8Array(2);
  /** 1 once an under-body unload has run: only a propped arm (the straightened arm left as a strut) is unloaded after it. */
  private readonly unPropOnly = new Int8Array(2);
  private readonly unT0 = new Float64Array(2);
  private readonly unCnt = new Float64Array(2);
  private readonly unLoad = new Float64Array(2);
  private readonly armOf: Int8Array;
  private readonly unP: Float32Array;
  private readonly unE: Float32Array;
  private readonly unM: Uint8Array;
  private readonly upperArms: Int32Array;
  private readonly unF: [number, number, number] = [0, 0, 0];
  private readonly unTmp = new Float64Array(3);
  private easeSt = 0;
  private easeT0 = 0;
  private easeLow = 0;
  /** start=descend: the measured pose at the start, blended toward the descent pose (4 floats per joint). */
  private readonly startPose: Float32Array;
  private readonly feet: Int32Array;
  private readonly chest: number;
  /** The two-segment chest point (position 0-2, velocity 3-5; rig/variants chestPointInto), refreshed where it is read. */
  private readonly cp = new Float64Array(6);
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
  // ---- staged descent (start=descend, descendFeedback): 0 off / abandoned, 1 crouch, 2 hands and knees, 3 on knees (hold)
  private dc = 0;
  /** Staged descent: 1 while waiting for the balance below to bring the body to rest over both feet (layer transparent). */
  private dcWait = 0;
  /** Descent feedback integrators (m·s), fore-aft and sideways. */
  private fbIF = 0;
  /** 0..1: descent stage 2b progress (deep squat with the hands down → hands and knees), ungated, after four-point support. */
  private dcS3 = 0;
  /** 0..1: descent lean onto the hands (balance target toward the hands by descendHandShare), from four-point contact. */
  private dcLean = 0;
  /** side-sit forearm lowering progress (descendForearm) */
  private dcFa = 0;
  /** forearm lowering: the arm the lie goes down onto (the one carrying more load when the lie starts) */
  private lieA = 0;
  /** Sit route: 1 once the body has started to tip back (balance error beyond descendTolerance): the hands go back. */
  private sitTip = 0;
  /** Side-sit: time the squat has been complete, low and still without sitting (stall: the body is let sit back). */
  private sitStall = 0;
  /** Side-sit: first hand load, low-passed over 0.2 s (the touch spike is not a load). */
  private hAf = 0;
  /** Side-sit: 1 once the first hand carries its load (braked lowering). */
  private sitBrake = 0;
  private fbIL = 0;
  private dcWaitT = 0;
  private dcQuiet = 0;
  /** 1 once 'fallStart' was emitted. */
  private announced = 0;
  /** Host hook, called once when the fall takes the body (descent: at the end of the wait): stops the body-owning layers
   * below (set by startFall / startDescent; null when the host manages the layers itself). */
  hostRelease: (() => void) | null = null;
  /** The airborne stage (airborne.ts; air* params): flight, orientation, brace and landing before the first impact. */
  readonly air: AirborneStage;
  private dcS1 = 0;
  private dcS2 = 0;
  private dcHold = 0;
  private armK = 0;
  /** feedback deltas (deg): hip flexion, ankle dorsiflexion, hip abduction (left; right gets the negative) */
  private fbHip = 0;
  private fbAnk = 0;
  private fbAbd = 0;
  /** 1 once a hand or knee carries descendLoadN (feedback handed over to the wider support) */
  private dcSupported = 0;
  private readonly crouchT: Float64Array;
  private readonly quadT: Float64Array;
  private readonly reachT: Float64Array;
  private readonly sitT: Float64Array;
  private readonly sitSideT: Float64Array[];
  private readonly faSideT: Float64Array[];
  private readonly faLieT: Float64Array[];
  /** Per-arm enable for the descent reach (1 on); the side-sit reaches with the descendSide hand first. */
  private readonly armMask = new Uint8Array([1, 1]);
  /** 1 for the parts a sit-back descent sits on (pelvis, thighs): their contact is not an impact. */
  private readonly isSeat: Uint8Array;
  private readonly lieT: Float64Array;
  private readonly hipJ: Int32Array;
  private readonly ankleJ: Int32Array;
  private readonly shins: Int32Array;
  private readonly dcTarget = new Float64Array(6);
  // ---- relaxed rest (restPose 'relaxed')
  /** Variant dof tables and their poses per rest class, group (RV_GROUPS) and variant. */
  private readonly rv: Float64Array[][][];
  private readonly rvq: Float32Array[][][];
  /** joint -> variant group (index into RV_GROUPS) */
  private readonly grp: Int8Array;
  /** The picked variants as one dof table, the measured pose (live during SETTLE), a scratch pose, the per-joint share of the
   *  way to the variant, and the rest class the variants were picked for (-1 none). */
  private readonly vt: Float64Array;
  private readonly m0: Float32Array;
  private readonly mq: Float32Array;
  private readonly aJ: Float64Array;
  private relaxCls = -1;
  /** relaxed rest: 1 once the variants may be picked (trunk on the ground and the COM slow, restVariantSpeed), 2 never (the
   *  ground under the pelvis steeper than restMaxSlope then) */
  private rvGate = 0;

  private readonly omega: number;

  constructor(private readonly params: FallParams, private readonly rig: RigInfo) {
    this.omega = OMEGA / Math.sqrt(legRatio(rig));
    const J = rig.jointCount;
    this.J = J;
    this.hold = new Float32Array(J * 4);
    this.koPose = new Float32Array(J * 4);
    this.easeMode = easeModes(rig);
    this.easeP = new Float32Array(J * 4);
    this.easeJ = new Uint8Array(J);
    this.startPose = new Float32Array(J * 4);
    this.jointCapOverride = new Float32Array(J).fill(-1);
    this.capB = new Float64Array(J);
    this.fbPose = new Float32Array(4 * J);
    this.cls = [FORWARD, BACKWARD, SIDE_LEFT, SIDE_RIGHT, COLLAPSE, SPIN].map((s) => buildTable(rig, s));
    this.crouchT = buildTable(rig, DESCEND_CROUCH);
    this.quadT = buildTable(rig, DESCEND_QUAD);
    this.reachT = buildTable(rig, DESCEND_REACH);
    this.sitT = buildTable(rig, DESCEND_SIT);
    this.sitSideT = [buildTable(rig, DESCEND_SIT_SIDE_LEFT), buildTable(rig, DESCEND_SIT_SIDE_RIGHT)];
    this.faSideT = [buildTable(rig, DESCEND_FOREARM_SIDE_LEFT), buildTable(rig, DESCEND_FOREARM_SIDE_RIGHT)];
    this.faLieT = [buildTable(rig, DESCEND_FOREARM_LIE_LEFT), buildTable(rig, DESCEND_FOREARM_LIE_RIGHT)];
    this.isSeat = new Uint8Array(rig.partCount);
    for (let i = 0; i < rig.partCount; i++) if (/pelvis|thigh/i.test(rig.partNames[i]!)) this.isSeat[i] = 1;
    this.lieT = buildTable(rig, DESCEND_LIE);
    this.hipJ = Int32Array.of(rig.jointNames.indexOf('hip_l'), rig.jointNames.indexOf('hip_r'));
    this.ankleJ = Int32Array.of(rig.jointNames.indexOf('ankle_l'), rig.jointNames.indexOf('ankle_r'));
    this.shins = Int32Array.of(rig.partNames.indexOf('shin_l'), rig.partNames.indexOf('shin_r'));
    this.rest = [REST_PRONE, REST_SUPINE, REST_SIDE_LEFT, REST_SIDE_RIGHT].map((s) => buildTable(rig, s));
    this.rv = REST_VARIANTS.map((v) => RV_GROUPS.map((g) => v[g].map((s) => buildTable(rig, s))));
    this.rvq = this.rv.map((cl) => cl.map((gs) => gs.map((t) => {
      const q = new Float32Array(4 * J), v = new Float64Array(3);
      for (let j = 0; j < J; j++) {
        q[4 * j + 3] = 1;
        if (jointDofs(rig, j).length === 0) continue;
        v[0] = t[3 * j]!; v[1] = t[3 * j + 1]!; v[2] = t[3 * j + 2]!;
        writeJointDofs(rig, q, j, v, true);
      }
      return q;
    })));
    this.grp = new Int8Array(J);
    for (let j = 0; j < J; j++) {
      const r = rig.jointRegion[j];
      this.grp[j] = r === 'arm_l' ? 0 : r === 'arm_r' ? 1 : r === 'leg_l' ? 2 : r === 'leg_r' ? 3 : r === 'spine' ? 4 : 5;
    }
    this.vt = new Float64Array(3 * J);
    this.m0 = new Float32Array(4 * J);
    this.mq = new Float32Array(4 * J);
    this.aJ = new Float64Array(J);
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
    this.upperArms = Int32Array.of(rig.jointChild[this.solvers[0]!.chain.shoulder]!, rig.jointChild[this.solvers[1]!.chain.shoulder]!);
    this.armOf = new Int8Array(J).fill(-1);
    for (let a = 0; a < 2; a++) for (let k = 1; k < 4; k++) this.armOf[this.armJ[a]![k]!] = a;
    this.unP = new Float32Array(J * 4);
    this.unE = new Float32Array(J * 4);
    this.unM = new Uint8Array(J);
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
    let m = 0; for (let i = 0; i < rig.partMass.length; i++) m += rig.partMass[i]!;
    this.massKg = m;
    this.spU = rig.partNames.indexOf('spine_upper');
    this.spX = rig.partNames.indexOf('spine_lumbar');
    this.spY = rig.partNames.indexOf('spine_thoracic');
    this.air = new AirborneStage(rig, params);
    this.debug = { phase: PHASE_PROTECT, weights: this.w, dominant: 4, magnitude: 0, timeToImpact: Infinity, impactAt: Number.NaN, restClass: -1, restPick: new Int8Array(6).fill(-1) };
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
    measurePose(this.rig, ctx.sensors.states, this.startPose);
    this.dc = this.params.start === 'descend' && this.params.descendFeedback > 0 ? 1 : 0;
    this.dcS1 = 0; this.dcS2 = 0; this.dcHold = 0; this.armK = 0; this.dcSupported = 0;
    this.dcWait = this.dc > 0 ? 1 : 0; this.dcWaitT = 0; this.dcQuiet = 0; this.announced = 0;
    if (this.dcWait === 0) this.release();
    this.fbHip = 0; this.fbAnk = 0; this.fbAbd = 0; this.fbIF = 0; this.fbIL = 0; this.dcS3 = 0; this.dcLean = 0; this.dcFa = 0; this.lieA = 0; this.autoSide = 0; this.sitTip = 0; this.sitStall = 0; this.hAf = 0; this.sitBrake = 0; this.armMask[0] = 1; this.armMask[1] = 1;
    this.dropK = 0;
    this.yieldF.fill(0); this.armYield = 0; this.yieldArm = -1;
    this.ko = 0;
    this.relaxCls = -1;
    this.rvGate = 0;
    this.debug.restPick.fill(-1);
    this.easeSt = 0;
    this.unSt.fill(0);
    this.unPropOnly.fill(0);
    this.lowered = 0; this.rollLow = 0; this.rollDone = 0; this.assistOn = 0;
    this.stallT = 0;
    this.stallAt = -1;
    this.air.reset();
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
    const fl = this.feet[0]! * STRIDE, fr = this.feet[1]! * STRIDE, cp = this.cp;
    chestPointInto(this.rig, st, cp, 0);
    const px = cp[0]! - 0.5 * (st[fl]! + st[fr]!), pz = cp[2]! - 0.5 * (st[fl + 2]! + st[fr + 2]!);
    const vx = cp[3]! - 0.5 * (st[fl + 7]! + st[fr + 7]!), vz = cp[5]! - 0.5 * (st[fl + 9]! + st[fr + 9]!);
    const dx = px + vx / this.omega, dz = pz + vz / this.omega;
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
    // finite test without the Number.isFinite builtin call (which boxes its argument)
    const tti = tti0 - tti0 === 0 ? Math.min(0.5, Math.max(0, tti0)) : 0.3;
    const dx = this.dirX, dz = this.dirZ;
    const lx = dz, lz = -dx; // left of the fall direction
    const cp = this.cp;
    chestPointInto(this.rig, st, cp, 0);
    const cx = cp[0]! + cp[3]! * tti + dx * p.reachLead, cz = cp[2]! + cp[5]! * tti + dz * p.reachLead;
    // a backward fall: the hands go behind; "left" of the fall direction is then the character's right
    const back = this.w[1]! > 0.5 ? -1 : 1;
    const feetY = this.groundY0;
    // largest drop so far (hasDrop: one measured; no -Infinity start value, a merged Infinity constant boxes the double)
    let drop = 0, hasDrop = 0;
    for (let a = 0; a < 2; a++) {
      if (this.capB[this.armJ[a]![1]!]! < 0.5) { this.rOn[a] = 0; continue; }
      const sg = (a === 0 ? 1 : -1) * back;
      const x = cx + sg * lx * p.reachLateral, z = cz + sg * lz * p.reachLateral;
      this.rayO[0] = x; this.rayO[1] = st[c + 1]! + 0.3; this.rayO[2] = z;
      if (!ctx.world.raycast(this.rayO, this.rayD, 4, this.hit)) { this.rOn[a] = 0; continue; }
      this.target[0] = x; this.target[1] = this.hit.point[1]; this.target[2] = z;
      drop = hasDrop === 1 ? Math.max(drop, feetY - this.hit.point[1]) : feetY - this.hit.point[1]; hasDrop = 1;
      if (a === 1 || (a === 0 && this.capB[this.armJ[1]![1]!]! < 0.5)) this.dropK = Math.min(1, Math.max(this.dropK, (drop - p.reachDrop) / 0.2));
      if (Math.max(this.dropK, this.w[0]! + (p.start === 'descend' ? 0 : this.w[4]!)) <= 0.1 && a === 1) { this.rOn[a] = 0; this.rOn[0] = 0; continue; }
      this.normal[0] = -this.hit.normal[0]; this.normal[1] = -this.hit.normal[1]; this.normal[2] = -this.hit.normal[2];
      const sv = this.solvers[a]!, q = this.rq[a]!, ref = this.rref[a]!;
      sv.setTarget(st, this.target, this.normal);
      ref.set(q);
      this.rw.fill(0.02);
      sv.solve(q, ref, this.rw, p.reachIterations);
      this.rOn[a] = 1;
    }
  }

  // reach share (written out at its two uses): max(dropK, forward class + collapse class unless a voluntary descent)
  /** 0..1: how far the landing surface lies below the feet (0 at reachDrop, 1 at reachDrop + 0.2 m): reach in every direction. */
  private dropK = 0;
  /** 1 once 'lowered' was emitted. */
  private lowered = 0;
  /** Roll-finished trigger: time (s) every part has stayed below rollDoneSpeed since the first impact; 1 once emitted. */
  private rollLow = 0;
  private rollDone = 0;
  /** Descent hip helper force (optional assist): the force vector, total mass (kg), 1 once announced. */
  private readonly assistF: [number, number, number] = [0, 0, 0];
  private readonly massKg: number;
  private assistOn = 0;
  private stallT = 0;
  private stallAt = -1;
  /** Time the rest hold was measured (REST entry). */
  private holdT0 = 0;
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

  /**
   * Relaxed rest: pick, for lying class `cls`, one variant per group (RV_GROUPS; the trunk keeps the template unless restTrunk):
   * a seeded draw weighted toward the variants nearest the measured limb (RV_TEMP, RV_SAME); its joints, restVariety of the way
   * from the template, go into vt. m0 is the measured pose (updated every SETTLE step); each limb keeps a seeded share of it up
   * to restKeep (none for a limb whose hand / foot is held RV_RAISED or more above the ground), and the variant share is scaled
   * by consciousness (the consciousness pull toward the measured pose does the rest). Allocation-free.
   */
  private relaxPick(ctx: BehaviourContext, cls: number): void {
    const rig = this.rig, J = this.J, p = this.params, st = ctx.sensors.states, rng = ctx.rng;
    measurePose(rig, st, this.mq);
    this.m0.set(this.mq);
    const MQ = this.mq, c = Math.min(1, Math.max(0, p.consciousness));
    let prev = -1;
    for (let g = 0; g < 6; g++) {
      if (g === 4 && !p.restTrunk) {
        // the trunk as the template (a twisting or bending trunk on the ground is slow to come to rest)
        const R = this.rest[cls]!;
        for (let j = 0; j < J; j++) if (this.grp[j] === g) { this.vt[3 * j] = R[3 * j]!; this.vt[3 * j + 1] = R[3 * j + 1]!; this.vt[3 * j + 2] = R[3 * j + 2]!; this.aJ[j] = c; }
        this.debug.restPick[g] = -1;
        continue;
      }
      const tabs = this.rv[cls]![g]!, qs = this.rvq[cls]![g]!;
      let best = 0, bs = 0;
      for (let k = 0; k < tabs.length; k++) {
        const Q = qs[k]!;
        let dsum = 0;
        for (let j = 0; j < J; j++) {
          if (this.grp[j] !== g || this.dofCount[j] === 0) continue;
          const o = 4 * j;
          const dd = Math.abs(MQ[o]! * Q[o]! + MQ[o + 1]! * Q[o + 1]! + MQ[o + 2]! * Q[o + 2]! + MQ[o + 3]! * Q[o + 3]!);
          dsum += 2 * Math.acos(Math.min(1, dd));
        }
        // Gumbel-max: argmin of d - T·G, G = -log(-log U)
        const u = Math.min(1 - 1e-9, Math.max(1e-9, rng.next()));
        const sc = dsum + (g === 1 || g === 3 ? (k === prev ? RV_SAME : 0) : 0) + RV_TEMP * Math.log(-Math.log(u));
        if (k === 0 || sc < bs) { bs = sc; best = k; }
      }
      prev = best;
      this.debug.restPick[g] = best;
      // the variant restVariety of the way from the template (a seeded jitter of ±8 deg per DOF on top cost ~20 phase 3
      // protective runs, time to rest: dropped)
      const T = tabs[best]!, R = this.rest[cls]!, vb = p.restVariety;
      for (let j = 0; j < J; j++) {
        if (this.grp[j] !== g) continue;
        for (let d = 0; d < 3; d++) {
          const o = 3 * j + d;
          this.vt[o] = R[o]! + vb * (T[o]! - R[o]!);
        }
      }
      // limbs: the measured pose kept by a seeded share up to restKeep; the neck: the whole way
      let a = g < 4 ? 1 - p.restKeep * rng.next() : 1;
      let prop = 0;
      if (g < 2) {
        // an arm carrying the body (hand + forearm load >= unloadLoad: propped) rests as the template arm, as before (the rest
        // unload lets it go gently). A variant pulled it out from under a body sitting propped on a slope, which then dropped
        // onto its back (75 deg limit violation, 9 cm joint separation); holding it at its pose at the pick left the arm pushed
        // up, and the get-up's blend out of it swung the hand at up to 4.7 m/s (phase 5 limit 4.5)
        const f = ctx.sensors.partForce;
        if (f && f[this.hands[g]!]! + f[this.forearms[g]!]! >= p.unloadLoad) prop = 1;
      }
      if (prop) {
        for (let j = 0; j < J; j++) if (this.grp[j] === g) { this.vt[3 * j] = R[3 * j]!; this.vt[3 * j + 1] = R[3 * j + 1]!; this.vt[3 * j + 2] = R[3 * j + 2]!; }
        this.debug.restPick[g] = -1;
        a = 1;
      } else if (g < 4) {
        // the limb's end (hand / foot) held up off the ground: all the way to the variant
        const e = (g < 2 ? this.hands[g]! : this.feet[g - 2]!) * STRIDE;
        this.rayO[0] = st[e]!; this.rayO[1] = st[e + 1]! + 0.05; this.rayO[2] = st[e + 2]!;
        if (ctx.world.raycast(this.rayO, this.rayD, 2, this.hit) && this.hit.distance - 0.05 >= RV_RAISED) a = 1;
      }
      a *= c;
      for (let j = 0; j < J; j++) if (this.grp[j] === g) this.aJ[j] = a;
    }
    this.relaxCls = cls;
  }

  private release(): void {
    const r = this.hostRelease;
    this.hostRelease = null;
    if (r) r();
  }

  /**
   * Staged descent, before it begins: the layer writes nothing (the balance below keeps the body) until both feet carry load,
   * the capture point is within descendBeginTolerance of the feet midpoint and the COM slower than descendBeginSpeed, for
   * descendBeginTime, or descendWait
   * has passed. A capture point beyond descendFallDistance begins at once as a fall. Returns true while still waiting.
   */
  private descentWait(ctx: BehaviourContext): boolean {
    const s = ctx.sensors, p = this.params, st = s.states, dt = ctx.dt;
    const fl = this.feet[0]! * STRIDE, fr = this.feet[1]! * STRIDE;
    const ex = s.capturePoint[0]! - 0.5 * (st[fl]! + st[fr]!), ez = s.capturePoint[2]! - 0.5 * (st[fl + 2]! + st[fr + 2]!);
    const err = Math.sqrt(ex * ex + ez * ez);
    const f = s.partForce;
    const both = f ? f[this.feet[0]!]! >= p.descendLoadN && f[this.feet[1]!]! >= p.descendLoadN : true;
    const still = hypot2(s.comVel[0]!, s.comVel[2]!) < p.descendBeginSpeed;
    this.dcQuiet = both && still && err < p.descendBeginTolerance ? this.dcQuiet + dt : 0;
    this.dcWaitT += dt;
    const fall = err > p.descendFallDistance;
    if (this.dcQuiet < p.descendBeginTime && this.dcWaitT < p.descendWait && !fall) return true;
    this.dcWait = 0;
    measurePose(this.rig, st, this.startPose);
    this.release();
    // descendSide auto: toward the foot that carries more weight as the descent begins (left on a tie)
    if (p.descendSide === 'auto') this.autoSide = f && f[this.feet[1]!]! > f[this.feet[0]!]! ? -1 : 1;
    ctx.emit('descentStage', { stage: fall ? 'fall' : 'crouch', waited: this.dcWaitT, error: err });
    if (fall) { this.dc = 0; this.armK = 0; ctx.emit('descentAbandoned', { error: err }); }
    return false;
  }

  update(ctx: BehaviourContext): BehaviourStatus {
    const S = this.S, p = this.params, s = ctx.sensors, dt = ctx.dt;
    if (S[4] !== 1) this.onStart(ctx);
    this.fillCaps();
    // falls and descents opt out of the optional muscle gravity compensation (gravity is meant to act here)
    ctx.out.gravityScale?.fill(0);
    // staged kneel descent: slippery feet (descendFootFriction) from the hands stage on, so the feet can slide back and the
    // knees reach the floor (with the heels down the ankle limit holds the knees ~0.4 m up)
    if (p.descendFootFriction !== 1 && this.dc >= 2 && p.descendRoute === 'kneel' && this.debug.phase < PHASE_SETTLE && ctx.out.frictionScale) {
      ctx.out.frictionScale[this.feet[0]!] = p.descendFootFriction; ctx.out.frictionScale[this.feet[1]!] = p.descendFootFriction;
    }
    // knockout release (koRelease): at consciousness 0 a staged descent is abandoned at once (wait included: the body-owning
    // layers below are released), so no stage logic, hand IK or hip assist acts on an unconscious body
    if (p.koRelease && !(p.consciousness > 0)) {
      if (this.dcWait === 1) { this.dcWait = 0; measurePose(this.rig, s.states, this.startPose); this.release(); }
      if (this.dc > 0) { this.dc = 0; this.armK = 0; ctx.emit('descentAbandoned', { reason: 'unconscious' }); }
    } else this.ko = 0;
    if (this.dcWait === 1 && this.descentWait(ctx)) return 'running';
    S[0] = ctx.elapsed;
    const t = ctx.elapsed;
    let phase = this.debug.phase;
    // ---- impact detection ----
    if (phase === PHASE_PROTECT) {
      this.classify(ctx);
      if (this.dc > 0) phase = this.descentUpdate(ctx);
      const k = Math.min(1, dt / 0.08);
      const d0 = this.dominant();
      for (let i = 0; i < NCLS; i++) this.w[i] = this.w[i]! + (this.wt[i]! - this.w[i]!) * k;
      const d1 = this.dominant();
      if (this.announced === 0) { this.announced = 1; ctx.emit('fallStart', { start: p.start, direction: FALL_CLASSES[d1]!, speed: this.debug.magnitude * this.omega, timeToImpact: Number.isFinite(this.debug.timeToImpact) ? this.debug.timeToImpact : -1 }); }
      else if (d1 !== d0) ctx.emit('fallDirection', { direction: FALL_CLASSES[d1]! });
      const f = s.partForce;
      for (let i = 0; i < this.rig.partCount; i++) {
        if (this.isFoot[i] === 1 || s.partContact[i] !== 1) continue;
        if (this.dc > 0 && p.descendRoute === 'sit' && this.isSeat[i] === 1) continue;
        if (this.dc > 0 && (i === this.hands[0] || i === this.hands[1] || i === this.forearms[0] || i === this.forearms[1] || i === this.shins[0] || i === this.shins[1])) continue;
        if ((f ? f[i]! : 0) > IMPACT_N || s.partImpactSpeed[i]! > 1.5) {
          phase = PHASE_IMPACT;
          S[1] = t;
          S[2] = t;
          this.debug.impactAt = t;
          // speed: the contact approach speed, or (a part already resting on the ground when it took the load, approach
          // speed 0) the part's own speed
          const o = i * STRIDE, ps = Math.sqrt(s.states[o + 7]! ** 2 + s.states[o + 8]! ** 2 + s.states[o + 9]! ** 2);
          ctx.emit('impact', { part: this.rig.partNames[i]!, speed: s.partImpactSpeed[i]! > 0 ? s.partImpactSpeed[i]! : ps, approach: s.partImpactSpeed[i]!, direction: FALL_CLASSES[d1]! });
          break;
        }
      }
    }
    if (phase === PHASE_IMPACT) {
      if (t - S[2]! >= p.yieldTime) { phase = PHASE_ROLL; S[2] = t; }
    }
    // stall on the head (a backward fall that ends on the shoulders and head with the legs up): once the head carries more
    // than stallHeadN for stallTime while the pelvis is above the chest, switch to the side pose (side from the rng sign) with
    // firm legs and trunk so the body tips over onto its side instead of balancing on the head
    if (phase !== PHASE_PROTECT && phase !== PHASE_REST && p.stallHeadN > 0 && this.stallAt < 0) {
      const hf = s.partForce ? s.partForce[this.headPart]! : 0;
      chestPointInto(this.rig, s.states, this.cp, 0);
      const inverted = s.states[this.pelvisPart * STRIDE + 1]! > this.cp[1]! + 0.05;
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
    // roll finished (a future get-up trigger): after the first impact, every part slower than rollDoneSpeed for rollDoneTime
    if (phase >= PHASE_IMPACT && this.rollDone === 0) {
      this.rollLow = s.maxPartSpeed < p.rollDoneSpeed ? this.rollLow + dt : 0;
      if (this.rollLow >= p.rollDoneTime) { this.rollDone = 1; ctx.emit('rollDone', { posture: REST_CLASSES[this.restClassNow(ctx)] ?? 'other', after: t - S[1]! }); }
    }
    if (phase === PHASE_SETTLE || phase === PHASE_REST) {
      // the relax blend runs at 1/relaxTime once the trunk lies on the ground; while the body is still propped up (on hands,
      // knees, elbows) it runs at 1/lowerTime, so the arms let it down slowly instead of dropping the face onto the ground.
      // The neck's own blend (S[11]) waits for the trunk: the head stays held until the chest is down.
      const trunkDown = s.partContact[this.spL] === 1 || s.partContact[this.spU] === 1 || (this.spX >= 0 && s.partContact[this.spX] === 1) || (this.spY >= 0 && s.partContact[this.spY] === 1);
      // forearm lowering (staged descent, descendForearm): the settle blends progress only while the head sinks slower than
      // descendHeadSpeed (the head is lowered onto the arm by neck and shoulder, not released); 1 otherwise
      const hOk = this.dc > 0 && p.descendForearm > 0 ? Math.max(0.02, Math.min(1, (p.descendHeadSpeed + s.states[this.headPart * STRIDE + 8]!) / p.descendHeadSpeed)) : 1;
      S[3] = Math.min(1, S[3]! + hOk * dt / (trunkDown ? p.relaxTime : p.lowerTime));
      if (trunkDown) S[11] = Math.min(1, S[11]! + hOk * dt / p.relaxTime);
      // 'lowered' (once): the trunk is on the ground (settling can start while still propped on hands and knees)
      if (trunkDown && this.lowered === 0) { this.lowered = 1; ctx.emit('lowered', { posture: REST_CLASSES[S[6]!] ?? 'other' }); }
      // follow a change of lying class once it has held 0.3 s
      const rc = this.restClassNow(ctx);
      if (rc !== S[6]) {
        if (rc === S[8]) S[7] = S[7]! + dt; else { S[8] = rc; S[7] = dt; }
        if (S[7]! >= 0.3) { S[6] = rc; this.debug.restClass = rc; S[7] = 0; }
      } else S[7] = 0;
      // relaxed rest: (re)pick the per-limb variants for the lying class (once the trunk is on the ground and the COM slower than
      // restVariantSpeed, and again when the class changes). A body still propped up (sitting on a slope or a step, on hands and
      // knees) rests as the template until then: the rest unload lets it down (variants picked at the settle start moved the
      // legs and arms under a body sitting propped on a slope, which then dropped onto its back: 75 deg limit violation, 9 cm
      // joint separation; gating on the trunk: phase 3 protective +12 runs, on the COM speed as well: +1, knockouts +2)
      // On ground steeper than restMaxSlope the body rests as the template: the get-up's blend out of a variant on the 15 deg
      // phase 5 slope swung a hand or foot at up to 5 m/s (limit 4.5; 3.7 from the template)
      if (this.lowered === 1 && this.rvGate === 0 && hypot2(s.comVel[0]!, s.comVel[2]!) + Math.abs(s.comVel[1]!) < p.restVariantSpeed) {
        const po = this.rig.pelvis * STRIDE;
        this.rayO[0] = s.states[po]!; this.rayO[1] = s.states[po + 1]!; this.rayO[2] = s.states[po + 2]!;
        this.rvGate = ctx.world.raycast(this.rayO, this.rayD, 2, this.hit) && this.hit.normal[1] < Math.cos(p.restMaxSlope * DEG) ? 2 : 1;
      }
      if (S[6]! >= 0 && this.rvGate === 1 && (p.restPose === 'relaxed' || (p.restPose === 'supine' && S[6] === 1))) {
        if (this.relaxCls !== S[6]) this.relaxPick(ctx, S[6]!);
        else if (phase === PHASE_SETTLE) measurePose(this.rig, s.states, this.m0);
      } else this.relaxCls = -1;
      // hold what you have: once the blend is done and the body is nearly still, the measured pose becomes the target
      // (no PD error left to make the limbs creep or chatter against the ground)
      if (phase === PHASE_SETTLE && S[3]! >= 1 && (S[11]! >= 1 || t - S[2]! > p.lowerTime + p.relaxTime)) {
        if (s.maxPartSpeed < p.holdSpeed) S[10] = S[10]! + dt; else S[10] = 0;
        if (S[10]! >= 0.2) {
          phase = PHASE_REST;
          measurePose(this.rig, s.states, this.hold);
          this.holdT0 = t;
        }
      }
      // rest ease (restEase, passive straightening): after the hold blend, the hold eases over restEaseTime to the same pose
      // with every joint off its limits by restEase (ease.ts); once the body is still again the measured pose is the hold
      // again, blended in over holdBlend (no PD error left pushing a limb that could not get there)
      if (phase === PHASE_REST && p.restEase > 0 && this.ko === 0) {
        if (this.easeSt === 0 && t - this.holdT0 >= p.holdBlend) {
          easePose(this.rig, this.easeMode, p.restEase * DEG, this.hold, this.easeP, this.easeJ);
          this.easeSt = 1; this.easeT0 = t; this.easeLow = 0;
        } else if (this.easeSt === 1 && t - this.easeT0 >= p.restEaseTime) {
          this.easeLow = s.maxPartSpeed < p.holdSpeed ? this.easeLow + dt : 0;
          if (this.easeLow >= 0.2) {
            this.hold.set(this.easeP);
            measurePose(this.rig, s.states, this.easeP);
            this.easeSt = 2; this.easeT0 = t;
          }
        }
      }
      if ((phase === PHASE_REST || (phase === PHASE_SETTLE && S[3]! >= 1)) && p.restUnload && this.ko === 0 && p.consciousness > 0) this.unloadUpdate(ctx, t, dt, phase);
      if (phase === PHASE_REST && S[5] !== 1 && s.restTime >= p.restDwell) {
        S[5] = 1;
        ctx.emit('atRest', describeRest(this.rig, s) as unknown as Readonly<Record<string, number | string | boolean>>);
      }
    }
    this.debug.phase = phase;
    this.debug.dominant = this.dominant();
    // hands: first contact time per arm (starts the timed brace), and reach to the predicted contact while falling
    for (let a = 0; a < 2; a++) {
      if (this.handT0[a] !== this.handT0[a] && (s.partContact[this.hands[a]!] === 1 || s.partContact[this.forearms[a]!] === 1)) this.handT0[a] = t;
    }
    // reach is used for forward falls (forward class weight; the side and backward tables measured better: v8 notes)
    if (phase === PHASE_PROTECT && p.reach > 0 && this.dc === 0) this.reachUpdate(ctx);
    else if (this.dc > 0 && phase < PHASE_REST && this.armK > 0) this.descentReach(ctx);
    if (p.descendArmYield > 0) this.armYieldUpdate(ctx, phase);
    // airborne stage (before the first impact; not in a staged descent or knocked out): blended over the protective pose
    if (this.dc === 0 && this.ko === 0) this.air.update(ctx, phase, S[12]!, S[13]!, S[1] === S[1]);
    this.write(ctx, phase);
    if (this.air.weight > 0 && this.dc === 0 && this.ko === 0) this.air.write(ctx, this.capB, Math.min(1, Math.max(0, p.consciousness)), Math.min(1, Math.max(0, p.strength)));
    // knocked out (koRelease): no extra substeps either, the body is a plain ragdoll (measured: with the fall's substeps a
    // seated knockout left a hand creeping on the floor in 1/10 seeds and settled up to 5.3 s; without, 3.0 s like the ragdoll)
    ctx.out.minSubsteps = phase < PHASE_SETTLE && this.ko === 0 ? p.fallSubsteps : 0;
    return 'running';
  }

  /**
   * Staged voluntary descent (start=descend, descendFeedback 1). EXPERIMENTAL, off by default: reaches a stable hip-hinge
   * crouch with the hands near or on the floor, but not yet hands and knees (the heels-down knee height floor and the backward tip are open).
   * Wait: the layer leaves the body to the balance until it is quiet over both feet (descendBegin*, at most descendWait).
   * Stage 1 crouch: from the measured start pose toward DESCEND_CROUCH (hip hinge). Stage 2a: toward DESCEND_REACH (deep
   * squat, arms down; the arm IK puts the hands on the floor descendHandLead ahead of the chest). Stage 2b, once both hands
   * carry descendHandTouchN: the balance target moves descendHandShare of the way to the hands over descendLeanTime and the
   * pose goes toward DESCEND_QUAD at a rate set by the hand load (descendHandWeightN). The COM is kept over the feet by a
   * PI feedback on the capture point relative to the feet midpoint (fore-aft: ankle dorsiflexion and hip flexion; sideways:
   * hip ab/adduction); stage 1/2a progress slows to a stop as the error approaches descendTolerance. With both knees loaded
   * for descendHold the layer settles. An error beyond descendFallDistance with the hands unloaded abandons the descent
   * (it is then a fall).
   * Returns the phase. Allocation-free.
   */
  private descentUpdate(ctx: BehaviourContext): number {
    const s = ctx.sensors, p = this.params, dt = ctx.dt, S = this.S;
    if (p.descendRoute === 'sit' && this.dc >= 2) return this.sitUpdate(ctx);
    const fx = S[12]!, fz = S[13]!;
    let eF = 0, eL = 0;
    const f = s.partForce;
    const hand = f ? f[this.hands[0]!]! + f[this.hands[1]!]! + f[this.forearms[0]!]! + f[this.forearms[1]!]! : 0;
    const kL = f ? f[this.shins[0]!]! : 0, kR = f ? f[this.shins[1]!]! : 0;
    {
      // reference: the feet midpoint (the support centre jumps with the contact count). Stage 2 leans it forward: toward the
      // toes (descendToeLead) with the stage progress until the hands touch, then descendHandShare of the way to the hands
      // as they take load (the knees reach the floor only with the weight forward, heels lifting)
      const st = s.states, fl = this.feet[0]! * STRIDE, fr = this.feet[1]! * STRIDE;
      const hl = this.hands[0]! * STRIDE, hr = this.hands[1]! * STRIDE;
      const mx = 0.5 * (st[fl]! + st[fr]!), mz = 0.5 * (st[fl + 2]! + st[fr + 2]!);
      // (minJerk written out: no double through a call)
      let toe = 0, h = 0;
      if (this.dc >= 2) {
        let x = Math.min(1, this.dcS2 * 2), q = x <= 0 ? 0 : x >= 1 ? 1 : x;
        toe = p.descendToeLead * (q * q * q * (10 - 15 * q + 6 * q * q));
        x = this.dcLean; q = x <= 0 ? 0 : x >= 1 ? 1 : x;
        h = p.descendHandShare * (q * q * q * (10 - 15 * q + 6 * q * q));
      }
      const rx = mx + fx * toe + h * (0.5 * (st[hl]! + st[hr]!) - mx - fx * toe), rz = mz + fz * toe + h * (0.5 * (st[hl + 2]! + st[hr + 2]!) - mz - fz * toe);
      const ex = s.capturePoint[0]! - rx, ez = s.capturePoint[2]! - rz;
      eF = ex * fx + ez * fz - p.descendLead;
      eL = ex * fz - ez * fx - this.sideSign() * p.descendSideShift;
    }
    // balance feedback until both knees carry load; with both hands loaded (four-point support) the progress is no longer
    // gated by the balance error (the knees go down while the feedback keeps pushing the weight forward)
    const hL = f ? f[this.hands[0]!]! + f[this.forearms[0]!]! : 0, hR = f ? f[this.hands[1]!]! + f[this.forearms[1]!]! : 0;
    const fourPoint = this.dc === 2 && hL >= p.descendHandTouchN && hR >= p.descendHandTouchN;
    // with the helper force on, the balance feedback stops once the lean starts (it would hold the body back over the feet)
    if (this.dcSupported === 0 && (this.dc === 3 || (p.descendAssist > 0 && this.dcLean > 0))) this.dcSupported = 1;
    const err = Math.sqrt(eF * eF + eL * eL);
    if (this.dcSupported === 0 && hand < p.descendLoadN && err > p.descendFallDistance) { this.dc = 0; this.armK = 0; ctx.emit('descentAbandoned', { error: err }); return PHASE_PROTECT; }
    const gate = this.dcSupported === 1 || fourPoint ? 1 : Math.max(0, 1 - err / p.descendTolerance);
    if (this.dcSupported === 0) {
      const lim = 30;
      // PI on the fore-aft error (the crouch moves the pelvis back: a pure P leaves the COM behind its target), P sideways
      this.fbIF = Math.max(-0.1, Math.min(0.1, this.fbIF + eF * dt));
      this.fbIL = Math.max(-0.1, Math.min(0.1, this.fbIL + eL * dt));
      const uF = eF + p.descendIntegral * this.fbIF, uL = eL + p.descendIntegral * this.fbIL;
      this.fbAnk = Math.max(-lim, Math.min(lim, -p.descendAnkleGain * uF));
      this.fbHip = Math.max(-lim, Math.min(lim, -p.descendHipGain * uF));
      this.fbAbd = Math.max(-15, Math.min(15, p.descendLateralGain * uL));
    } else {
      const k = Math.min(1, dt / 0.3);
      this.fbAnk -= this.fbAnk * k; this.fbHip -= this.fbHip * k; this.fbAbd -= this.fbAbd * k;
    }
    // optional hip helper force (descendAssist, a share of body weight; off by default): forward along the held heading
    // during stage 2, carrying the body over the toes onto the hands; gone once the knees carry load
    if (p.descendAssist > 0 && this.dc === 2) {
      const x = this.dcS2, q = x <= 0 ? 0 : x >= 1 ? 1 : x;
      const k = p.descendAssist * this.massKg * 9.81 * (this.dcLean > 0 ? 1 : q * q * q * (10 - 15 * q + 6 * q * q));
      this.assistF[0] = fx * k; this.assistF[1] = 0; this.assistF[2] = fz * k;
      ctx.out.assists.addForce(this.pelvisPart, this.assistF);
      if (this.assistOn === 0) { this.assistOn = 1; ctx.emit('descentAssist', { share: p.descendAssist, maxN: p.descendAssist * this.massKg * 9.81 }); }
    }
    if (this.dc === 1) {
      this.dcS1 = Math.min(1, this.dcS1 + gate * dt / p.descendTime);
      if (this.dcS1 >= 1) { this.dc = 2; if (p.descendSide === 'auto' && this.autoSide === 0) this.autoSide = eL >= 0 ? 1 : -1; this.setHandTargets(ctx); ctx.emit('descentStage', { stage: 'hands' }); }
    } else {
      if (this.dcLean === 0) this.dcS2 = Math.min(1, this.dcS2 + gate * dt / p.descendKneelTime);
      this.armK = Math.min(1, this.dcS2 * 2);
      // 2b: with both hands loaded the knees go down (heels lift, weight onto the hands), not gated by the balance error
      // the lean starts once both hands touch; the knees follow at a rate set by the weight the hands carry
      if (this.dcLean > 0 || fourPoint) this.dcLean = Math.min(1, this.dcLean + dt / p.descendLeanTime);
      if (this.dcLean > 0) this.dcS3 = Math.min(1, this.dcS3 + Math.min(1, (hL + hR) / p.descendHandWeightN) * dt / p.descendKneelTime);
      if (this.dc === 2 && kL >= 0.5 * p.descendLoadN && kR >= 0.5 * p.descendLoadN) { this.dc = 3; ctx.emit('descentStage', { stage: 'knees' }); }
      if (this.dc === 3) {
        this.dcHold += dt;
        if (this.dcHold >= p.descendHold && this.dcS3 >= 1) {
          const t = ctx.elapsed;
          S[1] = t; S[2] = t; S[3] = 0; S[11] = 0;
          this.debug.impactAt = t;
          S[6] = this.restClassNow(ctx);
          this.debug.restClass = S[6]!;
          ctx.emit('settling', { posture: REST_CLASSES[S[6]!]! });
          return PHASE_SETTLE;
        }
      }
    }
    return PHASE_PROTECT;
  }

  /**
   * Sit-back route (descendRoute 'sit'), after the stage-1 crouch. Stage 2: toward DESCEND_SIT (deep squat, the hands reach
   * back to the floor beside the pelvis, descendSitHandBack behind it); the balance feedback keeps the COM over the feet and
   * gates the progress while the pelvis is above descendSitLetGoY, below it the body is let sit back (the drop is short).
   * Stage 3 (seated: pelvis carries descendLoadN): hold descendHold, then lie back toward DESCEND_LIE (head tucked) over
   * descendLieTime under leg and trunk control, then settle. Returns the phase. Allocation-free.
   */
  private sitUpdate(ctx: BehaviourContext): number {
    const s = ctx.sensors, p = this.params, dt = ctx.dt, S = this.S, st = s.states, f = s.partForce;
    const fx = S[12]!, fz = S[13]!;
    const fl = this.feet[0]! * STRIDE, fr = this.feet[1]! * STRIDE;
    const ex = s.capturePoint[0]! - 0.5 * (st[fl]! + st[fr]!), ez = s.capturePoint[2]! - 0.5 * (st[fl + 2]! + st[fr + 2]!);
    let eF = ex * fx + ez * fz - p.descendLead, eL = ex * fz - ez * fx - this.sideSign() * p.descendSideShift;
    const pelY = st[this.pelvisPart * STRIDE + 1]! - this.groundY0;
    const pelF = f ? f[this.pelvisPart]! : 0;
    const side = this.sideSign();
    if (this.dc === 2 && side !== 0) {
      // side-sit: weight toward the descendSide foot, that hand down to the floor outside it first; once it carries
      // descendHandTouchN the second hand follows and the body lowers onto that hip (feedback off, ungated)
      const A = side > 0 ? 0 : 1, B = 1 - A;
      const hA = f ? f[this.hands[A]!]! + f[this.forearms[A]!]! : 0;
      // after the touch the balance target moves descendHandShare of the way toward that hand (lean onto it); the body is
      // let go only once the hand carries descendHandWeightN
      const touchA = s.partContact[this.hands[A]!] === 1 || s.partContact[this.forearms[A]!] === 1;
      if (this.dcLean === 0 && touchA) ctx.emit('descentStage', { stage: 'hand' });
      if (this.dcLean > 0 || touchA) this.dcLean = Math.min(1, this.dcLean + dt / p.descendLeanTime);
      if (this.dcLean > 0) {
        const ho = this.hands[A]! * STRIDE;
        const xl = this.dcLean, ql = xl <= 0 ? 0 : xl >= 1 ? 1 : xl, xf = this.dcFa, qf = xf <= 0 ? 0 : xf >= 1 ? 1 : xf;
        const h = p.descendHandShare * (ql * ql * ql * (10 - 15 * ql + 6 * ql * ql)) + Math.max(0, p.descendForearmShare - p.descendHandShare) * p.descendForearm * (qf * qf * qf * (10 - 15 * qf + 6 * qf * qf));
        const mx = 0.5 * (st[fl]! + st[fr]!), mz = 0.5 * (st[fl + 2]! + st[fr + 2]!);
        let dx = st[ho]! - mx, dz = st[ho + 2]! - mz;
        // forearm lowering: a hand placed behind the feet (beside where the hip lands) pulls the target sideways only
        const dF = dx * fx + dz * fz;
        if (p.descendForearm > 0 && dF < 0) { dx -= dF * fx; dz -= dF * fz; }
        const rx = s.capturePoint[0]! - (mx + h * dx), rz = s.capturePoint[2]! - (mz + h * dz);
        eF = rx * fx + rz * fz - p.descendLead; eL = rx * fz - rz * fx;
      }
      this.hAf += (hA - this.hAf) * Math.min(1, dt / 0.2);
      // braked lowering: once the hand carries descendHandWeightN the balance feedback stays on (target toward the hand),
      // the squat deepens again only while the hand keeps half that load and the pelvis sinks slower than descendSinkSpeed
      if (this.sitBrake === 0 && this.hAf >= p.descendHandWeightN) { this.sitBrake = 1; ctx.emit('descentStage', { stage: 'handLoaded' }); }
      if (this.dcSupported === 0 && pelY < p.descendSitTouchY) this.dcSupported = 1;
      // stalled squat: the sit pose is complete, the pelvis is below the let-go height and has stopped sinking, propped on
      // the hands (a deep squat that balances over the feet and hands never reaches descendSitTouchY): let it sit back
      if (this.dcSupported === 0 && this.dcS2 >= 1 && pelY < p.descendSitLetGoY && Math.abs(st[this.pelvisPart * STRIDE + 8]!) < 0.05) {
        this.sitStall += dt;
        if (this.sitStall >= 0.5) this.dcSupported = 1;
      } else this.sitStall = 0;
      // forearm lowering (descendForearm): below descendForearmY with the hand loaded the trunk bends down over that arm,
      // rate-limited (descendForearmTime) and only while the head sinks slower than descendHeadSpeed and the hand keeps load
      let headOk = 1;
      if (p.descendForearm > 0 && this.sitBrake === 1) {
        const hv = -st[this.headPart * STRIDE + 8]!;
        headOk = Math.max(0, Math.min(1, (p.descendHeadSpeed - hv) / p.descendHeadSpeed));
        if (this.dcFa > 0 || pelY < p.descendForearmY) {
          if (this.dcFa === 0) ctx.emit('descentStage', { stage: 'forearm' });
          this.dcFa = Math.min(1, this.dcFa + Math.max(1e-6, headOk) * dt / p.descendForearmTime);
        }
      }
      this.armMask[A] = 1; this.armMask[B] = this.sitBrake;
      const err = Math.sqrt(eF * eF + eL * eL);
      if (this.dcSupported === 0) {
        const lim = 30;
        this.fbIF = Math.max(-0.1, Math.min(0.1, this.fbIF + eF * dt));
        this.fbIL = Math.max(-0.1, Math.min(0.1, this.fbIL + eL * dt));
        const uF = eF + p.descendIntegral * this.fbIF, uL = eL + p.descendIntegral * this.fbIL;
        this.fbAnk = Math.max(-lim, Math.min(lim, -p.descendAnkleGain * uF));
        this.fbHip = Math.max(-lim, Math.min(lim, -p.descendHipGain * uF));
        this.fbAbd = Math.max(-15, Math.min(15, p.descendLateralGain * uL));
      } else {
        const k = Math.min(1, dt / 0.3);
        this.fbAnk -= this.fbAnk * k; this.fbHip -= this.fbHip * k; this.fbAbd -= this.fbAbd * k;
      }
      // the squat stops deepening from the touch until the hand carries its load (leaning onto it, not sitting back)
      const sink = -st[this.pelvisPart * STRIDE + 8]!;
      // the hand share scales the rate (a step at half load stalled sink seeds with the hand at 60-80 N, body still)
      const brake = Math.max(0, Math.min(1, (p.descendSinkSpeed - sink) / p.descendSinkSpeed)) * Math.min(1, this.hAf / (0.5 * p.descendHandWeightN)) * headOk;
      const gate = this.dcSupported === 1 ? 1 : this.sitBrake === 1 ? brake : this.dcLean > 0 ? 0 : Math.max(0, 1 - err / p.descendTolerance);
      this.dcS2 = Math.min(1, this.dcS2 + gate * dt / p.descendKneelTime);
      this.armK = Math.min(1, this.armK + dt / 0.4);
      if (pelF >= p.descendLoadN || this.sitStall >= 0.5) { this.dc = 3; this.dcHold = 0; ctx.emit('descentStage', { stage: 'seated' }); }
      return PHASE_PROTECT;
    }
    if (this.dc === 3 && side !== 0) {
      // side-sat: hold, then settle (the usual settle lowers onto the side)
      const k = Math.min(1, dt / 0.3);
      this.fbAnk -= this.fbAnk * k; this.fbHip -= this.fbHip * k; this.fbAbd -= this.fbAbd * k;
      this.dcS2 = Math.min(1, this.dcS2 + dt / p.descendKneelTime);
      this.dcHold += dt;
      if (this.dcHold >= p.descendHold) {
        // lie down onto that side (forearm, then shoulder) toward the side rest pose over descendLieTime
        if (this.dcS3 === 0) {
          ctx.emit('descentStage', { stage: 'lie' });
          // forearm lowering: lie down onto the arm that carries the body (the planted descendSide arm, or the other one
          // when the body sat back onto it); the other arm stops propping
          if (p.descendForearm > 0 && f) {
            const l0 = f[this.hands[0]!]! + f[this.forearms[0]!]!, l1 = f[this.hands[1]!]! + f[this.forearms[1]!]!;
            this.lieA = l1 > l0 ? 1 : 0;
            this.armMask[1 - this.lieA] = 0;
          }
        }
        // forearm lowering: the lie progresses only while the head sinks slower than descendHeadSpeed
        const hOk = p.descendForearm > 0 ? Math.max(0.02, Math.min(1, (p.descendHeadSpeed + st[this.headPart * STRIDE + 8]!) / p.descendHeadSpeed)) : 1;
        this.dcS3 = Math.min(1, this.dcS3 + hOk * dt / p.descendLieTime);
        if (this.dcS3 >= 1) {
          const t = ctx.elapsed;
          S[1] = t; S[2] = t; S[3] = 0; S[11] = 0;
          this.debug.impactAt = t;
          S[6] = this.restClassNow(ctx);
          this.debug.restClass = S[6]!;
          ctx.emit('settling', { posture: REST_CLASSES[S[6]!]! });
          return PHASE_SETTLE;
        }
      }
      return PHASE_PROTECT;
    }
    if (this.dc === 2) {
      if (this.dcSupported === 0 && pelY < p.descendSitLetGoY) this.dcSupported = 1;
      const err = Math.sqrt(eF * eF + eL * eL);
      if (this.dcSupported === 0) {
        const lim = 30;
        this.fbIF = Math.max(-0.1, Math.min(0.1, this.fbIF + eF * dt));
        this.fbIL = Math.max(-0.1, Math.min(0.1, this.fbIL + eL * dt));
        const uF = eF + p.descendIntegral * this.fbIF, uL = eL + p.descendIntegral * this.fbIL;
        this.fbAnk = Math.max(-lim, Math.min(lim, -p.descendAnkleGain * uF));
        this.fbHip = Math.max(-lim, Math.min(lim, -p.descendHipGain * uF));
        this.fbAbd = Math.max(-15, Math.min(15, p.descendLateralGain * uL));
      } else {
        const k = Math.min(1, dt / 0.3);
        this.fbAnk -= this.fbAnk * k; this.fbHip -= this.fbHip * k; this.fbAbd -= this.fbAbd * k;
      }
      const gate = this.dcSupported === 1 ? 1 : Math.max(0, 1 - err / p.descendTolerance);
      this.dcS2 = Math.min(1, this.dcS2 + gate * dt / p.descendKneelTime);
      // arms forward (pose: counterweight) on the way down; the hands go back to the floor only near the let-go height
      if (err > p.descendTolerance) this.sitTip = 1;
      this.armK = pelY < p.descendSitLetGoY + 0.1 || this.sitTip === 1 ? Math.min(1, this.armK + dt / 0.3) : Math.max(0, this.armK - dt / 0.3);
      if (pelF >= p.descendLoadN) { this.dc = 3; this.dcHold = 0; ctx.emit('descentStage', { stage: 'seated' }); }
      return PHASE_PROTECT;
    }
    // seated: hold, then lie back
    const k = Math.min(1, dt / 0.3);
    this.fbAnk -= this.fbAnk * k; this.fbHip -= this.fbHip * k; this.fbAbd -= this.fbAbd * k;
    this.dcS2 = Math.min(1, this.dcS2 + dt / p.descendKneelTime);
    this.dcHold += dt;
    if (this.dcHold >= p.descendHold) {
      if (this.dcS3 === 0) ctx.emit('descentStage', { stage: 'lie' });
      this.dcS3 = Math.min(1, this.dcS3 + dt / p.descendLieTime);
      this.armK = Math.max(0, 1 - 2 * this.dcS3);
      if (this.dcS3 >= 1) {
        const t = ctx.elapsed;
        S[1] = t; S[2] = t; S[3] = 0; S[11] = 0;
        this.debug.impactAt = t;
        S[6] = this.restClassNow(ctx);
        this.debug.restClass = S[6]!;
        ctx.emit('settling', { posture: REST_CLASSES[S[6]!]! });
        return PHASE_SETTLE;
      }
    }
    return PHASE_PROTECT;
  }

  /** Descent hand targets: on the floor descendHandLead ahead of the chest's ground point, shoulder width apart; a hand
   * that carries load keeps its target (a loaded hand is not dragged). */
  private setHandTargets(ctx: BehaviourContext): void {
    const s = ctx.sensors, S = this.S, fx = S[12]!, fz = S[13]!, lx = fz, lz = -fx;
    const st = s.states, c = this.chest * STRIDE, f = s.partForce, cp = this.cp;
    chestPointInto(this.rig, st, cp, 0);
    for (let a = 0; a < 2; a++) {
      if (f && f[this.hands[a]!]! >= 0.5 * this.params.descendLoadN) continue;
      const sg = a === 0 ? 1 : -1;
      const sit = this.params.descendRoute === 'sit', pc = this.pelvisPart * STRIDE, side = this.sideSign();
      if (sit && side !== 0 && sg === side) {
        // side-sit: the descendSide hand goes to the floor outside that foot, a little behind it
        const fo = this.feet[a]! * STRIDE, lat = this.params.descendSitSideReach;
        const x = st[fo]! + sg * lx * lat - fx * this.params.descendSitSideBack, z = st[fo + 2]! + sg * lz * lat - fz * this.params.descendSitSideBack;
        this.rayO[0] = x; this.rayO[1] = st[c + 1]! + 0.3; this.rayO[2] = z;
        const y = ctx.world.raycast(this.rayO, this.rayD, 4, this.hit) ? this.hit.point[1] : this.groundY0;
        this.dcTarget[3 * a] = x; this.dcTarget[3 * a + 1] = y; this.dcTarget[3 * a + 2] = z;
        continue;
      }
      const x = sit ? st[pc]! - fx * this.params.descendSitHandBack + sg * lx * 0.22 : cp[0]! + fx * this.params.descendHandLead + sg * lx * 0.17;
      const z = sit ? st[pc + 2]! - fz * this.params.descendSitHandBack + sg * lz * 0.22 : cp[2]! + fz * this.params.descendHandLead + sg * lz * 0.17;
      this.rayO[0] = x; this.rayO[1] = st[c + 1]! + 0.3; this.rayO[2] = z;
      const y = ctx.world.raycast(this.rayO, this.rayD, 4, this.hit) ? this.hit.point[1] : this.groundY0;
      this.dcTarget[3 * a] = x; this.dcTarget[3 * a + 1] = y; this.dcTarget[3 * a + 2] = z;
    }
  }

  private descentReach(ctx: BehaviourContext): void {
    const st = ctx.sensors.states, p = this.params;
    this.setHandTargets(ctx);
    for (let a = 0; a < 2; a++) {
      if (this.capB[this.armJ[a]![1]!]! < 0.5 || this.armMask[a] === 0) { this.rOn[a] = 0; continue; }
      this.target[0] = this.dcTarget[3 * a]!; this.target[1] = this.dcTarget[3 * a + 1]!; this.target[2] = this.dcTarget[3 * a + 2]!;
      this.normal[0] = 0; this.normal[1] = -1; this.normal[2] = 0;
      const sv = this.solvers[a]!, q = this.rq[a]!, ref = this.rref[a]!;
      sv.setTarget(st, this.target, this.normal);
      ref.set(q);
      this.rw.fill(0.02);
      sv.solve(q, ref, this.rw, p.reachIterations);
      this.rOn[a] = 1;
    }
  }

  /** descendSide as a sign along the character's left (+1 left, −1 right, 0 none). */
  private sideSign(): number { const d = this.params.descendSide; return d === 'left' ? 1 : d === 'right' ? -1 : d === 'auto' ? this.autoSide : 0; }
  /** descendSide auto: resolved at the hands stage (+1 left, −1 right; 0 before) */
  private autoSide = 0;
  /** Arm yield (descendArmYield): yield level 0..1 of the yielding arm, its index (-1 none), per-arm low-passed load (N). */
  armYield = 0;
  private yieldArm = -1;
  private readonly yieldF = new Float64Array(2);
  /** Arm yield: which arm yields and how much (side-sit only; descendArmYield 0 = off, nothing computed). Allocation-free. */
  private armYieldUpdate(ctx: BehaviourContext, phase: number): void {
    const p = this.params, f = ctx.sensors.partForce, side = this.sideSign();
    this.yieldArm = -1; this.armYield = 0;
    if (!(p.descendArmYield > 0) || this.dc < 2 || side === 0 || p.descendRoute !== 'sit' || phase >= PHASE_REST) return;
    const k = Math.min(1, ctx.dt / 0.2);
    for (let a = 0; a < 2; a++) {
      const l = f ? f[this.hands[a]!]! + f[this.forearms[a]!]! : 0;
      this.yieldF[a] = this.yieldF[a]! + (l - this.yieldF[a]!) * k;
    }
    const a = this.dc === 3 && this.dcS3 > 0 && p.descendForearm > 0 ? this.lieA : side > 0 ? 0 : 1;
    this.yieldArm = a;
    this.armYield = p.descendArmYield * Math.min(1, this.yieldF[a]! / p.descendHandWeightN);
  }
  private readonly fbPose: Float32Array;
  private readonly fb3 = new Float64Array(3);
  /** pose[j] = pose[j] * F, F the hip (flexion, ab/adduction) or ankle (dorsiflexion) feedback rotation. Allocation-free. */
  private applyDescentFeedback(j: number, pose: Float32Array | Float64Array | number[]): void {
    const hip = j === this.hipJ[0] || j === this.hipJ[1], ank = j === this.ankleJ[0] || j === this.ankleJ[1];
    if (!hip && !ank) return;
    const v = this.fb3;
    v[0] = (hip ? this.fbHip : this.fbAnk) * DEG;
    v[1] = hip ? (j === this.hipJ[0] ? this.fbAbd : -this.fbAbd) * DEG : 0;
    v[2] = 0;
    if (v[0] === 0 && v[1] === 0) return;
    writeJointDofs(this.rig, this.fbPose, j, v, false);
    const o = 4 * j, F = this.fbPose;
    const ax = pose[o]!, ay = pose[o + 1]!, az = pose[o + 2]!, aw = pose[o + 3]!;
    const bx = F[o]!, by = F[o + 1]!, bz = F[o + 2]!, bw = F[o + 3]!;
    pose[o] = aw * bx + ax * bw + ay * bz - az * by;
    pose[o + 1] = aw * by - ax * bz + ay * bw + az * bx;
    pose[o + 2] = aw * bz + ax * by - ay * bx + az * bw;
    pose[o + 3] = aw * bw - ax * bx - ay * by - az * bz;
  }

  private readonly cur = new Float64Array(4);
  /** Capability 0..1 of joint j: its limb's cap (0 when the limb is flagged injured), 1 for the spine and neck. Per joint so a
   * per-joint capability (joints below a wound limp, above still working) can replace the per-limb params without an API break. */
  jointCap(j: number): number {
    const p = this.params, reg = this.region[j], sd = this.side[j];
    let v = 1;
    if (reg === R_ARM) v = sd === 0 ? (p.injuredArmL ? 0 : p.capArmL) : (p.injuredArmR ? 0 : p.capArmR);
    else if (reg === R_LEG) v = sd === 0 ? (p.injuredLegL ? 0 : p.capLegL) : (p.injuredLegR ? 0 : p.capLegR);
    const jc = this.jointCapOverride[j]!;
    if (jc >= 0) v = Math.min(v, jc);
    return Math.min(1, Math.max(0, v));
  }
  /** jointCap of every joint, filled once per step (fillCaps) and read in the hot code (a double returned from a call V8
   * does not inline is boxed). Params and joint caps only change between steps. */
  private readonly capB: Float64Array;
  private fillCaps(): void {
    const p = this.params, cb = this.capB;
    for (let j = 0; j < this.J; j++) {
      const reg = this.region[j], sd = this.side[j];
      let v = 1;
      if (reg === R_ARM) v = sd === 0 ? (p.injuredArmL ? 0 : p.capArmL) : (p.injuredArmR ? 0 : p.capArmR);
      else if (reg === R_LEG) v = sd === 0 ? (p.injuredLegL ? 0 : p.capLegL) : (p.injuredLegR ? 0 : p.capLegR);
      const jc = this.jointCapOverride[j]!;
      if (jc >= 0) v = Math.min(v, jc);
      cb[j] = Math.min(1, Math.max(0, v));
    }
  }
  /** Per-joint capability set by the host (-1 = not set). */
  readonly jointCapOverride: Float32Array;
  /** Host: capability of one joint (0 limp .. 1 full; negative clears it). The effective value is min(limb cap, joint cap). */
  setJointCapability(joint: number, cap: number): void { this.jointCapOverride[joint] = cap < 0 ? -1 : Math.min(1, cap); }

  private readonly saved = new Float64Array(16);
  /** Save the table pose of the 4 arm joints (before the IK overwrites them). */
  private tablePose(js: Int32Array, pose: ArrayLike<number>): void {
    for (let i = 0; i < 4; i++) for (let k = 0; k < 4; k++) this.saved[4 * i + k] = pose[4 * js[i]! + k]!;
  }
  /** u of nlerpBack (passed through a typed array: a double argument to a call V8 does not inline is boxed). */
  private readonly nlU = new Float64Array(1);
  /** pose[joint] = normalize(lerp(pose, saved, u)) for the 4 arm joints (sign-aligned), u = nlU[0]. */
  private nlerpBack(js: Int32Array, pose: Float32Array | Float64Array | number[]): void {
    const u = this.nlU[0]!;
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
    // minimum-jerk blends written out (minJerk's arithmetic): a double passed to or returned from a call V8 does not
    // inline is boxed, and write() is too large for every call in it to be inlined
    let ramp = 1;
    if (rampTime > 0) { const x = ctx.elapsed / rampTime, q = x <= 0 ? 0 : x >= 1 ? 1 : x; ramp = q * q * q * (10 - 15 * q + 6 * q * q); }
    const str = Math.min(1, Math.max(0, p.strength));
    let rBody = 0, rNeck = 0;
    if (phase >= PHASE_SETTLE) {
      const x = this.S[3]!, q = x <= 0 ? 0 : x >= 1 ? 1 : x; rBody = q * q * q * (10 - 15 * q + 6 * q * q);
      const y = this.S[11]!, r = y <= 0 ? 0 : y >= 1 ? 1 : y; rNeck = r * r * r * (10 - 15 * r + 6 * r * r);
    }
    // rest hold blend (the same for every joint)
    let uHold = 1;
    if (phase === PHASE_REST && p.holdBlend > 0) { const x = (ctx.elapsed - this.holdT0) / p.holdBlend, q = x <= 0 ? 0 : x >= 1 ? 1 : x; uHold = q * q * q * (10 - 15 * q + 6 * q * q); }
    // rest ease blend: hold → ease target over restEaseTime (state 1), over holdBlend (state 2: ease target → re-measured hold)
    let uE = 0;
    if (phase === PHASE_REST && this.easeSt > 0) {
      const T = this.easeSt === 1 ? p.restEaseTime : p.holdBlend;
      const x = T > 0 ? (ctx.elapsed - this.easeT0) / T : 1, q = x <= 0 ? 0 : x >= 1 ? 1 : x; uE = q * q * q * (10 - 15 * q + 6 * q * q);
    }
    const relaxed = phase >= PHASE_SETTLE && this.relaxCls >= 0;
    const rest = phase >= PHASE_SETTLE ? (relaxed ? this.vt : this.rest[this.S[6]!]!) : this.rest[0]!;
    const impact = phase >= PHASE_IMPACT;
    const descending = (p.start === 'descend' && !impact) || this.dc > 0;
    // descendSide on the open-loop descent: a hip ab/adduction lean toward that side (weight onto that leg)
    const sideLean = !(this.dc > 0) && descending && this.sideSign() !== 0;
    if (sideLean) { this.fbHip = 0; this.fbAnk = 0; this.fbAbd = this.sideSign() * p.descendSideAbd * ramp; }
    const staged = this.dc > 0;
    let u2 = 0, u3 = 0, u1 = 1, uF = 0;
    if (staged) {
      let x = this.dcS2, q = x <= 0 ? 0 : x >= 1 ? 1 : x; u2 = q * q * q * (10 - 15 * q + 6 * q * q);
      x = this.dcS3; q = x <= 0 ? 0 : x >= 1 ? 1 : x; u3 = q * q * q * (10 - 15 * q + 6 * q * q);
      x = this.dcS1; q = x <= 0 ? 0 : x >= 1 ? 1 : x; u1 = q * q * q * (10 - 15 * q + 6 * q * q);
      if (p.descendRoute === 'sit' && this.sideSign() !== 0) { x = this.dcFa; q = x <= 0 ? 0 : x >= 1 ? 1 : x; uF = p.descendForearm * (q * q * q * (10 - 15 * q + 6 * q * q)); }
    }
    const headRot = this.S[9]!;
    // a sideways fall (the class weights are frozen at the impact): its arms let go from the roll on (rollArmTone)
    // (rollArmLower: only the lower arm, the one on the side fallen onto, lets go)
    const sideFall = w[2]! + w[3]! > 0.5, lowerSide = w[2]! >= w[3]! ? 0 : 1;
    for (let j = 0; j < J; j++) {
      const n = this.dofCount[j]!;
      if (n === 0) continue;
      const r = this.region[j] === R_NECK ? rNeck : rBody;
      for (let d = 0; d < 3; d++) {
        let v = 0;
        if (d < n) {
          if (staged) {
            const sitR = p.descendRoute === 'sit';
            const sd = sitR ? this.sideSign() : 0;
            v = (1 - u2) * this.crouchT[3 * j + d]! + u2 * (sitR ? (sd > 0 ? this.sitSideT[0]! : sd < 0 ? this.sitSideT[1]! : this.sitT) : this.reachT)[3 * j + d]!;
            if (uF > 0) v = (1 - uF) * v + uF * this.faSideT[sd > 0 ? 0 : 1]![3 * j + d]!;
            v = (1 - u3) * v + u3 * (sitR ? (sd !== 0 && uF > 0 ? this.faLieT[this.lieA]! : sd > 0 ? this.rest[2]! : sd < 0 ? this.rest[3]! : this.lieT) : this.quadT)[3 * j + d]!;
          } else for (let k = 0; k < NCLS; k++) v += w[k]! * this.cls[k]![3 * j + d]!;
          v = (1 - r) * v + r * rest[3 * j + d]!;
        }
        tmp[d] = v;
      }
      // forward: the head is also turned to one side (face away from the ground)
      if (this.region[j] === R_NECK && n === 3) tmp[2] = tmp[2]! + (1 - r) * w[0]! * headRot * 20 * DEG;
      writeJointDofs(this.rig, out.pose, j, tmp, true);
      if (relaxed && r > 0) {
        // relaxed rest: the variant only part of the way: toward the measured (eased) pose by r·(1 - share)
        const o = 4 * j, M = this.m0, u = r * (1 - this.aJ[j]!);
        const d = out.pose[o]! * M[o]! + out.pose[o + 1]! * M[o + 1]! + out.pose[o + 2]! * M[o + 2]! + out.pose[o + 3]! * M[o + 3]!;
        const sg = d < 0 ? -1 : 1;
        let x = out.pose[o]! + (sg * M[o]! - out.pose[o]!) * u, y = out.pose[o + 1]! + (sg * M[o + 1]! - out.pose[o + 1]!) * u;
        let z = out.pose[o + 2]! + (sg * M[o + 2]! - out.pose[o + 2]!) * u, w4 = out.pose[o + 3]! + (sg * M[o + 3]! - out.pose[o + 3]!) * u;
        const l = Math.sqrt(x * x + y * y + z * z + w4 * w4) || 1;
        x /= l; y /= l; z /= l; w4 /= l;
        out.pose[o] = x; out.pose[o + 1] = y; out.pose[o + 2] = z; out.pose[o + 3] = w4;
      }
      if (phase === PHASE_REST) {
        // rest hold: from the settle target to the measured pose over holdBlend (an instant switch unloads the PD error the
        // limbs were resting against and sets them moving again: ~0.15 m/s for 0.2 s, push100 v10 notes)
        const o = 4 * j, H = this.hold;
        const u = uHold;
        let h0 = H[o]!, h1 = H[o + 1]!, h2 = H[o + 2]!, h3 = H[o + 3]!;
        if (uE > 0) {
          // the hold eased toward easeP (normalised blend on the near hemisphere)
          const E = this.easeP;
          const de = h0 * E[o]! + h1 * E[o + 1]! + h2 * E[o + 2]! + h3 * E[o + 3]!, se = de < 0 ? -1 : 1;
          h0 += (se * E[o]! - h0) * uE; h1 += (se * E[o + 1]! - h1) * uE; h2 += (se * E[o + 2]! - h2) * uE; h3 += (se * E[o + 3]! - h3) * uE;
          const lh = Math.sqrt(h0 * h0 + h1 * h1 + h2 * h2 + h3 * h3) || 1;
          h0 /= lh; h1 /= lh; h2 /= lh; h3 /= lh;
        }
        const d = out.pose[o]! * h0 + out.pose[o + 1]! * h1 + out.pose[o + 2]! * h2 + out.pose[o + 3]! * h3;
        const sg = d < 0 ? -1 : 1;
        let x = out.pose[o]! + (sg * h0 - out.pose[o]!) * u, y = out.pose[o + 1]! + (sg * h1 - out.pose[o + 1]!) * u;
        let z = out.pose[o + 2]! + (sg * h2 - out.pose[o + 2]!) * u, w4 = out.pose[o + 3]! + (sg * h3 - out.pose[o + 3]!) * u;
        const l = Math.sqrt(x * x + y * y + z * z + w4 * w4) || 1;
        x /= l; y /= l; z /= l; w4 /= l;
        out.pose[o] = x; out.pose[o + 1] = y; out.pose[o + 2] = z; out.pose[o + 3] = w4;
        const ua = this.armOf[j]!;
        if (ua >= 0 && this.unSt[ua] === 1) this.unloadPose(ctx, j, ua, rest, out.pose);
      } else {
        // descend: from the measured start pose (the balance's half squat) toward the table pose, at full pose weight (the
        // stack's own rest pose below is standing: blending against it by weight lifted the body ~0.3 m at the hand-over)
        const rr = staged ? u1 : ramp;
        if (rr < 1) {
          const o = 4 * j, SP = this.startPose;
          const d = out.pose[o]! * SP[o]! + out.pose[o + 1]! * SP[o + 1]! + out.pose[o + 2]! * SP[o + 2]! + out.pose[o + 3]! * SP[o + 3]!;
          const sg = d < 0 ? -1 : 1;
          let x = sg * SP[o]! + (out.pose[o]! - sg * SP[o]!) * rr, y = sg * SP[o + 1]! + (out.pose[o + 1]! - sg * SP[o + 1]!) * rr;
          let z = sg * SP[o + 2]! + (out.pose[o + 2]! - sg * SP[o + 2]!) * rr, w4 = sg * SP[o + 3]! + (out.pose[o + 3]! - sg * SP[o + 3]!) * rr;
          const l = Math.sqrt(x * x + y * y + z * z + w4 * w4) || 1;
          x /= l; y /= l; z /= l; w4 /= l;
          out.pose[o] = x; out.pose[o + 1] = y; out.pose[o + 2] = z; out.pose[o + 3] = w4;
        }
        // descent balance feedback: added AFTER the start-pose blend (before, at stage progress 0 the blend returned the
        // measured start pose exactly and the feedback had no effect)
        if (staged || sideLean) this.applyDescentFeedback(j, out.pose);
        // rest unload of a propped arm already in SETTLE (the prop found once the settle blend is done)
        const ua = this.armOf[j]!;
        if (phase === PHASE_SETTLE && ua >= 0 && this.unSt[ua] === 1) this.unloadPose(ctx, j, ua, rest, out.pose);
      }
      const reg = this.region[j]!;
      const sd = this.side[j]!;
      const cap = this.capB[j]!;
      // impaired joint or reduced consciousness: the target is pulled toward the joint's measured pose by (1 - capability ·
      // consciousness): at 0 the spring has no error left (no active torque in any direction, only damping): the joint folds
      // or trails, never straightens. (Scaling the pose WEIGHT instead blends in the layers below, i.e. the stack's standing
      // rest pose: a semi-conscious descent stood up first, pelvis 0.83 -> 0.89 m.)
      const keep = cap * c;
      if (keep < 1) {
        const o = 4 * j, M = this.cur;
        measureJoint(this.rig, ctx.sensors.states, j, M, 0);
        const d = out.pose[o]! * M[0]! + out.pose[o + 1]! * M[1]! + out.pose[o + 2]! * M[2]! + out.pose[o + 3]! * M[3]!;
        const sg = d < 0 ? -1 : 1, u = 1 - keep;
        let x = out.pose[o]! + (sg * M[0]! - out.pose[o]!) * u, y = out.pose[o + 1]! + (sg * M[1]! - out.pose[o + 1]!) * u;
        let z = out.pose[o + 2]! + (sg * M[2]! - out.pose[o + 2]!) * u, w4 = out.pose[o + 3]! + (sg * M[3]! - out.pose[o + 3]!) * u;
        const l = Math.sqrt(x * x + y * y + z * z + w4 * w4) || 1;
        x /= l; y /= l; z /= l; w4 /= l;
        out.pose[o] = x; out.pose[o + 1] = y; out.pose[o + 2] = z; out.pose[o + 3] = w4;
      }
      let tone: number, zeta: number;
      if (reg === R_ARM && staged) {
        tone = p.braceTone; zeta = 1.5;
        // arm yield: the planted arm's shoulder and elbow give under its load (low tone, overdamped: folds at a bounded rate)
        const ya = this.yieldArm;
        if (ya >= 0 && this.armYield > 0 && (j === this.armJ[ya]![1] || j === this.armJ[ya]![2])) {
          tone += (p.descendArmYieldTone - tone) * this.armYield;
          zeta += (p.descendArmYieldDamping - zeta) * this.armYield;
        }
      }
      else if (reg === R_ARM) {
        // timed brace: braceTone until this hand touches (at most 0.4 s past the first impact), then impactBraceTone for
        // impactBraceTime, then down to yieldTone over yieldRamp (strong first, then the elbows give and absorb)
        // (no NaN constant merged into h0 and no Number.isNaN call: both box the double)
        const h0 = sd >= 0 ? this.handT0[sd]! : 0;
        const t = ctx.elapsed;
        if (sd >= 0 && h0 === h0) {
          const u = (t - h0 - p.impactBraceTime) / Math.max(1e-3, p.yieldRamp);
          tone = u <= 0 ? p.impactBraceTone : u >= 1 ? p.yieldTone : p.impactBraceTone + (p.yieldTone - p.impactBraceTone) * u;
          zeta = u <= 0 ? 1.2 : p.yieldDamping;
        } else if (impact && t - this.S[1]! > 0.4) { tone = p.yieldTone; zeta = p.yieldDamping; }
        else { tone = p.braceTone; zeta = 1.2; }
        // the impact is taken: from the roll on the arms let go (rollArmTone, over rollArmTime): a brace still held after the
        // landing levers the body over (a side fall rolled onto the back on its braced lower arm)
        if (phase >= PHASE_ROLL && tone > p.rollArmTone && sideFall && (!p.rollArmLower || sd === lowerSide)) {
          const x = phase === PHASE_ROLL ? (t - this.S[2]!) / Math.max(1e-3, p.rollArmTime) : 1, q = x <= 0 ? 0 : x >= 1 ? 1 : x;
          tone += (p.rollArmTone - tone) * q;
        }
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
      // rest ease: the joints eased off a limit get restEaseTone from the ease on (a limb left strained under load would fold
      // back at restTone)
      if (this.easeSt > 0 && phase === PHASE_REST && this.easeJ[j] === 1 && p.restEaseTone > tone) tone = p.restEaseTone;
      // rest unload: a propped arm's elbow gives way (unloadYieldTone, overdamped); a jammed arm moves out at restEaseTone
      if (phase >= PHASE_SETTLE && this.armOf[j]! >= 0 && this.unSt[this.armOf[j]!] === 1) {
        const ua = this.armOf[j]!;
        if (this.unKind[ua] === 1 && j === this.armJ[ua]![2]) { tone = p.unloadYieldTone; zeta = p.yieldDamping; }
        else tone = Math.max(tone, p.unloadArmTone);
      }
      const passive = p.passiveTone;
      // consciousness and strength both scale the active part of the tone; at consciousness 0 nothing is stiffened (a loose
      // neck from a knockout stays loose)
      // an impaired joint keeps (1 - cap)·impairedTone around its measured pose: no spring error, so this only resists motion
      // in either direction (muscle viscosity: the limb trails instead of whipping), it never drives the joint anywhere
      out.tone[j] = passive + cap * c * str * (tone - passive) + (1 - cap) * c * p.impairedTone;
      out.toneWeight[j] = 1;
      out.dampingRatio[j] = zeta + (p.impairedDamping - zeta) * (1 - cap);
      // full pose weight from the first step: the pose itself is blended from the measured start pose (no snap toward the
      // layers below, e.g. the stack's standing rest pose straightening a buckled knee)
      out.poseWeight[j] = 1;
    }
    // reach to contact: the IK arm pose replaces the table arm pose (weight reach), faded out with the settle blend
    if (p.reach > 0 && phase < PHASE_REST) {
      // weight: reach × forward-class share (frozen at impact with the class weights) × (1 - settle blend)
      const k = staged ? this.armK * (1 - rBody) : p.reach * Math.min(1, Math.max(this.dropK, w[0]! + (p.start === 'descend' ? 0 : w[4]!)) / 0.6) * (1 - rBody);
      if (k > 0) {
        for (let a = 0; a < 2; a++) {
          if (this.rOn[a] !== 1) continue;
          // forearm lowering, lying down: the planted arm yields from the IK (hand held, arm straight) to the table arm
          // (elbow bent: forearm then elbow onto the floor) over the first part of the lie
          const ka = uF > 0 && a === this.lieA ? k * Math.max(0, 1 - p.descendForearmYield * u3) : k;
          if (ka <= 0) continue;
          const sv = this.solvers[a]!, js = this.armJ[a]!;
          // write the IK pose into the frame, then nlerp each joint back toward the table pose by (1 - k)
          this.tablePose(js, out.pose);
          sv.writePose(this.rq[a]!, out.pose);
          if (ka < 1) { this.nlU[0] = 1 - ka; this.nlerpBack(js, out.pose); }
        }
      }
    }
    // arm yield set: the yielding shoulder and elbow targets follow their measured pose by descendArmYieldSet × yield (the
    // arm does not spring back toward the IK's near-straight elbow: it folds until the forearm meets the floor)
    const ya = this.yieldArm, us = p.descendArmYieldSet * this.armYield * (1 - rBody);
    if (ya >= 0 && us > 0 && phase < PHASE_REST) {
      for (let i = 1; i <= 2; i++) {
        const j = this.armJ[ya]![i]!, o = 4 * j, M = this.cur;
        measureJoint(this.rig, ctx.sensors.states, j, M, 0);
        const d = out.pose[o]! * M[0]! + out.pose[o + 1]! * M[1]! + out.pose[o + 2]! * M[2]! + out.pose[o + 3]! * M[3]!;
        const sg = d < 0 ? -1 : 1;
        let x = out.pose[o]! + (sg * M[0]! - out.pose[o]!) * us, y = out.pose[o + 1]! + (sg * M[1]! - out.pose[o + 1]!) * us;
        let z = out.pose[o + 2]! + (sg * M[2]! - out.pose[o + 2]!) * us, w4 = out.pose[o + 3]! + (sg * M[3]! - out.pose[o + 3]!) * us;
        const l = Math.sqrt(x * x + y * y + z * z + w4 * w4) || 1;
        x /= l; y /= l; z /= l; w4 /= l;
        out.pose[o] = x; out.pose[o + 1] = y; out.pose[o + 2] = z; out.pose[o + 3] = w4;
      }
    }
    if (p.koRelease && !(c > 0)) this.writeKnockout(ctx);
  }

  /**
   * koRelease at consciousness 0: every joint at passiveTone; at passiveTone 0 (motors off) also a constant command: the pose
   * measured at the knockout as the target and a fixed damping ratio. The target followed the measured pose before (no spring
   * error), which changes every step: each change re-activates the joint constraints, so the limp body never fell asleep and
   * its light parts (feet, hands) kept chattering on the ground. With the motors off the target exerts nothing. With passive
   * tone left on, the target is the measured pose of every joint (no drive in any direction).
   */
  /**
   * Rest unload (restUnload, on by default): a resting body must not stay loaded on a locked or folded arm. Per arm with capability, from the end
   * of the settle blend (a propped arm) or of the hold blend (alongside the rest ease): hand + forearm contact load >= unloadLoad for 0.3 s (propped) / 0.5 s with the elbow straight (<= unloadLockDeg: propped) or
   * folded (>= unloadFoldDeg) or the elbow or wrist within 1 deg of a limit (under the body) starts the unload, once per arm. Propped: the arm lets go
   * of the prop (its joints to the lying rest pose's arm at unloadYieldTone, overdamped): the trunk lowers. Jammed: the arm moves to
   * the lying rest pose's arm over unloadTime while an upward assist on the upper trunk (unloadLift x the arm load at the
   * start, at most 250 N; ramps over the first and last quarter) lifts the chest off it (unloadUnder only: measured
   * mixed, see its doc); after it only a propped arm is unloaded (the straightened arm left as a strut). After unloadTime the measured pose is held again.
   */
  private unloadUpdate(ctx: BehaviourContext, t: number, dt: number, phase: number): void {
    const p = this.params, s = ctx.sensors, f = s.partForce;
    if (!f) return;
    if (phase === PHASE_REST && t - this.holdT0 < p.holdBlend) return;
    let scanned = false;
    for (let a = 0; a < 2; a++) {
      const st = this.unSt[a]!;
      if (st === 2) continue;
      const load = f[this.hands[a]!]! + f[this.forearms[a]!]!;
      if (st === 1) {
        const u = (t - this.unT0[a]!) / p.unloadTime;
        if (this.unKind[a] === 2 && u < 1) {
          const k = Math.min(250, p.unloadLift * this.unLoad[a]!) * Math.min(1, 4 * u, 4 * (1 - u));
          this.unF[0] = 0; this.unF[1] = k; this.unF[2] = 0;
          ctx.out.assists.addForce(this.spU, this.unF);
        }
        if (u >= 1) {
          this.unSt[a] = this.unKind[a] === 2 && this.unPropOnly[a] === 0 ? 0 : 2;
          if (this.unKind[a] === 2) this.unPropOnly[a] = 1;
          this.unCnt[a] = 0;
          ctx.emit('restUnload', { arm: a === 0 ? 'left' : 'right', phase: 'done' });
          // hold what you have again (the ease blend at 1 holds easeP); in SETTLE the REST entry measures the hold
          if (phase !== PHASE_REST) continue;
          measurePose(this.rig, s.states, this.hold);
          this.easeP.set(this.hold);
          this.easeSt = 2; this.easeT0 = t - p.holdBlend;
          this.holdT0 = Math.min(this.holdT0, t - p.holdBlend);
        }
        continue;
      }
      const ej = this.armJ[a]![2]!, wj = this.armJ[a]![3]!;
      if (this.capB[ej]! < 0.5 || load < p.unloadLoad) { this.unCnt[a] = 0; continue; }
      if (!scanned) { measurePose(this.rig, s.states, this.unP); easePose(this.rig, this.easeMode, DEG, this.unP, this.unE, this.unM); scanned = true; }
      const o = 4 * ej, P = this.unP;
      const flex = 2 * Math.atan2(Math.sqrt(P[o]! * P[o]! + P[o + 1]! * P[o + 1]! + P[o + 2]! * P[o + 2]!), Math.abs(P[o + 3]!));
      const kind = flex <= p.unloadLockDeg * DEG ? 1 : flex >= p.unloadFoldDeg * DEG || this.unM[ej] === 1 || this.unM[wj] === 1 ? 2 : 0;
      if (kind === 0 || (kind === 2 && (!p.unloadUnder || this.unPropOnly[a] === 1 || phase !== PHASE_REST))) { this.unCnt[a] = 0; continue; }
      this.unCnt[a] = this.unCnt[a]! + dt;
      if (this.unCnt[a]! >= (kind === 1 ? 0.3 : 0.5)) {
        this.unSt[a] = 1; this.unKind[a] = kind; this.unT0[a] = t; this.unLoad[a] = load;
        ctx.emit('restUnload', { arm: a === 0 ? 'left' : 'right', phase: 'start', kind: kind === 1 ? 'propped' : 'jammed', load });
      }
    }
  }

  /** Rest unload target for joint j of arm a (after the rest hold): the arm's joints go to the lying rest pose's (min-jerk
   *  over unloadTime). */
  private unloadPose(ctx: BehaviourContext, j: number, a: number, rest: Float64Array, pose: Float32Array): void {
    const p = this.params, o = 4 * j, E = this.unE, tmp = this.unTmp;
    const x = (ctx.elapsed - this.unT0[a]!) / p.unloadTime, q = x <= 0 ? 0 : x >= 1 ? 1 : x, u = q * q * q * (10 - 15 * q + 6 * q * q);
    if (this.unKind[a] === 1 && j === this.armJ[a]![2]) { tmp[0] = 90 * DEG; tmp[1] = 0; tmp[2] = 0; }
    else if (this.unKind[a] === 1) { tmp[0] = rest[3 * j]!; tmp[1] = rest[3 * j + 1]!; tmp[2] = rest[3 * j + 2]!; }
    // under the body: the arm straightens down along the trunk (out from under the chest, not up beside the head)
    else if (j === this.armJ[a]![1]) { tmp[0] = 0; tmp[1] = 15 * DEG; tmp[2] = 0; }
    else if (j === this.armJ[a]![2]) { tmp[0] = 10 * DEG; tmp[1] = 0; tmp[2] = 0; }
    else { tmp[0] = 0; tmp[1] = 0; tmp[2] = 0; }
    // the target joint rotation into the scratch pose (free in write(): the scan uses it in update())
    writeJointDofs(this.rig, E, j, tmp, true);
    const d = pose[o]! * E[o]! + pose[o + 1]! * E[o + 1]! + pose[o + 2]! * E[o + 2]! + pose[o + 3]! * E[o + 3]!, sg = d < 0 ? -1 : 1;
    let x0 = pose[o]! + (sg * E[o]! - pose[o]!) * u, x1 = pose[o + 1]! + (sg * E[o + 1]! - pose[o + 1]!) * u;
    let x2 = pose[o + 2]! + (sg * E[o + 2]! - pose[o + 2]!) * u, x3 = pose[o + 3]! + (sg * E[o + 3]! - pose[o + 3]!) * u;
    const l = Math.sqrt(x0 * x0 + x1 * x1 + x2 * x2 + x3 * x3) || 1;
    x0 /= l; x1 /= l; x2 /= l; x3 /= l;
    pose[o] = x0; pose[o + 1] = x1; pose[o + 2] = x2; pose[o + 3] = x3;
  }

  private writeKnockout(ctx: BehaviourContext): void {
    const out = ctx.out, p = this.params, J = this.J;
    if (this.ko === 0) { this.ko = 1; measurePose(this.rig, ctx.sensors.states, this.koPose); }
    const still = p.passiveTone <= 0;
    for (let j = 0; j < J; j++) {
      out.tone[j] = p.passiveTone;
      out.toneWeight[j] = 1;
      out.poseWeight[j] = 1;
      if (still) {
        const o = 4 * j, K = this.koPose;
        out.pose[o] = K[o]!; out.pose[o + 1] = K[o + 1]!; out.pose[o + 2] = K[o + 2]!; out.pose[o + 3] = K[o + 3]!;
        out.dampingRatio[j] = 1;
      } else {
        // passive tone left on: no spring error anywhere (the hand IK and the arm-yield set wrote after the consciousness pull)
        const M = this.cur;
        measureJoint(this.rig, ctx.sensors.states, j, M, 0);
        const o = 4 * j;
        out.pose[o] = M[0]!; out.pose[o + 1] = M[1]!; out.pose[o + 2] = M[2]!; out.pose[o + 3] = M[3]!;
      }
    }
  }
}

/**
 * Measured joint deltas (the pose convention of ControlFrame.pose) from part states: D = Rp0 · qp⁻¹ · qc · Rc0⁻¹, with qp / qc
 * the parent's / child's world orientations and Rp0 / Rc0 their rest orientations. Allocation-free.
 */
export function measurePose(rig: RigInfo, st: ArrayLike<number>, out: Float32Array): void {
  // through a Float64Array scratch, so measureJoint only ever writes one array type (the same doubles are stored)
  for (let j = 0; j < rig.jointCount; j++) {
    measureJoint(rig, st, j, MP, 0);
    const o = 4 * j;
    out[o] = MP[0]!; out[o + 1] = MP[1]!; out[o + 2] = MP[2]!; out[o + 3] = MP[3]!;
  }
}
const MP = new Float64Array(4);

/** Per joint on split-spine rigs: -1 as is, -2 follower (identity), >= 0 the part to measure the leader to; null otherwise. */
const SPLIT_MEASURE = new WeakMap<RigInfo, Int32Array | null>();
function splitMeasure(rig: RigInfo): Int32Array | null {
  let v = SPLIT_MEASURE.get(rig);
  if (v === undefined) {
    const sp = spineSplitOf(rig.def);
    v = null;
    if (sp) {
      v = new Int32Array(rig.jointCount).fill(-1);
      for (const pr of sp.pairs) {
        const l = rig.jointIndex(pr.leader), f = rig.jointIndex(pr.follower);
        if (l < 0 || f < 0) continue;
        v[l] = rig.jointChild[f]!;
        v[f] = -2;
      }
    }
    SPLIT_MEASURE.set(rig, v);
  }
  return v;
}

/** measurePose for one joint, into out[o..o+3]. */
export function measureJoint(rig: RigInfo, st: ArrayLike<number>, j: number, out: Float32Array | Float64Array, o: number): void {
  const R = rig.partRestRotation;
  let c = rig.jointChild[j]!;
  const pp = rig.partParent[c]!;
  // split spine: a split pair is measured as the base's joint (the convention of ControlFrame.pose there, see muscles
  // splitSpine): the leader over the pair (its parent to the follower's child), the follower as identity
  const sm = splitMeasure(rig);
  if (sm !== null) {
    const m = sm[j]!;
    if (m === -2) { out[o] = 0; out[o + 1] = 0; out[o + 2] = 0; out[o + 3] = 1; return; }
    if (m >= 0) c = m;
  }
  {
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
    out[o] = dx; out[o + 1] = dy; out[o + 2] = dz; out[o + 3] = dw;
  }
}

export function createBodyFall(params: FallParams, rig: RigInfo): BodyFall {
  return new BodyFall(params, rig);
}
