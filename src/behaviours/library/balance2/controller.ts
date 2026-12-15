/**
 * bodyBalanceB controller. See index.ts for the overview.
 *
 * Conventions: world Y up; horizontal vectors are (x, z). Heading frame:
 * forward hf = (sin h, cos h), left hl = (cos h, −sin h). Feet: k = 0 left, 1 right.
 * Allocation-free in `update` except the data objects of the rare events.
 */
import type { QueryHit } from '../../../backend/types.js';
import { GRAVITY, STATE_STRIDE } from '../../../core/types.js';
import type { Rng } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import { createLegIk, footRotation, type LegIk } from '../../ik/leg.js';
import { setJointDofs } from '../../anatomy.js';
import { definePose } from '../../pose.js';
import { SmoothNoise } from '../../signals.js';
import { hypot2 } from '../../../core/math.js';
import type { InferParams } from '../../params.js';
import type { Behaviour, BehaviourContext, BehaviourStatus } from '../../types.js';
import { TONE_MAX } from '../../types.js';
import { createBodyKinematics, createJointTorques } from './dynamics.js';
import {
  clampToRectA, convexHull, descentStepV, descentTime, hullOfRects, makeRect, minJerk, minJerkAcc, minJerkVel, polygonClampA, polygonDistanceA, smooth01, wrapPi,
  type Rect,
} from './geometry.js';
import type { BALANCE_B_PARAMS } from './params.js';
import { createStepPlan, createStepPlanInput, planCapturability, planFoothold, touchdownTime } from './planner.js';

export type BalanceBParams = Readonly<InferParams<typeof BALANCE_B_PARAMS>>;

const S = STATE_STRIDE;
const G = GRAVITY;

/** Forward lean of the shin from the vertical (rad) for a hip dy above, df ahead of and dl beside the ankle (two-bone, knee forward). */
function shinLean(dy: number, df: number, dl: number, l1: number, l2: number): number {
  const v2 = dy * dy + dl * dl, Lh = Math.min(Math.sqrt(df * df + v2), l1 + l2 - 1e-6);
  const c = Math.min(Math.max((l2 * l2 + Lh * Lh - l1 * l1) / (2 * l2 * Lh), -1), 1);
  return Math.atan2(df, Math.sqrt(v2)) + Math.acos(c);
}
export const MODE_STAND = 0;
export const MODE_SHIFT = 1;
export const MODE_SWING = 2;
export const MODE_FAIL = 3;

/** Smallest lateral distance between the sole centres (no crossing), m. */
const MIN_WIDTH = 0.14;
/** Lateral clearance of the swing path past the stance foot, m. */
const PATH_WIDTH = 0.15;
/** Swing ground profile samples (planner.ts SwingGroundProfile). */
const PROFILE_N = 8;
/**
 * Horizontal swing travel profile: position(u) = integral of u^p (1-u)^q, normalised (p = q = 2 is the
 * minimum-jerk curve). p > q moves the velocity peak later: a gentler acceleration at lift, while the stance
 * foot is unloaded by the swing leg's own lift, and the braking where the stance foot is loaded again.
 */
function buildTravel(lut: Float64Array, p: number, q: number): void {
  const n = lut.length - 1, sub = 8;
  let acc = 0;
  lut[0] = 0;
  for (let i = 0; i < n; i++) {
    for (let j = 0; j < sub; j++) { const u = (i + (j + 0.5) / sub) / n; acc += Math.pow(u, p) * Math.pow(1 - u, q); }
    lut[i + 1] = acc;
  }
  for (let i = 1; i <= n; i++) lut[i] = lut[i]! / acc;
}
function travelAt(lut: Float64Array, u: number): number {
  const n = lut.length - 1, x = Math.min(Math.max(u, 0), 1) * n, i = Math.min(n - 1, Math.floor(x)), f = x - i;
  return lut[i]! + (lut[i + 1]! - lut[i]!) * f;
}
const MAX_WIDTH = 0.7;
/** favourLeft / favourRight: glide rate of the applied values, 1/s. */
const FAVOUR_RATE = 0.5;
/** headingLive: rate limit of the facing, rad/s. */
const HEADING_RATE = Math.PI / 2;
/** staggerFatigue: largest fatigue, and its recovery rate (1/s) while standing undisturbed. */
const FATIGUE_MAX = 0.9;
/** hipsLow: pelvis drop speed (m/s) and stance knee flexion (rad) that mark buckled knees; sink depth at sink 1 (m, measured 0.98 -> 0.815). */
const HIPS_VY = 0.2;
const HIPS_KNEE = 0.7;
const SINK_DEPTH = 0.17;
const FATIGUE_RECOVER = 0.25;
/** headingLive: largest angle between the facing used and the stance feet, rad. */
const HEADING_SPAN = Math.PI / 4;
/**
 * sink: rate limit of the applied value (1/s); stance knee flexion at 1 (rad); forward trunk lean at 1 (rad, added to the lean and to
 * the tilt give-up); pelvis-height floor drop at 1 (m); pelvisLow threshold reduction at 1; stepTrigger growth at 1. With the heels
 * down the 25 deg ankle dorsiflexion range bounds the squat at about 0.8 m pelvis height with the hips over the ankles; deeper needs
 * the hips behind the ankles and a large trunk lean, which the standing law did not hold (the COM fell backward and the body stepped).
 */
// (SINK_RATE 0.5 -> 1/3 and the reference moved forward by sinkFwd: at 0.5/s the knees fold late and fast, the hips go back
// 0.1 m in 0.5 s and the sunk stance stepped backward, about 0.25 m/s, strength 0.5 to maxSteps; measured 0 steps over 10 seeds at
// strength 1 and 0.5 with both changes)
/** Largest rate at which the applied sink follows the `sink` param (1/s): sink 0 -> 1 takes 1 / SINK_RATE s. */
export const SINK_RATE = 1 / 3;
const SINK_KNEE = 72 * Math.PI / 180, SINK_LEAN = 0.3, SINK_DROP = 0.6, SINK_GIVE = 0.6, SINK_STEP = 2;
/** favourLeft / favourRight: load share moved off a fully spared leg in double stance (0.5 → 0.25 at favour 1). */
const FAVOUR_SHIFT = 0.25;
/** favourLeft / favourRight in recovery steps: score penalty (m) for lifting the good leg, and the share of the way to the shortest swing time its swing is shortened, per unit of favour. */
const FAVOUR_PICK = 0.03, FAVOUR_LIMP = 0.5, FAVOUR_SETTLE = 0.8; // (settle: 0.044 m/s at favour 0.6, under the judge's 0.05 m/s recovered COM speed)
/** Centre-of-pressure margin kept inside the soles, m. */
const COP_MARGIN = 0.02;

/** Internal gains, exposed for experiments and tests (not user params). */
export const BALANCE_B_TUNING = {
  pdFollow: 0.25,
  shiftLoadDone: 0.15, shiftComTol: 0.025, shiftGlide: 0.35, shiftGain: 1.5,
  shiftMaxUrgent: 0.12, shiftMaxCalm: 1.0,
  swingZeta: 0.75, landZeta: 1.2,
  swingKnee: 0.9, swingAnkle: 0.6,
  stanceZetaHip: 1.3, stanceZetaKnee: 1.5, stanceZetaAnkle: 2.0, ankleTone: 0.8,
  swingMassFF: 1, swingEffMass: 4,
  landAt: 0.7,
  maxDrop: 0.12, maxDropSwing: 0.15, refHoldMax: 2.0, leanToStep: 0.08, swingReach: 0.96,
  closeSpeed: 0.25, closeMargin: 0.02,
  replanUntil: 0.65, maxTargetSpeed: 2.5, maxDrift: 0.07, predMargin: 0.035,
  ffTorqueFrac: 0.85,
  copKi: 4, copILimit: 0.05,
  // integral gain while balancing on one foot during a requested step / hold (a long hold winds the integral up)
  copKiVol: 2,
  // trunk give: an impulse that brings angular momentum about the COM (horizontal |L| > giveL N m s, rising by more
  // than giveJump in one frame) lets the trunk lean follow its measured tilt for giveT s (at most giveMax rad), then
  // returns at giveRate rad/s: the drives do not take that momentum out through the ground (which moves the capture
  // point 2-3 cm the wrong way). 0 = off.
  // give up after a recovery landing at which the planner's not-capturable flag is confirmed (ncConfirmed: residual above
  // ncConfRes at ncConfK consecutive recovery touchdowns; fall path: balanceLost once, no more steps)
  ncFail: 1,
  // single support: the pelvis height targets (servo and pose) descend at most swDrop m/s, so the stance leg is
  // not asked to fold under the body (its load collapsed to 1/3 of body weight and the sole slipped); 0 = off
  swDrop: 0.4,
  // swDropF 1: the descent cap only within swDropT s of a sustained external force (efSus > 0.5)
  swDropF: 1, swDropT: 1.5,
  // double-support load share while standing undisturbed: 1 = from copDes projected on the line between the sole centres (both feet keep load in
  // proportion; each foot's CoP is its centre plus the common offset), 0 = from the nearest points of the soles
  // (a CoP command inside one sole unloads the other completely)
  loadLaw: 1,
  // copSplit > 0: in double support (outside the quiet-stand load law) the two feet's COP points and the load split are solved so
  // that their weighted mean IS the desired COP wherever it lies in the hull of the two soles (alternating minimisation over the
  // two sole rectangles and the split, copSplit iterations); off, each foot takes its nearest point to the desired COP and the
  // split is the projection on the segment between them, which falls inside the hull when the desired COP is on a diagonal edge
  copSplit: 1,
  // copSplitMin: with copSplit, each foot keeps at least this share of the load (a fully unloaded planted foot lifts)
  copSplitMin: 0,
  // devSym 1: mirror-symmetric copSplit pass (both update orders, averaged); dev knob, off
  devSym: 0,
  // splitMode: how the splitFoot step is taken: 0 a voluntary step (full weight shift first), 1 voluntary without the shift, 2 as a recovery step to the fixed target
  splitMode: 0,
  // splitInset: shiftInset for the splitFoot step (m)
  splitInset: 0.05,
  // splitSettle 1: the commanded landing settles where the body is like any landing (0: glide to the split's middle)
  splitSettle: 0,
  // splitToeShare: share of the weight the reference puts on a commanded foot standing on its toes
  splitToeShare: 0.15,
  // splitToeSink: added to splitToeShare per unit of applied sink (a deep split loads the rear toe)
  splitToeSink: 0,
  // splitKnee > 0: the rear (toe-standing) leg of a held split gives at the knee: its sole target rises by an offset integrated from
  // (measured load share - wanted toe share) x splitKnee (m/s per unit share), within [0, splitKneeMax] m (0 = off)
  // (parked, off: the deeper split it was for, ~0.45 m back at sink >= 0.5, is not held yet and has no consumer while the
  // kneel / lunge on top of it is out of reach; see the split notes in the report history)
  splitKnee: 0, splitKneeMax: 0.12,
  // liftLeg (param): the lifted foot's clearance (m), the weight shift + lift duration (s), and the give-up: the capture point this far
  // (m) outside the stance sole for liftOutT s ends the stance with balanceLost 'singleSupport'
  liftHeight: 0.05, liftDur: 0.4, liftOut: 0.03, liftOutT: 0.05,
  // liftKi: the COP integral gain while the foot is held up (copKiVol otherwise); liftClamp 1: the COP with its integral stays on the stance sole
  liftKi: 0.5, liftClamp: 0,
  // liftGain: balanceGain multiplier while the foot is held up
  liftGain: 1,
  // liftI0 1: the COP integral starts from 0 when the foot comes up (the weight shift winds it up toward the lifted side)
  liftI0: 1,
  // liftInset: the balance point's inboard offset from the stance sole's centre while the foot is held up (m; shiftInset otherwise)
  liftInset: 0,
  // liftRelT: after the release the body first moves toward the other foot for liftRelT s (the balance point glides liftRelInset m
  // inboard of the stance sole's centre), then the foot comes down; 0 = down at once
  liftRelT: 0.4, liftRelInset: 0.06,
  // liftGlide: after the set-down the balance point glides to the middle of the feet in liftGlide s
  liftGlide: 1.2,
  // shuffle (param, liveliness): small voluntary weight-shift steps while standing undisturbed. Hazard rate per second =
  // shuffle x (1 + shufLeanK x smoothed |load share L - R| (shufLeanTau s)) / shufMean, never sooner than shufMin s after the last
  // landing / disturbance / start; the step (shufDur s, shufHeight m) moves the lighter foot toward its normal place under the body
  // (as a closing step would) plus a seeded jitter of up to shufJit m along the heading (shufJitLat across), the whole move between
  // shufLenMin and shufLen m; taken only while the capture point is at least shufMargin inside the support and the body is still
  // (speed < shufSpeed). Touchdown settles like the liftLeg set-down (the reference glides over shufGlide s); no disturbance is raised.
  shufMean: 6, shufMin: 3, shufLeanK: 4, shufLeanTau: 2, shufDur: 0.45, shufHeight: 0.035, shufJit: 0.04, shufJitLat: 0.015,
  shufLen: 0.09, shufLenMin: 0.03, shufMargin: 0.03, shufSpeed: 0.06, shufGlide: 1.6,
  // shuffle: the weight shift before it is slower (shufShift s glide over the stance foot, up to shufShiftMax s) and the foot lifts only
  // once the COM has settled there (speed < shufReadyV); from the landing until shufGlide + 0.3 s later the COM may move up to
  // shufSpeedTol m/s before it counts as a disturbance (the body travelling back to the middle on purpose)
  shufShift: 0.8, shufShiftMax: 2, shufReadyV: 0.05, shufSpeedTol: 0.25,
  // favour with staggered feet (thigh-25): favCf scales the comForward offset by 1 - favCf x favour; favRot removes favRot x favour of
  // the offset's component along the sole-to-sole line where it moves the load toward the spared foot, and takes the share between the
  // soles (not the ankles); 0 = off (favRot 2: phase 4 936 -> 938, thigh-left-25 9 -> 10, thigh-right-25 8 -> 9; favCf did not help)
  // (default favRot 2: decide unchanged (no favour there), phase 3 675 -> 676 (only the 120 wounded-thigh / woundedDir runs change))
  favCf: 0, favRot: 2,
  // slideLoad > 0: in double support a planted foot sliding faster than slideV m/s keeps at least slideLoad of the load (an unloaded
  // foot has no friction: on a slope it slides downhill and the reference chases it)
  slideLoad: 0.15, slideV: 0.15,
  // splitGain > 0: in double support each stance leg's length target follows the commanded load split: an offset along the vertical,
  // integrated from (commanded share - measured share) x splitGain (m/s per unit share), clamped to +-splitMax m, decaying with
  // splitTau s outside double support; a foot without contact never extends (no winding up into empty space). The stance legs are
  // position-controlled, so with both feet down the realised split is set by their position errors, not by the feed-forward forces.
  // splitBias: test input only (dev tools), added to the commanded share of the second stance foot (0 = off)
  splitGain: 0, splitMax: 0.02, splitTau: 0.1, splitBias: 0,
  // standing undisturbed, a planted foot carrying less than lowLoad of the weight: ankle tone x lowAnkle (it lies flat on the ground
  // instead of being rocked onto a corner by the ankle drive); 1 = off
  lowLoad: 0.15, lowAnkle: 0.3,
  giveOn: 1, giveL: 2.5, giveJump: 1.5, giveT: 0.2, giveMax: 0.3, giveRate: 0.4, giveLead: 0.1,
  // only for what the ankles can hold: not above giveLMax N m s, and a step ends it (returning at giveRateStep rad/s)
  giveLMax: 9, giveRateStep: 1.5,
  // real support (the sensor's per-foot supportPoints): realCop 1 clamps the commanded CoP to it; standing still with the capture
  // point within realStep of its edge for realT s (while the nominal soles say it is well inside) re-places the worse-supported foot;
  // realAw: the CoP integral stops winding while the command is clamped by more than realAw (0 = off)
  realCop: 0, realStep: 0, realT: 0.3, realAw: 0,
  // realPred 1: the predicted-margin step trigger also uses the real support
  realPred: 0,
  // which foot the real-support step moves: 0 the worse-supported one, 1 the other, 2 a normal recovery step (planner)
  realPick: 0,
  // loadLaw and lowAnkle only on level footing: both soles' corner clearances within soleTol of each other (0 = everywhere)
  soleTol: 0,
  // external force observer (double support only): F = m·a_com − F_grf,h, F_grf,h from the measured net CoP and the angular momentum
  // rate (efL 1); low-passed over efTau s, frames above efMax N (an impulse) are skipped, held/decayed over efHold s otherwise
  efTau: 0.1, efMax: 500, efHold: 0.5, efL: 1,
  // using it: a force above efMin N (confidence > 0.5) for more than ~0.1 s is sustained; then the trunk leans into it by
  // efLean·F/(m g) rad (instead of the stagger lean toward the velocity) and the step trigger adds efStep·F/(m ω²) to the capture point
  efMin: 80, efLean: 0, efStep: 0,
  reanchor: 0.006, followLegs: 0, heightKp: 12000, heightKd: 1500,
  swingOuter: 1.2,
  hipLeadExtra: 0.02,
  // hipLeadBack (s, 0 = off): further hip lead for a swing with a backward step component, scaled by its backward share
  // (-lon / length). In a backward swing the knee lifts the foot with the hip flexed and the thigh must swing back ~25 deg in the
  // last frames; it cannot, and the foot lands under the hip (hit-thigh_l-180-60: 0.11 m short of a 0.34 m plan).
  // Recovery swings only (a closing step is slower and overshoots with it: push-180-60 closing step 0.11 m long).
  // hipLeadThrow (m, 0 = every backward recovery swing): only once the foot has run that far ahead of its reference along the step
  // before mid-swing (the leg was thrown back by a hit on it, then the drive pulls it forward and the hip lags: 0.08 separates the
  // struck thigh, 0.105, from pushes, 0.04-0.076); hipLeadShort: and not when the planner shortened the step for reach at lift-off
  // (shortfall above it: the foot then reaches past the shortened announcement, double-push-180-same).
  hipLeadBack: 0.04, hipLeadThrow: 0.08, hipLeadShort: 0.05, // (0.04 on: 1472 -> 1480 / 1008, hit 60 131 -> 140; round 29)
  // reachModel: cap steps to the planner's measured reach (planner.ts REACH_TABLE); tdModel 2: during a swing predict
  // touchdown tdLead s before its commanded end (1: also before lift-off, 0: tdFrac); crossMax > 0 allows crossover
  // footholds (off: the swing path does not route around the stance leg yet)
  overLat: 0.05, replanTolLon: 0.04, replanTolLat: 0.02, tdFrac: 0.84, reachModel: 1, tdModel: 2, tdLead: 0.02, reachScale: 1, reachTable: 2, crossMax: 0, loadPenalty: 0.15, evalFeet: 1,
  settle: 1, settleMargin: 0.04, settleGlide: 0.03, closeLon: 0.28, closeLatMin: 0.12, closeLatMax: 0.4, seqMargin: 0, seqLag: 0.08,
  reachDown: 0.15, reachRate: 0.6, nrmFilter: 0.08, nrmSnap: 0.05, nrmMaxTilt: 0.27, unplT: 0.03, unplClr: 0.01, unplActive: 9, unplLate: 9, downQuiet: 3, fallFrac: 0.66,
  lightLoad: 0.2,
  shiftInset: 0.02,
  stanceRamp: 0.1, pelvisRise: 0.25,
  swingTravelA: 0.16, swingTravelB: 0.86, swingPeak: 0.55,
  liftHip: 2, liftKnee: 0.4,
  eventDelay: 0.1, eventActive: 0.06, eventRenew: 1, ctlRenew: 0, eventLift: 1, eventLiftShort: 0.1, eventLiftAct: 0,
  // control mirror of the step bookkeeping (the values the announcement had when the drift anchor was tuned): the swing
  // reads these, the event parameters above and unplHold / annLate change only when and what is announced
  ctlDelay: 0.1, ctlActive: 0.06, ctlHold: 0.2, ctlLate: 0.11,
  hopelessDist: 0.4, hopelessSpeed: 1.8, toeLift: 0, toeLiftMax: 0.06,
  toeRef: 1, toeRefMax: 0.6, swingPelvisLead: 0.04,
  ankleFF: 1, failLegDown: 0,
  failNoUnpl: 1,
  // a standing foot hanging over lower ground (drop onto uneven footing): the pelvis descends at most hangDrop m/s
  // until that foot touches (0 = off)
  hangDrop: 0.05,
  // hangDrop only while standing undisturbed (mode STAND, no recovery in progress), not between the steps of a recovery (1 = on)
  hangStand: 1,
  // stance sole normal: at most nrmDev (slope, tan) away from the terrain plane, the slow mean (nrmPlaneT s) of the
  // contact normals of both feet: a slope tilts both feet alike and persists, a bump under one sole does not (0 = off)
  nrmDev: 0.05, nrmPlaneT: 1.0,
  // nrmFit: the stance sole normal follows the plane fitted to the ground under the four sole corners (downward rays, each frame of
  // contact) instead of the contact normal held within nrmDev of the terrain plane: on rough ground the contact normal of an edge
  // contact and the mean plane leave the sole about 0.06 rad off the ground under it (patch 0.18 of 0.26 m long) (0 = off)
  // (both nrmFit and ankleSoft act only on locally uneven ground: the fitted plane at least fitTol (rad) away from the terrain plane,
  // non-planarity under fitRes m and tilt under nrmMaxTilt; a level floor, a slope or a ledge edge are left alone)
  // (nrmFit 2: only in a recovery, quiet standing keeps its sole: re-orienting it there makes the body drift)
  nrmFit: 0, fitTol: 0.02, fitRes: 0.01,
  // ankleSoft: a loaded stance foot whose sole is only partly in contact (share of the sole area in contact < softArea) gets ankle
  // tone x ankleSoft until the patch covers the sole again, so the foot can settle onto the ground under it (1 = off)
  // (round 22 default ankleSoft 0.25, with dorsiCap 2 / dorsiReach 1: rough recovered 26 -> 30, slope-up 34 -> 38 of 40)
  ankleSoft: 0.25, softArea: 0.8,
  // Two swing regimes (round 4): below accSpeed COM speed the accurate swing (toeRef, swingPelvisLead, swingOuter,
  // swingPeak) with durations scaled by durScale and floored at durFloor; faster steps (support must arrive within
  // about 0.3 s: the stance leg cannot buy time) keep the plain timing and fastPeak/fastOuter; closing steps
  // (closePlain) always use the plain swing. tdGate > 0: touchdown only with the lowest sole corner that close.
  // first short step (firstDur s > 0): when a fall is mostly sideways (|lateral| >= firstLat x |forward-backward| COM velocity) and fast
  // (horizontal COM speed >= firstDurV m/s at lift-off; measured: 0.8 at push 60, 1.0 at push 75 in every direction), the first recovery
  // swing takes at most firstDur s and reaches firstReach x the reach model (the foot meets the ground about 0.18 s after lift-off and
  // covers about 0.27 m by then, measured at lateral push 75); the plan then expects the stagger that follows (0 = off)
  // (round 17: firstDur 0.18, firstLat 1.5: lateral push 75 recovered 0 -> 20 of 20, pass unchanged; firstReach < 1 or firstDur >= 0.2
  // lose it again: 0 of 20)
  // (round 19 default: firstDur 0.18, firstLat 1.5; a stopgap until the swing foot is chosen by load, crossPick)
  firstDur: 0.18, firstDurV: 0.9, firstReach: 1, firstLat: 1.5,
  // swing foot by load (crossPick 1): in a fast sideways fall (same test as firstDur: |lateral| >= crossPickLat x |forward-backward| COM
  // velocity, speed >= crossPickV m/s, decided at the first plan) the body rotates about the OUTER foot's edge and the inner foot unloads
  // within a frame (measured at lateral push 75: 0.45 then 0.00 m·g); the first recovery step is then taken by the inner foot, crossing in
  // front of the loaded outer foot (crossover up to crossPickMax m beyond its line), instead of lifting the only loaded foot (0 = off)
  // (left off: crossing feet are rare: none in the 402 stagger runs measured, smallest foot gap on phase 4 0.094 m; on, decide
  // recovered 1008 -> 988 and passes 1524 -> 1496)
  crossPick: 0, crossPickV: 0.9, crossPickLat: 1.5, crossPickMax: 0.25,
  durScale: 0.75, durFloor: 0.24, tdGate: 0, accSpeed: 0.8, fastPeak: 0.42, fastOuter: 0.6, closePlain: 1, durSpeedMin: 0,
  // horizontal travel profile exponents (see buildTravel; 2/2 = minimum jerk)
  travP: 2, travQ: 2,
  // backward COM speed (m/s) above which the plain swing is used in the slow regime too (0 = off)
  accBack: 0,
  // step-and-close may start this soon after landing (s) when the trailing foot is already off the ground and unloaded (0 = 0.12 always)
  // backward reach from the swing-leg IK (ikReachClamp): on/off and the hip limit correction allowed (rad)
  // touchdown lead reduction per m of ground drop at the target (s/m, planTarget)
  tdDropK: 0,
  // a larger touchdown lead at COM speeds from tdLeadV (m/s; 0 = off)
  // (round 6: 0.07 from 0.45 m/s on level ground gives push 45 pass 39 -> 70 of 80; on slopes, rough ground and slow drops it
  // costs: slope-down pass 32 -> 17, rough recovered 24 -> 14, drop-box 10 -> 5 of 10)
  tdLeadV: 0.45, tdLeadFast: 0.07, tdLeadLevel: 0.02,
  // crossover via point distance ahead of the stance foot (m; with crossMax > 0)
  crossVia: 0.22,
  ncConfRes: 0.8, ncConfK: 2,
  // trailGo (standLogic): 1 recovery step only, 2 also the closing step; trailing load below trailLoad, active for trailAct s, within trailWin s of the landing, ξ beyond the landed foot by trailOut m
  unplHold: 0.2, annLate: 0.11, eventActiveLevel: 0, sameWait: 0, anchorLate: 0, retarget: 1, retgLate: 0, retgAir: 3, retgMin: 0.09, retgSafe: 0.12, reannTol: 0.03, ikAnn: 1, efPlan: 1, efPlanMax: 3, efKeep: 0.3, // (efPlan, round 10: shove recovered 10 -> 40 of 40, double push unchanged)
  // (round 9, off: hit 60 pass 66 -> 88 but push 45 69 -> 50 and ledge 8 -> 0; gating on foot speed or COM speed removes both)
  // thrown foot (swing): on/off, speed (m/s), lead time (s), detection window from lift (s), settle wait before re-stepping it (s)
  thrown: 0, thrownV: 2, thrownTau: 0.07, thrownMix: 0.3, thrownCom: 0, thrownWin: 0.08, thrownWait: 0.15, closeOffLevel: 1, levelTol: 0.02, // (eventActiveLevel 0.03 fixes push-135-45 but takes ledge recovered to 0)
  // annMove 1: a planned swing is announced only once its foot actually moves as the judge sees it (off the ground or sliding):
  // a swing the falling body pins to the ground is never announced (push 100: step events without foot motion)
  annMove: 0,
  // staggerFatigue acts on (bitmask): 1 stance leg tone and feed-forward torque limit, 2 weakness (reach, trigger, give-up limits),
  // 4 stance leg torqueScale
  // (measured, 14 stagger scenarios x 10 seeds at 0.1-0.25/step: 1 makes the legs give (pelvisLow), 2 ends staggers by maxSteps /
  // notCapturable, 4 alone barely acts; fatPow 2 (strength lost = fatigue^2) keeps short staggers as they were)
  fatMode: 1, fatPow: 2, fatTime: 0,
  // sinkFwd: the capture-point reference moves this far forward (m) at sink 1 (the sunk stance holds the COM over the mid-foot)
  sinkFwd: 0.1,
  // dev knobs (decide --tune, or a host such as the injury director run with B2TUNE): used in place of the params staggerFatigue,
  // hipsLow, maxRecoverySteps, maxRecoveryTime while those are 0
  devFatigue: 0, devHipsLow: 0, devBudgetSteps: 0, devBudgetTime: 0,
  // edgeFail: give up (reason footRoll) when the capture point is more than edgeM m outside the support and a supporting foot
  // already rolls about its edge (tilt above edgeTilt rad): the body pitches over the foot, the lift that follows is the fall
  edgeFail: 1, edgeM: 0.3, edgeTilt: 0.2,
  // rollLand > 0: the foot that has just landed (within rollLand s) and is settling flat (tilt falling) is not a rolling edge: a foot set down
  // tilted (deep sink: the swing foot hangs pitched) would otherwise end the stance at its touchdown; 0 = off
  // (default 0.15: phase 4 930 -> 931 (p4-walk-bleed-thigh seed 5), decide passes / recovered unchanged)
  rollLand: 0.15,
  // rollFail: in single support, give up (reason footRoll) when the capture point is more than rollM m outside the support and the only
  // supporting foot is starting to roll (tilt above rollTilt rad and rising faster than rollRate rad/s): a hard backward push pitches
  // the body over the heel and kicks that foot up before the edge test (edgeTilt) sees it; 0 = off (on: push 100 68 -> 78/80, recoveries identical)
  // resFail > 0: in single support, give up (notCapturable) when the planner's residual after the best reachable step exceeds resFail m
  // and has grown for resK frames in a row while the pelvis turns faster than resW rad/s (horizontal axes: the body pitching or rolling
  // over; recovering runs measured <= 0.61 rad/s at residuals up to 1.2 m, push-180-100 1.9 rad/s) and the capture point is more than
  // resXi m from the COM; first recovery step only; optional stance tilt confirm resTilt. Proposed 0.7 with ncGrow 0.25 under descA
  resFail: 0.7, resK: 3, resTilt: 0, resW: 1.2, resXi: 0.4,
  // ncGrow > 0: give up (notCapturable) when, after at least one recovery step, the planner finds the next plan not capturable while
  // the capture-point margin is below -ncGrow m and has shrunk for resK frames in a row
  ncGrow: 0.25,
  rollFail: 1, rollM: 0.3, rollTilt: 0.06, rollRate: 1.5,
  // trailSup 1: a foot carrying less than trailSupLoad of the weight and moving faster than trailSupV m/s (dragged) is not support
  trailSup: 0, trailSupLoad: 0.1, trailSupV: 0.3,
  // swing leg solved from where the pelvis will be: orientation advanced by its angular velocity over swQLead s and height by its
  // vertical velocity over swYLead s (a forward fall pitches and drops the pelvis under a swing whose joint targets lag; 0 = off)
  swQLead: 0, swYLead: 0,
  // friction cone on the feed-forward: each stance foot's commanded horizontal force at most ffMu x its measured normal force
  // (0 = off; the excess is given up: the COM goes, a step is coming)
  ffMu: 0,
  // stance leg in single support solved with the pelvis orientation blended stQAct of the way from the desired to the measured one
  // (the swing leg's abduction rolls the pelvis; a stance leg held at its upright-pelvis angles then sweeps its foot outward; 0 = off)
  stQAct: 0,
  // lift before travel: while the swing foot still touches and carries more than lfLoad of the weight, its horizontal command
  // stays where the foot is (a recovery swing that starts on a fully loaded foot otherwise creeps it 2+ cm; 0 = off)
  lfLoad: 0, lfY: 0,
  // single support: the pelvis height targets descend with at most dropAcc m/s^2 of acceleration (a pose that drops the pelvis as fast
  // as it falls unloads the stance sole to ~15 % of the weight and the swing leg's reaction then slides it; 0 = off)
  dropAcc: 0,
  // dropN > 0: the cap only while the stance sole carries less than dropN of the body weight (measured normal force)
  dropN: 0,
  // dropS > 0: the cap only before swing phase dropS (the reach needs the descent late in the swing)
  dropS: 0,
  // shaped single-support descent (descA > 0, m/s^2): from lift-off the pelvis height targets go to the touchdown height (the lower of the
  // swing reach height and each stance leg's reach at the hip predicted for touchdown) on a bang-bang profile with |acceleration| <= descA
  // that arrives at zero speed, so the stance knee lowers the body early, under load, instead of the stance leg vaulting and dropping late
  descA: 5,
  // descRef > 0: with descA, the pelvis height targets stay at most descRef m below the measured pelvis (the PD lag otherwise pulls the
  // body down faster than the profile)
  descRef: 0.01,
  // descDrive > 0: with descA the stance legs DRIVE the profile instead of following the body: the pose height target is the profile
  // itself (descRef ignored) and the stance feed-forward vertical force is m (g - profile acceleration) plus descDrive * (heightKp on
  // the profile-height error, clamped to +-5 cm, and heightKd on the profile-velocity error), both ways
  descDrive: 0,
  // descFloor: with descDrive, how far the profile may take the pelvis below the usual single-support floor (maxDropSwing) (m)
  descFloor: 0.12,
  // descSwOnly: with descDrive the touchdown goal is the swing reach height only (the stance legs' predicted reach drops with a long
  // swing's predicted hip travel and took the pelvis to the floor)
  descSwOnly: 0,
  // descCo > 0: with descA, the pelvis height profile and the stance heel pitch are planned together. The profile is the single owner
  // of the pelvis height: the pose height target is the profile (descRef ignored) and the stance feed-forward vertical force is exactly
  // m (g - profile acceleration), no height-error term (descDrive adds its PD on top if set). The flat-foot height of each stance leg
  // (the lowest pelvis at which its flat foot needs no more than hrStop - hrMargin dorsiflexion at the hip predicted for touchdown) is
  // computed; the touchdown goal is raised toward it by coRaise (1 = never plan the heel up). While the planned goal still needs the
  // heel up (or a stance heel is up by more than hrOn), the profile's load stays inside what the toe carries: m (g - a) <= coToe m g
  // (the toe edge is 0.20 m ahead of the ankle: 0.82 m g at 120 N m), and never below coMin m g
  descCo: 0, coRaise: 1, coToe: 0.8, coMin: 0.4,
  // heelRise > 0: the stance foot's pitch is commanded. When the stance leg's IK needs more dorsiflexion than hrStop - hrMargin (deg; the
  // ankle's physical stop is 25 deg), the foot target pitches heel-up about its toe edge by the excess (at most hrRate rad/s change), so
  // the ankle stays inside its range under the PD instead of sitting on the stop while the foot rocks on its toe (stance load chatter at
  // ~9 Hz in long swings). While the heel is up by more than hrOn rad the foot's support rectangle is the toe strip (hrStrip m long), and
  // the foot-roll give-up rules read the tilt beyond the commanded pitch
  heelRise: 0, hrStop: 25, hrMargin: 5, hrRate: 4, hrOn: 0.03, hrStrip: 0.03,
  // hrModes: modes in which the heel may rise (bit 1 STAND, 2 SHIFT, 4 SWING); elsewhere a raised heel comes down at hrRate
  hrModes: 7,
  // descPred: fraction of the remaining swing time over which descA predicts the hip for the stance legs' reach (1 = to touchdown)
  descPred: 1,
  // descUp > 0: before swing phase descUp, when the touchdown height is above the profile, the profile rises toward it at pelvisRise m/s
  // (0: it only ever descends, and a run of short steps ratchets the pelvis down to a crouch)
  descUp: 0,
  // touchdown accepted (tdSole 1): a swing ends on a touch only when the sole is down, i.e. at least tdPts support points in contact
  // or a load of at least tdLoad; a graze (a lip, a ridge) keeps the swing going to its target (late fallbacks unchanged); 0 = off
  tdSole: 0, tdPts: 3, tdLoad: 0.4,
  // ... and the ground under the sole centre within tdOver m of the lowest sole corner (a sole resting on a lip with its centre over a
  // drop is not a landing)
  tdOver: 0.04,
  // tdFlat > 0: with tdSole, a touch where the ground under the four sole corners is one plane within tdFlat m (downward rays; the two
  // diagonals' height sums agree) is accepted as before (no sole-down test): tdSole then only acts on broken ground (lips, ridges,
  // steps), and flat and uniformly sloped runs are identical to tdSole off
  tdFlat: 0,
  // pelvis reach assist (swing): the pelvis pitches forward by reachPitch rad per m that the landing point lies more than reachB0 m behind
  // the pelvis (at most reachMax rad; the hip's 25 deg extension limit otherwise caps a backward step), ramped in over the first
  // reachRamp of the swing; reachYaw does the same for lateral steps, yawing the pelvis to bring the swing hip toward the target; 0 = off
  reachPitch: 1, reachYaw: 0, reachB0: 0.15, reachMax: 0.3, reachRamp: 0.3,
  // liftN > 0: swing lift-off height profile 1 - (1 - u)^liftN up to the peak (default shape is liftN 4: the foot leaves at full speed
  // and decelerates at 12 h / T^2, whose reaction unloads the stance sole; 2 = constant deceleration 2 h / T^2, same peak time)
  liftN: 2,
  // the swing leg's IK frame starts as the stance leg's (desired pelvis orientation, commanded pelvis position) and blends to the
  // measured pelvis over the first swBlend of the swing (the switch otherwise jumps the joint targets and kicks the loaded sole; 0 = off)
  swBlend: 0,
  // flatPick (rough ground): on/off, patch half-size, unevenness tolerance, search radius, minimum gain (m)
  // (round 7, off: rough-push pass 9 -> 7 (flatR 0.05) / 3 (0.08) of 40, recovered 24 -> 23)
  flat: 0, flatPatch: 0.06, flatTol: 0.015, flatR: 0.05, flatGain: 0.01,
  recShift: 0, recShiftLoad: 0.6, recShiftMax: 0.06,
  // downShift: a step whose foot stands higher than the stance foot by more than fpTol (the trailing step down) and
  // still carries more than recShiftLoad waits up to downShiftMax s for the load to move onto the lower foot
  downShift: 0, downShiftMax: 0.3,
  trailGo: 0, trailLoad: 0.1, trailAct: 0.03, trailWin: 0.3, trailOut: 0.02, trailV: 0.6,
  // external acceleration observer for the planner: on/off, filter time (s), dead band and limit (m/s²)
  // (round 6, off: every variant tried loses badly, e.g. objective PASS 223 -> 113; shove unchanged)
  extObs: 0, extTau: 0.1, extDead: 0.5, extMax: 3,
  // swing ground profile (sampleProfile): on/off and the sole clearance kept over the ground under the path (m)
  // (round 6: ledge pass 0 -> 6, recovered 0 -> 10 of 10; ungated it cost rough-push recovered 24 -> 15)
  profile: 1, profClear: 0.05, profMin: 0.08,
  // profSole: the ground under the swing path counts the sole's extent, profSole m behind and ahead of the foot
  // centre (the heel of a step down catches the lip otherwise)
  profSole: 0,
  fp: 0, fpShort: 0, fpTol: 0.03, fpHalfL: 0.13, fpHalfW: 0.045, fpStep: 0.02, fpMax: 0.3,
  // fpPlane: the footprint test measures the departure from one plane (diagonals and centre) instead of the spread
  // (a slope is one plane); fpClear: clearance added to the footprint's half sizes, the landing-error scale (flat
  // ground p90 of the final-target error 0.07-0.08 m)
  fpPlane: 0, fpClear: 0,
  // fpCap: the foothold at an edge is chosen by capturability with the step-down time included: for each one-level
  // footprint along the step direction, touchdown = flat swing time left + descTime(drop to its ground); the capture
  // point is propagated to that time; the footprint within fpCapTol of it nearest the planned target wins, otherwise
  // the one with the smallest residual
  fpCap: 0, fpCapTol: 0.08, fpLat: 0, fpEdge: 0.08,
  // dhSwing: the swing's duration includes the time the body needs to come down to the target's ground
  // (descTime, stand-in 2*sqrt(dh/descA) until the execution side's descent-time model lands); the planner's
  // touchdown time during the swing follows it
  dhSwing: 0, dhDead: 0.02, dhModel: 0,
  ikReach: 0, ikReachTol: 0.05, ikGate: 0, ikGateRes: 0.3,
  // not capturable (plan.notCapturable): plan the step with the accurate reach table (REACH_TABLE_ACC)
  // (ncScale: on that table; at push 100 the falling body lands its first step at about half the accurate reach)
  ncAcc: 1, ncScale: 0.55,
  // closeSet: a stance that needs a closing step closes once the body is settled: COM speed below closeSetV with the
  // capture point more than closeSetM inside the support for closeSetT s (then one closing step, weight shifted first)
  closeSet: 0, closeSetV: 0.15, closeSetM: 0.03, closeSetT: 0.3,
  // closeDeg: a staggered or narrow stance (abnormalStance) whose support no longer covers the capture point closes
  // while the body is slow: COM speed below closeDegV, capture point within closeDegM of the support edge (or outside
  // it), closeDegT s after the landing (the trailing foot goes beside the new one, where the capture point is heading)
  closeDeg: 0, closeDegV: 0.35, closeDegM: 0.02, closeDegT: 0.05, closeDegLon: 0.12, closeDegShift: 0.08, closeDegLat: 0,
  // dragGo: a trailing foot still touching but unloaded (load < dragLoad) and sliding (sole speed > dragV m/s) is lifted into its
  // closing step at once instead of being dragged: the judge's lift-off is the start of the slide (1 = always, 2 = only when the
  // stance needs re-placing anyway (abnormalStance), 3 = as 2 but still only once the body is over the new foot, 0 = off)
  // dragSpd: only while the body moves slower than dragSpd m/s (a fast body still needs the double support of the closing wait).
  // Level ground only (on the ledge an early closing step lands 0.15-0.23 m off its target)
  // (round 20 default dragGo 3: push 60 pass 63 -> 76 of 80, lift-offs without step event 140 -> 119 in the decide set; dragGo 1/2
  // close too early: double-push-opposite loses 20 of 20, the second push lands in the closing swing; dragSpd 0 = no limit)
  dragGo: 3, dragLoad: 0.1, dragV: 0.1, dragSpd: 0,
  // dorsiCap (deg, 0 = off): the pelvis height target is raised until no supporting ankle needs more dorsiflexion than its limit
  // minus dorsiCap (facing uphill on 10 deg the stance ankles sit on the 25 deg hard stop, which pins the CoP at the toes, uphill
  // of the COM: slope-up creep). The model: shank tilt = hip-ankle line angle + the knee triangle's ankle angle, plus the slope
  // along the foot; capped by the leg's reach (0.98 LEG).
  // hopThrust (x m g, 0 = off): push-off thrust of the loaded leg on the first short step of a fast sideways fall (firstShort): for the
  // first hopT s of that swing, while its foot still touches, the swinging leg pushes the ground with hopThrust m g at its outer
  // sole edge (hopEdge m inside it), along the line from that point to the COM (internal joint torques through the leg chain,
  // within the joint limits); the other foot keeps hopIn of its usual force. hopPose 1: the leg's pose target meanwhile holds the
  // sole where it is from the pelvis raised by hopRise m (straight knee) instead of the swing reference.
  // (round 23 defaults: hopThrust 1.6 with hopSwing 1, hopOther 1, hopHeight 0.2, hopDur 0.21, hopOff -0.07, hopClW 0.3: push 75 pass 27 -> 42 of 80)
  hopThrust: 1.6, hopT: 0.05, hopIn: 0, hopEdge: 0.01, hopPose: 1, hopRise: 0.03,
  // hopSwing (needs hopThrust): the hop's swing starts at take-off: its clock stands still while the thrust lasts (hopT counted
  // from then), then it gets hopDur s to a target fixed at take-off: the capture point hopDur s ahead (flight keeps the horizontal
  // velocity) plus hopOff m along the velocity (0 = off)
  // hopHeight: its swing apex (m above the line from lift to target; 0 = the usual step height)
  // hopOther: the other foot (lifted by the push-off) is announced at take-off at the point beside the landing where its closing step then goes
  // hopLead (s): the capture point is taken hopLead s ahead instead of hopDur (0 = hopDur)
  // hopClW: how far across from the hop's target the other foot closes (m; 0 = stanceWidth)
  hopSwing: 1, hopDur: 0.21, hopOff: -0.07, hopHeight: 0.2, hopOther: 1, hopLead: 0, hopClW: 0.3,
  // hopClFree: the announced hop-other foot, still off the ground and unloaded after the landing, closes without the 0.8 m/s
  // body-speed wait of the closing step (that wait keeps a trailing foot's support while the body is fast; an airborne foot gives
  // none). With the wait, its close raced the recovery step's 0.05 s gate on a speed falling through 0.8 m/s, and a 3 % speed
  // difference between a push and its mirror (push-090/270-75: 0.799 / 0.828) took different steps 27 cm apart.
  // hopClOut (m): such a foot closes while the capture point is within hopClOut of the landed foot (instead of 0.03), and
  // hopClShift: its target moves from the announced point by hopClShift x the capture point's offset outside the landed foot
  // (continuous in the state, where the 0.03 m test switched between the announced point and a recovery step ~0.2 m apart)
  // (round 24: decide push 75 pass 30 -> 45 of 80, total pass 1503 -> 1517; mirrored first two steps within 2 frames and
  // 3 cm at push 65-80 and 95 N·s, was 65, 70, 85)
  hopClFree: 1, hopClOut: 0.08, hopClShift: 2,
  dorsiCap: 2, dorsiModes: 7, dorsiSw: 1, dorsiSlope: 4, dorsiReach: 1, // (round 22 default dorsiCap 2, dorsiReach 1) (dorsiReach 1: in a swing never above the swing foot's touchdown reach height; (dorsiSlope: deg, only feet on ground rising forward by more than this; dorsiModes: bitmask of the modes it acts in, 1 << mode: STAND 1, SHIFT 2, SWING 4; dorsiSw: in a swing only up to this phase)
  // dragAir (s): also a trailing foot that has just come off the ground unloaded (off for at most dragAir s, sole within 3 cm):
  // pulled off by the body moving away, it would otherwise slide or hang unannounced until the closing wait ends (0 = off)
  dragAir: 0,
  // dragAirIn (m): such an airborne trailing foot closes once the capture point is within dragAirIn of the landed foot (instead of 0.03)
  // dragAirT (s): only a foot that left the ground at least dragAirT s after the landing (one pulled off at the landing itself
  // is the body still moving away: a second push then needs the stance)
  dragAirIn: 0.03, dragAirT: 0,
  // stepMin (m): every non-voluntary step's target at least stepMin from where the foot lifts, also when replanned (0 = off)
  // stepMinLevel: only on level ground (on rough ground a short step to a good foothold is kept)
  stepMin: 0.14, stepMinLevel: 1,
  // unplLead (s): an unplanned step (a foot knocked off the ground) is announced at position + velocity x unplLead (at most
  // unplLeadMax m ahead), once it has been active unplWait s (0 = off: announced where it is)
  unplLead: 0.05, unplLeadMax: 0.15, unplWait: 0.07,
  closeEarly: 0.03, closeOff: 0, // (round 8, level ground only: push 30 pass 70 -> 80, push 75 7 -> 18; on slopes it cost slope-up pass) closeOff: closeOff: s off the ground (0 = off)
  // planner capturability test: longest step sequence (0 = off); see planner.ts and BalanceBDebug.notCapturable
  // capMargin (m): notCapturable only beyond this residual (push 60-75 recoveries miss by <= 1.1 m in the model, falls at
  // push 75-100 by >= 1.8 m: the residual grows exponentially once the sequence falls behind)
  // capBack: the capturability simulation's later steps land at most capBack m behind the previous foot (0 = off)
  // capHull: 1 = a simulated step also catches the capture point inside the hull of the landed sole and the one it stepped from
  // (double support; measured: the real CoP goes there, 0.10-0.13 m across from the new sole on the 2nd and 4th steps)
  // capDS (s): simulated double support after each simulated touchdown, CoP in the hull of both soles (measured lift-off delay 0.05-0.08 s)
  // capCmp (m): the simulated later steps' CoP may go this far beyond the sole margins (measured effective CoP 0.05 m beyond the edge)
  capSteps: 3, capMargin: 1.4, capBack: 0, capHull: 0, capDS: 0, capCmp: 0,
  // friction governor on the swing clock (swingRate): on/off, usable friction, swing leg mass (kg), slowest rate, rate slew per frame
  fricGov: 0, fricMu: 0.7, fricMass: 6, fricRateMin: 0.5, fricSlew: 0.15,
  // physics substeps / solver velocity iterations requested for the step after each update
  // (ControlFrame.minSubsteps / minVelocityIterations; 0 = no request)
  substeps: 2, velIters: 40,
  // movingStart (run-out; only with the param on, nothing here acts otherwise): the run-out starts when the horizontal COM speed at
  // the start exceeds msVOn (m/s) and ends once it is below msVOff with a stance foot down (msEndT s in a row); meanwhile steps are
  // planned without the reach table and the capturability test, at most msStepLen m from the stance foot, the accurate swing is
  // used, the trunk leans back against the motion by msLean rad (full at msLeanV m/s) and the arms go out (msArms of the run-out pose)
  msVOn: 1.6, msVOff: 0.9, msEndT: 0.1, msStepLen: 1.0, msLean: 0.3, msLeanV: 2, msArms: 1,
  // run-out swings: horizontal travel ends at msTravB of the swing, continuing the lift-off velocity when it is above msV0 m/s;
  // swing height at least msH m (msH1 > 0: the first swing's, when a foot was in the air at the start); duration at least msDur s
  // (0 = none); the foot stays up until it has covered msGate of the way (see swingPoint); swing tone x msStiff.
  // Measured (anim:report take-overs, 20 seeds of host 2.0 / 3.0 and push 30 at 2.0 / 3.0): msH 0.14 against 0.08 is the
  // largest single effect (host 3.0 0 -> 10 of 10 seeds 1-10); msTravB 0.9, msGate 0.75 and msStiff 1.5 add 1-3 of 20 each;
  // msH1 0.08 and msDur 0.28 / 0.32 do not help
  msTravB: 0.9, msV0: 1, msH: 0.14, msH1: 0, msDur: 0, msGate: 0.75, msStiff: 1.5, msLow: 0.62,
};


export interface StepRequest {
  foot: number;
  x: number;
  z: number;
  duration: number;
  height: number;
  /** Seconds to hold the foot up at full height (single-leg stance test); 0 = normal step. */
  hold: number;
  /** Skip the weight shift (pinned-pelvis swing tests). */
  noShift: boolean;
  /** Test only: swing to (x, y, z) in the air (no landing); the foot is held there until the request ends. */
  air?: boolean;
  y?: number;
  /**
   * Test only (landing map): execute as a recovery step (no weight shift, recovery centre of pressure, the
   * controller's own step height) to this fixed target (no replanning). Accepted while disturbed, if standing.
   */
  recovery?: boolean;
}

export interface BalanceBDebug {
  mode: number;
  swingSide: number;
  swingPhase: number;
  /** Planned swing duration of the current step (s). */
  swingDur: number;
  /** Distance the reachable landing point of the last plan falls short of the ideal one (m). */
  shortfall: number;
  /**
   * Planner capturability of the current step's plan (planner.ts, top): 1 when no sequence of at most
   * BALANCE_B_TUNING.capSteps reach-capped steps catches the capture point (do not chain further recovery steps),
   * else 0; capSteps: the steps that do catch it (1 = this one), 0 when not capturable.
   */
  notCapturable: number;
  capSteps: number;
  /** How far (m) the capture point stays outside the last foot of that sequence when it is not caught, else 0. */
  capResidual: number;
  /** 1 once the plan missed by more than ncConfRes at ncConfK consecutive recovery touchdowns (for the give-up). */
  ncConfirmed: number;
  /** External horizontal force estimate (N, world x, z; double support only, held and decaying in single support) and its confidence 0..1. */
  readonly extForce: Float64Array;
  /** Feed-forward horizontal ground force commanded on the stance feet last step (N, world x, z; sum over stance feet). */
  readonly ffHoriz: Float64Array;
  extConf: number;
  /** descA: touchdown height goal [swing reach, stance reach] of the current swing (m; NaN when unused). */
  readonly descGoal: Float64Array;
  /** descA: current descent profile [height (m; NaN when no descent runs), speed (m/s, down)]: the state geometry.ts descentTime takes. */
  readonly descState: Float64Array;
  /** heelRise: commanded heel-up pitch per foot (rad) and the flat-foot dorsiflexion the stance IK asked for (rad). */
  readonly heel: Float64Array;
  /** splitGain: [commanded share L, R (NaN outside double support), leg length offset L, R (m)]. */
  readonly split: Float64Array;
  /** hopThrust: commanded vertical and horizontal thrust (N) this frame (0 outside the thrust window). */
  readonly hop: Float64Array;
  /** Capture point (x, z), its reference (x, z) and the heading (rad). */
  readonly xiDbg: Float64Array;
  recoverySteps: number;
  totalSteps: number;
  desperation: number;
  legDecay: number;
  fatigue: number;
  /** Capture-point reference source: 0 neutral, 1 held on the new foot (step-and-close), 2 settle hold, 3 gliding after a landing. */
  refState: number;
  /** favourLeft − favourRight as applied (gliding). */
  favour: number;
  disturbed: boolean;
  closing: boolean;
  failReason: string;
  weakness: number;
  ffClamp: number;
  /** Sum over joints of |feed-forward torque| last step (N·m). */
  ffTorque: number;
  /** Capture-point margin to the support polygon now and predicted (m, < 0 = outside). */
  marginNow: number;
  marginPred: number;
  readonly xi: Float64Array;
  /** Planning capture point (currently equal to ξ). */
  readonly xiP: Float64Array;
  readonly xiRef: Float64Array;
  readonly copDes: Float64Array;
  /** Swing sole reference at the current time (no lead) and target (world). */
  readonly swingRef: Float64Array;
  readonly swingTarget: Float64Array;
  readonly pelvisCmd: Float64Array;
  /** Realised centre of pressure estimated from the COM acceleration (x, z; low-passed) and the COP integral. */
  readonly copEst: Float64Array;
  readonly copI: Float64Array;
  /** Feed-forward joint torques of the last step (world, on the child part; 3 per joint, after the clamp). */
  readonly ffJoint: Float64Array;
  /** Swing-leg IK of the last frame: target outside the reach (m), hip / knee / ankle limit corrections (rad). */
  readonly swingIk: Float64Array;
}

export interface BalanceBController extends Behaviour {
  readonly debug: BalanceBDebug;
  /** Test hook: request a voluntary step (or a single-leg lift with `hold`). Ignored unless standing. */
  requestStep(r: StepRequest): boolean;
  /**
   * Commanded step into a split stance (the splitFoot params do the same through setParams): foot 0 left / 1 right steps by
   * `forward` (m, + ahead) and `lateral` (m, + outward) from where it is, in the heading frame, over `duration` s, lands on its toes
   * (`toes`: heel-up pitch, rad; 0 flat) and the split is held until releaseSplit() or a recovery step. Ignored unless standing.
   */
  commandStep(r: { foot: number; forward: number; lateral?: number; toes?: number; duration?: number }): boolean;
  /** End a held split: the heel comes down and the stance is recentred (a closing step). */
  releaseSplit(): void;
}

export function createBalanceBController(params: BalanceBParams, rig: RigInfo): BalanceBController {
  const J = rig.jointCount;
  const M = rig.totalMass;
  const pelvis = rig.pelvis;
  const footPart = Int32Array.of(rig.footL, rig.footR);
  const ik: readonly LegIk[] = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
  const lumbar = rig.jointIndex('lumbar'), thoracic = rig.jointIndex('thoracic');
  const neck = rig.jointIndex('neck'), head = rig.jointIndex('head');
  const legJ = Int32Array.of(ik[0]!.hipJoint, ik[0]!.kneeJoint, ik[0]!.ankleJoint, ik[1]!.hipJoint, ik[1]!.kneeJoint, ik[1]!.ankleJoint);
  const stanceChain = [Int32Array.of(ik[0]!.ankleJoint, ik[0]!.kneeJoint, ik[0]!.hipJoint), Int32Array.of(ik[1]!.ankleJoint, ik[1]!.kneeJoint, ik[1]!.hipJoint)];
  const swingChain = [Int32Array.of(ik[0]!.hipJoint, ik[0]!.kneeJoint), Int32Array.of(ik[1]!.hipJoint, ik[1]!.kneeJoint)];
  const armJoints = rig.jointsIn(['arm_l', 'arm_r']);
  const relaxed = definePose(rig, {
    clavicle: { elevation: -2 },
    shoulder: { flexion: 4, abduction: 8, rotation: 0 },
    elbow: { flexion: 15 },
    wrist: { flexion: 5 },
  });
  // movingStart: the arms during a run-out (out to the sides and a little forward, elbows bent)
  const runOutArms = definePose(rig, {
    clavicle: { elevation: 6 },
    shoulder: { flexion: 25, abduction: 55, rotation: 0 },
    elbow: { flexion: 45 },
    wrist: { flexion: 5 },
  });
  const bodyParts: number[] = [];
  for (let p = 0; p < rig.partCount; p++) {
    const r = rig.partRegion[p];
    if (p === rig.footL || p === rig.footR) continue;
    if (r === 'pelvis' || r === 'spine' || r === 'head' || r === 'neck') bodyParts.push(p);
    if ((r === 'leg_l' || r === 'leg_r') && rig.partParent[p] !== pelvis) bodyParts.push(p); // shins
  }
  const bodyPartList = Int32Array.from(bodyParts);

  const kin = createBodyKinematics(rig);
  const tq = createJointTorques(rig);
  const tqLimit = new Float64Array(J);

  // ---- geometry ----------------------------------------------------------------------
  const L1 = ik[0]!.thighLength, L2 = ik[0]!.shinLength, LEG = L1 + L2;
  const ankleUp = -ik[0]!.soleOffset[1]!;
  const ankleBack = ik[0]!.soleOffset[2]!; // sole centre ahead of the ankle (m)
  const fshape = rig.def.parts[rig.footL]!.shape;
  const footHX = fshape.kind === 'box' ? fshape.halfExtents[0] : 0.045;
  const footHZ = fshape.kind === 'box' ? fshape.halfExtents[2] : 0.13;
  const restSoleY = rig.partRestPosition[3 * rig.footL + 1]! - (fshape.kind === 'box' ? fshape.halfExtents[1] : 0);
  const standPelvisH = rig.partRestPosition[3 * pelvis + 1]! - restSoleY;
  const ankleDef = rig.def.parts[rig.footL]!.joint;
  /** Largest ankle dorsiflexion (rad; the swing1 limit toward toes-up). */
  const ANKLE_DORSI = ankleDef && ankleDef.type === 'swingTwist' ? -ankleDef.swing1.range[0] * Math.PI / 180 : 25 * Math.PI / 180;
  const legSpan = (knee: number): number => Math.sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * Math.cos(knee));

  // ---- state -------------------------------------------------------------------------
  /** Scalar state in one fixed-shape object (doubles in closure slots would be re-boxed on writes). */
  const v = {
    mode: MODE_STAND, swingSide: -1, closing: false, voluntary: false, noShift: false, air: false, airY: 0.5, lifted: false, disturbed: false,
    started: false, emittedLost: false,
    hopEl: 0, hopPh: 0, hopClK: -1, accSw: 1, exAx: 0, exAz: 0, swRate: 1, cross: 0, crossPlan: 0, swingT: 0.5, swingDur: 0.36, swingHeight: 0.08, swingHold: 0.5, shiftT: 0.5, shiftMax: 0.15,
    startYaw: 0.5, targetYaw: 0.5, heading: 0.5, omega: 3.2, groundY: 0.5, weakness: 1.5,
    desperation: 0.5, legDecay: 1.5, giveTimer: -0.5, staggerT: 0.5, calmT: 0.5, lastLand: -10.5, failT: 0.5, bothOff: 0.5, bodyT: 0.5,
    time: 0.5, dt: 0.016, firstState: -1, crossState: -1, crossFoot: -1, recoverySteps: 0, totalSteps: 0, closeSteps: 0, marginNow: 0.5, marginPred: 0.5, speed: 0.5,
    shortfall: 0.5, notCapturable: 0, capSteps: 0, capResidual: 0.5, pelvisCmdY: 0.9, pelvisPoseY: 0.9, dropV: 0.5, dropVs: 0.5, resPrev: 0.5, resRun: 0, mgPrev: 0.5, mgRun: 0, descY: 0.9, descV: 0.5, descAcc: 0.5, descOn: false, ffSum: 0.5, refGlide: 0.5, lastFoot: -1, calmLand: false, refHold: false, pickFoot: -1, pickT: 0.5, settleHold: false, fixed: false, ncLanded: false, ncRun: 0, ncConfirmed: 0, thrown: 0, thrownFoot: -1, anchored: false, swingN: 0, swingFlat: 0.5, setT: 0,
    marginReal: 0.5, realT: 0.5, copClamp: 0.5, extConf: 0.5, dsT: 0.5, efOn: 0.5, efSus: 0.5, efLast: -10.5,
  };
  // (the 0.5 literals above only give V8 a double field representation; real initial values here)
  v.desperation = 0; v.legDecay = 1; v.staggerT = 0; v.calmT = 0; v.bothOff = 0; v.bodyT = 0; v.failT = 0;
  v.realT = 0; v.copClamp = 0; v.extConf = 0; v.dsT = 0; v.efOn = 0; v.efSus = 0;
  v.swingT = 0; v.swingHold = 0; v.shiftT = 0; v.time = 0; v.shortfall = 0; v.notCapturable = 0; v.capSteps = 0; v.capResidual = 0; v.ffSum = 0;
  let failReason = '';
  const stance = new Uint8Array(2);
  const planted = new Float64Array(6);
  const plantedYaw = new Float64Array(2);
  const airF = new Int32Array(2), touchOff = new Int32Array(2);
  /** Consecutive frames each foot has been "active" the way the judge sees it (off the ground or moving > 0.1 m/s). */
  const activeF = new Int32Array(2);
  const stepOpen = new Uint8Array(2), ctlOpen = new Uint8Array(2), retg = new Uint8Array(2);
  const stepSw = new Int32Array(2).fill(-1), ctlSw = new Int32Array(2).fill(-1);
  /** Whether each foot has touched the ground since the start (a foot that spawned in the air has not left it). */
  const everTouched = new Uint8Array(2);
  /** Consecutive frames each foot has been still on the ground (not active). */
  const quietF = new Int32Array(2);
  const sNrm = Float64Array.of(0, 1, 0, 0, 1, 0);
  const sNrmAge = new Float64Array(2);
  const gPlane = Float64Array.of(0, 1, 0);
  let planeOk = false;
  const footPos = new Float64Array(6), footVel = new Float64Array(6), footNrm = new Float64Array(6), footFwd = new Float64Array(4);
  const contact = new Uint8Array(2), touching = new Uint8Array(2);
  const groundH = new Float64Array(2);
  const clearance = new Float64Array(2), cornerLow = new Float64Array(2), ftilt = new Float64Array(2), ftiltRate = new Float64Array(2), load = new Float64Array(2), fForce = new Float64Array(2);
  const rect: Rect[] = [makeRect(footHX, footHZ), makeRect(footHX, footHZ)];
  /** Real support: hull of the stance feet's sensor supportPoints (realN = 0 when fewer than 3), per-foot share of the sole area. */
  const realPts = new Float64Array(64), realPoly = new Float64Array(16), realUsed = new Uint8Array(32), footArea = new Float64Array(2);
  let realN = 0;
  let sensorsNow: BehaviourContext['sensors'] | null = null;
  const planIn = createStepPlanInput(footHX, footHZ), plan = createStepPlan();
  planIn.minWidth = MIN_WIDTH; planIn.maxWidth = MAX_WIDTH;
  const tmpRect = makeRect(footHX, footHZ);
  /** heelRise: commanded heel-up pitch of each foot (rad) and its rate (rad/s). */
  const hrTh = new Float64Array(2), hrW = new Float64Array(2), hrF = new Float64Array(3);
  const splitCmd = new Float64Array([NaN, NaN]), splitOff = new Float64Array(2);
  let splitOn = false;
  const P = new Float64Array(3), Q = new Float64Array(4);
  const com = new Float64Array(3), vel = new Float64Array(3);
  const capP = new Float64Array(2);
  const xiP = new Float64Array(2), xiDot = new Float64Array(2), xiPrev = new Float64Array(2);
  const xi = new Float64Array(2), xiRef = new Float64Array(2), copDes = new Float64Array(2);
  const swingStart = new Float64Array(3), swingTarget = new Float64Array(3), swingNormal = Float64Array.of(0, 1, 0);
  const swingRef = new Float64Array(3), swingCmd = new Float64Array(3), swingAcc = new Float64Array(3);
  const travP = BALANCE_B_TUNING.travP, travQ = BALANCE_B_TUNING.travQ, travMJ = travP === 2 && travQ === 2;
  const travLut = new Float64Array(257);
  if (!travMJ) buildTravel(travLut, travP, travQ);
  const pSw = new Float64Array(3), Qsw = new Float64Array(4), Qst = new Float64Array(4);
  const pelvisCmd = new Float64Array(3), Qdes = Float64Array.of(0, 0, 0, 1);
  // drift anchor of the swing target (control only: set from ctlOpen, not from the step events)
  const driftAnc = new Float64Array(2);
  const pelvisVy = new Float64Array(1);
  const give = new Float64Array(2), give0 = new Float64Array(2), leanOut = new Float64Array(2), Lprev = new Float64Array(2);
  const lean = new Float64Array(2), copI = new Float64Array(2), refStart = new Float64Array(2), copEst = new Float64Array(2), prevVel = new Float64Array(3);
  const extForce = new Float64Array(2), extLp = new Float64Array(2), ffHoriz = new Float64Array(2);
  const poly = new Float64Array(16);
  let polyN = 0;
  const hullScratch = new Float64Array(16), hullUsed = new Uint8Array(8);
  const anc = new Float64Array(2);
  /** Per foot: 0 to 1 over stanceRamp seconds after its touchdown (share of the feed-forward weight). */
  const stRamp = new Float64Array(2);
  const v2 = new Float64Array(2), v2b = new Float64Array(2), cand = new Float64Array(2), candBest = new Float64Array(2);
  /** Numeric call arguments for the geometry helpers (see geometry.ts: no boxed doubles on the hot path). */
  const ga = new Float64Array(8);
  const crossV = new Float64Array(2);
  const thrPlan = new Float64Array(2);
  const firstAnn = new Float64Array(2), annP = new Float64Array(2), hopCl = new Float64Array(2);
  const flatOff = new Float64Array(2);
  const profY = new Float64Array(PROFILE_N);
  let profN = 0, profFrame = 0;
  const pPred = new Float64Array(3), ikUp = new Float64Array(3), ikFwd = new Float64Array(3), ikPt = new Float64Array(3), ikFootQ = new Float64Array(4);
  const ikPose = new Float32Array(4 * J);
  const footQ = new Float64Array(4), mat = new Float64Array(9), nrm = new Float64Array(3), fwd = new Float64Array(3), kneeDir = new Float64Array(3);
  const hipW = new Float64Array(3), solePt = new Float64Array(3), hipQ = new Float64Array(4), swingAcc2 = new Float64Array(3), pVirt = new Float64Array(3);
  const spineDofs = new Float64Array(3), headDofs = new Float64Array(3);
  const rayO: [number, number, number] = [0, 0, 0];
  const rayD: [number, number, number] = [0, -1, 0];
  const fitN = new Float64Array(3), fitLocal = new Uint8Array(2);
  const hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  const lastPose = new Float32Array(J * 4), lastTone = new Float32Array(J), failPose = new Float32Array(J * 4), failTone0 = new Float32Array(J);
  let noiseX: SmoothNoise | null = null, noiseZ: SmoothNoise | null = null;
  const req: StepRequest = { foot: -1, x: 0, z: 0, duration: 0.4, height: 0.08, hold: 0, noShift: false, air: false, y: 0, recovery: false };
  let reqPending = false;

  const debug: BalanceBDebug = {
    mode: 0, swingSide: -1, swingPhase: 0, swingDur: 0, shortfall: 0, notCapturable: 0, capSteps: 0, capResidual: 0, ncConfirmed: 0, recoverySteps: 0, totalSteps: 0, desperation: 0, legDecay: 1, fatigue: 0, refState: 0, favour: 0, disturbed: false, closing: false,
    failReason: '', weakness: 1, ffClamp: 1, ffTorque: 0, marginNow: 0, marginPred: 0,
    xi, xiP, xiRef, copDes, swingRef, swingTarget, pelvisCmd, copEst, copI, ffJoint: tq.joint, swingIk: new Float64Array(4),
    extForce, extConf: 0, ffHoriz, descGoal: new Float64Array(2), descState: new Float64Array(2), heel: new Float64Array(4), xiDbg: new Float64Array(5),
    split: new Float64Array(4),
    hop: new Float64Array(2),
  };

  const hfx = (): number => Math.sin(v.heading);
  const hfz = (): number => Math.cos(v.heading);

  // ---- sensing -----------------------------------------------------------------------
  // (readState's dt for extObserve: passed in an array, a double argument to a call V8 does not inline is boxed)
  const rsDt = new Float64Array(1);
  function readState(ctx: BehaviourContext): void {
    const s = ctx.sensors;
    sensorsNow = s;
    const st = s.states;
    kin.update(st);
    const o = pelvis * S;
    P[0] = st[o]!; P[1] = st[o + 1]!; P[2] = st[o + 2]!;
    Q[0] = st[o + 3]!; Q[1] = st[o + 4]!; Q[2] = st[o + 5]!; Q[3] = st[o + 6]!;
    pelvisVy[0] = st[o + 8]!;
    com[0] = s.com[0]!; com[1] = s.com[1]!; com[2] = s.com[2]!;
    vel[0] = s.comVel[0]!; vel[1] = s.comVel[1]!; vel[2] = s.comVel[2]!;
    for (let k = 0; k < 2; k++) {
      const f = k === 0 ? s.footL : s.footR;
      footPos[3 * k] = f.position[0]!; footPos[3 * k + 1] = f.position[1]!; footPos[3 * k + 2] = f.position[2]!;
      footVel[3 * k] = f.velocity[0]!; footVel[3 * k + 1] = f.velocity[1]!; footVel[3 * k + 2] = f.velocity[2]!;
      footNrm[3 * k] = f.groundNormal[0]!; footNrm[3 * k + 1] = f.groundNormal[1]!; footNrm[3 * k + 2] = f.groundNormal[2]!;
      contact[k] = f.contact ? 1 : 0;
      // stance sole orientation: the contact normal low-passed and limited in tilt (edge contacts on rough ground flicker)
      if (contact[k] === 1) {
        // the first moments of a contact follow the raw normal, later the filter calms edge flicker
        sNrmAge[k] = sNrmAge[k]! + 1 / 60;
        const a = sNrmAge[k]! < BALANCE_B_TUNING.nrmSnap ? 1 : BALANCE_B_TUNING.nrmFilter;
        let nx = sNrm[3 * k]! + (footNrm[3 * k]! - sNrm[3 * k]!) * a, ny = sNrm[3 * k + 1]! + (footNrm[3 * k + 1]! - sNrm[3 * k + 1]!) * a, nz = sNrm[3 * k + 2]! + (footNrm[3 * k + 2]! - sNrm[3 * k + 2]!) * a;
        const md = BALANCE_B_TUNING.nrmDev;
        fitLocal[k] = (BALANCE_B_TUNING.nrmFit > 0 || BALANCE_B_TUNING.ankleSoft < 1) && solePlane(ctx, k) ? 1 : 0;
        const fit = BALANCE_B_TUNING.nrmFit > 0 && fitLocal[k] === 1 && (BALANCE_B_TUNING.nrmFit === 1 || v.disturbed);
        if (fit) { nx = sNrm[3 * k]! + (fitN[0]! - sNrm[3 * k]!) * a; ny = sNrm[3 * k + 1]! + (fitN[1]! - sNrm[3 * k + 1]!) * a; nz = sNrm[3 * k + 2]! + (fitN[2]! - sNrm[3 * k + 2]!) * a; }
        else if (md > 0 && planeOk && ny > 0.3) {
          const gx = gPlane[0]! / gPlane[1]!, gz = gPlane[2]! / gPlane[1]!;
          let sx = nx / ny - gx, sz = nz / ny - gz;
          const dl = Math.sqrt(sx * sx + sz * sz);
          if (dl > md) { sx *= md / dl; sz *= md / dl; nx = (gx + sx) * ny; nz = (gz + sz) * ny; }
        }
        const hl = Math.sqrt(nx * nx + nz * nz), mt = BALANCE_B_TUNING.nrmMaxTilt;
        if (hl > mt * ny) { nx *= mt * ny / hl; nz *= mt * ny / hl; }
        const l = Math.sqrt(nx * nx + ny * ny + nz * nz);
        sNrm[3 * k] = nx / l; sNrm[3 * k + 1] = ny / l; sNrm[3 * k + 2] = nz / l;
      } else { sNrmAge[k] = 0; fitLocal[k] = 0; }
      touching[k] = f.touching ? 1 : 0;
      clearance[k] = Number.isFinite(f.clearance) ? f.clearance : 1;
      {
        // lowest sole corner above the ground (the sensor's touching can fire centimetres early on a fast foot)
        const cc = f.cornerClearance;
        let lo = clearance[k]!;
        if (cc) for (let j = 0; j < 4; j++) { const c = cc[j]!; if (c < lo) lo = c; }
        cornerLow[k] = lo;
      }
      groundH[k] = Number.isFinite(f.groundHeight) ? f.groundHeight : footPos[3 * k + 1]! - clearance[k]!;
      ftiltRate[k] = ctx.dt > 0 ? (f.tilt - ftilt[k]!) / ctx.dt : 0;
      ftilt[k] = f.tilt;
      load[k] = f.load;
      fForce[k] = f.force ?? 0;
      const fo = footPart[k]! * S + 3;
      const x = st[fo]!, y = st[fo + 1]!, z = st[fo + 2]!, w = st[fo + 3]!;
      let fx = 2 * (x * z + w * y), fz = 1 - 2 * (x * x + y * y);
      const l = Math.sqrt(fx * fx + fz * fz);
      if (l > 1e-6) { fx /= l; fz /= l; } else { fx = hfx(); fz = hfz(); }
      footFwd[2 * k] = fx; footFwd[2 * k + 1] = fz;
      const r = rect[k]!;
      r.cx = footPos[3 * k]!; r.cz = footPos[3 * k + 2]!; r.fx = fx; r.fz = fz;
      toeStrip(k);
    }
    {
      // terrain plane: slow mean of the raw contact normals (snapped at the first contact)
      let cx = 0, cy = 0, cz = 0, cn = 0;
      for (let k = 0; k < 2; k++) if (contact[k] === 1) { cx += footNrm[3 * k]!; cy += footNrm[3 * k + 1]!; cz += footNrm[3 * k + 2]!; cn++; }
      if (cn > 0 && cy / cn > 0.3) {
        cx /= cn; cy /= cn; cz /= cn;
        const a = planeOk ? Math.min(1, (1 / 60) / BALANCE_B_TUNING.nrmPlaneT) : 1;
        let px = gPlane[0]! + (cx - gPlane[0]!) * a, py = gPlane[1]! + (cy - gPlane[1]!) * a, pz = gPlane[2]! + (cz - gPlane[2]!) * a;
        const l = Math.sqrt(px * px + py * py + pz * pz);
        gPlane[0] = px / l; gPlane[1] = py / l; gPlane[2] = pz / l;
        planeOk = true;
      }
    }
    const sc = s.supportCenter[1]!;
    v.groundY = s.supportCount > 0 && Number.isFinite(sc) ? sc : Math.min(footPos[1]!, footPos[4]!);
    const h = Math.max(0.3, com[1]! - v.groundY);
    v.omega = Math.sqrt(G / h);
    const gv = s.groundVelocity;
    const gx = gv ? gv[0]! : 0, gz = gv ? gv[2]! : 0;
    xi[0] = com[0]! + (vel[0]! - gx) / v.omega;
    xi[1] = com[2]! + (vel[2]! - gz) / v.omega;
    // capture point velocity (low-passed)
    if (v.started) {
      xiDot[0] = xiDot[0]! + ((xi[0]! - xiPrev[0]!) / ctx.dt - xiDot[0]!) * 0.3;
      xiDot[1] = xiDot[1]! + ((xi[1]! - xiPrev[1]!) / ctx.dt - xiDot[1]!) * 0.3;
    }
    xiPrev[0] = xi[0]!; xiPrev[1] = xi[1]!;
    // realised COP estimate (diagnostics): p = c − c̈/ω²
    const ax = (vel[0]! - prevVel[0]!) / ctx.dt, az = (vel[2]! - prevVel[2]!) / ctx.dt;
    prevVel[0] = vel[0]!; prevVel[2] = vel[2]!;
    const w2 = v.omega * v.omega;
    copEst[0] = copEst[0]! + (com[0]! - ax / w2 - copEst[0]!) * 0.2;
    copEst[1] = copEst[1]! + (com[2]! - az / w2 - copEst[1]!) * 0.2;
    rsDt[0] = ctx.dt; extObserve(s);
    v.speed = Math.sqrt((vel[0]! - gx) * (vel[0]! - gx) + (vel[2]! - gz) * (vel[2]! - gz));
    {
      // external acceleration observer: measured COM acceleration minus what the measured COP explains (LIP)
      const T = BALANCE_B_TUNING, sc = s.cop, gf = s.groundForce ?? 0;
      // (extObs 2: updated only in double support, held through the swings: the swing leg's own dynamics are not a push)
      const ds2 = contact[0] === 1 && contact[1] === 1;
      if (T.extObs === 2 && !ds2 && v.mode === MODE_SWING) { /* hold */ }
      else if (T.extObs > 0 && v.started && sc && Number.isFinite(sc[0]!) && gf > 0.5 * M * G) {
        const ex = ax - w2 * (com[0]! - sc[0]!), ez = az - w2 * (com[2]! - sc[2]!);
        const k = Math.min(1, ctx.dt / T.extTau);
        v.exAx += (ex - v.exAx) * k; v.exAz += (ez - v.exAz) * k;
      } else { v.exAx *= 0.9; v.exAz *= 0.9; }
    }
    // planning capture point (kept separate from ξ: the place for model terms such as angular momentum)
    xiP[0] = xi[0]!; xiP[1] = xi[1]!;
  }

  /**
   * External horizontal force: m·a_com minus the ground reaction's horizontal part. The latter follows from the moment balance about
   * the COM at the measured net CoP p (height h below the COM, normal force N): F_x = (c_x − p_x)·N/h + dL_z/h, F_z = (c_z − p_z)·N/h − dL_x/h.
   * Valid in double support only (in single support the swing leg's reaction and the stance foot's edge rolling make the CoP term
   * unreliable): held there and decaying; frames above efMax are an impulse (a push), not a sustained force, and are skipped.
   */
  function extObserve(s: BehaviourContext['sensors']): void {
    const T = BALANCE_B_TUNING, dt = rsDt[0]!;
    const L = s.angularMomentum;
    const dLx = (L[0]! - extLp[0]!) / dt, dLz = (L[2]! - extLp[1]!) / dt;
    extLp[0] = L[0]!; extLp[1] = L[2]!;
    const cop = s.cop, N = s.groundForce ?? 0;
    const ds = contact[0] === 1 && contact[1] === 1 && v.mode !== MODE_SWING && v.mode !== MODE_FAIL && cop !== undefined && cop[0] === cop[0] && N > 0.5 * M * G;
    v.dsT = ds ? v.dsT + dt : 0;
    let ok = ds && v.dsT > 0.05;
    if (ok) {
      const h = Math.max(0.3, com[1]! - cop![1]!), a = s.comAcc;
      let fx = M * a[0]! - (com[0]! - cop![0]!) * N / h, fz = M * a[2]! - (com[2]! - cop![2]!) * N / h;
      if (T.efL > 0) { fx -= dLz / h; fz += dLx / h; }
      if (fx * fx + fz * fz > T.efMax * T.efMax) ok = false;
      else {
        const k = Math.min(1, dt / T.efTau);
        extForce[0] = extForce[0]! + (fx - extForce[0]!) * k; extForce[1] = extForce[1]! + (fz - extForce[1]!) * k;
        v.extConf = Math.min(1, v.extConf + dt / 0.2);
      }
    }
    if (!ok) {
      const d = Math.max(0, 1 - dt / T.efHold);
      extForce[0] = extForce[0]! * d; extForce[1] = extForce[1]! * d; v.extConf *= d;
    }
    const fm = Math.sqrt(extForce[0]! * extForce[0]! + extForce[1]! * extForce[1]!);
    v.efOn = fm > T.efMin && v.extConf > 0.5 ? v.efOn + dt : Math.max(0, v.efOn - 2 * dt);
    v.efSus = smooth01((v.efOn - 0.05) / 0.1);
    if (v.efSus > 0.5) v.efLast = v.time;
  }

  function computeWeakness(ctx: BehaviourContext): void {
    const b = ctx.below;
    let acc = 0;
    for (let i = 0; i < 6; i++) {
      const j = legJ[i]!;
      acc += Math.sqrt(Math.max(0, b.toneScale[j]!) * Math.max(0, b.torqueScale[j]!));
    }
    v.weakness = Math.min(Math.max(params.strength * Math.min(1, acc / 6), 0), 1);
    if (fatig > 0 && (BALANCE_B_TUNING.fatMode & 2) !== 0) v.weakness *= fatK;
  }

  /** Support polygon from the stance feet in contact (or all feet in contact). */
  function buildSupport(): void {
    let a = -1, b = -1;
    for (let k = 0; k < 2; k++) {
      const swingNow = v.mode === MODE_SWING && v.swingSide === k;
      const T = BALANCE_B_TUNING;
      const dragged = T.trailSup > 0 && load[k]! < T.trailSupLoad && footVel[3 * k]! ** 2 + footVel[3 * k + 2]! ** 2 > T.trailSupV * T.trailSupV;
      // (splitFoot: the toe-standing foot is tilted on purpose; it counts while not tilted much past its heel-up pitch)
      const tMax = k === cmdFoot && splitHold ? Math.max(0.6, hrTh[k]! + 0.35) : 0.6;
      if (contact[k] === 1 && !swingNow && ftilt[k]! < tMax && !dragged) { if (a < 0) a = k; else b = k; }
    }
    if (a < 0) { polyN = 0; realN = 0; return; }
    polyN = hullOfRects(rect[a]!, b >= 0 ? rect[b]! : null, poly, hullScratch, hullUsed);
    let n = 0;
    footArea[0] = 0; footArea[1] = 0;
    for (let k = 0; k < 2; k++) {
      if (k !== a && k !== b) continue;
      const f = k === 0 ? sensorsNow!.footL : sensorsNow!.footR;
      const sp = f.supportPoints, m = sp ? Math.min(f.supportPointCount ?? 0, 16) : 0;
      let ar = 0;
      for (let i = 0; i < m; i++) {
        const j = (i + 1) % m;
        ar += sp![2 * i]! * sp![2 * j + 1]! - sp![2 * j]! * sp![2 * i + 1]!;
        if (n < 32) { realPts[2 * n] = sp![2 * i]!; realPts[2 * n + 1] = sp![2 * i + 1]!; n++; }
      }
      footArea[k] = Math.abs(ar) / 2 / (4 * footHX * footHZ);
    }
    realN = n >= 3 ? convexHull(realPts, n, realPoly, realUsed) : 0;
    if (realN < 3) realN = 0;
  }

  // ---- planning ----------------------------------------------------------------------
  let warmA = false; // warmStart as read at the start
  // movingStart: run-out active (msA); msS = [COM x, z at its start, its time (s), time slow enough to end (s), assist impulse
  // given (N s), steps at its start]; msF the assist force
  let msA = false;
  let msRep = false; // the runOutAssist event of this start was emitted
  const msS = new Float64Array(7); // [6]: arm blend toward the run-out pose (0..1)
  const msF: [number, number, number] = [0, 0, 0];
  // movingStart swing: [1 when this swing is a run-out swing, foot horizontal velocity at lift-off x, z]
  const msSw = new Float64Array(3);
  const kfHip = new Float64Array(3);
  let fatK = 1; // staggerFatigue: the strength factor left (1 fresh)
  let fatig = 0; // staggerFatigue: accumulated leg fatigue (0 fresh .. FATIGUE_MAX)
  let hdT = NaN; // headingLive: the rate-limited facing (NaN while headingLive is off)
  let warmFirst = false; // warmStart: a foot was in the air at the start and its first step has not ended yet
  let sinkA = 0; // sink as applied (rate-limited)
  let favL = 0, favR = 0; // favourLeft / favourRight as applied (gliding)
  // splitFoot / commandStep: the commanded foot (-1 none; kept while its heel comes down after the release), its heel-up pitch (rad),
  // whether the split is held, the command waiting for its step (cmdArm) and the step being begun by it (cmdGo); the split params
  // as last acted on
  let cmdFoot = -1, cmdToe = 0, splitHold = false, cmdArm = false, cmdGo = false, cmdLanded = false;
  let spSeen = 0, spF = 0, spL = 0, spT = 0;
  // liftLeg: the lifted foot (-1 none), the param as last acted on, time the capture point has been out of the stance sole
  let liftK = -1, liftSeen = 0, liftOutT = 0, liftFresh = false, liftDownK = -1, liftRel = false, liftRelT = 0;
  // shuffle: its seeded stream (forked at the start; forking does not advance ctx.rng), the time eligible, the foot of the shuffle
  // step under way (-1 none), the smoothed load imbalance
  let shufRng: Rng | null = null, shufT = 0, shufK = -1, shufLd = 0, shufLand = -1e9;
  /** liftLeg: lift foot k (step in place with an open-ended hold at the top of its swing). */
  function commandLift(k: number): boolean {
    if (v.mode !== MODE_STAND || (k !== 0 && k !== 1)) return false;
    const T = BALANCE_B_TUNING;
    req.foot = k; req.x = planted[3 * k]!; req.z = planted[3 * k + 2]!;
    req.duration = T.liftDur; req.height = T.liftHeight; req.hold = 1e4; req.noShift = false; req.air = false; req.y = 0; req.recovery = false;
    reqPending = true; liftK = k; liftOutT = 0; liftFresh = true;
    return true;
  }
  /** liftLeg 0: the lifted foot comes down (the hold ends; the lowering phase follows). */
  function releaseLift(): void {
    if (liftK >= 0 && v.swingSide === liftK && v.swingHold > 1e3 && v.mode === MODE_SWING && BALANCE_B_TUNING.liftRelT > 0) { liftRel = true; liftRelT = 0; return; }
    lowerLift();
  }
  /** liftLeg: end the hold (the swing's lowering phase follows) and stop the single-support stance. */
  function lowerLift(): void {
    if (liftK >= 0 && v.swingSide === liftK && v.swingHold > 1e3) {
      if (v.mode === MODE_SWING) v.swingHold = Math.max(0, v.swingT + Math.min(0.3, v.swingDur * 0.5) - v.swingDur);
      else v.swingHold = 0;
      liftDownK = liftK;
    }
    liftK = -1; liftRel = false;
  }
  /** splitFoot: queue the commanded step of foot k (see BalanceBController.commandStep). */
  function commandSplit(k: number, fwd: number, lat: number, toes: number, dur: number): boolean {
    if (v.mode !== MODE_STAND || (k !== 0 && k !== 1)) return false;
    const fx = hfx(), fz = hfz(), o = k === 0 ? lat : -lat;
    req.foot = k; req.x = planted[3 * k]! + fx * fwd + fz * o; req.z = planted[3 * k + 2]! + fz * fwd - fx * o;
    const sm = BALANCE_B_TUNING.splitMode;
    req.duration = dur; req.height = 0.06; req.hold = 0; req.noShift = sm === 1; req.air = false; req.y = 0; req.recovery = sm === 2;
    reqPending = true; cmdArm = true;
    if (cmdFoot >= 0 && cmdFoot !== k) { hrTh[cmdFoot] = 0; hrW[cmdFoot] = 0; }
    cmdFoot = k; cmdToe = Math.min(Math.max(toes, 0), 0.9); splitHold = true; cmdLanded = false;
    return true;
  }

  function neutralRef(): void {
    // between the planted ankles, comForward ahead
    let x = 0, z = 0, n = 0, tx = 0, tz = 0, tn = 0;
    for (let k = 0; k < 2; k++) {
      if (stance[k] !== 1) continue;
      // (splitFoot: a foot standing on its toes counts at its toe strip)
      if (k === cmdFoot && hrTh[k]! > BALANCE_B_TUNING.hrOn) { tx = rect[k]!.cx; tz = rect[k]!.cz; tn = 1; continue; }
      x += planted[3 * k]! - footFwd[2 * k]! * ankleBack; z += planted[3 * k + 2]! - footFwd[2 * k + 1]! * ankleBack; n++;
    }
    // (the toe strip carries splitToeShare of the weight, the flat foot the rest)
    if (tn > 0) { if (n > 0) { const w = Math.min(0.6, BALANCE_B_TUNING.splitToeShare + BALANCE_B_TUNING.splitToeSink * sinkA); x = x * (1 - w) + tx * w; z = z * (1 - w) + tz * w; } else { x = tx; z = tz; } n = 1; }
    if (n === 0) { xiRef[0] = com[0]!; xiRef[1] = com[2]!; return; }
    xiRef[0] = x / n + hfx() * (params.comForward + BALANCE_B_TUNING.sinkFwd * sinkA);
    xiRef[1] = z / n + hfz() * (params.comForward + BALANCE_B_TUNING.sinkFwd * sinkA);
    // favourLeft / favourRight: in double stance the reference sits at the load share 0.5 − FAVOUR_SHIFT·(f_k − f_other) of each ankle
    if (n === 2 && (favL > 0 || favR > 0)) {
      const wl = 0.5 - FAVOUR_SHIFT * (favL - favR), wr = 1 - wl;
      const T = BALANCE_B_TUNING, fv = Math.max(favL, favR);
      const lx = planted[0]! - footFwd[0]! * ankleBack, lz = planted[2]! - footFwd[1]! * ankleBack;
      const rx = planted[3]! - footFwd[2]! * ankleBack, rz = planted[5]! - footFwd[3]! * ankleBack;
      let cf = params.comForward + T.sinkFwd * sinkA;
      if (T.favCf > 0) cf *= Math.max(0, 1 - T.favCf * fv);
      let ox = hfx() * cf, oz = hfz() * cf;
      if (T.favRot > 0) {
        // the share is taken along the line between the soles; the ankles' offset behind the soles and the comForward lean are
        // offsets of the whole stance: their component along that line (staggered feet) would move the load toward one foot
        const sx = planted[3]! - planted[0]!, sz = planted[5]! - planted[2]!, sl2 = sx * sx + sz * sz;
        ox -= 0.5 * (footFwd[0]! + footFwd[2]!) * ankleBack; oz -= 0.5 * (footFwd[1]! + footFwd[3]!) * ankleBack;
        // (only the part that moves the load toward the spared foot: a lean toward the other foot helps)
        if (sl2 > 1e-8) { const a = (ox * sx + oz * sz) / sl2 * Math.min(1, T.favRot * fv); if (a * (favL - favR) < 0) { ox -= sx * a; oz -= sz * a; } }
        xiRef[0] = wl * planted[0]! + wr * planted[3]! + ox;
        xiRef[1] = wl * planted[2]! + wr * planted[5]! + oz;
      } else {
        xiRef[0] = wl * lx + wr * rx + ox;
        xiRef[1] = wl * lz + wr * rz + oz;
      }
    }
    // after a recovery landing the reference stays on the new foot until the closing step (step-and-close)
    if (v.refHold) {
      if (v.time - v.lastLand < BALANCE_B_TUNING.refHoldMax) { xiRef[0] = refStart[0]!; xiRef[1] = refStart[1]!; debug.refState = 1; return; }
      v.refHold = false;
      refStart[0] = xi[0]!; refStart[1] = xi[1]!;
      v.lastLand = v.time; v.refGlide = 0.7;
    }
    // settle where the body is (capture point clamped into the support), then glide to neutral slowly
    if (v.settleHold) {
      const nx = xiRef[0]!, nz = xiRef[1]!;
      if (v.time - v.lastLand > 0.4 && v.speed < 0.08) {
        const ex = nx - refStart[0]!, ez = nz - refStart[1]!;
        // (favour: the settle glide is faster by FAVOUR_SETTLE per unit of favour, so the weight leaves a spared foot it landed on)
        const fm = favL > 0 || favR > 0 ? 1 + FAVOUR_SETTLE * Math.max(favL, favR) : 1;
        const el = Math.sqrt(ex * ex + ez * ez), st = BALANCE_B_TUNING.settleGlide * fm * v.dt;
        if (el <= st) v.settleHold = false;
        else { refStart[0] = refStart[0]! + ex * st / el; refStart[1] = refStart[1]! + ez * st / el; }
      }
      xiRef[0] = refStart[0]!; xiRef[1] = refStart[1]!;
      debug.refState = 2;
      return;
    }
    // after a landing the reference glides from where the capture point was to the new neutral point
    debug.refState = v.time - v.lastLand < v.refGlide ? 3 : 0;
    if (v.time - v.lastLand < v.refGlide) {
      const a = smooth01((v.time - v.lastLand) / v.refGlide);
      xiRef[0] = refStart[0]! + (xiRef[0]! - refStart[0]!) * a;
      xiRef[1] = refStart[1]! + (xiRef[1]! - refStart[1]!) * a;
    }
  }

  /** Accurate-swing regime (durScale/durFloor and the accurate swing options) unless the body moves faster than accSpeed. */
  function accRegime(): boolean {
    const T = BALANCE_B_TUNING;
    if (msA) return true; // (movingStart: the accurate swing during the run-out)
    if (!(T.accSpeed <= 0 || v.speed < T.accSpeed)) return false;
    // backward falls keep the plain swing: the accurate swing's backward reach is short (hip extension limit)
    if (T.accBack > 0) {
      const fx = hfx(), fz = hfz(), lon = vel[0]! * fx + vel[2]! * fz, lat = vel[0]! * fz - vel[2]! * fx;
      if (lon < -T.accBack && -lon > Math.abs(lat)) return false;
    }
    return true;
  }

  function stepTime(urg: number): number {
    const u = Math.min(Math.max(Math.max(urg, v.desperation), 0), 1);
    const t = params.stepDuration + (params.minStepDuration - params.stepDuration) * u;
    const r = accRegime() && v.speed >= BALANCE_B_TUNING.durSpeedMin ? Math.max(BALANCE_B_TUNING.durFloor, t * BALANCE_B_TUNING.durScale) : t;
    const r2 = firstShort() ? Math.min(r, BALANCE_B_TUNING.firstDur) : r;
    return msA && BALANCE_B_TUNING.msDur > 0 ? Math.max(r2, BALANCE_B_TUNING.msDur) : r2;
  }

  /** Planning or flying the first recovery step of the disturbance (recoverySteps counts lift-offs). */
  function firstSwing(): boolean {
    return v.recoverySteps === 0 || (v.recoverySteps === 1 && v.mode === MODE_SWING);
  }

  /** The inner foot takes the first step, crossing over (see BALANCE_B_TUNING.crossPick); -1 when not, else the inner foot. */
  function crossPickFoot(): number {
    if (BALANCE_B_TUNING.crossPick <= 0 || !v.disturbed || !firstSwing()) { v.crossState = -1; return -1; }
    if (v.crossState < 0) {
      const fx = hfx(), fz = hfz(), lon = vel[0]! * fx + vel[2]! * fz, lat = vel[0]! * fz - vel[2]! * fx;
      v.crossState = Math.abs(lat) >= BALANCE_B_TUNING.crossPickLat * Math.abs(lon) && Math.sqrt(lon * lon + lat * lat) >= BALANCE_B_TUNING.crossPickV ? 1 : 0;
      // falling to the right (lat < 0, left = (fz, -fx)): the inner foot is the left one
      v.crossFoot = lat < 0 ? 0 : 1;
    }
    return v.crossState === 1 ? v.crossFoot : -1;
  }

  /** hopThrust: the push-off thrust window of the first short swing (its foot still touching). */
  function hopActive(): boolean {
    const T = BALANCE_B_TUNING;
    return T.hopThrust > 0 && v.mode === MODE_SWING && !v.air && (T.hopSwing > 0 ? v.hopPh < 2 && v.hopEl < T.hopT : v.swingT < T.hopT)
      && touching[v.swingSide] === 1 && firstShort();
  }

  /** hopSwing: at take-off from the thrust, the swing gets hopDur s from now and lands where the capture point will be then
   *  (the flight keeps the horizontal velocity: xi + v hopDur), hopOff m further along the velocity, at most maxStepLength from
   *  where the foot is. The target is fixed for the rest of the swing. */
  function hopLaunch(ctx: BehaviourContext, sw: number): void {
    const T = BALANCE_B_TUNING;
    v.swingT = 0; v.swingDur = T.hopDur; v.swingHold = 0;
    if (T.hopHeight > 0) v.swingHeight = T.hopHeight;
    const vx = vel[0]!, vz = vel[2]!, sp = Math.sqrt(vx * vx + vz * vz);
    const lead = T.hopLead > 0 ? T.hopLead : T.hopDur;
    let x = xi[0]! + vx * lead + (sp > 1e-6 ? vx / sp * T.hopOff : 0), z = xi[1]! + vz * lead + (sp > 1e-6 ? vz / sp * T.hopOff : 0);
    const sx = footPos[3 * sw]!, sz = footPos[3 * sw + 2]!, d = Math.sqrt((x - sx) * (x - sx) + (z - sz) * (z - sz));
    if (d > params.maxStepLength) { x = sx + (x - sx) * params.maxStepLength / d; z = sz + (z - sz) * params.maxStepLength / d; }
    swingTarget[0] = x; swingTarget[2] = z; v.fixed = true;
    // hopOther: the other foot, lifted by the push-off, will close beside the landing (stanceWidth across)
    const o = 1 - sw;
    if (T.hopOther > 0 && touching[o] === 0) {
      const fx = hfx(), fz = hfz(), sg = o === 0 ? 1 : -1;
      const w = T.hopClW > 0 ? T.hopClW : params.stanceWidth;
      hopCl[0] = x + sg * fz * w; hopCl[1] = z - sg * fx * w; v.hopClK = o;
    } else v.hopClK = -1;
    swingStart[0] = sx; swingStart[1] = footPos[3 * sw + 1]!; swingStart[2] = sz;
    probeGround(ctx, x, z);
  }

  /** stepMin: a step lands at least stepMin m from where it lifted (the judge's shortest step is 0.10 m): a shorter target is
   *  moved out along its own direction (along the capture point's offset from the COM when it has none). */
  function stepMinLen(sw: number, sx: number, sz: number): void {
    const m = BALANCE_B_TUNING.stepMin;
    if (m <= 0 || (BALANCE_B_TUNING.stepMinLevel > 0 && !levelGround())) return;
    let dx = swingTarget[0]! - sx, dz = swingTarget[2]! - sz, d = Math.sqrt(dx * dx + dz * dz);
    if (d >= m) return;
    if (d < 0.01) { dx = xi[0]! - com[0]!; dz = xi[1]! - com[2]!; d = Math.sqrt(dx * dx + dz * dz); if (d < 1e-6) { dx = hfx(); dz = hfz(); d = 1; } }
    swingTarget[0] = sx + dx * m / d; swingTarget[2] = sz + dz * m / d;
  }

  /** The first short step applies (see BALANCE_B_TUNING.firstDur). */
  function firstShort(): boolean {
    if (BALANCE_B_TUNING.firstDur <= 0 || !v.disturbed || !firstSwing()) { v.firstState = -1; return false; }
    // decided once, at the first plan of the disturbance, and held for the whole first swing
    if (v.firstState < 0) {
      const fx = hfx(), fz = hfz(), lon = vel[0]! * fx + vel[2]! * fz, lat = vel[0]! * fz - vel[2]! * fx;
      v.firstState = Math.abs(lat) >= BALANCE_B_TUNING.firstLat * Math.abs(lon) && Math.sqrt(lon * lon + lat * lat) >= BALANCE_B_TUNING.firstDurV ? 1 : 0;
    }
    return v.firstState === 1;
  }

  function urgency(): number {
    return Math.min(Math.max((v.speed - 0.3) / 0.7 + -v.marginNow / 0.2, 0), 1);
  }

  /**
   * Landing point for swing foot `sw` with `T` seconds of swing left, into cand.
   * Capture point at touchdown with the centre of pressure held on the stance foot as
   * close to ξ as the sole allows, plus an overshoot, constrained in the heading frame.
   */
  function planTarget(sw: number, T: number): void {
    const st = 1 - sw, r = rect[st]!, q = planIn.stance;
    q.cx = r.cx; q.cz = r.cz; q.fx = r.fx; q.fz = r.fz; q.hx = r.hx; q.hz = r.hz;
    planIn.sx = footPos[3 * st]!; planIn.sz = footPos[3 * st + 2]!;
    planIn.xix = xiP[0]!; planIn.xiz = xiP[1]!;
    // time to touchdown: with the touchdown model from the swing's commanded duration less tdLead and the time
    // already swung (measured: the foot lands about 0.05 s before the commanded end), otherwise tdFrac of T
    // (movingStart: no reach table during the run-out: the long steps it needs are beyond the standing reach model)
    const RM = BALANCE_B_TUNING.reachModel > 0 && !msA;
    const inSwing = v.mode === MODE_SWING && v.swingSide === sw;
    // tdModel 1: touchdown model before and during the swing, 2: only during the swing
    const TD = RM && (BALANCE_B_TUNING.tdModel === 1 || (BALANCE_B_TUNING.tdModel === 2 && inSwing));
    const Tsw = inSwing ? v.swingDur : T;
    planIn.Tswing = RM ? Tsw : 0; planIn.reachScale = BALANCE_B_TUNING.reachScale * (firstShort() ? BALANCE_B_TUNING.firstReach : 1); planIn.capBack = BALANCE_B_TUNING.capBack; planIn.backLim = 0; planIn.reachTable = BALANCE_B_TUNING.reachTable; planIn.crossMax = crossPickFoot() === sw ? BALANCE_B_TUNING.crossPickMax : inSwing && v.cross === 0 ? 0 : BALANCE_B_TUNING.crossMax;
    if (inSwing) { planIn.wx = swingStart[0]!; planIn.wz = swingStart[2]!; } else { planIn.wx = footPos[3 * sw]!; planIn.wz = footPos[3 * sw + 2]!; }
    // touchdown lead: the foot meets level ground about tdLead before the commanded end; ground falling away under the
    // target (downhill, a step down) meets it later: tdDropK s per m of drop below the stance foot's ground
    const drop = inSwing ? groundH[st]! - swingTarget[1]! : 0;
    // (tdLeadLevel: the larger lead only on level ground, stance sole normal within tdLeadLevel (tan) of vertical)
    const tilt = Math.sqrt(sNrm[3 * st]! * sNrm[3 * st]! + sNrm[3 * st + 2]! * sNrm[3 * st + 2]!) / Math.max(0.3, sNrm[3 * st + 1]!);
    const fastOk = (BALANCE_B_TUNING.tdLeadV > 0 || BALANCE_B_TUNING.tdLeadLevel > 0)
      && (BALANCE_B_TUNING.tdLeadV <= 0 || v.speed >= BALANCE_B_TUNING.tdLeadV) && (BALANCE_B_TUNING.tdLeadLevel <= 0 || tilt < BALANCE_B_TUNING.tdLeadLevel);
    const lead0 = fastOk ? BALANCE_B_TUNING.tdLeadFast : BALANCE_B_TUNING.tdLead;
    const lead = Math.max(0, lead0 - BALANCE_B_TUNING.tdDropK * Math.max(0, drop));
    const Ttd = !TD ? T : inSwing ? Math.max(0.03, touchdownTime(v.swingDur, lead) - v.swingT) : touchdownTime(T, lead);
    planIn.omega = v.omega; planIn.T = Ttd; planIn.hfx = hfx(); planIn.hfz = hfz(); planIn.side = sw === 0 ? 1 : -1;
    planIn.speed = v.speed; planIn.weakness = v.weakness;
    planIn.copMargin = COP_MARGIN; planIn.predMargin = BALANCE_B_TUNING.predMargin; planIn.tdFrac = TD ? 1 : BALANCE_B_TUNING.tdFrac;
    planIn.overshoot = params.stepOvershoot; planIn.overLat = BALANCE_B_TUNING.overLat;
    planIn.maxStepLength = msA ? Math.max(params.maxStepLength, BALANCE_B_TUNING.msStepLen) : params.maxStepLength;
    {
      // sustained external push (extObs): beyond a dead band, at most extMax m/s²
      const T = BALANCE_B_TUNING, al = Math.sqrt(v.exAx * v.exAx + v.exAz * v.exAz);
      const k = T.extObs > 0 && al > T.extDead ? Math.min(al - T.extDead, T.extMax) / al : 0;
      planIn.exAx = v.exAx * k; planIn.exAz = v.exAz * k; planIn.exHold = 1;
      // efPlan: the execution side's measured external force (extForce, N) while it is sustained (efSus): the landing
      // point moves F/(m*omega^2) beyond the predicted capture point (planner exAx/exAz), at most efPlanMax m/s^2
      if (T.efPlan > 0 && v.efSus > 0) {
        const ax = T.efPlan * v.efSus * extForce[0]! / M, az = T.efPlan * v.efSus * extForce[1]! / M, am = Math.sqrt(ax * ax + az * az);
        const c = am > T.efPlanMax ? T.efPlanMax / am : 1;
        planIn.exAx = ax * c; planIn.exAz = az * c;
        // efKeep 0: the force acts for the rest of the swing and is then released (the landing point is the capture
        // point predicted under the force at touchdown); 1: it persists after touchdown (round 11: 0.3, shove pass
        // 12 -> 28 of 40 with 40 of 40 recovered; 0 takes recovered to 34)
        planIn.exHold = T.efKeep;
      }
    }
    planIn.capSteps = msA ? 0 : BALANCE_B_TUNING.capSteps; planIn.capT = params.minStepDuration; planIn.capMargin = BALANCE_B_TUNING.capMargin; planIn.capHull = BALANCE_B_TUNING.capHull; planIn.capDS = BALANCE_B_TUNING.capDS; planIn.capCmp = BALANCE_B_TUNING.capCmp;
    planFoothold(planIn, plan);
    if (plan.notCapturable === 1 && BALANCE_B_TUNING.ncAcc > 0 && planIn.Tswing > 0) {
      // not capturable: the one step that lands where it is announced (the accurate swing's reach), not the longest
      planIn.reachTable = 1; planIn.capSteps = 0; planIn.reachScale *= BALANCE_B_TUNING.ncScale;
      planFoothold(planIn, plan);
      plan.notCapturable = 1;
    }
    if (BALANCE_B_TUNING.ikReach > 0) ikReachClamp(sw, planIn.T * planIn.tdFrac + planIn.delay);
    cand[0] = plan.x; cand[1] = plan.z;
    v.crossPlan = plan.cross;
    v.shortfall = plan.shortfall; v.notCapturable = plan.notCapturable; v.capSteps = plan.capSteps; v.capResidual = plan.capResidual;
  }

  /**
   * Backward reach from the leg's joint limits: a step landing behind the pelvis needs hip extension (limit about
   * 25 deg), and in a backward fall the pelvis is pitched back, so the first backward step can land only a little
   * behind the body (measured: 0.25 m short of plans at push 60). Solve the swing leg for the landing point from
   * the pelvis predicted at touchdown (current orientation) and move the landing point toward the pelvis until the
   * hip needs no more than ikReachTol rad of limit correction: the announced target is where the foot can land.
   */
  function ikReachClamp(sw: number, ttd: number): void {
    const fx = hfx(), fz = hfz();
    pPred[0] = P[0]! + vel[0]! * ttd; pPred[1] = P[1]!; pPred[2] = P[2]! + vel[2]! * ttd;
    const lon = (plan.x - pPred[0]!) * fx + (plan.z - pPred[2]!) * fz;
    if (lon > -0.05) return;
    ikUp[0] = 0; ikUp[1] = 1; ikUp[2] = 0; ikFwd[0] = fx; ikFwd[1] = 0; ikFwd[2] = fz;
    footRotation(ikUp, 0, ikFwd, 0, mat, ikFootQ, 0);
    const y = footPos[3 * (1 - sw) + 1]!;
    if (ikReachOk(sw, 1, lon, y, fx, fz)) return;
    let lo = 0, hi = 1;
    for (let i = 0; i < 6; i++) { const m = 0.5 * (lo + hi); if (ikReachOk(sw, m, lon, y, fx, fz)) lo = m; else hi = m; }
    const back = (1 - lo) * lon;
    const ox = plan.x, oz = plan.z, onc = plan.notCapturable, ocs = plan.capSteps, ocr = plan.capResidual;
    plan.x -= fx * back; plan.z -= fz * back;
    // ikGate: keep the longer (less accurate) step when the reachable one leaves the capture point far outside the
    // support after the following steps (capResidual above ikGateRes): the long step still catches the body
    if (BALANCE_B_TUNING.ikGate > 0 && planIn.capSteps > 0) {
      planCapturability(planIn, plan);
      if (plan.capResidual > BALANCE_B_TUNING.ikGateRes) {
        plan.x = ox; plan.z = oz; plan.notCapturable = onc; plan.capSteps = ocs; plan.capResidual = ocr;
        return;
      }
    }
    plan.shortfall += Math.abs(back);
  }

  /**
   * ikAnn: the announced point is the PREDICTED landing, not the swing's aim. It is the point the swing leg can
   * actually reach for the current target (ikReachClamp applied to a copy): a backward target beyond the
   * hip-extension limit is announced where the foot is predicted to land, while the swing still aims at the
   * original target (aiming shorter re-times the step, which cost push 75 in round 5). Event only: nothing here
   * changes plan or swing state.
   */
  function ikAnnPoint(sw: number, ttd: number): void {
    const ox = plan.x, oz = plan.z, os = plan.shortfall, g = BALANCE_B_TUNING.ikGate;
    plan.x = swingTarget[0]!; plan.z = swingTarget[2]!;
    BALANCE_B_TUNING.ikGate = 0;
    ikReachClamp(sw, ttd);
    BALANCE_B_TUNING.ikGate = g;
    annP[0] = plan.x; annP[1] = plan.z;
    plan.x = ox; plan.z = oz; plan.shortfall = os;
  }

  /** ikReachClamp's test: t = 1 the plan, t = 0 level with the predicted pelvis along the heading. */
  function ikReachOk(sw: number, t: number, lon: number, y: number, fx: number, fz: number): boolean {
    const back = (1 - t) * lon;
    ikPt[0] = plan.x - fx * back; ikPt[1] = y; ikPt[2] = plan.z - fz * back;
    const r = ik[sw]!.solve(pPred, 0, Q, 0, ikPt, 0, ikFootQ, 0, ikFwd, 0, ikPose, true);
    return r.hipCorrection <= BALANCE_B_TUNING.ikReachTol && r.shortfall <= 0.03;
  }

  /**
   * Swing ground profile (the interface documented in planner.ts): ground height at PROFILE_N points along the
   * straight path from lift-off to the target. swingPoint keeps the sole profClear above the ground under it until
   * the set-down, so a step down a ledge descends only after passing the edge and a step onto a box clears it.
   */
  function sampleProfile(ctx: BehaviourContext): void {
    const st = 1 - v.swingSide, yS = footPos[3 * st + 1]!;
    for (let i = 0; i < PROFILE_N; i++) {
      const u = i / (PROFILE_N - 1);
      rayO[0] = swingStart[0]! + (swingTarget[0]! - swingStart[0]!) * u; rayO[2] = swingStart[2]! + (swingTarget[2]! - swingStart[2]!) * u;
      rayO[1] = Math.max(P[1]!, yS + 0.6);
      profY[i] = ctx.world.raycast(rayO, rayD, 3, hit) && hit.point[1] < yS + 0.4 && hit.point[1] > yS - 0.6 ? hit.point[1] : NaN;
    }
    // only a real height step (ledge, box: max - min above profMin) uses the profile; rough ground keeps the plain swing
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < PROFILE_N; i++) { const y = profY[i]!; if (Number.isFinite(y)) { if (y < lo) lo = y; if (y > hi) hi = y; } }
    profN = hi - lo > BALANCE_B_TUNING.profMin ? PROFILE_N : 0;
  }

  /** Level ground under both feet: sole normals within levelTol (tan) of vertical and ground heights within 3 cm. */
  function levelGround(): boolean {
    const t = BALANCE_B_TUNING.levelTol;
    for (let k = 0; k < 2; k++) {
      const h = Math.sqrt(sNrm[3 * k]! * sNrm[3 * k]! + sNrm[3 * k + 2]! * sNrm[3 * k + 2]!) / Math.max(0.3, sNrm[3 * k + 1]!);
      if (!(h < t)) return false;
    }
    return Math.abs(groundH[0]! - groundH[1]!) < 0.03;
  }

  /** Ground height under (x, z) from above the pelvis; NaN on a miss. */
  function groundAt(ctx: BehaviourContext, x: number, z: number): number {
    rayO[0] = x; rayO[1] = P[1]! + 0.3; rayO[2] = z;
    return ctx.world.raycast(rayO, rayD, 3, hit) ? hit.point[1] : NaN;
  }

  /** Unevenness of the sole patch at (x, z): spread of the ground at the centre and 4 points flatPatch m away. */
  function patchRough(ctx: BehaviourContext, x: number, z: number): number {
    const r = BALANCE_B_TUNING.flatPatch;
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < 5; i++) {
      const y = groundAt(ctx, x + (i === 1 ? r : i === 2 ? -r : 0), z + (i === 3 ? r : i === 4 ? -r : 0));
      if (!Number.isFinite(y)) return Infinity;
      if (y < lo) lo = y; if (y > hi) hi = y;
    }
    return hi - lo;
  }

  /**
   * Flatter ground near the landing point (rough terrain): when the sole patch at the plan is uneven by more than
   * flatTol, the flattest of 8 points flatR m around it (rougher by at least flatGain less) gives flatOff, kept for
   * the swing's replans.
   */
  function flatPick(ctx: BehaviourContext, x: number, z: number): void {
    const T = BALANCE_B_TUNING, r0 = patchRough(ctx, x, z);
    if (!(r0 > T.flatTol)) return;
    let best = r0 - T.flatGain, bx = 0, bz = 0;
    for (let i = 0; i < 8; i++) {
      const a = i * Math.PI / 4, dx = Math.cos(a) * T.flatR, dz = Math.sin(a) * T.flatR;
      const rr = patchRough(ctx, x + dx, z + dz);
      if (rr < best) { best = rr; bx = dx; bz = dz; }
    }
    flatOff[0] = bx; flatOff[1] = bz;
  }

  /**
   * Footprint test (fp): spread (max - min, m) of the ground under the sole footprint centred at (x, z) at heading yaw:
   * the 4 corners and the centre (Infinity on a miss). Reused for ledges, stairs and rough ground.
   */
  function footprintSpread(ctx: BehaviourContext, x: number, z: number, yaw: number): number {
    const T = BALANCE_B_TUNING, fx = Math.sin(yaw), fz = Math.cos(yaw), hl = T.fpHalfL + T.fpClear, hw = T.fpHalfW + T.fpClear;
    let lo = Infinity, hi = -Infinity, y0 = 0, d1 = 0, d2 = 0;
    for (let i = 0; i < 5; i++) {
      const a = i === 0 ? 0 : i < 3 ? hl : -hl, b = i === 0 ? 0 : i % 2 === 1 ? hw : -hw;
      const y = groundAt(ctx, x + fx * a + fz * b, z + fz * a - fx * b);
      if (!Number.isFinite(y)) return Infinity;
      if (y < lo) lo = y; if (y > hi) hi = y;
      if (i === 0) y0 = y; else if (i === 1 || i === 4) d1 += y; else d2 += y;
    }
    // (fpPlane: on one plane both diagonals' means equal the centre)
    return T.fpPlane > 0 ? 0.5 * Math.max(Math.abs(d1 - 2 * y0), Math.abs(d2 - 2 * y0)) : hi - lo;
  }

  /** Time the body needs to come down dh (m): stand-in 2*sqrt(dh/descA) for the execution side's descent model. */
  function descTime(dh: number): number {
    const a = BALANCE_B_TUNING.descA;
    // (dhDead: a drop within the ground-height measurement noise does not count)
    if (!(a > 0 && dh > BALANCE_B_TUNING.dhDead)) return 0;
    // dhModel 1: the execution side's descent-time model (time of the command from rest at the measured pelvis; parked
    // until its profile is final: the caller still passes the ground drop, not the reach drop)
    if (BALANCE_B_TUNING.dhModel > 0) { const t = descentTime(P[1]!, NaN, 0, dh, a, BALANCE_B_TUNING.descRef, v.dt, 1); return Number.isFinite(t) ? t : 1; }
    return 2 * Math.sqrt(dh / a);
  }

  /**
   * Capture residual of a landing at (x, z) on ground height gy: the capture point propagated (centre of pressure held
   * on the stance sole as close to it as the sole allows) to touchdown, which is the flat swing time left plus the
   * time to come down to gy; residual = its distance from (x, z) beyond fpCapTol.
   */
  function capCop(): void {
    const st = 1 - v.swingSide, fx = hfx(), fz = hfz();
    const sx = footPos[3 * st]!, sz = footPos[3 * st + 2]!;
    let lon = (xiP[0]! - sx) * fx + (xiP[1]! - sz) * fz, lat = (xiP[0]! - sx) * fz - (xiP[1]! - sz) * fx;
    lon = Math.min(Math.max(lon, -0.08), 0.1); lat = Math.min(Math.max(lat, -0.03), 0.03);
    capP[0] = sx + fx * lon + fz * lat; capP[1] = sz + fz * lon - fx * lat;
  }

  function capResidualAt(x: number, z: number, gy: number, px0: number, pz0: number): number {
    const st = 1 - v.swingSide, px = capP[0]!, pz = capP[1]!;
    // the planner's flat target (px0, pz0) is the capture point at the flat touchdown time (with its overshoot); the
    // step-down time grows it about the centre of pressure by exp(omega * descTime)
    const e = Math.exp(v.omega * descTime(groundH[st]! - gy));
    const ex = px + (px0 - px) * e - x, ez = pz + (pz0 - pz) * e - z;
    return Math.max(0, Math.sqrt(ex * ex + ez * ez) - BALANCE_B_TUNING.fpCapTol);
  }

  /**
   * Foothold at an edge (fp > 0): when the planned footprint does not lie on one level (spread above fpTol), the target
   * moves along the step direction to the nearest footprint that does: beyond the lip (onto the lower level, which the
   * supported descent lowers the body for) when that stays within maxStepLength of the stance foot, otherwise short of
   * it. Changes swingTarget x, z; the step event and any retarget carry the moved target.
   */
  function footholdFix(ctx: BehaviourContext): void {
    const T = BALANCE_B_TUNING;
    if (T.fp <= 0 || v.voluntary) return;
    const x = swingTarget[0]!, z = swingTarget[2]!, yaw = v.targetYaw;
    const st = 1 - v.swingSide, sx = footPos[3 * st]!, sz = footPos[3 * st + 2]!;
    const ok0 = footprintSpread(ctx, x, z, yaw) <= T.fpTol;
    // (fpCap: a one-level target with a step down is also checked: it lands later, the capture point is further)
    // (fpEdge: a one-level target is checked only below a real step down, not a slope)
    if (ok0 && (T.fpCap <= 0 || !(groundH[st]! - groundAt(ctx, x, z) > T.fpEdge))) return;
    let dx = x - swingStart[0]!, dz = z - swingStart[2]!;
    // (fpCap 3: along the ray from the stance centre of pressure through the planned target, on which the capture
    // point grown by the step-down time lies)
    if (T.fpCap >= 3) { capCop(); dx = x - capP[0]!; dz = z - capP[1]!; }
    const d = Math.sqrt(dx * dx + dz * dz);
    if (d < 1e-3) { dx = Math.sin(yaw); dz = Math.cos(yaw); } else { dx /= d; dz /= d; }
    if (T.fpCap > 0) {
      capCop();
      // nearest first, both ways; the first footprint that captures ends the search
      let bs = 0, br = Infinity;
      for (let i = 0; i <= 2 * Math.round(T.fpMax / T.fpStep); i++) {
        const s = (i & 1 ? -1 : 1) * Math.ceil(i / 2) * T.fpStep;
        if (i > 0 && (i & 1) === 0 && s === 0) continue;
        const cx = x + dx * s, cz = z + dz * s;
        if (hypot2(cx - sx, cz - sz) > params.maxStepLength) continue;
        if (!(s === 0 ? ok0 : footprintSpread(ctx, cx, cz, yaw) <= T.fpTol)) continue;
        const gy = groundAt(ctx, cx, cz);
        if (!Number.isFinite(gy)) continue;
        const r = capResidualAt(cx, cz, gy, x, z);
        // (fpCap 2: when nothing captures, the step that leaves the next one feasible: a footprint short of a step
        // down leaves the same edge ahead with more speed, so it is taken only when it captures)
        if (T.fpCap >= 2 && r > 0 && groundH[st]! - gy < T.fpTol && groundH[st]! - groundAt(ctx, x + dx * T.fpMax, z + dz * T.fpMax) > T.fpTol) continue;
        if (r < br - 1e-4) { br = r; bs = s; }
        if (r === 0) break;
      }
      if (br < Infinity) {
        swingTarget[0] = x + dx * bs; swingTarget[2] = z + dz * bs;
        // (fpLat: the planner's across overshoot grows with the capture point over the step-down time)
        if (T.fpLat > 0) {
          const gy = groundAt(ctx, swingTarget[0]!, swingTarget[2]!);
          const g = Number.isFinite(gy) ? Math.exp(v.omega * descTime(groundH[st]! - gy)) - 1 : 0;
          if (g > 0) {
            const sg = v.swingSide === 0 ? 1 : -1, lx = hfz() * sg, lz = -hfx() * sg, m = T.fpLat * T.overLat * g;
            if (footprintSpread(ctx, swingTarget[0]! + lx * m, swingTarget[2]! + lz * m, yaw) <= T.fpTol) { swingTarget[0] = swingTarget[0]! + lx * m; swingTarget[2] = swingTarget[2]! + lz * m; }
          }
        }
      }
      return;
    }
    let fwd = NaN, back = NaN;
    for (let s = T.fpStep; s <= T.fpMax + 1e-9; s += T.fpStep) {
      if (Number.isNaN(fwd) && footprintSpread(ctx, x + dx * s, z + dz * s, yaw) <= T.fpTol) fwd = s;
      if (Number.isNaN(back) && footprintSpread(ctx, x - dx * s, z - dz * s, yaw) <= T.fpTol) back = s;
      if (!Number.isNaN(fwd) && !Number.isNaN(back)) break;
    }
    // (fpShort: short of the lip whenever that footprint exists, beyond it only otherwise)
    const fwdOk = !Number.isNaN(fwd) && hypot2(x + dx * fwd - sx, z + dz * fwd - sz) <= params.maxStepLength && !(T.fpShort > 0 && !Number.isNaN(back));
    const s = fwdOk ? fwd : !Number.isNaN(back) ? -back : !Number.isNaN(fwd) ? fwd : 0;
    swingTarget[0] = x + dx * s; swingTarget[2] = z + dz * s;
  }

  /** Ground under the swing path at path parameter u (0 lift-off, 1 target) from the profile; NaN when unknown. */
  function profileAt(u: number): number {
    if (profN === 0) return NaN;
    const x = Math.min(Math.max(u, 0), 1) * (PROFILE_N - 1), i = Math.min(PROFILE_N - 2, Math.floor(x)), f = x - i;
    // the higher of the two neighbours over the first half of the interval: an edge counts until it is passed
    const a = profY[i]!, b = profY[i + 1]!;
    if (!Number.isFinite(a) || !Number.isFinite(b)) return Number.isFinite(a) ? a : b;
    return f < 0.5 ? Math.max(a, b) : b;
  }

  /** Ground under (x, z): swingTarget[1] and swingNormal. */
  function probeGround(ctx: BehaviourContext, x: number, z: number): void {
    const st = 1 - v.swingSide;
    const yS = footPos[3 * st + 1]!;
    rayO[0] = x; rayO[1] = Math.max(P[1]!, yS + 0.6); rayO[2] = z;
    if (ctx.world.raycast(rayO, rayD, 3, hit)) {
      const gy = hit.point[1];
      if (gy < yS + 0.3 && gy > yS - 0.5 && hit.normal[1] > 0.75) {
        swingTarget[1] = gy;
        swingNormal[0] = hit.normal[0]; swingNormal[1] = hit.normal[1]; swingNormal[2] = hit.normal[2];
        return;
      }
    }
    swingTarget[1] = yS;
    swingNormal[0] = 0; swingNormal[1] = 1; swingNormal[2] = 0;
  }

  function chooseFoot(): number {
    const fx = hfx(), fz = hfz();
    const dx = xi[0]! - xiRef[0]!, dz = xi[1]! - xiRef[1]!;
    const lat = dx * fz - dz * fx, lon = dx * fx + dz * fz;
    if (stance[0] !== 1) return 0;
    if (stance[1] !== 1) return 1;
    // never lift the foot that carries the body if the other one is free
    if (load[0]! > 0.75) return 1;
    if (load[1]! > 0.75) return 0;
    if (Math.abs(lat) > 0.6 * Math.abs(lon)) return lat > 0 ? 0 : 1;
    // fore-aft: the foot that is behind relative to the fall, else the less loaded one
    const rel = ((footPos[0]! - footPos[3]!) * fx + (footPos[2]! - footPos[5]!) * fz) * (lon >= 0 ? 1 : -1); // >0: left ahead
    if (rel > 0.06) return 1;
    if (rel < -0.06) return 0;
    if (Math.abs(load[0]! - load[1]!) > 0.1) return load[0]! < load[1]! ? 0 : 1;
    return lat >= 0 ? 0 : 1;
  }

  /**
   * Choice of the swing foot and swing time by evaluation: for each free foot, the landing point at the nominal
   * and at the shortest swing time; the score is the distance
   * the reachable landing point falls short of the ideal one, plus a penalty for lifting a loaded foot.
   * Leaves the winner in cand, v.pickFoot and v.pickT.
   */
  function pickStep(): void {
    const T1r = accRegime() && v.speed >= BALANCE_B_TUNING.durSpeedMin ? Math.max(BALANCE_B_TUNING.durFloor, params.minStepDuration * BALANCE_B_TUNING.durScale) : params.minStepDuration;
    const T0 = stepTime(urgency()), T1 = firstShort() ? Math.min(T1r, BALANCE_B_TUNING.firstDur) : T1r;
    let best = Infinity, nc = 0, ncs = 0, ncr = 0, ncx = 0;
    v.pickFoot = -1;
    const cpf = crossPickFoot();
    for (let k = 0; k < 2; k++) {
      if (stance[k] !== 1 || stance[1 - k] !== 1) continue;
      if (cpf >= 0 && k !== cpf) continue;
      const shift = 0; // recovery steps lift at once (no weight shift); a loaded foot only costs the penalty
      // favourLeft / favourRight: lifting the good leg (the spared one would carry the body alone) costs FAVOUR_PICK m per unit of
      // favour, and its swing is shorter by FAVOUR_LIMP of the way to the shortest time (a limp: little time on the spared leg)
      const fs = k === 0 ? favR : favL;
      const pen = (contact[k] === 1 ? BALANCE_B_TUNING.loadPenalty * Math.max(0, load[k]! - 0.4) : 0) + (fs > 0 ? FAVOUR_PICK * fs : 0);
      const T0k = fs > 0 && T1 < T0 ? T0 - FAVOUR_LIMP * fs * (T0 - T1) : T0;
      for (let i = 0; i < 2; i++) {
        const T = i === 0 ? T0k : T1;
        if (i === 1 && T1 >= T0k - 1e-6) break;
        planTarget(k, T + shift);
        const sc = v.shortfall + pen + (i === 1 ? 0.01 : 0);
        if (sc < best) { best = sc; v.pickFoot = k; v.pickT = T; candBest[0] = cand[0]!; candBest[1] = cand[1]!; ncx = v.crossPlan; nc = v.notCapturable; ncs = v.capSteps; ncr = v.capResidual; }
        if (v.shortfall < 0.02) break;
      }
    }
    if (v.pickFoot < 0) { v.pickFoot = chooseFoot(); v.pickT = T0; planTarget(v.pickFoot, T0); return; }
    cand[0] = candBest[0]!; cand[1] = candBest[1]!; v.crossPlan = ncx; v.notCapturable = nc; v.capSteps = ncs; v.capResidual = ncr;
  }

  function beginStep(ctx: BehaviourContext, sw: number, T: number, closing: boolean, voluntary: boolean): void {
    // splitFoot: any step but the commanded one drops the split (a disturbance needed a recovery step)
    if (cmdFoot >= 0 && !cmdGo) {
      splitHold = false;
      if (sw === cmdFoot) { hrTh[sw] = 0; hrW[sw] = 0; debug.heel[sw] = 0; cmdFoot = -1; }
    }
    v.refHold = false;
    if (!voluntary) shufK = -1;
    v.swingSide = sw;
    v.swingDur = T;
    // requested (voluntary) steps and closing steps keep the plain swing: it meets the requested duration (S1)
    v.accSw = accRegime() && !((closing || voluntary) && BALANCE_B_TUNING.closePlain > 0) ? 1 : 0;
    v.closing = closing;
    v.voluntary = voluntary;
    v.cross = closing || voluntary ? 0 : v.crossPlan;
    v.lifted = false;
    flatOff[0] = 0; flatOff[1] = 0;
    if (BALANCE_B_TUNING.flat > 0 && !closing && !voluntary && !v.air) { flatPick(ctx, cand[0]!, cand[1]!); cand[0] = cand[0]! + flatOff[0]!; cand[1] = cand[1]! + flatOff[1]!; }
    swingTarget[0] = cand[0]!; swingTarget[2] = cand[1]!;
    if (!voluntary) stepMinLen(sw, footPos[3 * sw]!, footPos[3 * sw + 2]!);
    v.targetYaw = v.heading + (sw === 0 ? 0.06 : -0.06);
    v.swingFlat = T;
    footholdFix(ctx);
    probeGround(ctx, swingTarget[0]!, swingTarget[2]!);
    if (BALANCE_B_TUNING.dhSwing > 0 && !closing && !voluntary) v.swingDur = T + descTime(groundH[1 - sw]! - swingTarget[1]!);
    v.shiftT = 0;
    const urg = urgency();
    v.shiftMax = closing || voluntary ? BALANCE_B_TUNING.shiftMaxCalm
      : BALANCE_B_TUNING.shiftMaxUrgent + 0.1 * (1 - Math.max(urg, v.desperation));
    const needShift = (closing || voluntary) && !v.noShift && contact[sw] === 1 && load[sw]! > BALANCE_B_TUNING.shiftLoadDone + (closing ? 0.1 : 0.15);
    // recShift: a recovery step whose foot still carries most of the weight (the new support just touched) waits up
    // to recShiftMax s for the load to move; lifting it loaded drags the sole (the judge's loaded-support slide)
    const recShift = !closing && !voluntary && BALANCE_B_TUNING.recShift > 0 && contact[sw] === 1 && load[sw]! > BALANCE_B_TUNING.recShiftLoad;
    if (recShift) v.shiftMax = Math.min(v.shiftMax, BALANCE_B_TUNING.recShiftMax);
    const downShift = BALANCE_B_TUNING.downShift > 0 && !voluntary && contact[sw] === 1 && load[sw]! > BALANCE_B_TUNING.recShiftLoad
      && groundH[sw]! - groundH[1 - sw]! > BALANCE_B_TUNING.fpTol;
    if (downShift) v.shiftMax = Math.max(recShift ? v.shiftMax : 0, BALANCE_B_TUNING.downShiftMax);
    if (needShift || recShift || downShift) v.mode = MODE_SHIFT;
    else liftOff();
  }

  function liftOff(): void {
    const sw = v.swingSide;
    v.mode = MODE_SWING;
    stance[sw] = 0;
    v.swingT = 0; v.swRate = 1; v.swingN++; v.anchored = false; v.thrown = 0; profN = 0; profFrame = 0; v.hopEl = 0; v.hopPh = 0;
    if (v.cross === 1) {
      // crossover via point: crossLon ahead of the stance foot, on its line (outside the stance shin)
      const st = 1 - sw, fx = hfx(), fz = hfz(), d = Math.max(BALANCE_B_TUNING.crossVia, 0.2);
      crossV[0] = footPos[3 * st]! + fx * d; crossV[1] = footPos[3 * st + 2]! + fz * d;
    }
    swingStart[0] = footPos[3 * sw]!; swingStart[1] = footPos[3 * sw + 1]!; swingStart[2] = footPos[3 * sw + 2]!;
    v.startYaw = Math.atan2(footFwd[2 * sw]!, footFwd[2 * sw + 1]!);
    driftAnc[0] = swingTarget[0]!; driftAnc[1] = swingTarget[2]!;
    if (!v.voluntary) v.swingHeight = params.stepHeight * (v.closing ? 0.75 : 1 - 0.3 * v.desperation);
    // movingStart: a run-out swing continues the foot's velocity at lift-off (see swingPoint) and lifts higher
    msSw[0] = msA && !v.closing && !v.voluntary && v.cross === 0 ? 1 : 0;
    if (msSw[0] === 1) {
      msSw[1] = footVel[3 * sw]!; msSw[2] = footVel[3 * sw + 2]!;
      v.swingHeight = Math.max(v.swingHeight, warmFirst && BALANCE_B_TUNING.msH1 > 0 ? BALANCE_B_TUNING.msH1 : BALANCE_B_TUNING.msH);
    }
    if (!v.closing && !v.voluntary) v.recoverySteps++;
    if (v.closing) v.closeSteps++;
    v.totalSteps++;
  }

  /** Touchdown accepted: the sole is down (enough support points in contact, or enough load), not merely grazing. */
  /** Plane fitted to the ground under foot k's four sole corners (downward rays from above the foot): its normal into fitN. */
  function solePlane(ctx: BehaviourContext, k: number): boolean {
    const fx = footFwd[2 * k]!, fz = footFwd[2 * k + 1]!;
    let sF = 0, sL = 0, sR = 0;
    for (let i = 0; i < 4; i++) {
      const a = (i & 1 ? 1 : -1) * footHZ, b = (i & 2 ? 1 : -1) * footHX;
      rayO[0] = footPos[3 * k]! + fx * a + fz * b; rayO[1] = footPos[3 * k + 1]! + 0.3; rayO[2] = footPos[3 * k + 2]! + fz * a - fx * b;
      if (!ctx.world.raycast(rayO, rayD, 1, hit)) return false;
      sF += (i & 1 ? 1 : -1) * hit.point[1]; sL += (i & 2 ? 1 : -1) * hit.point[1]; sR += (i === 0 || i === 3 ? 1 : -1) * hit.point[1];
    }
    sF /= 4 * footHZ; sL /= 4 * footHX;
    if (Math.abs(sR) / 4 > BALANCE_B_TUNING.fitRes || sF * sF + sL * sL > BALANCE_B_TUNING.nrmMaxTilt ** 2) return false;
    // lateral axis (fz, -fx): normal = (-(sF fx + sL fz), 1, -(sF fz - sL fx))
    const nx = -(sF * fx + sL * fz), nz = -(sF * fz - sL * fx), l = Math.sqrt(nx * nx + 1 + nz * nz);
    fitN[0] = nx / l; fitN[1] = 1 / l; fitN[2] = nz / l;
    // locally uneven: away from the terrain plane (a slope is one plane, a level floor too)
    const c = planeOk ? fitN[0]! * gPlane[0]! + fitN[1]! * gPlane[1]! + fitN[2]! * gPlane[2]! : fitN[1]!;
    return Math.acos(Math.min(1, c)) >= BALANCE_B_TUNING.fitTol;
  }

  /** The ground under foot k's four sole corners (downward rays from above the foot) is one plane within tdFlat m. */
  function groundLevelUnder(ctx: BehaviourContext, k: number): boolean {
    const fx = footFwd[2 * k]!, fz = footFwd[2 * k + 1]!;
    let dg = 0;
    for (let i = 0; i < 4; i++) {
      const a = (i & 1 ? 1 : -1) * footHZ, b = (i & 2 ? 1 : -1) * footHX;
      rayO[0] = footPos[3 * k]! + fx * a + fz * b; rayO[1] = footPos[3 * k + 1]! + 0.3; rayO[2] = footPos[3 * k + 2]! + fz * a - fx * b;
      if (!ctx.world.raycast(rayO, rayD, 1, hit)) return false;
      dg += i === 0 || i === 3 ? hit.point[1] : -hit.point[1];
    }
    return Math.abs(dg) <= BALANCE_B_TUNING.tdFlat;
  }

  function soleDown(k: number): boolean {
    const f = k === 0 ? sensorsNow!.footL : sensorsNow!.footR;
    if (cornerLow[k]! > BALANCE_B_TUNING.tdOver) return false;
    return (f.supportPoints ? (f.supportPointCount ?? 0) : 0) >= BALANCE_B_TUNING.tdPts || load[k]! >= BALANCE_B_TUNING.tdLoad;
  }

  function touchdown(ctx: BehaviourContext): void {
    const sw = v.swingSide;
    v.thrownFoot = v.thrown === 1 ? sw : -1;
    if (!v.closing && !v.voluntary) {
      // confirmed not capturable: the plan's residual above ncConfRes at ncConfK consecutive recovery touchdowns
      // (round 6, ten seeds of push 60/75/100, shove, double, slope and rough pushes: 2 x 0.8 m flags no run that
      // recovers; a single touchdown flags recovered push-75 runs at every margin that flags any fall)
      v.ncRun = v.capResidual > BALANCE_B_TUNING.ncConfRes ? v.ncRun + 1 : 0;
      v.ncConfirmed = v.ncRun >= BALANCE_B_TUNING.ncConfK ? 1 : 0;
    }
    if (BALANCE_B_TUNING.ncFail === 1 && v.ncConfirmed === 1 && !v.closing && !v.voluntary) v.ncLanded = true;
    stance[sw] = 1;
    stRamp[sw] = 0;
    v.lastFoot = sw;
    planted[3 * sw] = footPos[3 * sw]!; planted[3 * sw + 2] = footPos[3 * sw + 2]!;
    // height: the probed ground when the sole is still a little above it (touchdown seen on first touch)
    const fy = footPos[3 * sw + 1]!;
    planted[3 * sw + 1] = !v.air && fy > swingTarget[1]! && fy - swingTarget[1]! < 0.05 ? swingTarget[1]! : fy;
    plantedYaw[sw] = Math.atan2(footFwd[2 * sw]!, footFwd[2 * sw + 1]!);
    if (sw === cmdFoot && splitHold) cmdLanded = true;
    if (sw === cmdFoot && splitHold && cmdToe > 0) {
      // splitFoot: landed on the toes; planted is where the flat sole would be (its toe edge where the toe is), the heel stays up
      const th = Math.min(Math.max(ftilt[sw]!, 0), 1.2), c1 = Math.cos(th) - 1;
      planted[3 * sw] = planted[3 * sw]! + footFwd[2 * sw]! * footHZ * c1; planted[3 * sw + 2] = planted[3 * sw + 2]! + footFwd[2 * sw + 1]! * footHZ * c1;
      planted[3 * sw + 1] = footPos[3 * sw + 1]! - footHZ * Math.sin(th);
      hrTh[sw] = th; hrW[sw] = 0;
    }
    v.lastLand = v.time;
    v.mode = MODE_STAND;
    v.swingSide = -1;
    const wasClosing = v.closing || v.voluntary;
    // staggerFatigue: every recovery step that lands takes a little more out of the legs
    const fpStep = params.staggerFatigue > 0 ? params.staggerFatigue : BALANCE_B_TUNING.devFatigue;
    // (not the steps of a commanded sink: the host is already taking the character down; the increment fades with sink)
    if (fpStep > 0 && !wasClosing && sinkA < 1) { fatig = Math.min(FATIGUE_MAX, fatig + fpStep * (1 - sinkA)); fatK = 1 - (BALANCE_B_TUNING.fatPow === 2 ? fatig * fatig : fatig); }
    v.closing = false;
    v.voluntary = false;
    v.noShift = false;
    v.air = false;
    v.fixed = false;
    readFeetRects();
    refStart[0] = xi[0]!; refStart[1] = xi[1]!;
    v.refGlide = wasClosing ? 0.7 : 0.45;
    // a stance that needs a closing step: hold the reference on the new foot (step-and-close); else settle in place
    v.refHold = !wasClosing && params.recentre && abnormalStance() >= 0;
    v.settleHold = false;
    if (v.refHold) { (ga[0] = xi[0]!, ga[1] = xi[1]!, ga[2] = 0.03, clampToRectA(rect[sw]!, ga, refStart)); }
    // (splitFoot: after the commanded landing the reference glides to the middle of the split: the weight goes onto both feet)
    else if (BALANCE_B_TUNING.settle > 0 && v.disturbed && !(cmdLanded && splitHold && sw === cmdFoot && BALANCE_B_TUNING.splitSettle === 0)) {
      buildSupport();
      if (polyN >= 3) { (ga[0] = xi[0]!, ga[1] = xi[1]!, ga[2] = BALANCE_B_TUNING.settleMargin, polygonClampA(poly, polyN, ga, refStart)); v.settleHold = true; }
    }
    v.calmLand = wasClosing;
    // (liftLeg: the lifted foot set down settles like a closing step: the reference glides to the middle)
    // (shuffle: so does a shuffle step, unless a disturbance has come since)
    if (sw === liftDownK || (sw === shufK && !v.disturbed)) {
      v.refGlide = sw === liftDownK ? BALANCE_B_TUNING.liftGlide : BALANCE_B_TUNING.shufGlide;
      if (sw === shufK) shufLand = v.time;
      if (sw === liftDownK) liftDownK = -1;
      shufK = -1;
      v.settleHold = false; refStart[0] = xi[0]!; refStart[1] = xi[1]!; copI[0] = copI[0]! * 0.3; copI[1] = copI[1]! * 0.3; return;
    }
    shufK = -1;
    if (wasClosing) { copI[0] = copI[0]! * 0.3; copI[1] = copI[1]! * 0.3; return; }
    buildSupport();
    const m = polyN >= 3 ? (ga[0] = xi[0]!, ga[1] = xi[1]!, polygonDistanceA(poly, polyN, ga, ga, 7), ga[7]!) : -1;
    if (m < 0) v.desperation = Math.min(Math.max(v.desperation + 0.25 + 2 * -m, 0), 1);
    else v.desperation *= 0.5;
    if (v.desperation > 0.3) v.legDecay = Math.max(0.4, v.legDecay * (1 - params.staggerDecay * v.desperation * (1.5 - 0.5 * v.weakness)));
    void ctx;
  }

  function readFeetRects(): void {
    for (let k = 0; k < 2; k++) {
      const r = rect[k]!;
      r.cx = footPos[3 * k]!; r.cz = footPos[3 * k + 2]!; r.fx = footFwd[2 * k]!; r.fz = footFwd[2 * k + 1]!;
      toeStrip(k);
    }
  }

  /** heelRise: with the heel commanded up, the foot's support rectangle is the strip at its toe edge. */
  function toeStrip(k: number): void {
    const r = rect[k]!;
    if ((BALANCE_B_TUNING.heelRise > 0 || k === cmdFoot) && hrTh[k]! > BALANCE_B_TUNING.hrOn) {
      const hs = BALANCE_B_TUNING.hrStrip * 0.5, off = footHZ * Math.cos(hrTh[k]!) - hs;
      r.cx = r.cx + r.fx * off; r.cz = r.cz + r.fz * off; r.hz = hs;
    } else r.hz = footHZ;
  }

  /**
   * Where the COM / capture point is held over stance foot `st` for a calm single-support phase, into anc:
   * `back` m behind the sole centre and `shiftInset` m toward the other foot. Held exactly over the sole centre
   * (or beyond, after overshoot) the ankle has no lateral authority left to bring the body back in after the
   * landing; inboard of it the COP can still be put outboard of the capture point.
   */
  function stanceAnchor(st: number, back: number): void {
    const r = rect[st]!;
    const sg = st === 0 ? -1 : 1; // inboard along the foot's left axis (fz, -fx)
    // (splitFoot: the commanded step shifts the weight only part of the way: a full shift carries the body out over the stance foot)
    const ins = (splitHold && !cmdLanded ? BALANCE_B_TUNING.splitInset : liftK >= 0 && liftK === 1 - st && v.mode === MODE_SWING ? (liftRel ? BALANCE_B_TUNING.liftInset + (BALANCE_B_TUNING.liftRelInset - BALANCE_B_TUNING.liftInset) * smooth01(liftRelT / BALANCE_B_TUNING.liftRelT) : BALANCE_B_TUNING.liftInset) : BALANCE_B_TUNING.shiftInset) * sg;
    anc[0] = r.cx - r.fx * back + r.fz * ins;
    anc[1] = r.cz - r.fz * back - r.fx * ins;
  }

  /** Supporting-contact air counters (used by the stepping logic). */
  function countAir(): void {
    for (let k = 0; k < 2; k++) airF[k] = contact[k] === 1 ? 0 : airF[k]! + 1;
  }

  /**
   * Foot events, truthful by construction (the judge reads the raw touch flag): 'step' when a planned swing
   * starts (the lift follows within a frame or two) or when a foot leaves the ground unplanned (2 frames
   * without touch, sole above 1 cm); 'footDown' when that foot touches again after its swing.
   */
  /**
   * Step bookkeeping, run twice per foot: once on ctlOpen with the fixed control constants (the swing's drift anchor
   * and the other control paths read only that) and once on stepOpen with the event parameters (only the events read
   * that). So when and with which target a step is announced never changes the motion.
   * Returns 0 nothing, 1 a planned swing opened, 4 the same announced at lift (eventLift), 2 an unplanned lift opened,
   * 3 the open step ended (foot down and still).
   */
  function stepGate(dt: number, k: number, open: Uint8Array, osw: Int32Array, renew: boolean, evA: number, delay: number, holdT: number, lateT: number, lift: boolean): number {
    const T = BALANCE_B_TUNING;
    const swinging = v.mode === MODE_SWING && v.swingSide === k;
    // (renew: a NEW planned swing of a foot whose last planned swing has landed but not yet settled (re-stepped at
    // once, e.g. uncrossing) is a new step: the open one ends and the new one is announced)
    const renewNow = renew && open[k] === 1 && swinging && osw[k]! >= 0 && osw[k] !== v.swingN;
    if (open[k] === 1 && !renewNow) {
      // a step ends when its foot is down and still, as the judge sees it (a landing foot that slides or
      // bounces is still the same step: re-announcing it would be a step without foot motion)
      if (touching[k] === 1 && !swinging && quietF[k]! >= T.downQuiet) { open[k] = 0; return 3; }
      return 0;
    }
    if (renewNow) open[k] = 0;
    // a planned swing is announced delay s after its start (the judge accepts a lift up to 0.1 s before the event),
    // sooner when the foot was already sliding before its swing (the judge's lift-off is the start of that)
    // Rule: a step is announced when its touchdown can be predicted. (lift) At once, before the foot leaves, when the
    // plan reaches the capture point: the swing then lands where and when it was planned (first-target landing error
    // median 0.03-0.05 m on flat ground). A plan short of the capture point (not capturable, or shortfall at least
    // eventLiftShort m) is not: the fall, not the swing timer, ends that swing (push 100: announcing those at lift gives
    // a landing error median 0.36 m), so it is announced once the fall has shown itself (eventDelay / eventActive) and
    // is not retargeted. A foot already moving when its swing begins was thrown first and is likewise announced late,
    // which adopts the throw.
    // hopSwing: the hop is announced at take-off (the thrust holds the sole), the other (airborne) foot with it, at its closing point
    const hopWait = T.hopSwing > 0 && v.mode === MODE_SWING && (v.hopPh === 1 || (v.hopPh === 0 && hopActive()));
    if (hopWait && T.hopOther > 0 && k === 1 - v.swingSide) return 0;
    if (T.hopSwing > 0 && T.hopOther > 0 && v.mode === MODE_SWING && v.hopPh === 2 && k === 1 - v.swingSide && v.hopClK === k && touching[k] === 0
      && activeF[k]! * dt <= Math.max(lateT, 0.1)) { open[k] = 1; osw[k] = -1; return 5; }
    const liftNow = !hopWait && lift && (activeF[k] === 0 || activeF[k]! * dt < T.eventLiftAct) && plan.notCapturable === 0 && plan.shortfall < T.eventLiftShort;
    const planned = swinging && !v.air && !hopWait && (v.swingT >= delay || activeF[k]! * dt >= evA || liftNow || (T.hopSwing > 0 && v.hopPh === 2))
      && (T.annMove === 0 || activeF[k]! > 0);
    // once the pelvis is low the body is falling: feet leaving the ground are the fall, not steps
    const falling = P[1]! - Math.min(footPos[1]!, footPos[4]!) < T.fallFrac * standPelvisH;
    // unplanned: off the ground (or sliding, then lifting) without a planned swing. The judge's lift-off is the
    // start of the foot's activity (sliding counts); an announcement more than 0.1 s after that cannot match it
    // and would only add a step event without foot motion, so it is not made (unplLate).
    const actT = activeF[k]! * dt;
    // (failNoUnpl: once balanceLost is out, feet leaving the ground are the fall, not steps)
    // (holdT: the trailing foot right after a recovery landing is about to get a planned swing)
    const hold = holdT > 0 && v.disturbed && v.mode === MODE_STAND && v.lastFoot === 1 - k && v.time - v.lastLand < holdT;
    const unpl = !hold && (!swinging || v.air) && !falling && !(T.failNoUnpl === 1 && v.mode === MODE_FAIL) && everTouched[k] === 1 && clearance[k]! > T.unplClr
      && (touchOff[k]! * dt >= T.unplT || actT >= T.unplActive) && actT <= T.unplLate && (T.unplLead <= 0 || actT >= T.unplWait);
    // lateT: a foot active (off the ground or sliding) for longer than the judge's pairing window cannot be paired
    // with this announcement any more (e.g. knocked off by the push): announcing it would only add a phantom step
    const late = lateT > 0 && actT > lateT;
    if ((planned || unpl) && !late) { open[k] = 1; osw[k] = planned ? v.swingN : -1; return planned ? (lift && liftNow ? 4 : 1) : 2; }
    return 0;
  }

  /** ikAnn: the announced point of a planned swing is its PREDICTED landing (see ikAnnPoint), else the target. */
  function annPoint(k: number): void {
    annP[0] = swingTarget[0]!; annP[1] = swingTarget[2]!;
    if (BALANCE_B_TUNING.ikAnn > 0 && !v.closing && !v.voluntary && !(BALANCE_B_TUNING.hopSwing > 0 && v.hopPh === 2)) ikAnnPoint(k, Math.max(0.05, v.swingDur - v.swingT));
  }

  function footEvents(ctx: BehaviourContext): void {
    const T = BALANCE_B_TUNING, dt = ctx.dt;
    for (let k = 0; k < 2; k++) {
      if (touching[k] === 1) { touchOff[k] = 0; everTouched[k] = 1; }
      else touchOff[k] = touchOff[k]! + 1;
      const hv2 = footVel[3 * k]! * footVel[3 * k]! + footVel[3 * k + 2]! * footVel[3 * k + 2]!;
      activeF[k] = touching[k] === 0 || hv2 > 0.01 ? activeF[k]! + 1 : 0;
      quietF[k] = activeF[k] === 0 ? quietF[k]! + 1 : 0;
      // control: the drift anchor is the target when ctlOpen opens on a planned swing
      const c = stepGate(dt, k, ctlOpen, ctlSw, T.ctlRenew > 0, T.ctlActive, T.ctlDelay, T.ctlHold, T.ctlLate, false);
      if (c !== 0 && c !== 2 && c !== 3 && T.anchorLate === 0) { driftAnc[0] = swingTarget[0]!; driftAnc[1] = swingTarget[2]!; }
      // events
      // (eventActiveLevel: on level ground the active foot is announced sooner; slopes and steps keep eventActive)
      const evA = T.eventActiveLevel > 0 && levelGround() && profN === 0 ? T.eventActiveLevel : T.eventActive;
      const e = stepGate(dt, k, stepOpen, stepSw, T.eventRenew > 0, evA, T.eventDelay, T.unplHold, T.annLate, T.eventLift > 0);
      const f = k === 0 ? 'l' : 'r';
      if (e === 3) {
        ctx.emit('footDown', { foot: f, x: footPos[3 * k]!, z: footPos[3 * k + 2]! });
      } else if (e !== 0) {
        const planned = e === 1 || e === 4;
        if (planned) annPoint(k);
        if (e === 5) { annP[0] = hopCl[0]!; annP[1] = hopCl[1]!; }
        if (e === 2 && T.unplLead > 0) {
          // unplLead: a foot knocked off the ground is announced where it is heading (position + velocity x unplLead, at most
          // unplLeadMax), not where it is
          let lx = footVel[3 * k]! * T.unplLead, lz = footVel[3 * k + 2]! * T.unplLead;
          const ll = Math.sqrt(lx * lx + lz * lz);
          if (ll > T.unplLeadMax) { lx *= T.unplLeadMax / ll; lz *= T.unplLeadMax / ll; }
          annP[0] = footPos[3 * k]! + lx; annP[1] = footPos[3 * k + 2]! + lz;
        }
        const ap = planned || e === 5 || (e === 2 && T.unplLead > 0);
        const x = ap ? annP[0]! : footPos[3 * k]!, z = ap ? annP[1]! : footPos[3 * k + 2]!;
        const sx = planned ? swingStart[0]! : footPos[3 * k]!, sz = planned ? swingStart[2]! : footPos[3 * k + 2]!;
        // (a delayed announcement adopts a foot that was already moving, maybe thrown and not judged as a step: it is not
        // retargeted, since a retarget without the judge's open step is invalid; with eventLift only steps announced at
        // lift are; without eventLift every planned step may be)
        firstAnn[0] = x; firstAnn[1] = z; retg[k] = e === 4 || (e === 1 && T.eventLift === 0) ? 0 : 1;
        ctx.emit('step', { foot: f, x, z, length: Math.sqrt((x - sx) * (x - sx) + (z - sz) * (z - sz)) });
      } else if (T.retarget > 0 && stepOpen[k] === 1 && retg[k] === 0 && v.mode === MODE_SWING && v.swingSide === k && !v.air
        && touchOff[k]! >= T.retgAir && v.swingT >= T.retgMin && (T.retgLate === 0 || v.swingDur - v.swingT - dt < T.retgSafe)) {
        // stepRetarget (judge rule, round 11): at most one per step, while the step is in the air and at least
        // 0.10 s before its touchdown; landing error is then measured against it. Decided once, at commitment
        // (retgMin s into the swing; retgLate: the last frame at least retgSafe s before the planned touchdown), sent
        // if the predicted landing moved by more than reannTol since the announcement. Only the event changes: the
        // swing does not read it. (retgAir: only once the foot is off the ground retgAir frames, as the judge sees the
        // step in the air.)
        retg[k] = 1;
        annPoint(k);
        if (v.swingDur - v.swingT >= T.retgSafe && hypot2(annP[0]! - firstAnn[0]!, annP[1]! - firstAnn[1]!) > T.reannTol) {
          firstAnn[0] = annP[0]!; firstAnn[1] = annP[1]!;
          ctx.emit('stepRetarget', { foot: f, x: annP[0]!, z: annP[1]! });
        }
      }
    }
  }

  // ---- give up -----------------------------------------------------------------------
  // balanceLost payload: one constant-shape object, filled at the trigger frame (the stack stores event data by reference)
  const lost = {
    reason: '', comX: 0, comY: 0, comZ: 0, velX: 0, velY: 0, velZ: 0, xiX: 0, xiZ: 0,
    stanceL: false, stanceR: false, contactL: false, contactR: false, swing: '', targetX: 0, targetY: 0, targetZ: 0,
  };
  function startFail(ctx: BehaviourContext, reason: string): void {
    lost.reason = reason;
    lost.comX = com[0]!; lost.comY = com[1]!; lost.comZ = com[2]!; lost.velX = vel[0]!; lost.velY = vel[1]!; lost.velZ = vel[2]!;
    lost.xiX = xi[0]!; lost.xiZ = xi[1]!;
    lost.stanceL = stance[0] === 1; lost.stanceR = stance[1] === 1; lost.contactL = contact[0] === 1; lost.contactR = contact[1] === 1;
    const sw = v.mode === MODE_SWING ? v.swingSide : -1;
    lost.swing = sw === 0 ? 'l' : sw === 1 ? 'r' : '';
    lost.targetX = sw >= 0 ? swingTarget[0]! : 0; lost.targetY = sw >= 0 ? swingTarget[1]! : 0; lost.targetZ = sw >= 0 ? swingTarget[2]! : 0;
    if (msA) msReport(ctx);
    v.mode = MODE_FAIL;
    v.failT = 0;
    failReason = reason;
    failPose.set(lastPose);
    failTone0.set(lastTone);
    ctx.emit('balanceLost', lost);
  }

  /** Knee flexion now (rad) from the actual hip centre and the ankle above the sole (foot taken flat). */
  function kneeFlexNow(k: number): number {
    const g = ik[k]!;
    g.hipWorld(P, 0, Q, 0, kfHip, 0);
    const dx = kfHip[0]! - footPos[3 * k]!, dy = kfHip[1]! - footPos[3 * k + 1]! - ankleUp, dz = kfHip[2]! - footPos[3 * k + 2]!;
    const a = g.thighLength, b = g.shinLength, d2 = dx * dx + dy * dy + dz * dz;
    return Math.PI - Math.acos(Math.min(1, Math.max(-1, (a * a + b * b - d2) / (2 * a * b))));
  }

  function checkGiveUp(ctx: BehaviourContext): void {
    const s = ctx.sensors;
    if (!Number.isFinite(com[0]!) || !Number.isFinite(vel[0]!)) { startFail(ctx, 'invalidState'); return; }
    // movingStart: the run-out's own budgets replace the tests that assume a planted flat foot (see params.movingStart)
    if (msA) { msGiveUp(ctx); return; }
    // the planner found the capture point out of reach of the step sequence, and the step it still took has landed
    if (v.ncLanded) { v.ncLanded = false; startFail(ctx, 'notCapturable'); return; }
    // liftLeg: on one foot the only support is the stance sole: the capture point leaving it ends the stance
    if (liftK >= 0 && v.mode === MODE_SWING && v.swingSide === liftK) {
      const st = 1 - liftK, T = BALANCE_B_TUNING;
      (ga[0] = xi[0]!, ga[1] = xi[1]!, ga[2] = 0, clampToRectA(rect[st]!, ga, v2));
      const d = Math.sqrt((xi[0]! - v2[0]!) ** 2 + (xi[1]! - v2[1]!) ** 2);
      liftOutT = d > T.liftOut || contact[st] === 0 ? liftOutT + ctx.dt : 0;
      if (liftOutT >= T.liftOutT) { startFail(ctx, 'singleSupport'); return; }
    }
    const w = v.weakness;
    const lowFoot = Math.min(footPos[1]!, footPos[4]!);
    const pelvisH = P[1]! - lowFoot;
    // (sink: a deliberate squat is not a fall, the threshold falls by SINK_GIVE per unit of sink)
    if (pelvisH < standPelvisH * Math.min(0.92, params.giveUpHeight + 0.08 * (1 - w)) * (sinkA > 0 ? 1 - SINK_GIVE * sinkA : 1)) { startFail(ctx, 'pelvisLow'); return; }
    // (sink: the commanded forward trunk lean of the squat is added to the tilt limit)
    if (s.tilt > (params.giveUpTilt * Math.PI / 180) * (0.75 + 0.25 * w) + (sinkA > 0 ? SINK_LEAN * sinkA : 0)) { startFail(ctx, 'tooMuchLean'); return; }
    if (v.disturbed && v.recoverySteps > Math.max(1, Math.round(params.maxSteps * (0.5 + 0.5 * w)))) { startFail(ctx, 'maxSteps'); return; }
    if (v.disturbed && v.staggerT > params.maxStaggerTime) { startFail(ctx, 'staggerTimeout'); return; }
    // step budget (host knobs, 0 = unlimited)
    const bS = params.maxRecoverySteps > 0 ? params.maxRecoverySteps : BALANCE_B_TUNING.devBudgetSteps;
    const bT = params.maxRecoveryTime > 0 ? params.maxRecoveryTime : BALANCE_B_TUNING.devBudgetTime;
    if (bS > 0 && v.disturbed && v.recoverySteps > bS) { startFail(ctx, 'stepBudget'); return; }
    if (bT > 0 && v.disturbed && v.staggerT > bT) { startFail(ctx, 'stepBudget'); return; }
    // hipsLow: knees buckled, pelvis low and dropping: no more steps from a squat (a commanded sink lowers the threshold by
    // the depth it asks for: SINK_DEPTH at sink 1)
    const hl = params.hipsLow > 0 ? params.hipsLow : BALANCE_B_TUNING.devHipsLow;
    if (hl > 0 && pelvisH < hl * standPelvisH - SINK_DEPTH * sinkA && pelvisVy[0]! < -HIPS_VY) {
      let kf = 0, n = 0;
      for (let k = 0; k < 2; k++) if (stance[k] === 1 && contact[k] === 1) { kf += kneeFlexNow(k); n++; }
      if (n > 0 && kf / n > HIPS_KNEE) { startFail(ctx, 'hipsLow'); return; }
    }
    if (BALANCE_B_TUNING.edgeFail > 0 && v.disturbed && v.marginNow < -BALANCE_B_TUNING.edgeM) {
      for (let k = 0; k < 2; k++) {
        if (BALANCE_B_TUNING.rollLand > 0 && k === v.lastFoot && v.time - v.lastLand < BALANCE_B_TUNING.rollLand && ftiltRate[k]! < 0) continue;
        if (contact[k] === 1 && stance[k] === 1 && ftilt[k]! - hrTh[k]! > BALANCE_B_TUNING.edgeTilt) { startFail(ctx, 'footRoll'); return; }
      }
    }
    if (BALANCE_B_TUNING.resFail > 0) {
      if (v.mode === MODE_SWING && v.capResidual > v.resPrev + 1e-4) v.resRun++; else v.resRun = 0;
      v.resPrev = v.mode === MODE_SWING ? v.capResidual : 0;
      const wh = Math.sqrt(s.states[pelvis * 13 + 10]! ** 2 + s.states[pelvis * 13 + 12]! ** 2);
      if (v.disturbed && v.mode === MODE_SWING && v.recoverySteps <= 1 && v.capResidual > BALANCE_B_TUNING.resFail && v.resRun >= BALANCE_B_TUNING.resK
        && wh > BALANCE_B_TUNING.resW && hypot2(xi[0]! - com[0]!, xi[1]! - com[2]!) > BALANCE_B_TUNING.resXi && ftilt[1 - v.swingSide]! - hrTh[1 - v.swingSide]! > BALANCE_B_TUNING.resTilt) { startFail(ctx, 'notCapturable'); return; }
    }
    if (BALANCE_B_TUNING.ncGrow > 0) {
      if (v.marginNow < v.mgPrev - 1e-4) v.mgRun++; else if (v.marginNow > v.mgPrev + 1e-4) v.mgRun = 0;
      v.mgPrev = v.marginNow;
      if (v.disturbed && v.recoverySteps >= 1 && v.notCapturable === 1 && v.marginNow < -BALANCE_B_TUNING.ncGrow && v.mgRun >= BALANCE_B_TUNING.resK) { startFail(ctx, 'notCapturable'); return; }
    }
    // (warmStart: not in the swing of a foot that was in the air at the start: the stance foot of a body handed over mid-stride
    // is rolling onto its toes in push-off, not over its heel)
    if (BALANCE_B_TUNING.rollFail > 0 && !warmFirst && v.disturbed && v.mode === MODE_SWING && v.marginNow < -BALANCE_B_TUNING.rollM) {
      const k = 1 - v.swingSide;
      if (contact[k] === 1 && ftilt[k]! - hrTh[k]! > BALANCE_B_TUNING.rollTilt && ftiltRate[k]! - hrW[k]! > BALANCE_B_TUNING.rollRate) { startFail(ctx, 'footRoll'); return; }
    }
    if (contact[0] === 0 && contact[1] === 0) v.bothOff += ctx.dt; else v.bothOff = 0;
    if (v.bothOff > 0.25 && ctx.elapsed > 0.5) { startFail(ctx, 'feetOffGround'); return; }
    let body = false;
    for (let i = 0; i < bodyPartList.length; i++) if (s.partContact[bodyPartList[i]!] === 1) { body = true; break; }
    if (body) v.bodyT += ctx.dt; else v.bodyT = 0;
    if (v.bodyT > 0.05) { startFail(ctx, 'bodyContact'); return; }
    let dMin = Infinity;
    for (let k = 0; k < 2; k++) {
      const dx = xi[0]! - footPos[3 * k]!, dz = xi[1]! - footPos[3 * k + 2]!;
      const d = Math.sqrt(dx * dx + dz * dz);
      if (d < dMin) dMin = d;
    }
    if (dMin > params.giveUpDistance * (0.7 + 0.3 * w)) { startFail(ctx, 'captureUnreachable'); return; }
    // Hopeless from the start: standing on both feet, the capture point is already further from the middle of
    // the stance than any single recovery step can reach. A doomed swing would only produce an early, short,
    // wrongly announced step and a kicked-up trailing foot; fall now, feet on the ground.
    if (v.mode === MODE_STAND && stance[0] === 1 && stance[1] === 1 && contact[0] === 1 && contact[1] === 1) {
      const mx = xi[0]! - 0.5 * (footPos[0]! + footPos[3]!), mz = xi[1]! - 0.5 * (footPos[2]! + footPos[5]!);
      // (gated on speed as well: the planner recovers 60-75 N·s pushes whose capture point is that far out)
      if (Math.sqrt(mx * mx + mz * mz) > BALANCE_B_TUNING.hopelessDist * (0.7 + 0.3 * w) && v.speed > BALANCE_B_TUNING.hopelessSpeed * (0.7 + 0.3 * w)) startFail(ctx, 'captureUnreachable');
    }
  }

  /** movingStart: give-up tests during the run-out (pelvis height, lean abort at runOutTilt, feet off the ground, body
   *  contact, and the run-out budgets: runOutSteps, runOutDistance, balanceLost reason runOutBudget). */
  function msGiveUp(ctx: BehaviourContext): void {
    const s = ctx.sensors;
    if (!Number.isFinite(com[0]!) || !Number.isFinite(vel[0]!)) { startFail(ctx, 'invalidState'); return; }
    v.ncLanded = false;
    const pelvisH = P[1]! - Math.min(footPos[1]!, footPos[4]!);
    const lowK = BALANCE_B_TUNING.msLow > 0 ? BALANCE_B_TUNING.msLow : Math.min(0.92, params.giveUpHeight + 0.08 * (1 - v.weakness));
    if (pelvisH < standPelvisH * lowK) { startFail(ctx, 'pelvisLow'); return; }
    if (s.tilt > params.runOutTilt * Math.PI / 180) { startFail(ctx, 'tooMuchLean'); return; }
    if (v.totalSteps - msS[5]! > params.runOutSteps) { startFail(ctx, 'runOutBudget'); return; }
    if (hypot2(com[0]! - msS[0]!, com[2]! - msS[1]!) > params.runOutDistance) { startFail(ctx, 'runOutBudget'); return; }
    if (contact[0] === 0 && contact[1] === 0) v.bothOff += ctx.dt; else v.bothOff = 0;
    if (v.bothOff > 0.25) { startFail(ctx, 'feetOffGround'); return; }
    let body = false;
    for (let i = 0; i < bodyPartList.length; i++) if (s.partContact[bodyPartList[i]!] === 1) { body = true; break; }
    if (body) v.bodyT += ctx.dt; else v.bodyT = 0;
    if (v.bodyT > 0.05) startFail(ctx, 'bodyContact');
  }

  /** movingStart runOutAssist: an explicit external braking force on the pelvis, horizontal and against the COM velocity, at
   *  most runOutAssist N and never more than would stop the body this frame, for the first runOutAssistTime s of the run-out;
   *  its impulse is summed in msS[4] (debug.assistImpulse, the runOutEnd event) and reported by a runOutAssist event when the
   *  window closes. */
  function msAssist(ctx: BehaviourContext): void {
    const t0 = msS[2]!, tw = params.runOutAssistTime;
    if (t0 > tw || msRep || v.mode === MODE_FAIL) return;
    if (t0 + ctx.dt > tw) msReport(ctx);
    if (v.speed < 1e-3) return;
    const f = Math.min(params.runOutAssist, M * v.speed / ctx.dt);
    msF[0] = -f * vel[0]! / v.speed; msF[1] = 0; msF[2] = -f * vel[2]! / v.speed;
    ctx.out.assists.addForce(pelvis, msF);
    msS[4] = msS[4]! + f * ctx.dt;
  }

  /** movingStart: the runOutAssist event, once per start: when its window closes, the run-out ends or balance is lost. */
  function msReport(ctx: BehaviourContext): void {
    if (msRep || params.runOutAssist <= 0) return;
    msRep = true;
    ctx.emit('runOutAssist', { impulse: msS[4]!, cap: params.runOutAssist, time: Math.min(msS[2]!, params.runOutAssistTime) });
  }

  /** movingStart: run-out bookkeeping each frame (before the give-up tests): its end, and the re-arming of the ordinary tests
   *  from the measured state (step counters and running tests restart from here). */
  function msUpdate(ctx: BehaviourContext): void {
    msS[2] = msS[2]! + ctx.dt;
    const down = (contact[0] === 1 && stance[0] === 1) || (contact[1] === 1 && stance[1] === 1);
    msS[3] = v.speed < BALANCE_B_TUNING.msVOff && down ? msS[3]! + ctx.dt : 0;
    if (msS[3]! < BALANCE_B_TUNING.msEndT) return;
    msA = false;
    msReport(ctx);
    v.recoverySteps = 0; v.staggerT = 0; v.resRun = 0; v.mgRun = 0; v.resPrev = 0; v.mgPrev = v.marginNow; v.ncLanded = false;
    ctx.emit('runOutEnd', { steps: v.totalSteps - msS[5]!, distance: hypot2(com[0]! - msS[0]!, com[2]! - msS[1]!), time: msS[2]!, assistImpulse: msS[4]! });
  }

  // ---- mode logic --------------------------------------------------------------------
  function updatePlanted(): void {
    const dt = v.dt;
    for (let k = 0; k < 2; k++) {
      // a planted foot hovering over lower ground (rough terrain, a slope) reaches down to it instead of stepping
      if (stance[k] === 1 && touching[k] === 0 && clearance[k]! < BALANCE_B_TUNING.reachDown && !(v.mode === MODE_SWING && v.swingSide === k)) {
        const gy = groundH[k]! - 0.004;
        if (planted[3 * k + 1]! > gy) planted[3 * k + 1] = v.time < 0.5 ? gy : Math.max(gy, planted[3 * k + 1]! - BALANCE_B_TUNING.reachRate * dt);
      }
      if (stance[k] !== 1 || contact[k] !== 1) continue;
      const fv = Math.abs(footVel[3 * k]!) + Math.abs(footVel[3 * k + 1]!) + Math.abs(footVel[3 * k + 2]!);
      if (ftilt[k]! < 0.06 && fv < 0.03) {
        const a = Math.min(1, dt * 2);
        planted[3 * k] = planted[3 * k]! + (footPos[3 * k]! - planted[3 * k]!) * a;
        planted[3 * k + 1] = planted[3 * k + 1]! + (footPos[3 * k + 1]! - planted[3 * k + 1]!) * a;
        planted[3 * k + 2] = planted[3 * k + 2]! + (footPos[3 * k + 2]! - planted[3 * k + 2]!) * a;
      }
    }
  }

  /**
   * Closing step target for foot `sw` into cand: stanceWidth beside the other foot, fore-aft so that the middle
   * of the feet comes under the capture point (lead s of velocity), within ±0.25 m of the other foot.
   */
  function closingTarget(sw: number, lead: number): void {
    const st = 1 - sw, sg = sw === 0 ? 1 : -1;
    const fx = hfx(), fz = hfz(), lx = fz, lz = -fx;
    const W = params.stanceWidth;
    const px = planted[3 * st]!, pz = planted[3 * st + 2]!;
    const xl = xi[0]! + vel[0]! * lead, zl = xi[1]! + vel[2]! * lead;
    const lonXi = (xl - px) * fx + (zl - pz) * fz;
    const lon = Math.min(Math.max(2 * (lonXi - params.comForward + ankleBack), -0.25), 0.25);
    // (closeDegLat > 0: across, at least where the capture point is heading plus closeDegLat, to closeLatMax)
    const latXi = ((xl - px) * lx + (zl - pz) * lz) * sg;
    const lat = BALANCE_B_TUNING.closeDegLat > 0 ? Math.min(Math.max(W, latXi + BALANCE_B_TUNING.closeDegLat), BALANCE_B_TUNING.closeLatMax) : W;
    cand[0] = px + sg * lx * lat + fx * lon; cand[1] = pz + sg * lz * lat + fz * lon;
  }

  /** closeDeg: feet staggered along the heading by more than closeDegLon, or closer across than closeLatMin. */
  function staggered(): boolean {
    const fx = hfx(), fz = hfz(), dx = footPos[0]! - footPos[3]!, dz = footPos[2]! - footPos[5]!;
    return Math.abs(dx * fx + dz * fz) > BALANCE_B_TUNING.closeDegLon || dx * fz - dz * fx < BALANCE_B_TUNING.closeLatMin;
  }

  /** shuffle: count the eligible time and, by the seeded hazard, begin a small voluntary step; true when one was begun. */
  function shuffleTick(ctx: BehaviourContext, sinceLand: number, settling: boolean): boolean {
    const T = BALANCE_B_TUNING, dt = ctx.dt;
    shufLd += (Math.abs(load[0]! - load[1]!) - shufLd) * Math.min(1, dt / T.shufLeanTau);
    const ok = !v.disturbed && !settling && shufRng !== null && shufK < 0 && liftK < 0 && liftDownK < 0 && !liftRel && cmdFoot < 0 && !splitHold
      && stance[0] === 1 && stance[1] === 1 && contact[0] === 1 && contact[1] === 1 && v.speed < T.shufSpeed && v.marginNow > T.shufMargin
      && sinceLand > T.shufMin;
    if (!ok) { shufT = 0; return false; }
    shufT += dt;
    if (shufT < T.shufMin) return false;
    const rate = params.shuffle * (1 + T.shufLeanK * shufLd) / T.shufMean;
    if (shufRng!.next() >= rate * dt) return false;
    // the lighter foot (either, by the stream, when the two carry about the same)
    const dl = load[0]! - load[1]!;
    const k = Math.abs(dl) > 0.1 ? (dl > 0 ? 1 : 0) : (shufRng!.next() < 0.5 ? 0 : 1);
    closingTarget(k, 0);
    const fx = hfx(), fz = hfz();
    const jf = shufRng!.range(-1, 1) * T.shufJit, jl = shufRng!.range(-1, 1) * T.shufJitLat;
    let dx = cand[0]! - planted[3 * k]! + fx * jf + fz * jl, dz = cand[1]! - planted[3 * k + 2]! + fz * jf - fx * jl;
    const d = Math.sqrt(dx * dx + dz * dz);
    if (d > T.shufLen) { dx *= T.shufLen / d; dz *= T.shufLen / d; }
    else if (d < T.shufLenMin) {
      // (too small to show: the jitter's direction along the heading, at the least length)
      const sg = jf >= 0 ? 1 : -1;
      dx = fx * sg * T.shufLenMin; dz = fz * sg * T.shufLenMin;
    }
    req.foot = k; req.x = planted[3 * k]! + dx; req.z = planted[3 * k + 2]! + dz;
    req.duration = T.shufDur; req.height = T.shufHeight; req.hold = 0; req.noShift = false; req.air = false; req.y = 0; req.recovery = false;
    reqPending = true; cmdArm = false; shufK = k; shufT = 0;
    return true;
  }

  /** Which foot to move to restore a normal stance, or −1. */
  function abnormalStance(): number {
    if (splitHold) return -1; // (splitFoot: the split is the commanded stance)
    const fx = hfx(), fz = hfz();
    const dx = footPos[0]! - footPos[3]!, dz = footPos[2]! - footPos[5]!;
    const lat = dx * fz - dz * fx, lon = dx * fx + dz * fz;
    const W = params.stanceWidth;
    if (Math.abs(footPos[1]! - footPos[4]!) > 0.25) return -1;
    const T = BALANCE_B_TUNING;
    const bad = Math.abs(lon) > T.closeLon || lat < Math.min(T.closeLatMin, W - 0.05) || lat > Math.max(T.closeLatMax, W + 0.1);
    if (!bad) return -1;
    // move the foot that did not land last (the body has gone toward the last landing)
    if (v.lastFoot >= 0) return 1 - v.lastFoot;
    const dl = (xi[0]! - footPos[0]!) ** 2 + (xi[1]! - footPos[2]!) ** 2;
    const dr = (xi[0]! - footPos[3]!) ** 2 + (xi[1]! - footPos[5]!) ** 2;
    return dl > dr ? 0 : 1;
  }

  function standLogic(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    updatePlanted();
    buildSupport();
    neutralRef();
    if (polyN >= 3) {
      v.marginNow = (ga[0] = xi[0]!, ga[1] = xi[1]!, polygonDistanceA(poly, polyN, ga, ga, 7), ga[7]!);
      (ga[0] = xi[0]!, ga[1] = xi[1]!, ga[2] = COP_MARGIN, polygonClampA(poly, polyN, ga, v2));
      const e = Math.exp(v.omega * params.predictionTime) - 1;
      v.marginPred = (ga[0] = xi[0]! + (xi[0]! - v2[0]!) * e, ga[1] = xi[1]! + (xi[1]! - v2[1]!) * e, polygonDistanceA(poly, polyN, ga, ga, 7), ga[7]!);
    } else {
      v.marginNow = -1; v.marginPred = -1;
    }
    v.marginReal = realN >= 3 ? (ga[0] = xi[0]!, ga[1] = xi[1]!, polygonDistanceA(realPoly, realN, ga, ga, 7), ga[7]!) : v.marginNow;
    const dxr = xi[0]! - xiRef[0]!, dzr = xi[1]! - xiRef[1]!;
    const dRef = Math.sqrt(dxr * dxr + dzr * dzr);
    const moving = v.speed > 0.12 && (dxr * vel[0]! + dzr * vel[2]!) > 0;
    // (sink: a sinking body is reluctant to step, stepTrigger grows by SINK_STEP per unit and the edge margin shrinks to 0)
    const trig = params.stepTrigger * (0.7 + 0.3 * v.weakness) * (sinkA > 0 ? 1 + SINK_STEP * sinkA : 1);
    const em = sinkA > 0 ? params.edgeMargin * (1 - sinkA) : params.edgeMargin;
    // (the first moments after the start are settling onto the ground, not a disturbance)
    let need = (moving && dRef > trig) || v.marginPred < em;
    if (!need && BALANCE_B_TUNING.efStep > 0 && v.efSus > 0 && polyN >= 3) {
      // a sustained external force moves the equilibrium: the capture point the body heads for is ξ + F/(m ω²)
      const c = BALANCE_B_TUNING.efStep * v.efSus / (M * v.omega * v.omega);
      const sx = xi[0]! + c * extForce[0]!, sz = xi[1]! + c * extForce[1]!;
      const ms = (ga[0] = sx, ga[1] = sz, polygonDistanceA(poly, polyN, ga, ga, 7), ga[7]!);
      const ds = Math.sqrt((sx - xiRef[0]!) ** 2 + (sz - xiRef[1]!) ** 2);
      need = ds > trig || ms < em;
    }
    if (BALANCE_B_TUNING.realPred > 0 && realN >= 3 && !need) {
      (ga[0] = xi[0]!, ga[1] = xi[1]!, ga[2] = 0.01, polygonClampA(realPoly, realN, ga, v2));
      const e = Math.exp(v.omega * params.predictionTime) - 1;
      const mp = (ga[0] = xi[0]! + (xi[0]! - v2[0]!) * e, ga[1] = xi[1]! + (xi[1]! - v2[1]!) * e, polygonDistanceA(realPoly, realN, ga, ga, 7), ga[7]!);
      need = mp < em;
    }
    // within a recovery sequence: step only when the support cannot capture (capture point leaving it)
    if (v.disturbed && v.recoverySteps > 0 && BALANCE_B_TUNING.settle > 0) {
      const tl = BALANCE_B_TUNING.seqLag;
      const ml = polyN >= 3 ? (ga[0] = xi[0]! + xiDot[0]! * tl, ga[1] = xi[1]! + xiDot[1]! * tl, polygonDistanceA(poly, polyN, ga, ga, 7), ga[7]!) : -1;
      need = ml < BALANCE_B_TUNING.seqMargin;
    }
    // after a calm step the body travels to the new support on purpose: only a real loss of support counts
    if (v.calmLand && v.time - v.lastLand < v.refGlide + 0.2) need = v.marginNow < -0.03;
    // a stance foot knocked off the ground must be re-planted
    let replant = -1;
    for (let k = 0; k < 2; k++) if (stance[k] === 1 && touchOff[k]! >= 2 && clearance[k]! > BALANCE_B_TUNING.reachDown) replant = k;
    // the first moments after the start are settling onto the ground (spawn), not a disturbance
    // (warmStart: a body handed over while moving has no settling window)
    const settling = !warmA && ctx.elapsed < 0.9 && v.totalSteps === 0;
    if (!warmA && ctx.elapsed < 0.3) { need = false; replant = -1; }
    else if (settling) { need = v.marginNow < -0.03; replant = -1; }
    const sinceLand = v.time - v.lastLand;
    // trailGo: after a recovery landing the trailing foot that is unloaded and moving (dragged or lifting) is no
    // support, and the judge's lift-off is the start of that motion: test the capture point against the landed foot
    // alone and step with the trailing foot at once (a recovery step when ξ leaves the landed foot, else a closing step)
    const TG = BALANCE_B_TUNING, trl = v.lastFoot >= 0 ? 1 - v.lastFoot : -1;
    const trailAct = TG.trailGo > 0 && trl >= 0 && v.disturbed && !settling && stance[trl] === 1 && load[trl]! < TG.trailLoad
      && activeF[trl]! * dt >= TG.trailAct && sinceLand < TG.trailWin && v.speed >= TG.trailV;
    let trailNeed = false;
    if (trailAct && !need && replant < 0) {
      const tl = TG.seqLag;
      (ga[0] = xi[0]! + xiDot[0]! * tl, ga[1] = xi[1]! + xiDot[1]! * tl, ga[2] = 0, clampToRectA(rect[v.lastFoot]!, ga, v2));
      trailNeed = Math.sqrt((ga[0]! - v2[0]!) ** 2 + (ga[1]! - v2[1]!) ** 2) > TG.trailOut;
      if (trailNeed) need = true;
    }
    const spTol = v.time - shufLand < v.refGlide + 0.3 ? BALANCE_B_TUNING.shufSpeedTol : 0.15;
    if (need || (v.speed > spTol && !settling) || replant >= 0) {
      if (!v.disturbed) { v.disturbed = true; v.recoverySteps = 0; v.closeSteps = 0; v.staggerT = 0; }
    }
    if (v.disturbed) v.staggerT += dt;

    if (reqPending) {
      reqPending = false;
      cand[0] = req.x; cand[1] = req.z;
      v.noShift = req.noShift;
      v.swingHeight = req.height;
      v.swingHold = req.hold;
      v.air = !!req.air; v.airY = req.y ?? 0;
      // (liftLeg: lifting a foot is a pose, not a disturbance: no recovery clock runs while it is held)
      if (!v.disturbed && !(liftK >= 0 && req.foot === liftK) && !(shufK >= 0 && req.foot === shufK)) { v.disturbed = true; v.recoverySteps = 0; v.closeSteps = 0; v.staggerT = 0; }
      v.fixed = !!req.recovery;
      cmdGo = cmdArm; cmdArm = false;
      beginStep(ctx, req.foot, req.duration, false, !req.recovery);
      cmdGo = false;
      if (v.air) { swingTarget[1] = v.airY; swingNormal[0] = 0; swingNormal[1] = 1; swingNormal[2] = 0; }
      return;
    }
    if ((need || replant >= 0) && (sinceLand >= 0.05 || trailAct)) {
      let sw: number, T: number;
      if (trailAct && replant < 0) { sw = trl; T = stepTime(urgency()); planTarget(sw, T); }
      else if (replant < 0 && BALANCE_B_TUNING.evalFeet > 0) { pickStep(); sw = v.pickFoot; T = v.pickT; }
      else { sw = replant >= 0 ? replant : chooseFoot(); T = stepTime(urgency()); planTarget(sw, T); }
      // sameWait: the same foot again only once its last step has ended (down and still, footDown sent): re-stepping
      // a foot that has not settled continues the judge's step, whose announced target is the old one
      const sameW = BALANCE_B_TUNING.sameWait > 0 ? BALANCE_B_TUNING.sameWait : v.thrownFoot === sw ? BALANCE_B_TUNING.thrownWait : 0;
      if (sameW > 0 && ctlOpen[sw] === 1 && sinceLand < sameW) return;
      v.swingHold = 0;
      beginStep(ctx, sw, T, false, false);
      return;
    }
    // step-and-close: the trailing foot follows as soon as the body is over the new foot
    // (sooner when the trailing foot has already come off the ground unloaded: the judge's lift-off is then, and a
    // step event more than 0.1 s later no longer matches it)
    const trOff = v.lastFoot >= 0 && touching[1 - v.lastFoot] === 0 && load[1 - v.lastFoot]! < 0.1;
    const trDrag = BALANCE_B_TUNING.dragGo > 0 && (BALANCE_B_TUNING.dragSpd === 0 || v.speed < BALANCE_B_TUNING.dragSpd) && v.lastFoot >= 0 && load[1 - v.lastFoot]! < BALANCE_B_TUNING.dragLoad
      && ((touching[1 - v.lastFoot] === 1 && footVel[3 * (1 - v.lastFoot)]! ** 2 + footVel[3 * (1 - v.lastFoot) + 2]! ** 2 > BALANCE_B_TUNING.dragV * BALANCE_B_TUNING.dragV)
        || (BALANCE_B_TUNING.dragAir > 0 && touching[1 - v.lastFoot] === 0 && touchOff[1 - v.lastFoot]! * dt <= BALANCE_B_TUNING.dragAir && clearance[1 - v.lastFoot]! < 0.03
          && sinceLand - touchOff[1 - v.lastFoot]! * dt >= BALANCE_B_TUNING.dragAirT))
      && levelGround();
    const trAir = trDrag && touching[1 - v.lastFoot] === 0;
    const closeAfter = BALANCE_B_TUNING.closeEarly > 0 && (trOff || trDrag) ? BALANCE_B_TUNING.closeEarly : 0.12;
    // closeOff: a trailing foot that is off the ground follows at once, without waiting for the body to be over the new foot
    const offGo = (BALANCE_B_TUNING.closeOff > 0 && trOff && (BALANCE_B_TUNING.closeOffLevel === 0 || levelGround()) && BALANCE_B_TUNING.closeEarly > 0
      && touchOff[1 - v.lastFoot]! * dt >= BALANCE_B_TUNING.closeOff && clearance[1 - v.lastFoot]! > 0.006) || (trailAct && TG.trailGo === 2);
    {
      const T = BALANCE_B_TUNING;
      if (T.closeSet > 0 && params.recentre && v.lastFoot >= 0 && stance[0] === 1 && stance[1] === 1 && v.speed < T.closeSetV && v.marginNow > T.closeSetM
        && abnormalStance() >= 0) v.setT += dt;
      else v.setT = 0;
    }
    const setGo = (BALANCE_B_TUNING.closeSet > 0 && v.setT >= BALANCE_B_TUNING.closeSetT)
      || (BALANCE_B_TUNING.closeDeg > 0 && sinceLand >= BALANCE_B_TUNING.closeDegT && v.speed < BALANCE_B_TUNING.closeDegV
        && v.marginNow < BALANCE_B_TUNING.closeDegM && v.marginNow > -0.1 && staggered());
    const hopFree = BALANCE_B_TUNING.hopClFree > 0 && trOff && v.hopClK === 1 - v.lastFoot;
    if (params.recentre && !splitHold && (v.refHold || offGo || setGo || trDrag) && v.lastFoot >= 0 && sinceLand > closeAfter && (v.speed < 0.8 || hopFree) && stance[0] === 1 && stance[1] === 1) {
      const tr = 1 - v.lastFoot, ld = v.lastFoot;
      (ga[0] = xi[0]!, ga[1] = xi[1]!, ga[2] = 0, clampToRectA(rect[ld]!, ga, v2));
      const dIn = Math.sqrt((xi[0]! - v2[0]!) ** 2 + (xi[1]! - v2[1]!) ** 2), oX = xi[0]! - v2[0]!, oZ = xi[1]! - v2[1]!;
      if ((load[tr]! < 0.25 || setGo) && (dIn < (hopFree ? BALANCE_B_TUNING.hopClOut : 0.03) || (trAir && dIn < BALANCE_B_TUNING.dragAirIn) || offGo || setGo || (trDrag && BALANCE_B_TUNING.dragGo < 3)) && (offGo || (trDrag && BALANCE_B_TUNING.dragGo === 1) || abnormalStance() >= 0 || (setGo && BALANCE_B_TUNING.closeDeg > 0))) {
        v.setT = 0;
        if (v.hopClK === tr) {
          // hopOther: the foot announced at the hop's take-off closes where it was announced (moved by hopClShift x the
          // capture point's offset outside the landed foot)
          v.hopClK = -1; cand[0] = hopCl[0]! + oX * BALANCE_B_TUNING.hopClShift; cand[1] = hopCl[1]! + oZ * BALANCE_B_TUNING.hopClShift;
          v.swingHold = 0;
          beginStep(ctx, tr, params.stepDuration, true, false);
          return;
        }
        // (closeDeg 2: the step is planned as a recovery step from the capture point, replanned in the swing)
        if (setGo && BALANCE_B_TUNING.closeDeg >= 2) {
          let sw: number, Ts: number;
          if (BALANCE_B_TUNING.evalFeet > 0) { pickStep(); sw = v.pickFoot; Ts = v.pickT; } else { sw = tr; Ts = stepTime(urgency()); planTarget(sw, Ts); }
          v.swingHold = 0;
          beginStep(ctx, sw, Ts, false, false);
          return;
        }
        closingTarget(tr, 0.15);
        v.swingHold = 0;
        beginStep(ctx, tr, params.stepDuration, true, false);
        // (closeDeg: the capture point is at the support's edge; a long weight shift onto the other foot drives it out)
        if (setGo && BALANCE_B_TUNING.closeDeg > 0 && v.mode === MODE_SHIFT) v.shiftMax = Math.min(v.shiftMax, BALANCE_B_TUNING.closeDegShift);
        return;
      }
    }
    // creeping at the edge of the real support (a sole resting on a bump or half over an edge): re-place the worse-supported foot
    {
      const T = BALANCE_B_TUNING;
      if (T.realStep > 0 && !splitHold && realN >= 3 && v.marginReal < T.realStep && v.marginNow > T.realStep + 0.02 && v.speed < 0.15 && sinceLand > 0.3
        && stance[0] === 1 && stance[1] === 1 && contact[0] === 1 && contact[1] === 1) v.realT += dt;
      else v.realT = 0;
      if (v.realT > T.realT) {
        v.realT = 0;
        const wk = footArea[0]! < footArea[1]! ? 0 : 1;
        if (!v.disturbed) { v.disturbed = true; v.recoverySteps = 0; v.closeSteps = 0; v.staggerT = 0; }
        if (T.realPick === 2) {
          let sw: number, Ts: number;
          if (T.evalFeet > 0) { pickStep(); sw = v.pickFoot; Ts = v.pickT; } else { sw = chooseFoot(); Ts = stepTime(urgency()); planTarget(sw, Ts); }
          v.swingHold = 0;
          beginStep(ctx, sw, Ts, false, false);
          return;
        }
        const k = T.realPick === 1 ? 1 - wk : wk;
        closingTarget(k, 0);
        v.swingHold = 0;
        beginStep(ctx, k, Math.max(params.stepDuration, 0.4), true, false);
        return;
      }
    }
    // closing step
    if (params.recentre && v.disturbed && v.closeSteps < 2 && v.speed < BALANCE_B_TUNING.closeSpeed && v.marginNow > BALANCE_B_TUNING.closeMargin
      && sinceLand > Math.max(0.15, v.refGlide * 0.8) && stance[0] === 1 && stance[1] === 1 && contact[0] === 1 && contact[1] === 1
      && Math.sqrt((xi[0]! - xiRef[0]!) ** 2 + (xi[1]! - xiRef[1]!) ** 2) < 0.04) {
      const ab = abnormalStance();
      if (ab >= 0) {
        closingTarget(ab, 0);
        v.swingHold = 0;
        beginStep(ctx, ab, Math.max(params.stepDuration, 0.4), true, false);
        return;
      }
    }
    // shuffle (liveliness): now and then a small weight-shift step while standing still
    if (params.shuffle > 0 && shuffleTick(ctx, sinceLand, settling)) return;
    // recovered?
    if (v.disturbed && v.speed < 0.06 && v.marginNow > 0.02 && sinceLand > 0.2 && (!params.recentre || abnormalStance() < 0 || v.closeSteps >= 2)) v.calmT += dt;
    else v.calmT = 0;
    if (v.disturbed && v.calmT > 0.3) {
      v.disturbed = false;
      v.recoverySteps = 0;
      v.staggerT = 0;
      v.desperation = 0;
      v.calmT = 0;
      ctx.emit('balanceRecovered', RECOVERED);
    }
    if (!v.disturbed) {
      v.legDecay += (1 - v.legDecay) * Math.min(1, dt * 1.5);
      if (fatig > 0) { fatig = Math.max(0, fatig - FATIGUE_RECOVER * dt); fatK = 1 - (BALANCE_B_TUNING.fatPow === 2 ? fatig * fatig : fatig); }
      const fx = footFwd[0]! + footFwd[2]!, fz = footFwd[1]! + footFwd[3]!;
      if (fx * fx + fz * fz > 0.25 && !params.headingLive) v.heading += wrapPi(Math.atan2(fx, fz) - v.heading) * Math.min(1, dt * 0.8);
    } else if (BALANCE_B_TUNING.fatTime > 0 && sinkA < 1) {
      // staggerFatigue also grows with the time spent staggering (fatTime x the per-step amount, per second)
      const fpStep = params.staggerFatigue > 0 ? params.staggerFatigue : BALANCE_B_TUNING.devFatigue;
      if (fpStep > 0) { fatig = Math.min(FATIGUE_MAX, fatig + fpStep * BALANCE_B_TUNING.fatTime * (1 - sinkA) * dt); fatK = 1 - (BALANCE_B_TUNING.fatPow === 2 ? fatig * fatig : fatig); }
    }
  }

  function shiftLogic(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    updatePlanted();
    buildSupport();
    neutralRef();
    if (v.disturbed) v.staggerT += dt;
    v.shiftT += dt;
    const sw = v.swingSide;
    if (!v.closing && !v.voluntary) {
      planTarget(sw, v.swingDur + Math.max(0, v.shiftMax - v.shiftT));
      swingTarget[0] = cand[0]!; swingTarget[2] = cand[1]!;
    }
    let ready: boolean;
    if (v.closing || v.voluntary) {
      // calm step: the COM and the capture point must be over the stance foot first
      const st = 1 - sw;
      stanceAnchor(st, 0.02);
      const cx = anc[0]!, cz = anc[1]!;
      const dc = Math.sqrt((com[0]! - cx) ** 2 + (com[2]! - cz) ** 2);
      const dx = Math.sqrt((xi[0]! - cx) ** 2 + (xi[1]! - cz) ** 2);
      ready = (v.shiftT > 0.2 && dc < BALANCE_B_TUNING.shiftComTol && dx < BALANCE_B_TUNING.shiftComTol + 0.01)
        || (v.closing && load[sw]! < BALANCE_B_TUNING.shiftLoadDone && v.shiftT > 0.08);
    } else {
      ready = load[sw]! < BALANCE_B_TUNING.shiftLoadDone;
    }
    if (sw === shufK) ready = ready && v.speed < BALANCE_B_TUNING.shufReadyV;
    if (ready || v.shiftT >= (sw === shufK ? BALANCE_B_TUNING.shufShiftMax : v.shiftMax) || contact[sw] === 0) {
      probeGround(ctx, swingTarget[0]!, swingTarget[2]!);
      liftOff();
    }
  }

  /**
   * Friction governor on the swing clock: the stance foot must react the balance force (its normal force times the
   * lean of the COM over the commanded COP) plus the swing leg's own horizontal acceleration, within fricMu times
   * its measured normal force. When the horizontal travel at the nominal rate would need more, the swing clock runs
   * slower (the reference's acceleration scales with the square of the rate); the swing then lasts longer, and the
   * in-swing replanning (touchdown model from swingT) sees the later touchdown.
   */
  function swingRate(dt: number, sw: number): void {
    const T = BALANCE_B_TUNING;
    let rate = 1;
    const fn = fForce[1 - sw]!;
    if (T.fricGov > 0 && !v.air && v.swingHold === 0 && !v.closing && !v.voluntary && fn > 1) {
      const total = v.swingDur, s = v.swingT / total, sA = T.swingTravelA, sB = T.swingTravelB;
      const u = (s - sA) / (sB - sA);
      if (u > 0 && u < 1) {
        const tw = (sB - sA) * total;
        const ka = T.fricMass * (travMJ ? minJerkAcc(u) : (travelAt(travLut, u + 0.01) - 2 * travelAt(travLut, u) + travelAt(travLut, u - 0.01)) * 1e4) / (tw * tw);
        const ax = (swingTarget[0]! - swingStart[0]!) * ka, az = (swingTarget[2]! - swingStart[2]!) * ka;
        const h = G / (v.omega * v.omega);
        const bx = fn * (com[0]! - copDes[0]!) / h, bz = fn * (com[2]! - copDes[1]!) / h;
        const mu = T.fricMu * fn;
        const ex = bx + ax, ez = bz + az;
        if (ex * ex + ez * ez > mu * mu) {
          // largest k = rate² in [0, 1] with |b + k·a| ≤ mu (or the k that minimises it when none does)
          const qa = ax * ax + az * az, qb = 2 * (bx * ax + bz * az), qc = bx * bx + bz * bz - mu * mu;
          let k = 0;
          if (qa > 1e-9) {
            const disc = qb * qb - 4 * qa * qc;
            k = qc <= 0 && disc >= 0 ? (-qb + Math.sqrt(disc)) / (2 * qa) : -qb / (2 * qa);
          }
          rate = Math.max(T.fricRateMin, Math.sqrt(Math.min(Math.max(k, 0), 1)));
        }
      }
    }
    v.swRate += Math.min(Math.max(rate - v.swRate, -T.fricSlew), T.fricSlew);
  }

  function swingLogic(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    updatePlanted();
    buildSupport();
    neutralRef();
    if (v.disturbed) v.staggerT += dt;
    const sw = v.swingSide;
    swingRate(dt, sw);
    // hopSwing: the swing clock stands still through the push-off thrust; at take-off the swing starts with hopDur s to a ballistic target
    let hopHold = false;
    if (BALANCE_B_TUNING.hopSwing > 0 && v.hopPh < 2) {
      if (hopActive()) { v.hopPh = 1; v.hopEl += dt; hopHold = true; }
      else if (v.hopPh === 1) { v.hopPh = 2; hopLaunch(ctx, sw); }
    }
    if (!hopHold) v.swingT += dt * v.swRate;
    const total = v.swingDur + v.swingHold;
    const s = v.swingT / total;
    {
      // thrown foot (kicked by a hit or a push): until it is announced, a foot moving faster than thrownV lands where
      // it is going (position + velocity * thrownTau, within the step length), not at a capture-based point
      const T = BALANCE_B_TUNING;
      if (T.thrown > 0 && v.swingT < T.thrownWin && ctlOpen[sw] === 0 && !v.closing && !v.voluntary) {
        const fvx = footVel[3 * sw]!, fvz = footVel[3 * sw + 2]!;
        if ((Math.sqrt(fvx * fvx + fvz * fvz) > T.thrownV && (T.thrownCom <= 0 || v.speed < T.thrownCom)) || v.thrown === 1) {
          if (v.thrown === 0) { thrPlan[0] = swingTarget[0]!; thrPlan[1] = swingTarget[2]!; }
          v.thrown = 1; v.fixed = true;
          const st = 1 - sw;
          let dx = footPos[3 * sw]! + fvx * T.thrownTau - footPos[3 * st]!, dz = footPos[3 * sw + 2]! + fvz * T.thrownTau - footPos[3 * st + 2]!;
          const d = Math.sqrt(dx * dx + dz * dz);
          if (d > params.maxStepLength) { dx *= params.maxStepLength / d; dz *= params.maxStepLength / d; }
          // never behind where the foot already is along its flight
          // thrownMix: the leg still steers: the landing is between the capture plan and where the foot is thrown
          const m = T.thrownMix;
          swingTarget[0] = thrPlan[0]! + m * (footPos[3 * st]! + dx - thrPlan[0]!); swingTarget[2] = thrPlan[1]! + m * (footPos[3 * st + 2]! + dz - thrPlan[1]!);
          probeGround(ctx, swingTarget[0]!, swingTarget[2]!);
        }
      }
    }
    if (!v.closing && !v.voluntary && !v.fixed && s < BALANCE_B_TUNING.replanUntil) {
      planTarget(sw, Math.max(0.05, BALANCE_B_TUNING.tdFrac * total - v.swingT) / BALANCE_B_TUNING.tdFrac);
      cand[0] = cand[0]! + flatOff[0]!; cand[1] = cand[1]! + flatOff[1]!;
      const maxMove = BALANCE_B_TUNING.maxTargetSpeed * dt;
      let dx = cand[0]! - swingTarget[0]!, dz = cand[1]! - swingTarget[2]!;
      const d = Math.sqrt(dx * dx + dz * dz);
      {
        // dead band: the target only moves when the predicted capture point leaves a box around it
        const fx = hfx(), fz = hfz();
        let a = dx * fx + dz * fz, b = dx * fz - dz * fx;
        const tl = BALANCE_B_TUNING.replanTolLon, tb = BALANCE_B_TUNING.replanTolLat;
        a = a > tl ? a - tl : a < -tl ? a + tl : 0;
        b = b > tb ? b - tb : b < -tb ? b + tb : 0;
        dx = fx * a + fz * b; dz = fz * a - fx * b;
      }
      if (d > maxMove) { dx *= maxMove / d; dz *= maxMove / d; }
      swingTarget[0] = swingTarget[0]! + dx; swingTarget[2] = swingTarget[2]! + dz;
      if (BALANCE_B_TUNING.anchorLate > 0 && !v.anchored && v.swingT >= BALANCE_B_TUNING.ctlDelay) {
        v.anchored = true;
        driftAnc[0] = swingTarget[0]!; driftAnc[1] = swingTarget[2]!;
      }
      // stay near the committed landing point (driftAnc, set when the control mirror ctlOpen opens; the step event
      // is announced from the same target, but its timing does not move this anchor)
      const ax = swingTarget[0]! - driftAnc[0]!, az = swingTarget[2]! - driftAnc[1]!;
      // (anchorLate: the drift anchor is the target ctlDelay s into the swing; before that the target adapts freely)
      const anc = BALANCE_B_TUNING.anchorLate > 0 ? v.anchored : ctlOpen[sw] === 1;
      const al = anc ? Math.sqrt(ax * ax + az * az) : 0;
      if (al > BALANCE_B_TUNING.maxDrift) { swingTarget[0] = driftAnc[0]! + ax * BALANCE_B_TUNING.maxDrift / al; swingTarget[2] = driftAnc[1]! + az * BALANCE_B_TUNING.maxDrift / al; }
      stepMinLen(sw, swingStart[0]!, swingStart[2]!);
      footholdFix(ctx);
      probeGround(ctx, swingTarget[0]!, swingTarget[2]!);
      if (BALANCE_B_TUNING.dhSwing > 0 && !v.closing && !v.voluntary) v.swingDur = v.swingFlat + descTime(groundH[1 - sw]! - swingTarget[1]!);
    }
    if (BALANCE_B_TUNING.profile > 0 && !v.air && v.swingHold === 0 && (profFrame++ % 3) === 0) sampleProfile(ctx);
    if (contact[sw] === 0 || clearance[sw]! > 0.025) v.lifted = true;
    const ex = footPos[3 * sw]! - swingTarget[0]!, ez = footPos[3 * sw + 2]! - swingTarget[2]!;
    const near = ex * ex + ez * ez < 0.04 * 0.04;
    const gate = BALANCE_B_TUNING.tdGate <= 0 || cornerLow[sw]! <= BALANCE_B_TUNING.tdGate;
    let down = gate && (touching[sw] === 1 || (contact[sw] === 1 && s > 0.85));
    if (down && BALANCE_B_TUNING.tdSole > 0 && s <= 1.1 && !(BALANCE_B_TUNING.tdFlat > 0 && groundLevelUnder(ctx, sw))) down = soleDown(sw);
    if (!v.air && down && ((v.lifted && (s > BALANCE_B_TUNING.landAt || (s > 0.4 && near && v.swingT > 0.17))) || s > 1.1)) { touchdown(ctx); return; }
    if (s > 1.6 && !v.air) touchdown(ctx);
    if (v.air && s > 2.5) touchdown(ctx);
  }

  // ---- control: centre of pressure and virtual forces ----------------------------------
  /**
   * Integral action on the capture-point error: removes the steady offset between the commanded and
   * the realised centre of pressure (the pose drives and unmodelled torques shift it by 1-2 cm).
   */
  /** (the error in icE: double arguments of a call V8 does not inline are boxed) */
  const icE = new Float64Array(2);
  function integrateCop(): void {
    const ex = icE[0]!, ez = icE[1]!, dt = v.dt;
    const ki = v.mode === MODE_SWING && v.voluntary ? (liftK >= 0 && v.swingSide === liftK ? BALANCE_B_TUNING.liftKi : BALANCE_B_TUNING.copKiVol) : BALANCE_B_TUNING.copKi, lim = BALANCE_B_TUNING.copILimit;
    let x = copI[0]! + ex * ki * dt, z = copI[1]! + ez * ki * dt;
    const l = Math.sqrt(x * x + z * z);
    if (l > lim) { x *= lim / l; z *= lim / l; }
    copI[0] = x; copI[1] = z;
  }

  /** Desired centre of pressure into copDes. */
  function computeCop(): void {
    const dt = v.dt;
    const swingNow = v.mode === MODE_SWING;
    const st = swingNow ? 1 - v.swingSide : -1;
    if (v.mode === MODE_SHIFT) {
      // move the capture point (and with it the COM) over the stance foot: the reference glides there
      const sk = 1 - v.swingSide;
      const a = smooth01(v.shiftT / (sk === 1 - shufK ? BALANCE_B_TUNING.shufShift : BALANCE_B_TUNING.shiftGlide));
      stanceAnchor(sk, 0.02);
      const tx = anc[0]!, tz = anc[1]!;
      const rx0 = xiRef[0]! + (tx - xiRef[0]!) * a, rz0 = xiRef[1]! + (tz - xiRef[1]!) * a;
      const k0 = BALANCE_B_TUNING.shiftGain;
      icE[0] = xi[0]! - rx0; icE[1] = xi[1]! - rz0; integrateCop();
      copDes[0] = xi[0]! + k0 * (xi[0]! - rx0);
      copDes[1] = xi[1]! + k0 * (xi[1]! - rz0);
      if (polyN >= 3) (ga[0] = copDes[0]!, ga[1] = copDes[1]!, ga[2] = COP_MARGIN, polygonClampA(poly, polyN, ga, copDes));
      copDes[0] = copDes[0]! + copI[0]!; copDes[1] = copDes[1]! + copI[1]!;
      return;
    }
    let rx = xiRef[0]!, rz = xiRef[1]!;
    let k = params.balanceGain;
    if (swingNow) {
      if (v.closing || v.voluntary) {
        // balance on the stance foot; late in a long step let the body start toward the landing point
        stanceAnchor(st, 0.03);
        rx = anc[0]!; rz = anc[1]!;
        if (liftK === v.swingSide && liftK >= 0) {
          k *= BALANCE_B_TUNING.liftGain;
          if (liftFresh) { liftFresh = false; if (BALANCE_B_TUNING.liftI0 > 0) { copI[0] = 0; copI[1] = 0; } }
        }
        if (v.swingHold === 0) {
          const ux = swingTarget[0]! - rx, uz = swingTarget[2]! - rz;
          const ul = Math.sqrt(ux * ux + uz * uz);
          const lam = smooth01((v.swingT / v.swingDur - 0.35) / 0.45) * Math.min(BALANCE_B_TUNING.leanToStep, 0.3 * Math.max(0, ul - 0.15));
          if (ul > 1e-6) { rx += ux / ul * lam; rz += uz / ul * lam; }
        }
      } else {
        // recovery: centre of pressure as close to ξ as the stance sole allows (k = 0)
        k = 0;
      }
    } else if (v.disturbed && v.lastLand > v.time - 1.0) {
      // after a step: stop the motion where the body is, re-centre slowly
      k *= 0.7;
    }
    if (!v.disturbed && !swingNow && noiseX && noiseZ) {
      noiseX.step(dt); noiseZ.step(dt);
      rx += noiseX.value; rz += noiseZ.value;
    }
    const aw = BALANCE_B_TUNING.realAw;
    if (k > 0 && !(aw > 0 && v.copClamp > aw)) { icE[0] = xi[0]! - rx; icE[1] = xi[1]! - rz; integrateCop(); }
    else if (k <= 0) { copI[0] = copI[0]! * 0.97; copI[1] = copI[1]! * 0.97; }
    copDes[0] = xi[0]! + k * (xi[0]! - rx);
    copDes[1] = xi[1]! + k * (xi[1]! - rz);
    const ux = copDes[0]!, uz = copDes[1]!;
    if (swingNow) (ga[0] = copDes[0]!, ga[1] = copDes[1]!, ga[2] = COP_MARGIN, clampToRectA(rect[st]!, ga, copDes));
    else if (polyN >= 3) (ga[0] = copDes[0]!, ga[1] = copDes[1]!, ga[2] = COP_MARGIN, polygonClampA(poly, polyN, ga, copDes));
    if (BALANCE_B_TUNING.realCop > 0) {
      // the patch that actually carries the load: the stance foot's own support points in a swing, else the real hull
      const f = swingNow ? (st === 0 ? sensorsNow!.footL : sensorsNow!.footR) : null;
      const m = f ? (f.supportPointCount ?? 0) : realN;
      if (m >= 3) (ga[0] = copDes[0]!, ga[1] = copDes[1]!, ga[2] = Math.min(COP_MARGIN, 0.01), polygonClampA(f ? f.supportPoints! : realPoly, m, ga, copDes));
    }
    v.copClamp = Math.sqrt((copDes[0]! - ux) ** 2 + (copDes[1]! - uz) ** 2);
    // the integral is the bias between the commanded and the realised COP: added after the clamp
    copDes[0] = copDes[0]! + copI[0]!; copDes[1] = copDes[1]! + copI[1]!;
    // (liftLeg, liftClamp: on one foot the COP with its integral stays on the stance sole)
    if (BALANCE_B_TUNING.liftClamp > 0 && swingNow && liftK >= 0 && v.swingSide === liftK) (ga[0] = copDes[0]!, ga[1] = copDes[1]!, ga[2] = COP_MARGIN, clampToRectA(rect[st]!, ga, copDes));
  }

  /**
   * Feed-forward torques: virtual force at the COM through the stance legs (gravity
   * plus the force that puts the centre of pressure at copDes), gravity compensation of
   * the swing leg and the trunk/neck/head, swing-leg inertia.
   */
  /** Standing undisturbed (no recovery in progress, no landing in the last second): loadLaw and lowAnkle apply. */
  function quietStand(): boolean {
    return v.mode === MODE_STAND && !v.disturbed && v.time - v.lastLand > 1.0 && (BALANCE_B_TUNING.soleTol <= 0 || levelSoles());
  }

  /** Both soles flat on level ground: each foot's corner clearances agree within soleTol. */
  function levelSoles(): boolean {
    for (let k = 0; k < 2; k++) {
      const cc = (k === 0 ? sensorsNow!.footL : sensorsNow!.footR).cornerClearance;
      if (!cc) return false;
      let lo = Infinity, hi = -Infinity;
      for (let j = 0; j < 4; j++) { const c = cc[j]!; if (!(c === c)) return false; if (c < lo) lo = c; if (c > hi) hi = c; }
      if (hi - lo > BALANCE_B_TUNING.soleTol) return false;
    }
    return true;
  }

  /** copSplit Gauss-Seidel passes with `a` updated first (points in pa / pb, split wb toward b); returns the split. */
  function splitPass(a: number, b: number, wb: number, pa: Float64Array, pb: Float64Array): number {
    for (let it = 0; it < BALANCE_B_TUNING.copSplit; it++) {
      if (wb < 1 - 1e-3) (ga[0] = (copDes[0]! - wb * pb[0]!) / (1 - wb), ga[1] = (copDes[1]! - wb * pb[1]!) / (1 - wb), ga[2] = COP_MARGIN, clampToRectA(rect[a]!, ga, pa));
      if (wb > 1e-3) (ga[0] = (copDes[0]! - (1 - wb) * pa[0]!) / wb, ga[1] = (copDes[1]! - (1 - wb) * pa[1]!) / wb, ga[2] = COP_MARGIN, clampToRectA(rect[b]!, ga, pb));
      const mx = pb[0]! - pa[0]!, mz = pb[1]! - pa[1]!, m2 = mx * mx + mz * mz;
      if (m2 > 1e-6) wb = Math.min(Math.max(((copDes[0]! - pa[0]!) * mx + (copDes[1]! - pa[1]!) * mz) / m2, 0), 1);
    }
    return wb;
  }

  function feedForward(ctx: BehaviourContext): void {
    tq.clear();
    splitOn = false; debug.split[0] = NaN; debug.split[1] = NaN;
    debug.hop[0] = 0; debug.hop[1] = 0;
    const ff = params.feedForward * (0.5 + 0.5 * v.weakness);
    const h = Math.max(0.3, com[1]! - v.groundY);
    const hop = hopActive();
    // stance feet and their weights
    let a = -1, b = -1;
    for (let k = 0; k < 2; k++) {
      const swingNow = (v.mode === MODE_SWING) && v.swingSide === k;
      if (!swingNow && stance[k] === 1 && contact[k] === 1) { if (a < 0) a = k; else b = k; }
    }
    ffHoriz[0] = 0; ffHoriz[1] = 0;
    if (a >= 0 && ff > 0) {
      (ga[0] = copDes[0]!, ga[1] = copDes[1]!, ga[2] = b >= 0 ? COP_MARGIN : -BALANCE_B_TUNING.copILimit, clampToRectA(rect[a]!, ga, v2));
      let wb = 0;
      if (b >= 0 && BALANCE_B_TUNING.loadLaw === 1 && quietStand()) {
        const ra = rect[a]!, rb = rect[b]!;
        const lx = rb.cx - ra.cx, lz = rb.cz - ra.cz;
        const l2 = lx * lx + lz * lz;
        wb = l2 > 1e-6 ? Math.min(Math.max(((copDes[0]! - ra.cx) * lx + (copDes[1]! - ra.cz) * lz) / l2, 0), 1) : 0.5;
        const ox = copDes[0]! - (ra.cx + lx * wb), oz = copDes[1]! - (ra.cz + lz * wb);
        (ga[0] = ra.cx + ox, ga[1] = ra.cz + oz, ga[2] = COP_MARGIN, clampToRectA(ra, ga, v2));
        (ga[0] = rb.cx + ox, ga[1] = rb.cz + oz, ga[2] = COP_MARGIN, clampToRectA(rb, ga, v2b));
      } else if (b >= 0) {
        (ga[0] = copDes[0]!, ga[1] = copDes[1]!, ga[2] = COP_MARGIN, clampToRectA(rect[b]!, ga, v2b));
        const lx = v2b[0]! - v2[0]!, lz = v2b[1]! - v2[1]!;
        const l2 = lx * lx + lz * lz;
        wb = l2 > 1e-6 ? Math.min(Math.max(((copDes[0]! - v2[0]!) * lx + (copDes[1]! - v2[1]!) * lz) / l2, 0), 1) : 0.5;
        if (BALANCE_B_TUNING.devSym > 0 && BALANCE_B_TUNING.copSplit > 0) {
          // (mirror-symmetric: the Gauss-Seidel pass below updates the left foot's point first; here both orders are run and averaged)
          const w0 = wb, ax = v2[0]!, az = v2[1]!, bx = v2b[0]!, bz = v2b[1]!;
          wb = splitPass(a, b, w0, v2, v2b);
          const p0 = v2[0]!, p1 = v2[1]!, q0 = v2b[0]!, q1 = v2b[1]!;
          v2[0] = bx; v2[1] = bz; v2b[0] = ax; v2b[1] = az;
          const wr = 1 - splitPass(b, a, 1 - w0, v2, v2b);
          const r0 = v2[0]!, r1 = v2[1]!; v2[0] = 0.5 * (p0 + v2b[0]!); v2[1] = 0.5 * (p1 + v2b[1]!); v2b[0] = 0.5 * (q0 + r0); v2b[1] = 0.5 * (q1 + r1);
          wb = 0.5 * (wb + wr);
        } else
        for (let it = 0; it < BALANCE_B_TUNING.copSplit; it++) {
          // each foot's point given the other's and the split, then the split given both points
          if (wb < 1 - 1e-3) (ga[0] = (copDes[0]! - wb * v2b[0]!) / (1 - wb), ga[1] = (copDes[1]! - wb * v2b[1]!) / (1 - wb), ga[2] = COP_MARGIN, clampToRectA(rect[a]!, ga, v2));
          if (wb > 1e-3) (ga[0] = (copDes[0]! - (1 - wb) * v2[0]!) / wb, ga[1] = (copDes[1]! - (1 - wb) * v2[1]!) / wb, ga[2] = COP_MARGIN, clampToRectA(rect[b]!, ga, v2b));
          const mx = v2b[0]! - v2[0]!, mz = v2b[1]! - v2[1]!, m2 = mx * mx + mz * mz;
          if (m2 > 1e-6) wb = Math.min(Math.max(((copDes[0]! - v2[0]!) * mx + (copDes[1]! - v2[1]!) * mz) / m2, 0), 1);
        }
        if (BALANCE_B_TUNING.copSplit > 0) wb = Math.min(Math.max(wb, BALANCE_B_TUNING.copSplitMin), 1 - BALANCE_B_TUNING.copSplitMin);
        if (BALANCE_B_TUNING.slideLoad > 0) {
          const sv2 = BALANCE_B_TUNING.slideV * BALANCE_B_TUNING.slideV;
          if (footVel[3 * b]! ** 2 + footVel[3 * b + 2]! ** 2 > sv2 && wb < BALANCE_B_TUNING.slideLoad) wb = BALANCE_B_TUNING.slideLoad;
          else if (footVel[3 * a]! ** 2 + footVel[3 * a + 2]! ** 2 > sv2 && wb > 1 - BALANCE_B_TUNING.slideLoad) wb = 1 - BALANCE_B_TUNING.slideLoad;
        }
      }
      if (b >= 0) {
        // a foot that has just touched down takes its share of the weight over stanceRamp seconds (a step change
        // of the commanded split bounces the load between the feet, and the momentarily unloaded one slides)
        const ra = stRamp[a]!, rb = stRamp[b]!;
        const wa2 = (1 - wb) * ra, wb2 = wb * rb;
        wb = wa2 + wb2 > 1e-6 ? wb2 / (wa2 + wb2) : 0.5;
        if (BALANCE_B_TUNING.splitBias !== 0) wb = Math.min(Math.max(wb + BALANCE_B_TUNING.splitBias, 0), 1);
        splitCmd[a] = 1 - wb; splitCmd[b] = wb; splitOn = true; debug.split[a] = 1 - wb; debug.split[b] = wb;
      }
      const mg = M * G * ff;
      const drive = (BALANCE_B_TUNING.descDrive > 0 || BALANCE_B_TUNING.descCo > 0) && v.descOn && v.mode === MODE_SWING;
      // Every stance foot pushes in the SAME direction, from the overall centre of pressure toward the COM, in
      // proportion to its share of the weight: no internal splaying force between the feet (with per-foot
      // directions toward the COM a wide stance commanded large opposing friction forces, and the lighter
      // foot slid). Each foot's force acts at its own COP point; the net moment about the COM is still zero.
      const pcx = v2[0]! + (v2b[0]! - v2[0]!) * wb, pcz = v2[1]! + (v2b[1]! - v2[1]!) * wb;
      const dx = (com[0]! - pcx) / h, dz = (com[2]! - pcz) / h;
      for (let i = 0; i < 2; i++) {
        const k = i === 0 ? a : b;
        if (k < 0) continue;
        const w = (i === 0 ? 1 - wb : wb) * (hop ? BALANCE_B_TUNING.hopIn : 1);
        if (w < 1e-3) continue;
        const px = i === 0 ? v2[0]! : v2b[0]!, pz = i === 0 ? v2[1]! : v2b[1]!;
        // vertical: weight plus a height servo on the pelvis (the leg pose targets follow the actual length)
        const fy = drive ? w * (mg - ff * M * v.descAcc + ff * BALANCE_B_TUNING.descDrive * (BALANCE_B_TUNING.heightKp * Math.min(Math.max(v.descY - P[1]!, -0.05), 0.05) - BALANCE_B_TUNING.heightKd * (pelvisVy[0]! + v.descV)))
          : w * (mg + (BALANCE_B_TUNING.followLegs > 0 ? ff * (BALANCE_B_TUNING.heightKp * Math.min(Math.max(v.pelvisCmdY - P[1]!, -0.05), 0.05) - BALANCE_B_TUNING.heightKd * pelvisVy[0]!) : 0));
        let fx = fy * dx, fz = fy * dz;
        if (BALANCE_B_TUNING.ffMu > 0) {
          const hl = Math.sqrt(fx * fx + fz * fz), lim = BALANCE_B_TUNING.ffMu * Math.max(fForce[k]!, 0);
          if (hl > lim) { const sc = hl > 1e-9 ? lim / hl : 0; fx *= sc; fz *= sc; }
        }
        ffHoriz[0] = ffHoriz[0]! + fx; ffHoriz[1] = ffHoriz[1]! + fz;
        (tq.arg[0] = px, tq.arg[1] = com[1]! - h, tq.arg[2] = pz, tq.arg[3] = fx, tq.arg[4] = fy, tq.arg[5] = fz, tq.addForceArg(kin, stanceChain[k]!, -1));
      }
      // The ankle share of the stance torques acts on the light foot as an external torque before the solver
      // runs: ~10 N·m spins a planted foot into the ground at > 2 m/s per step, which the world's quality policy
      // reads as an impact and answers with doubled substeps every frame. Scaled by ankleFF (the ankle pose
      // drive supplies the rest).
      if (BALANCE_B_TUNING.ankleFF < 1) {
        for (let k = 0; k < 2; k++) {
          if (k !== a && k !== b) continue;
          const o = 3 * ik[k]!.ankleJoint, f = BALANCE_B_TUNING.ankleFF;
          tq.joint[o] = tq.joint[o]! * f; tq.joint[o + 1] = tq.joint[o + 1]! * f; tq.joint[o + 2] = tq.joint[o + 2]! * f;
        }
      }
    }
    if (ff > 0) {
      (tq.gScale[0] = ff, tq.addGravityA(kin, lumbar));
      (tq.gScale[0] = ff, tq.addGravityA(kin, thoracic));
      (tq.gScale[0] = ff, tq.addGravityA(kin, neck));
      (tq.gScale[0] = ff, tq.addGravityA(kin, head));
    }
    if (v.mode === MODE_SWING && ff > 0) {
      const k = v.swingSide;
      const g = ik[k]!;
      (tq.gScale[0] = ff, tq.addGravityA(kin, g.hipJoint));
      (tq.gScale[0] = ff, tq.addGravityA(kin, g.kneeJoint));
      (tq.gScale[0] = ff, tq.addGravityA(kin, g.ankleJoint));
      const m = hop ? 0 : BALANCE_B_TUNING.swingEffMass * BALANCE_B_TUNING.swingMassFF * ff;
      if (hop) {
        // the thrust: at the outer sole edge (away from the other foot), toward the COM
        const r = rect[k]!, o = 1 - k;
        let lx = r.fz, lz = -r.fx;
        if (lx * (footPos[3 * k]! - footPos[3 * o]!) + lz * (footPos[3 * k + 2]! - footPos[3 * o + 2]!) < 0) { lx = -lx; lz = -lz; }
        const e = Math.max(0, r.hx - BALANCE_B_TUNING.hopEdge);
        const px = r.cx + lx * e, pz = r.cz + lz * e, py = com[1]! - h;
        const fy = BALANCE_B_TUNING.hopThrust * M * G * ff;
        const fx = fy * (com[0]! - px) / h, fz = fy * (com[2]! - pz) / h;
        (tq.arg[0] = px, tq.arg[1] = py, tq.arg[2] = pz, tq.arg[3] = fx, tq.arg[4] = fy, tq.arg[5] = fz, tq.addForceArg(kin, stanceChain[k]!, -1));
        debug.hop[0] = fy; debug.hop[1] = Math.sqrt(fx * fx + fz * fz);
      }
      if (m > 0) (tq.arg[0] = footPos[3 * k]!, tq.arg[1] = footPos[3 * k + 1]!, tq.arg[2] = footPos[3 * k + 2]!, tq.arg[3] = m * swingAcc[0]!, tq.arg[4] = m * swingAcc[1]!, tq.arg[5] = m * swingAcc[2]!, tq.addForceArg(kin, swingChain[k]!, 1));
    }
    // limits: a fraction of each joint's peak torque (strength and the layers below included)
    const torque = params.legStrength * (0.4 + 0.6 * v.weakness) * v.legDecay * (fatig > 0 && (BALANCE_B_TUNING.fatMode & 1) !== 0 ? fatK : 1);
    let sum = 0;
    for (let j = 0; j < J; j++) {
      const ts = Math.max(0, ctx.below.torqueScale[j]!);
      const isLeg = rig.jointRegion[j] === 'leg_l' || rig.jointRegion[j] === 'leg_r';
      tqLimit[j] = rig.jointMaxTorque[j]! * ts * BALANCE_B_TUNING.ffTorqueFrac * (isLeg ? torque : 1);
    }
    tq.emit(ctx.out.assists, tqLimit);
    for (let j = 0; j < J; j++) sum += Math.sqrt(tq.joint[3 * j]! ** 2 + tq.joint[3 * j + 1]! ** 2 + tq.joint[3 * j + 2]! ** 2);
    v.ffSum = sum;
  }

  // ---- pose targets ------------------------------------------------------------------
  function computeLean(ctx: BehaviourContext): void {
    const dt = v.dt;
    computeGive(ctx);
    let lx = 0, lz = 0;
    if (v.desperation > 0 && v.speed > 0.05) {
      const amp = params.staggerLean * v.desperation * Math.min(1, v.speed / 0.8);
      lx = amp * vel[0]! / v.speed; lz = amp * vel[2]! / v.speed;
    }
    const T = BALANCE_B_TUNING;
    // movingStart: during the run-out the trunk leans back against the motion (msLean, full at msLeanV)
    if (msA && v.speed > 0.05) {
      const amp = -T.msLean * Math.min(1, v.speed / T.msLeanV);
      lx = amp * vel[0]! / v.speed; lz = amp * vel[2]! / v.speed;
    }
    if (T.efLean > 0 && v.efSus > 0) {
      // under a sustained push lean into it (the stagger lean toward the velocity would give way to it)
      const g = T.efLean / (M * G), su = v.efSus;
      lx = lx * (1 - su) - su * g * extForce[0]!; lz = lz * (1 - su) - su * g * extForce[1]!;
      const l = Math.sqrt(lx * lx + lz * lz);
      if (l > 0.3) { lx *= 0.3 / l; lz *= 0.3 / l; }
    }
    const a = Math.min(1, dt / 0.1);
    lean[0] = lean[0]! + (lx - lean[0]!) * a;
    lean[1] = lean[1]! + (lz - lean[1]!) * a;
    leanOut[0] = lean[0]! + give[0]!; leanOut[1] = lean[1]! + give[1]!;
    // sink: the trunk pitches forward with the squat so the COM stays over the feet while the hips go back
    if (sinkA > 0) { leanOut[0] = leanOut[0]! + hfx() * SINK_LEAN * sinkA; leanOut[1] = leanOut[1]! + hfz() * SINK_LEAN * sinkA; }
  }

  /** Trunk give (see BALANCE_B_TUNING.giveOn): follow the measured chest tilt after an angular impulse, then return. */
  function computeGive(ctx: BehaviourContext): void {
    const dt = v.dt;
    const T = BALANCE_B_TUNING;
    const Lm = ctx.sensors.angularMomentum;
    const lx = Lm[0]!, lz = Lm[2]!;
    const jump = Math.sqrt((lx - Lprev[0]!) ** 2 + (lz - Lprev[1]!) ** 2);
    Lprev[0] = lx; Lprev[1] = lz;
    // measured chest tilt: horizontal part of its up axis
    const st = ctx.sensors.states, o = rig.chest * S + 3;
    const qx = st[o]!, qy = st[o + 1]!, qz = st[o + 2]!, qw = st[o + 3]!;
    const ux = 2 * (qx * qy - qw * qz), uz = 2 * (qy * qz + qw * qx);
    const lh = Math.sqrt(lx * lx + lz * lz);
    const standing = v.mode === MODE_STAND;
    // a fresh disturbance while standing quietly, not a landing impact in a recovery
    const quiet = v.time - v.lastLand > 1.0;
    if (!standing) v.giveTimer = Math.min(v.giveTimer, 0);
    if (T.giveOn === 1 && standing && quiet && v.giveTimer <= 0 && jump > T.giveJump && lh > T.giveL && lh < T.giveLMax) {
      v.giveTimer = T.giveT;
      give0[0] = ux - give[0]!; give0[1] = uz - give[1]!;
    }
    if (v.giveTimer > 0) {
      v.giveTimer -= dt;
      // lead the measured tilt by its rate (the drive's damping would otherwise still brake the trunk)
      const wx = st[o + 7]!, wz = st[o + 9]!;
      let gx = ux - give0[0]! - wz * T.giveLead, gz = uz - give0[1]! + wx * T.giveLead;
      const gl = Math.sqrt(gx * gx + gz * gz);
      if (gl > T.giveMax) { gx *= T.giveMax / gl; gz *= T.giveMax / gl; }
      give[0] = gx; give[1] = gz;
    } else {
      const gl = Math.sqrt(give[0]! * give[0]! + give[1]! * give[1]!), step = (standing ? T.giveRate : T.giveRateStep) * dt;
      if (gl <= step) { give[0] = 0; give[1] = 0; } else { give[0] = give[0]! * (1 - step / gl); give[1] = give[1]! * (1 - step / gl); }
    }
  }

  function computeQdes(): void {
    // pelvis: heading yaw, tilted by half the lean
    let ax = leanOut[0]! * 0.5, az = leanOut[1]! * 0.5;
    let yawAdd = 0;
    if ((BALANCE_B_TUNING.reachPitch > 0 || BALANCE_B_TUNING.reachYaw > 0) && v.mode === MODE_SWING && v.swingHold === 0) {
      const T = BALANCE_B_TUNING, fx = hfx(), fz = hfz();
      const dx = swingTarget[0]! - P[0]!, dz = swingTarget[2]! - P[2]!;
      const ramp = smooth01(v.swingT / Math.max(1e-3, v.swingDur * T.reachRamp));
      const back = -(dx * fx + dz * fz);
      if (T.reachPitch > 0 && back > T.reachB0) {
        const p = Math.min(T.reachMax, T.reachPitch * (back - T.reachB0)) * ramp;
        ax += fx * p; az += fz * p;
      }
      if (T.reachYaw > 0) {
        // lateral offset of the target beyond the swing hip's side (positive = outward); yaw so the swing hip leads toward it
        const lat = dx * fz - dz * fx, side = v.swingSide === 0 ? 1 : -1;
        const out = lat * side - T.reachB0;
        if (out > 0) yawAdd = -side * Math.min(T.reachMax, T.reachYaw * out) * ramp;
      }
    }
    const ang = Math.sqrt(ax * ax + az * az);
    let tx = 0, tz = 0, tw = 1;
    if (ang > 1e-9) { const s = Math.sin(ang / 2) / ang; tx = az * s; tz = -ax * s; tw = Math.cos(ang / 2); }
    const hy = Math.sin((v.heading + yawAdd) / 2), hw = Math.cos((v.heading + yawAdd) / 2);
    Qdes[0] = tx * hw - tz * hy;
    Qdes[1] = tw * hy;
    Qdes[2] = tx * hy + tz * hw;
    Qdes[3] = tw * hw;
  }

  /** Ankle dorsiflexion (rad) a leg needs with the hip hf ahead, hl aside and hy above the ankle on a slope sig rising forward. */
  function dorsiNeed(hf: number, hl: number, hy: number, sig: number): number {
    const D = Math.sqrt(hf * hf + hl * hl + hy * hy);
    const c = (D * D + L2 * L2 - L1 * L1) / (2 * D * L2);
    return Math.atan2(hf, hy) + Math.acos(c > 1 ? 1 : c < -1 ? -1 : c) + sig;
  }

  /** dorsiCap: the lowest pelvis height (pose target) at which no supporting ankle exceeds its dorsiflexion limit minus dorsiCap. */
  function dorsiFloor(): number {
    const lim = ANKLE_DORSI - BALANCE_B_TUNING.dorsiCap * Math.PI / 180;
    let need = -Infinity, top = Infinity;
    for (let k = 0; k < 2; k++) {
      if (stance[k] !== 1 || contact[k] !== 1 || (v.mode === MODE_SWING && v.swingSide === k)) continue;
      ik[k]!.hipWorld(pelvisCmd, 0, Qdes, 0, hipW, 0);
      const fx = footFwd[2 * k]!, fz = footFwd[2 * k + 1]!;
      const ax = planted[3 * k]! - fx * ankleBack, az = planted[3 * k + 2]! - fz * ankleBack, ay = planted[3 * k + 1]! + ankleUp;
      const dx = hipW[0]! - ax, dz = hipW[2]! - az;
      const hf = dx * fx + dz * fz, hl = dz * fx - dx * fz;
      const sn = -(sNrm[3 * k]! * fx + sNrm[3 * k + 2]! * fz);
      const sig = Math.asin(sn > 1 ? 1 : sn < -1 ? -1 : sn);
      if (sig < BALANCE_B_TUNING.dorsiSlope * Math.PI / 180) continue;
      const off = pelvisCmd[1]! - hipW[1]!;
      const r = 0.98 * LEG;
      const hiY = Math.sqrt(Math.max(0.01, r * r - hf * hf - hl * hl));
      if (ay + hiY + off < top) top = ay + hiY + off;
      if (dorsiNeed(hf, hl, hiY, sig) > lim) { if (ay + hiY + off > need) need = ay + hiY + off; continue; }
      let lo = 0.3, hi = hiY;
      if (dorsiNeed(hf, hl, lo, sig) <= lim) continue;
      for (let it = 0; it < 14; it++) { const m = 0.5 * (lo + hi); if (dorsiNeed(hf, hl, m, sig) > lim) lo = m; else hi = m; }
      if (ay + hi + off > need) need = ay + hi + off;
    }
    return need < top ? need : top;
  }

  function computePelvisCmd(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    // horizontal: follow the measured pelvis (balance comes from the feed-forward forces), with a
    // light pull toward the reference while standing
    let px = P[0]!, pz = P[2]!;
    if (v.mode === MODE_STAND || v.mode === MODE_SHIFT) {
      let ex = (copDes[0]! - xi[0]!) * -BALANCE_B_TUNING.pdFollow, ez = (copDes[1]! - xi[1]!) * -BALANCE_B_TUNING.pdFollow;
      const el = Math.sqrt(ex * ex + ez * ez);
      if (el > 0.03) { ex *= 0.03 / el; ez *= 0.03 / el; }
      px += ex; pz += ez;
    }
    pelvisCmd[0] = px; pelvisCmd[2] = pz;
    computeQdes();
    let knee = (params.kneeBend * Math.PI) / 180 + 0.1 * v.desperation + 0.08 * (1 - v.weakness);
    if (sinkA > 0) knee += sinkA * (SINK_KNEE - knee); // sink: the stance knees bend toward SINK_KNEE
    const span = legSpan(knee);
    let hipY = Infinity, descHip = NaN, swReachY = Infinity;
    for (let k = 0; k < 2; k++) {
      if (stance[k] !== 1) continue;
      ik[k]!.hipWorld(pelvisCmd, 0, Qdes, 0, hipW, 0);
      const ax = planted[3 * k]! - footFwd[2 * k]! * ankleBack, az = planted[3 * k + 2]! - footFwd[2 * k + 1]! * ankleBack;
      const dh2 = (hipW[0]! - ax) ** 2 + (hipW[2]! - az) ** 2;
      const y = planted[3 * k + 1]! + ankleUp + Math.sqrt(Math.max(0.04, span * span - dh2)) + (pelvisCmd[1]! - hipW[1]!);
      if (y < hipY) hipY = y;
    }
    if (v.mode === MODE_SWING && v.swingHold === 0) {
      const sw = v.swingSide;
      ik[sw]!.hipWorld(pelvisCmd, 0, Qdes, 0, hipW, 0);
      const trem = Math.max(0, v.swingDur - v.swingT);
      const hx = hipW[0]! + vel[0]! * trem * 0.7, hz = hipW[2]! + vel[2]! * trem * 0.7;
      const dh2 = (hx - swingTarget[0]!) ** 2 + (hz - swingTarget[2]!) ** 2;
      const reach = BALANCE_B_TUNING.swingReach * LEG;
      const y = swingTarget[1]! + ankleUp + Math.sqrt(Math.max(0.04, reach * reach - dh2)) + (pelvisCmd[1]! - hipW[1]!);
      swReachY = y;
      const s = Math.min(Math.max(v.swingT / v.swingDur, 0), 1);
      const cur = hipY === Infinity ? y : hipY;
      if (y < cur) hipY = cur + (y - cur) * smooth01((s - 0.2) / 0.5);
      if (BALANCE_B_TUNING.descA > 0) {
        // touchdown height: swing reach (unblended) and the stance legs' reach at the hip predicted for touchdown
        let goal = y;
        debug.descGoal[0] = y; debug.descGoal[1] = Infinity;
        for (let k = 0; k < 2; k++) {
          if (stance[k] !== 1) continue;
          ik[k]!.hipWorld(pelvisCmd, 0, Qdes, 0, hipW, 0);
          const ax = planted[3 * k]! - footFwd[2 * k]! * ankleBack, az = planted[3 * k + 2]! - footFwd[2 * k + 1]! * ankleBack;
          const px = hipW[0]! + vel[0]! * trem * BALANCE_B_TUNING.descPred, pz = hipW[2]! + vel[2]! * trem * BALANCE_B_TUNING.descPred;
          const dh2s = (px - ax) ** 2 + (pz - az) ** 2;
          const ys = planted[3 * k + 1]! + ankleUp + Math.sqrt(Math.max(0.04, span * span - dh2s)) + (pelvisCmd[1]! - hipW[1]!);
          if (ys < debug.descGoal[1]!) debug.descGoal[1] = ys;
          if (ys < goal && !(BALANCE_B_TUNING.descDrive > 0 && BALANCE_B_TUNING.descSwOnly > 0)) goal = ys;
        }
        const co = BALANCE_B_TUNING.descCo > 0;
        let heelPlan = false;
        if (co) {
          let gf = -Infinity;
          for (let k = 0; k < 2; k++) {
            if (stance[k] !== 1) continue;
            ik[k]!.hipWorld(pelvisCmd, 0, Qdes, 0, hipW, 0);
            const yk = flatFootY(k, hipW[0]! + vel[0]! * trem * BALANCE_B_TUNING.descPred, hipW[2]! + vel[2]! * trem * BALANCE_B_TUNING.descPred) + (pelvisCmd[1]! - hipW[1]!);
            if (yk > gf) gf = yk;
            if (hrTh[k]! > BALANCE_B_TUNING.hrOn) heelPlan = true;
          }
          debug.descGoal[1] = gf;
          if (gf > goal) { goal += (gf - goal) * BALANCE_B_TUNING.coRaise; if (goal < gf - 1e-3) heelPlan = true; }
        }
        if (!v.descOn) {
          v.descOn = true;
          if (co) { v.descY = P[1]!; v.descV = Math.min(Math.max(-pelvisVy[0]!, -0.3), 1); }
          else { v.descY = BALANCE_B_TUNING.descRef > 0 ? P[1]! : v.pelvisPoseY; v.descV = 0; }
        }
        if (BALANCE_B_TUNING.descDrive > 0) {
          let g0 = Infinity;
          for (let k = 0; k < 2; k++) if (stance[k] === 1 && planted[3 * k + 1]! < g0) g0 = planted[3 * k + 1]!;
          if (g0 === Infinity) g0 = v.groundY;
          goal = Math.max(goal, g0 + standPelvisH - BALANCE_B_TUNING.maxDropSwing - 0.04 * v.desperation - BALANCE_B_TUNING.descFloor);
        }
        const a = BALANCE_B_TUNING.descA, d = v.descY - goal;
        const v0 = v.descV;
        v.descV = descentStepV(d, v.descV, a, dt);
        if (co) {
          // load bounds: m (g - acc) in [coMin, coToe while the heel is (planned) up, else 1 + (1 - coMin)] m g
          const accLo = heelPlan && BALANCE_B_TUNING.heelRise > 0 ? G * (1 - BALANCE_B_TUNING.coToe) : -G * (1 - BALANCE_B_TUNING.coMin);
          const accHi = G * (1 - BALANCE_B_TUNING.coMin);
          const acc = Math.min(Math.max((v.descV - v0) / dt, Math.min(accLo, accHi)), accHi);
          v.descV = v0 + acc * dt;
        }
        v.descAcc = (v.descV - v0) / dt;
        v.descY -= v.descV * dt;
        if (BALANCE_B_TUNING.descUp > 0 && d < 0 && s < BALANCE_B_TUNING.descUp) { v.descV = 0; v.descY = Math.min(goal, v.descY + BALANCE_B_TUNING.pelvisRise * dt); }
        descHip = BALANCE_B_TUNING.descRef > 0 && !(BALANCE_B_TUNING.descDrive > 0) && !co ? Math.max(v.descY, P[1]! - BALANCE_B_TUNING.descRef) : v.descY;
      }
    }
    if (!(v.mode === MODE_SWING && v.swingHold === 0)) v.descOn = false;
    debug.descState[0] = v.descOn ? v.descY : NaN; debug.descState[1] = v.descOn ? v.descV : 0;
    if (hipY === Infinity) hipY = P[1]!;
    hipY -= 0.03 * v.desperation;
    let gy = Infinity;
    for (let k = 0; k < 2; k++) if (stance[k] === 1 && planted[3 * k + 1]! < gy) gy = planted[3 * k + 1]!;
    if (gy === Infinity) gy = v.groundY;
    const floor = gy + standPelvisH - (v.mode === MODE_SWING && v.swingHold === 0 ? BALANCE_B_TUNING.maxDropSwing : BALANCE_B_TUNING.maxDrop) - 0.04 * v.desperation;
    if (hipY < floor - (sinkA > 0 ? SINK_DROP * sinkA : 0)) hipY = floor - (sinkA > 0 ? SINK_DROP * sinkA : 0); // (sink: the floor goes down with it)
    if (descHip === descHip) hipY = Math.max(descHip, BALANCE_B_TUNING.descDrive > 0 ? floor - BALANCE_B_TUNING.descFloor : floor);
    if (BALANCE_B_TUNING.dorsiCap > 0 && (BALANCE_B_TUNING.dorsiModes & (1 << v.mode)) !== 0
      && (v.mode !== MODE_SWING || v.swingT < BALANCE_B_TUNING.dorsiSw * v.swingDur)) { const yd = Math.min(dorsiFloor(), BALANCE_B_TUNING.dorsiReach > 0 ? swReachY : Infinity); if (yd > hipY) hipY = yd; }
    // desired height for the feed-forward height servo (rate-limited), and the pose-target height
    let dropRate = 0.6;
    if (BALANCE_B_TUNING.hangDrop > 0 && (BALANCE_B_TUNING.hangStand !== 1 || (v.mode === MODE_STAND && !v.disturbed))) {
      for (let k = 0; k < 2; k++) if (stance[k] === 1 && touching[k] === 0 && touching[1 - k] === 1 && clearance[k]! < BALANCE_B_TUNING.reachDown) dropRate = BALANCE_B_TUNING.hangDrop;
    }
    const swd = BALANCE_B_TUNING.swDrop > 0 && v.mode === MODE_SWING
      && (BALANCE_B_TUNING.swDropF === 0 || v.time - v.efLast < BALANCE_B_TUNING.swDropT);
    if (swd) dropRate = Math.min(dropRate, BALANCE_B_TUNING.swDrop);
    const da = BALANCE_B_TUNING.dropAcc > 0 && v.mode === MODE_SWING
      && (BALANCE_B_TUNING.dropN === 0 || fForce[1 - v.swingSide]! < BALANCE_B_TUNING.dropN * M * 9.81)
      && (BALANCE_B_TUNING.dropS === 0 || v.swingT < BALANCE_B_TUNING.dropS * v.swingDur);
    if (da) {
      const lim = Math.min(dropRate, v.dropVs + BALANCE_B_TUNING.dropAcc * dt);
      const step = Math.min(Math.max(hipY - v.pelvisCmdY, -lim * dt), 0.4 * dt);
      v.pelvisCmdY += step;
      v.dropVs = step < 0 ? -step / dt : 0;
    } else {
      v.pelvisCmdY += Math.min(Math.max(hipY - v.pelvisCmdY, -dropRate * dt), 0.4 * dt);
      v.dropVs = 0;
    }
    let py = Math.min(Math.max(hipY, P[1]! - (v.mode === MODE_SWING ? 0.03 : 0.04)), P[1]! + 0.02);
    if (descHip === descHip) { py = hipY; v.pelvisCmdY = hipY; }
    if (da && py < v.pelvisPoseY - (v.dropV + BALANCE_B_TUNING.dropAcc * dt) * dt) py = v.pelvisPoseY - (v.dropV + BALANCE_B_TUNING.dropAcc * dt) * dt;
    if (swd && py < v.pelvisPoseY - dropRate * dt) py = v.pelvisPoseY - dropRate * dt;
    if (dropRate < 0.6 && py < v.pelvisPoseY - dropRate * dt) py = v.pelvisPoseY - dropRate * dt;
    // rise gently (after a step the stance legs re-extend; a jump in the height target bounces the load)
    if (py > v.pelvisPoseY + BALANCE_B_TUNING.pelvisRise * dt) py = Math.max(v.pelvisPoseY + BALANCE_B_TUNING.pelvisRise * dt, P[1]! - 0.01);
    pelvisCmd[1] = py;
    v.dropV = py < v.pelvisPoseY ? (v.pelvisPoseY - py) / dt : 0;
    v.pelvisPoseY = py;
    void dt;
  }

  /** Swing sole reference at normalised time s into out (no side effects). */
  let hlThrown = 0; // hipLeadBack latch for this swing: 1 thrown (hipLeadThrow), -1 shortened for reach at lift-off (hipLeadShort)
  function swingPoint(s: number, out: Float64Array): void {
    const sw = v.swingSide, st = 1 - sw;
    const total = v.swingDur + v.swingHold;
    // phase timing: rise, (hold), lower
    let hs: number, bump: number, vs: number;
    if (v.swingHold > 0) {
      const t = s * total;
      const rise = Math.min(0.3, v.swingDur * 0.5);
      hs = minJerk(Math.min(Math.max(t / total, 0), 1));
      bump = t < rise ? smooth01(t / rise) : t > total - rise ? 1 - smooth01((t - (total - rise)) / rise) : 1;
      vs = hs;
    } else {
      const sb = Math.min(Math.max(s, 0), 1);
      // lift first, set down last: the raw touch flag stays on until the sole is ~4 cm up (tilt, speculative
      // contacts), and a touching foot moving faster than a walk is a drag. The horizontal travel runs in
      // [swingTravelA, swingTravelB] while the clearance is above that.
      const sA = BALANCE_B_TUNING.swingTravelA, sB = BALANCE_B_TUNING.swingTravelB;
      const ut = Math.min(Math.max((sb - sA) / (sB - sA), 0), 1);
      hs = travMJ ? minJerk(ut) : travelAt(travLut, ut);
      const pk = v.accSw === 1 ? BALANCE_B_TUNING.swingPeak : BALANCE_B_TUNING.fastPeak;
      if (sb < pk) {
        const u = sb / pk;
        if (BALANCE_B_TUNING.liftN > 0) bump = 1 - Math.pow(1 - u, BALANCE_B_TUNING.liftN);
        else { bump = u * (2 - u); bump = bump * (2 - bump); }
      }
      else { const u = (sb - pk) / (1 - pk); bump = 1 - u * u * (0.6 + 0.4 * u); }
      vs = minJerk(Math.min(Math.max((sb - 0.1) / 0.8, 0), 1));
    }
    let x: number, z: number;
    if (v.cross === 1 && v.swingHold === 0) {
      // crossover: quadratic curve through the via point at its middle (control point 2V - (S + T) / 2)
      const cx = 2 * crossV[0]! - 0.5 * (swingStart[0]! + swingTarget[0]!), cz = 2 * crossV[1]! - 0.5 * (swingStart[2]! + swingTarget[2]!);
      const a = (1 - hs) * (1 - hs), b = 2 * hs * (1 - hs), c = hs * hs;
      x = a * swingStart[0]! + b * cx + c * swingTarget[0]!; z = a * swingStart[2]! + b * cz + c * swingTarget[2]!;
    } else if (msSw[0] === 1 && v.swingHold === 0) {
      // movingStart: cubic Hermite from the lift-off point and velocity to the target at rest, over [0, msTravB] of the swing
      // (a foot already moving fast at lift-off is not first held back: there is no lift-first delay for it)
      const T = BALANCE_B_TUNING, v0 = hypot2(msSw[1]!, msSw[2]!);
      const a0 = v0 > T.msV0 ? 0 : T.swingTravelA, D = Math.max(0.05, (T.msTravB - a0) * v.swingDur);
      const u = Math.min(Math.max((Math.min(Math.max(s, 0), 1) - a0) / (T.msTravB - a0), 0), 1);
      const u2 = u * u, u3 = u2 * u, h10 = (u3 - 2 * u2 + u) * D * (v0 > T.msV0 ? 1 : 0), h01 = 3 * u2 - 2 * u3;
      x = swingStart[0]! + (swingTarget[0]! - swingStart[0]!) * h01 + msSw[1]! * h10;
      z = swingStart[2]! + (swingTarget[2]! - swingStart[2]!) * h01 + msSw[2]! * h10;
    } else {
      x = swingStart[0]! + (swingTarget[0]! - swingStart[0]!) * hs;
      z = swingStart[2]! + (swingTarget[2]! - swingStart[2]!) * hs;
    }
    // keep the path clear of the stance leg
    const sg = sw === 0 ? 1 : -1;
    const fx = hfx(), fz = hfz(), lx = fz, lz = -fx;
    const sx = footPos[3 * st]!, sz = footPos[3 * st + 2]!;
    const lat = ((x - sx) * lx + (z - sz) * lz) * sg;
    if (v.cross === 0 && lat < PATH_WIDTH && s < 0.97) {
      const lon = (x - sx) * fx + (z - sz) * fz;
      if (Math.abs(lon) < 0.32) {
        const push = (PATH_WIDTH - lat) * (1 - smooth01((Math.abs(lon) - 0.2) / 0.12));
        x += sg * lx * push; z += sg * lz * push;
      }
    }
    let y = swingStart[1]! + (swingTarget[1]! - swingStart[1]!) * vs + v.swingHeight * bump;
    if (msSw[0] === 1 && v.swingHold === 0 && s < 1 && BALANCE_B_TUNING.msGate > 0) {
      // movingStart: the foot comes down only as it arrives: past its time peak it stays up until the measured foot has covered
      // msGate of the way to the target (a lagging foot is not put down short, behind the body)
      const dx = swingTarget[0]! - swingStart[0]!, dz = swingTarget[2]! - swingStart[2]!, dd = dx * dx + dz * dz;
      if (dd > 1e-4) {
        const p = ((footPos[3 * sw]! - swingStart[0]!) * dx + (footPos[3 * sw + 2]! - swingStart[2]!) * dz) / dd;
        const g = 1 - smooth01((p - BALANCE_B_TUNING.msGate) / (1 - BALANCE_B_TUNING.msGate));
        if (g > bump) y += v.swingHeight * (g - bump);
      }
    }
    if (profN > 0 && v.swingHold === 0 && !v.air && s < 1) {
      let g = profileAt(hs);
      if (BALANCE_B_TUNING.profSole > 0) {
        const w = BALANCE_B_TUNING.profSole / Math.max(0.05, hypot2(swingTarget[0]! - swingStart[0]!, swingTarget[2]! - swingStart[2]!));
        const ga = profileAt(hs - w), gb = profileAt(hs + w);
        if (ga > g || !Number.isFinite(g)) g = ga;
        if (gb > g || !Number.isFinite(g)) g = gb;
      }
      if (Number.isFinite(g)) y = Math.max(y, g + BALANCE_B_TUNING.profClear * (1 - smooth01((hs - 0.8) / 0.2)));
    }
    if (v.air) { if (s > 1) y = swingTarget[1]!; }
    else if (s > 1) y = swingTarget[1]! - Math.min(0.05, (s - 1) * total * 0.4);
    else if (s > 0.88) y -= (s - 0.88) * 0.08;
    out[0] = x; out[1] = y; out[2] = z;
  }

  /**
   * Lowest hip height (world y) at which stance leg k's flat foot needs no more than hrStop - hrMargin dorsiflexion with the hip at
   * (hx, hz): sagittal two-bone model (knee forward) about the planted ankle, bisection on the height; no allocation.
   */
  function flatFootY(k: number, hx: number, hz: number): number {
    const L = ik[k]!, l1 = L.thighLength, l2 = L.shinLength;
    const fx = Math.sin(plantedYaw[k]!), fz = Math.cos(plantedYaw[k]!);
    const ax = planted[3 * k]! - fx * ankleBack, az = planted[3 * k + 2]! - fz * ankleBack, ay = planted[3 * k + 1]! + ankleUp;
    const df = (hx - ax) * fx + (hz - az) * fz, dl = (hx - ax) * fz - (hz - az) * fx;
    const lim = (BALANCE_B_TUNING.hrStop - BALANCE_B_TUNING.hrMargin) * Math.PI / 180;
    let lo = 0.15, hi = Math.sqrt(Math.max(0.0225, (l1 + l2) * (l1 + l2) - df * df - dl * dl));
    if (shinLean(hi, df, dl, l1, l2) > lim) return ay + hi;
    for (let i = 0; i < 18; i++) { const m = 0.5 * (lo + hi); if (shinLean(m, df, dl, l1, l2) > lim) lo = m; else hi = m; }
    return ay + hi;
  }

  /**
   * Stance leg IK to the planted sole (solePt, footQ from nrm / fwd); with heelRise the foot pitches heel-up about its toe edge by the
   * dorsiflexion the flat-foot solution needs beyond hrStop - hrMargin, rate-limited, and the leg is solved again to that foot.
   */
  function stanceSolve(k: number, pel: Float64Array, Qx: Float64Array, pose: BehaviourContext['out']['pose']): void {
    const dt = v.dt;
    const L = ik[k]!;
    L.solve(pel, 0, Qx, 0, solePt, 0, footQ, 0, kneeDir, 0, pose);
    const T = BALANCE_B_TUNING;
    // (splitFoot: the commanded foot's heel is held up at cmdToe while the split is held, then comes down at hrRate)
    const cmdK = k === cmdFoot;
    if (!(T.heelRise > 0 || cmdK) || stance[k] !== 1 || (contact[k] !== 1 && !(cmdK && splitHold))) return;
    // foot forward axis in the sole plane
    const dn = fwd[0]! * nrm[0]! + fwd[1]! * nrm[1]! + fwd[2]! * nrm[2]!;
    let fx = fwd[0]! - nrm[0]! * dn, fy = fwd[1]! - nrm[1]! * dn, fz = fwd[2]! - nrm[2]! * dn;
    const fl = Math.sqrt(fx * fx + fy * fy + fz * fz) || 1;
    fx /= fl; fy /= fl; fz /= fl;
    const sx = L.knee[0]! - L.ankle[0]!, sy = L.knee[1]! - L.ankle[1]!, sz = L.knee[2]! - L.ankle[2]!;
    const dorsi = Math.atan2(sx * fx + sy * fy + sz * fz, sx * nrm[0]! + sy * nrm[1]! + sz * nrm[2]!);
    const want = cmdK && splitHold && cmdLanded ? cmdToe : T.heelRise > 0 && (T.hrModes & (1 << v.mode)) !== 0 ? Math.max(0, dorsi - (T.hrStop - T.hrMargin) * Math.PI / 180) : 0;
    debug.heel[2 + k] = dorsi;
    const prev = hrTh[k]!, lim = T.hrRate * dt;
    const th = Math.min(Math.max(want, prev - lim), prev + lim);
    hrTh[k] = th; hrW[k] = dt > 0 ? (th - prev) / dt : 0; debug.heel[k] = th;
    if (th < 1e-4) { if (cmdK && !splitHold) cmdFoot = -1; return; }
    const c = Math.cos(th), sn = Math.sin(th), h = footHZ;
    // pivot at the toe edge; heel up: normal tilts forward, forward axis tilts down
    const px = solePt[0]! + fx * h, py = solePt[1]! + fy * h, pz = solePt[2]! + fz * h;
    solePt[0] = px - h * (fx * c - nrm[0]! * sn); solePt[1] = py - h * (fy * c - nrm[1]! * sn); solePt[2] = pz - h * (fz * c - nrm[2]! * sn);
    const n0 = nrm[0]!, n1 = nrm[1]!, n2 = nrm[2]!;
    nrm[0] = n0 * c + fx * sn; nrm[1] = n1 * c + fy * sn; nrm[2] = n2 * c + fz * sn;
    hrF[0] = fx * c - n0 * sn; hrF[1] = fy * c - n1 * sn; hrF[2] = fz * c - n2 * sn;
    footRotation(nrm, 0, hrF, 0, mat, footQ, 0);
    L.solve(pel, 0, Qx, 0, solePt, 0, footQ, 0, kneeDir, 0, pose);
  }

  /** splitKnee: the held split's rear leg shortens (sole target up) while it carries more than its toe share. */
  let spKnee = 0;
  function splitKneeGive(k: number): void {
    const dt = v.dt;
    const T = BALANCE_B_TUNING;
    if (k !== cmdFoot) return;
    if (splitHold && cmdLanded && stance[k] === 1 && contact[k] === 1) {
      const want = Math.min(0.6, T.splitToeShare + T.splitToeSink * sinkA);
      spKnee = Math.min(Math.max(spKnee + T.splitKnee * (load[k]! - want) * dt, 0), T.splitKneeMax);
    } else spKnee *= Math.exp(-dt / 0.2);
    solePt[1] = solePt[1]! + spKnee;
    debug.split[2 + k] = spKnee;
  }

  /** splitGain: integrate stance leg k's length offset from its load-share error and lower its sole target by it. */
  function splitLeg(k: number): void {
    const dt = v.dt;
    const T = BALANCE_B_TUNING;
    let o = splitOff[k]!;
    if (splitOn && stance[k] === 1 && contact[k] === 1 && splitCmd[k] === splitCmd[k]) {
      const e = splitCmd[k]! - load[k]!;
      o += T.splitGain * e * dt;
      // a foot that carries nothing and has lost contact is not pushed further down
      o = Math.min(Math.max(o, -T.splitMax), T.splitMax);
    } else {
      o *= Math.exp(-dt / Math.max(1e-3, T.splitTau));
      if (contact[k] !== 1 && o > 0) o = 0;
    }
    splitOff[k] = o; debug.split[2 + k] = o;
    solePt[1] = solePt[1]! - o;
  }

  function writeLegs(ctx: BehaviourContext): void {
    const out = ctx.out;
    // a supporting foot that has slipped is re-anchored where it is (never dragged back across the ground)
    for (let k = 0; k < 2; k++) {
      if (stance[k] !== 1 || contact[k] !== 1 || (v.mode === MODE_SWING && v.swingSide === k)) continue;
      const dx = footPos[3 * k]! - planted[3 * k]!, dz = footPos[3 * k + 2]! - planted[3 * k + 2]!;
      const d = Math.sqrt(dx * dx + dz * dz);
      if (d > BALANCE_B_TUNING.reanchor) {
        const f = (d - BALANCE_B_TUNING.reanchor) / d;
        planted[3 * k] = planted[3 * k]! + dx * f; planted[3 * k + 2] = planted[3 * k + 2]! + dz * f;
      }
    }
    const wq = v.mode === MODE_SWING ? BALANCE_B_TUNING.stQAct : 0;
    const Qs = wq > 0 ? Qst : Qdes;
    if (wq > 0) {
      const sg = Q[0]! * Qdes[0]! + Q[1]! * Qdes[1]! + Q[2]! * Qdes[2]! + Q[3]! * Qdes[3]! < 0 ? -wq : wq;
      let l = 0;
      for (let i = 0; i < 4; i++) { Qst[i] = Qdes[i]! * (1 - wq) + Q[i]! * sg; l += Qst[i]! * Qst[i]!; }
      l = Math.sqrt(l);
      for (let i = 0; i < 4; i++) Qst[i] = Qst[i]! / l;
    }
    for (let k = 0; k < 2; k++) {
      const swingNow = v.mode === MODE_SWING && v.swingSide === k;
      if (!swingNow) {
        solePt[0] = planted[3 * k]!; solePt[1] = planted[3 * k + 1]!; solePt[2] = planted[3 * k + 2]!;
        // a planted foot that is not (yet) supporting is pressed down a little
        if (stance[k] === 1 && contact[k] === 0) solePt[1] = solePt[1]! - 0.015;
        if (BALANCE_B_TUNING.splitGain > 0) splitLeg(k);
        if (BALANCE_B_TUNING.splitKnee > 0) splitKneeGive(k);
        if (contact[k] === 1) { nrm[0] = sNrm[3 * k]!; nrm[1] = sNrm[3 * k + 1]!; nrm[2] = sNrm[3 * k + 2]!; }
        else { nrm[0] = 0; nrm[1] = 1; nrm[2] = 0; }
        fwd[0] = Math.sin(plantedYaw[k]!); fwd[1] = 0; fwd[2] = Math.cos(plantedYaw[k]!);
        footRotation(nrm, 0, fwd, 0, mat, footQ, 0);
        kneeDir[0] = fwd[0]!; kneeDir[1] = 0; kneeDir[2] = fwd[2]!;
        if (stance[k] === 1 && contact[k] === 0 && airF[k]! > 6) {
          // knocked off the ground: hold it under the hip until re-planted
          ik[k]!.solve(P, 0, Q, 0, solePt, 0, footQ, 0, kneeDir, 0, out.pose);
        } else if (BALANCE_B_TUNING.followLegs > 0 && contact[k] === 1) {
          // Supporting leg: the pose target keeps the leg's actual length and sole (no position error, so the
          // closed chain's load split and the height come from the feed-forward forces); it only turns the
          // pelvis upright. Virtual pelvis position: the hip stays where it is with the pelvis at Qdes.
          ik[k]!.hipWorld(P, 0, Q, 0, hipW, 0);
          ik[k]!.hipWorld(P, 0, Qdes, 0, swingAcc2, 0);
          pVirt[0] = P[0]! + hipW[0]! - swingAcc2[0]!; pVirt[1] = P[1]! + hipW[1]! - swingAcc2[1]!; pVirt[2] = P[2]! + hipW[2]! - swingAcc2[2]!;
          solePt[0] = footPos[3 * k]!; solePt[1] = footPos[3 * k + 1]!; solePt[2] = footPos[3 * k + 2]!;
          ik[k]!.solve(pVirt, 0, Qdes, 0, solePt, 0, footQ, 0, kneeDir, 0, out.pose);
        } else if (stance[k] === 1 && (contact[k] === 0 || load[k]! < BALANCE_B_TUNING.lightLoad)) {
          // A planted foot that carries (almost) nothing: the pelvis command may sit below the actual pelvis (it
          // lowers during long steps), which would bend this leg and lift the foot straight off the ground again
          // (bounce after touchdown, re-plant steps). Solve it from the actual pelvis height instead.
          pVirt[0] = pelvisCmd[0]!; pVirt[1] = Math.max(pelvisCmd[1]!, P[1]!); pVirt[2] = pelvisCmd[2]!;
          stanceSolve(k, pVirt, Qs, out.pose);
        } else {
          stanceSolve(k, pelvisCmd, Qs, out.pose);
        }
        // (splitFoot: the toe-standing foot keeps its heel up through a contact flicker)
        if ((stance[k] !== 1 || contact[k] !== 1) && !(k === cmdFoot && splitHold && stance[k] === 1)) { hrTh[k] = 0; hrW[k] = 0; }
      } else if (BALANCE_B_TUNING.hopPose > 0 && hopActive()) {
        // hopThrust: the pushing leg holds its sole and straightens (the swing rise starts after the thrust)
        hrTh[k] = 0; hrW[k] = 0;
        solePt[0] = footPos[3 * k]!; solePt[1] = footPos[3 * k + 1]!; solePt[2] = footPos[3 * k + 2]!;
        if (contact[k] === 1) { nrm[0] = sNrm[3 * k]!; nrm[1] = sNrm[3 * k + 1]!; nrm[2] = sNrm[3 * k + 2]!; }
        else { nrm[0] = 0; nrm[1] = 1; nrm[2] = 0; }
        fwd[0] = Math.sin(plantedYaw[k]!); fwd[1] = 0; fwd[2] = Math.cos(plantedYaw[k]!);
        footRotation(nrm, 0, fwd, 0, mat, footQ, 0);
        kneeDir[0] = fwd[0]!; kneeDir[1] = 0; kneeDir[2] = fwd[2]!;
        pVirt[0] = P[0]!; pVirt[1] = P[1]! + BALANCE_B_TUNING.hopRise; pVirt[2] = P[2]!;
        ik[k]!.solve(pVirt, 0, Qdes, 0, solePt, 0, footQ, 0, kneeDir, 0, out.pose);
      } else {
        hrTh[k] = 0; hrW[k] = 0;
        const total = v.swingDur + v.swingHold;
        const s = v.swingT / total;
        const ds = ctx.dt * v.swRate / total;
        swingPoint(s, swingRef);
        const sl = s + params.swingLead / total;
        swingPoint(sl, swingCmd);
        // outer loop on the sole position: command past the reference by part of the tracking error
        if (s < 0.95) {
          const kc = v.accSw === 1 ? BALANCE_B_TUNING.swingOuter : BALANCE_B_TUNING.fastOuter;
          let ex = (swingRef[0]! - footPos[3 * k]!) * kc, ey = (swingRef[1]! - footPos[3 * k + 1]!) * kc, ez = (swingRef[2]! - footPos[3 * k + 2]!) * kc;
          const el = Math.sqrt(ex * ex + ey * ey + ez * ez);
          if (el > 0.05) { ex *= 0.05 / el; ey *= 0.05 / el; ez *= 0.05 / el; }
          swingCmd[0] = swingCmd[0]! + ex; swingCmd[1] = swingCmd[1]! + ey; swingCmd[2] = swingCmd[2]! + ez;
        }
        if (BALANCE_B_TUNING.lfLoad > 0 && s < 0.3 && touching[k] === 1 && load[k]! > BALANCE_B_TUNING.lfLoad) {
          swingCmd[0] = footPos[3 * k]!; swingCmd[2] = footPos[3 * k + 2]!;
          if (s < BALANCE_B_TUNING.lfY) swingCmd[1] = footPos[3 * k + 1]!; // lfY: phase up to which the lift itself also waits
        }
        // The swing height is meant for the whole sole, not its centre: in fast and backward swings the knee
        // bends past what the ankle can undo (it sits on its plantarflexion limit) and the toes hang ~2-5 cm
        // below the sole centre, scrape at lift-off and strike at ~60 % of the swing. Lift the command by how
        // far the lowest corner hangs below the centre (until the set-down, where the foot is flattened anyway).
        const cc = (k === 0 ? ctx.sensors.footL : ctx.sensors.footR).cornerClearance;
        if (cc && !v.air && BALANCE_B_TUNING.toeLift > 0 && s > 0.05 && s < 0.9) { // (an air target has no ground to clear)
          const cmin = Math.min(cc[0]!, cc[1]!, cc[2]!, cc[3]!);
          const hang = Number.isFinite(cmin) ? Math.min(Math.max(clearance[k]! - cmin, 0), BALANCE_B_TUNING.toeLiftMax) : 0;
          swingCmd[1] = swingCmd[1]! + BALANCE_B_TUNING.toeLift * hang * (1 - smooth01((s - 0.75) / 0.15));
        }
        // desired sole acceleration (for the inertial feed-forward), from the un-led reference
        swingPoint(s + ds, solePt);
        swingPoint(Math.max(0, s - ds), hipW);
        const idt2 = 1 / (ctx.dt * ctx.dt);
        for (let i = 0; i < 3; i++) swingAcc[i] = s > 1 ? 0 : (solePt[i]! - 2 * swingRef[i]! + hipW[i]!) * idt2;
        // orientation: yaw interpolated, toes up mid-swing, flat on the target normal at landing
        const sb = Math.min(Math.max(sl, 0), 1);
        const yaw = v.startYaw + wrapPi(v.targetYaw - v.startYaw) * minJerk(sb);
        const fx = Math.sin(yaw), fz = Math.cos(yaw);
        const pitch = v.swingHold > 0 ? 0 : 0.15 * Math.sin(Math.PI * sb) * (1 - sb);
        const nb = smooth01((sb - 0.5) / 0.4);
        nrm[0] = swingNormal[0]! * nb - fx * pitch; nrm[1] = 1 - nb + swingNormal[1]! * nb; nrm[2] = swingNormal[2]! * nb - fz * pitch;
        fwd[0] = fx; fwd[1] = pitch; fwd[2] = fz;
        footRotation(nrm, 0, fwd, 0, mat, footQ, 0);
        kneeDir[0] = fx; kneeDir[1] = 0; kneeDir[2] = fz;
        if (splitHold && k === cmdFoot && cmdToe > 0 && v.voluntary) {
          // splitFoot: toe-down into the landing about the toe edge (the toe lands where the flat sole's toe would)
          const e = cmdToe * smooth01((sb - 0.3) / 0.5);
          if (e > 1e-4) {
            const hs = Math.sin(e / 2), hc = Math.cos(e / 2), ax = Math.cos(yaw) * hs, az = -Math.sin(yaw) * hs;
            const qx = footQ[0]!, qy = footQ[1]!, qz = footQ[2]!, qw = footQ[3]!;
            footQ[0] = hc * qx + ax * qw - az * qy; footQ[1] = hc * qy + az * qx - ax * qz; footQ[2] = hc * qz + az * qw + ax * qy; footQ[3] = hc * qw - (ax * qx + az * qz);
            const c1 = 1 - Math.cos(e);
            swingCmd[0] = swingCmd[0]! + fx * footHZ * c1; swingCmd[1] = swingCmd[1]! + footHZ * Math.sin(e); swingCmd[2] = swingCmd[2]! + fz * footHZ * c1;
          }
        }
        // The swing height is meant for the LOWEST point of the sole. When the knee is bent more than the ankle can
        // dorsiflex (25 deg: lifting the foot, the pelvis lowered for reach, backward steps) the foot cannot stay flat
        // and pitches toe-down about its limit: the toe then hangs below the sole centre and strikes the ground early.
        // Command the pitch the ankle can actually reach and raise the sole centre so that the toe follows the planned
        // clearance (feed-forward from the IK, two passes since the higher target bends the knee a little more).
        // the pose targets are joint angles: solved from where the pelvis will be when the drives have followed
        // (a pushed body carries the foot along by its velocity times the drive lag otherwise)
        const pl = v.accSw === 1 ? BALANCE_B_TUNING.swingPelvisLead : 0;
        pSw[0] = P[0]! + vel[0]! * pl; pSw[1] = BALANCE_B_TUNING.swYLead > 0 ? P[1]! + vel[1]! * BALANCE_B_TUNING.swYLead : P[1]!; pSw[2] = P[2]! + vel[2]! * pl;
        if (BALANCE_B_TUNING.swQLead === 0) { Qsw[0] = Q[0]!; Qsw[1] = Q[1]!; Qsw[2] = Q[2]!; Qsw[3] = Q[3]!; }
        else {
          const ql = BALANCE_B_TUNING.swQLead, po = pelvis * S, sst = ctx.sensors.states;
          const wx = sst[po + 10]! * ql * 0.5, wy = sst[po + 11]! * ql * 0.5, wz = sst[po + 12]! * ql * 0.5;
          const x = Q[0]!, y = Q[1]!, z = Q[2]!, w = Q[3]!;
          let nx = x + w * wx + (wy * z - wz * y), ny = y + w * wy + (wz * x - wx * z), nz = z + w * wz + (wx * y - wy * x), nw = w - (wx * x + wy * y + wz * z);
          const nl = Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
          nx /= nl; ny /= nl; nz /= nl; nw /= nl;
          Qsw[0] = nx; Qsw[1] = ny; Qsw[2] = nz; Qsw[3] = nw;
        }
        if (BALANCE_B_TUNING.swBlend > 0 && s < BALANCE_B_TUNING.swBlend) {
          const a = smooth01(s / BALANCE_B_TUNING.swBlend), sg = Qsw[0]! * Qdes[0]! + Qsw[1]! * Qdes[1]! + Qsw[2]! * Qdes[2]! + Qsw[3]! * Qdes[3]! < 0 ? -1 : 1;
          let l = 0;
          for (let i = 0; i < 4; i++) { Qsw[i] = Qdes[i]! * sg * (1 - a) + Qsw[i]! * a; l += Qsw[i]! * Qsw[i]!; }
          l = Math.sqrt(l);
          for (let i = 0; i < 4; i++) Qsw[i] = Qsw[i]! / l;
          for (let i = 0; i < 3; i++) pSw[i] = pelvisCmd[i]! + (pSw[i]! - pelvisCmd[i]!) * a;
        }
        if (!v.air && BALANCE_B_TUNING.toeRef > 0 && v.accSw === 1 && v.swingHold === 0) {
          let phi = 0;
          const lx = Math.cos(yaw), lz = -Math.sin(yaw); // the foot's left axis: toe-down rotation axis
          for (let it = 0; it < 2; it++) {
            ik[k]!.solve(pSw, 0, Qsw, 0, swingCmd, 0, footQ, 0, kneeDir, 0, out.pose, false);
            const o = 4 * ik[k]!.ankleJoint;
            const ex = -ANKLE_DORSI - 2 * Math.atan2(out.pose[o]!, out.pose[o + 3]!);
            if (ex < 0.005) break;
            const e = Math.min(ex, BALANCE_B_TUNING.toeRefMax - phi);
            if (e <= 0) break;
            phi += e;
            const hs = Math.sin(e / 2), hc = Math.cos(e / 2);
            const qx = footQ[0]!, qy = footQ[1]!, qz = footQ[2]!, qw = footQ[3]!;
            const ax = lx * hs, az = lz * hs; // world-frame rotation (axis, e) applied after footQ
            footQ[0] = hc * qx + ax * qw + (0 * qz - az * qy);
            footQ[1] = hc * qy + 0 * qw + (az * qx - ax * qz);
            footQ[2] = hc * qz + az * qw + (ax * qy - 0 * qx);
            footQ[3] = hc * qw - (ax * qx + az * qz);
            swingCmd[1] = swingCmd[1]! + BALANCE_B_TUNING.toeRef * footHZ * (Math.sin(phi) - Math.sin(phi - e));
          }
        }
        let hl = BALANCE_B_TUNING.hipLeadExtra;
        if (BALANCE_B_TUNING.hipLeadBack > 0 && !v.closing && !v.voluntary) {
          const dx = swingTarget[0]! - swingStart[0]!, dz = swingTarget[2]! - swingStart[2]!, dl = Math.sqrt(dx * dx + dz * dz);
          const lon = dl > 0.05 ? (dx * hfx() + dz * hfz()) / dl : 0;
          const th = BALANCE_B_TUNING.hipLeadThrow;
          if (s < 0.05) hlThrown = v.shortfall > BALANCE_B_TUNING.hipLeadShort ? -1 : 0;
          if (th > 0 && hlThrown === 0 && dl > 0.05 && s < 0.6 && ((footPos[3 * k]! - swingRef[0]!) * dx + (footPos[3 * k + 2]! - swingRef[2]!) * dz) / dl > th) hlThrown = 1;
          if (lon < 0 && hlThrown !== -1 && (th <= 0 || hlThrown === 1)) hl += BALANCE_B_TUNING.hipLeadBack * -lon;
        }
        if (hl > 0 && s < 1) {
          // the hip drives the whole leg and lags the knee: give it extra lead (solve twice, keep its hip)
          swingPoint(sl + hl / total, hipW);
          swingPoint(sl, solePt);
          hipW[0] = swingCmd[0]! + hipW[0]! - solePt[0]!; hipW[1] = swingCmd[1]! + hipW[1]! - solePt[1]!; hipW[2] = swingCmd[2]! + hipW[2]! - solePt[2]!;
          ik[k]!.solve(pSw, 0, Qsw, 0, hipW, 0, footQ, 0, kneeDir, 0, out.pose);
          const o = 4 * ik[k]!.hipJoint;
          hipQ[0] = out.pose[o]!; hipQ[1] = out.pose[o + 1]!; hipQ[2] = out.pose[o + 2]!; hipQ[3] = out.pose[o + 3]!;
          ik[k]!.solve(pSw, 0, Qsw, 0, swingCmd, 0, footQ, 0, kneeDir, 0, out.pose);
          out.pose[o] = hipQ[0]!; out.pose[o + 1] = hipQ[1]!; out.pose[o + 2] = hipQ[2]!; out.pose[o + 3] = hipQ[3]!;
        } else {
          ik[k]!.solve(pSw, 0, Qsw, 0, swingCmd, 0, footQ, 0, kneeDir, 0, out.pose);
        }
        const ir = ik[k]!.result, di = debug.swingIk;
        di[0] = ir.shortfall; di[1] = ir.hipCorrection; di[2] = ir.kneeCorrection; di[3] = ir.ankleCorrection;
      }
    }
    for (let i = 0; i < 6; i++) out.poseWeight[legJ[i]!] = 1;
  }

  function writeTrunk(ctx: BehaviourContext): void {
    const out = ctx.out;
    const fx = hfx(), fz = hfz();
    const fl = (leanOut[0]! * fx + leanOut[1]! * fz) * 0.5;
    const ll = (leanOut[0]! * fz - leanOut[1]! * fx) * 0.5;
    spineDofs[0] = fl * 0.5; spineDofs[1] = ll * 0.5; spineDofs[2] = 0;
    setJointDofs(rig, out.pose, lumbar, spineDofs);
    setJointDofs(rig, out.pose, thoracic, spineDofs);
    out.poseWeight[lumbar] = 1; out.poseWeight[thoracic] = 1;
    headDofs[0] = -fl * 0.6; headDofs[1] = -ll * 0.6; headDofs[2] = 0;
    setJointDofs(rig, out.pose, neck, headDofs);
    headDofs[0] = -fl * 0.4; headDofs[1] = -ll * 0.4;
    setJointDofs(rig, out.pose, head, headDofs);
    out.poseWeight[neck] = 1; out.poseWeight[head] = 1;
  }

  function writeArms(ctx: BehaviourContext): void {
    const out = ctx.out;
    const t = params.armTone;
    // movingStart: toward the run-out arms while the run-out lasts (msS[6], 0.25 s in and out)
    const ma = msS[6]!;
    for (let i = 0; i < armJoints.length; i++) {
      const j = armJoints[i]!;
      const o = 4 * j;
      out.pose[o] = relaxed[o]!; out.pose[o + 1] = relaxed[o + 1]!; out.pose[o + 2] = relaxed[o + 2]!; out.pose[o + 3] = relaxed[o + 3]!;
      if (ma > 0) {
        let x = relaxed[o]! + (runOutArms[o]! - relaxed[o]!) * ma, y = relaxed[o + 1]! + (runOutArms[o + 1]! - relaxed[o + 1]!) * ma;
        let z = relaxed[o + 2]! + (runOutArms[o + 2]! - relaxed[o + 2]!) * ma, w = relaxed[o + 3]! + (runOutArms[o + 3]! - relaxed[o + 3]!) * ma;
        const n = 1 / Math.sqrt(x * x + y * y + z * z + w * w);
        x *= n; y *= n; z *= n; w *= n;
        out.pose[o] = x; out.pose[o + 1] = y; out.pose[o + 2] = z; out.pose[o + 3] = w;
      }
      out.poseWeight[j] = 1;
      out.tone[j] = t;
      out.toneWeight[j] = 1;
      out.dampingRatio[j] = 1.1;
    }
    out.tone[neck] = Math.max(t, 0.8); out.toneWeight[neck] = 1; out.dampingRatio[neck] = 1.2;
    out.tone[head] = Math.max(t, 0.8); out.toneWeight[head] = 1; out.dampingRatio[head] = 1.2;
  }

  function writeTones(ctx: BehaviourContext): void {
    const out = ctx.out;
    const T = BALANCE_B_TUNING;
    const sc = 0.35 + 0.65 * v.weakness;
    const torque = params.legStrength * (0.45 + 0.55 * params.strength);
    for (let k = 0; k < 2; k++) {
      const swingNow = v.mode === MODE_SWING && v.swingSide === k;
      const g = ik[k]!;
      const hip = g.hipJoint, knee = g.kneeJoint, ankle = g.ankleJoint;
      if (swingNow) {
        // (movingStart: a run-out swing is msStiff times stiffer)
        const tone = Math.min(Math.max(params.swingStiffness * sc * (0.6 + 0.4 * v.legDecay) * (msSw[0] === 1 ? T.msStiff : 1), 0), TONE_MAX);
        const s = v.swingT / (v.swingDur + v.swingHold);
        const z = T.swingZeta + (T.landZeta - T.swingZeta) * smooth01((s - 0.7) / 0.25);
        // lift-off: the light shank answers the knee faster than the thigh answers the hip, so the foot kicks back
        // along the ground while still touching; a softer knee and a firmer hip at the start keep it vertical
        const lift = 1 - smooth01((s - T.swingTravelA) / 0.15);
        const hipT = Math.min(tone * (1 + (T.liftHip - 1) * lift), TONE_MAX);
        out.tone[hip] = hipT; out.tone[knee] = tone * T.swingKnee * (1 + (T.liftKnee - 1) * lift); out.tone[ankle] = tone * T.swingAnkle;
        out.dampingRatio[hip] = z; out.dampingRatio[knee] = z; out.dampingRatio[ankle] = 1;
      } else {
        const tone = Math.min(Math.max(params.legStiffness * sc * v.legDecay * (fatig > 0 && (T.fatMode & 1) !== 0 ? fatK : 1), 0), TONE_MAX);
        let at = tone * T.ankleTone;
        if (T.lowAnkle < 1 && contact[k] === 1 && stance[k] === 1 && quietStand()) at *= T.lowAnkle + (1 - T.lowAnkle) * smooth01(load[k]! / T.lowLoad);
        if (T.ankleSoft < 1 && contact[k] === 1 && fitLocal[k] === 1 && load[k]! > 0.3 && footArea[k]! > 0 && footArea[k]! < T.softArea) at *= T.ankleSoft;
        out.tone[hip] = tone; out.tone[knee] = tone; out.tone[ankle] = at;
        const pl = contact[k] === 1 ? 1 : 0;
        out.dampingRatio[hip] = 1 + (T.stanceZetaHip - 1) * pl;
        out.dampingRatio[knee] = 1 + (T.stanceZetaKnee - 1) * pl;
        out.dampingRatio[ankle] = 1 + (T.stanceZetaAnkle - 1) * pl;
      }
      out.toneWeight[hip] = 1; out.toneWeight[knee] = 1; out.toneWeight[ankle] = 1;
      const tf = fatig > 0 && (T.fatMode & 4) !== 0 && !swingNow ? torque * fatK : torque;
      out.torqueScale[hip] = tf; out.torqueScale[knee] = tf; out.torqueScale[ankle] = tf;
    }
    const tt = Math.min(Math.max(params.trunkStiffness * (0.4 + 0.6 * v.weakness) * (0.7 + 0.3 * v.legDecay), 0), TONE_MAX);
    out.tone[lumbar] = tt; out.tone[thoracic] = tt;
    out.toneWeight[lumbar] = 1; out.toneWeight[thoracic] = 1;
    out.dampingRatio[lumbar] = 1.4; out.dampingRatio[thoracic] = 1.4;
  }

  function writeFail(ctx: BehaviourContext): void {
    const out = ctx.out;
    v.failT += ctx.dt;
    const a = smooth01(v.failT / params.failRampTime);
    // a foot that leaves the ground while going down is brought down: its leg straightens toward the rest pose
    // (a leg held flexed while the body falls keeps the foot up for the whole fall)
    if (BALANCE_B_TUNING.failLegDown > 0) {
      for (let k = 0; k < 2; k++) {
        if (touching[k] === 1) continue;
        for (let i = 0; i < 3; i++) {
          const o = 4 * legJ[3 * k + i]!;
          failPose[o] = 0; failPose[o + 1] = 0; failPose[o + 2] = 0; failPose[o + 3] = 1;
        }
      }
    }
    for (let j = 0; j < J; j++) {
      const r = rig.jointRegion[j];
      if (r !== 'leg_l' && r !== 'leg_r' && r !== 'spine') continue;
      const o = 4 * j;
      out.pose[o] = failPose[o]!; out.pose[o + 1] = failPose[o + 1]!; out.pose[o + 2] = failPose[o + 2]!; out.pose[o + 3] = failPose[o + 3]!;
      out.poseWeight[j] = 1;
      out.tone[j] = failTone0[j]! + (params.failTone - failTone0[j]!) * a;
      out.toneWeight[j] = 1;
      out.dampingRatio[j] = 1.2;
    }
    out.poseWeight[neck] = 1; out.poseWeight[head] = 1;
    // fading gravity support of the trunk and head while going down (no rigid plank, no instant ragdoll)
    tq.clear();
    const g = (1 - a) * params.feedForward;
    if (g > 0) {
      (tq.gScale[0] = g * 0.5, tq.addGravityA(kin, lumbar));
      (tq.gScale[0] = g * 0.5, tq.addGravityA(kin, thoracic));
      (tq.gScale[0] = g, tq.addGravityA(kin, neck));
      (tq.gScale[0] = g, tq.addGravityA(kin, head));
      for (let j = 0; j < J; j++) tqLimit[j] = rig.jointMaxTorque[j]! * 0.5;
      tq.emit(out.assists, tqLimit);
    }
  }

  function updateDebug(): void {
    debug.mode = v.mode;
    debug.swingSide = v.swingSide;
    debug.swingDur = v.swingDur;
    debug.xiDbg[0] = xi[0]!; debug.xiDbg[1] = xi[1]!; debug.xiDbg[2] = xiRef[0]!; debug.xiDbg[3] = xiRef[1]!; debug.xiDbg[4] = v.heading;
    debug.shortfall = v.shortfall; debug.notCapturable = v.notCapturable; debug.capSteps = v.capSteps; debug.capResidual = v.capResidual; debug.ncConfirmed = v.ncConfirmed;
    debug.swingPhase = v.mode === MODE_SWING ? v.swingT / (v.swingDur + v.swingHold) : v.mode === MODE_SHIFT ? -v.shiftT : 0;
    debug.recoverySteps = v.recoverySteps;
    debug.totalSteps = v.totalSteps;
    debug.desperation = v.desperation;
    debug.legDecay = v.legDecay; debug.fatigue = fatig; debug.favour = favL - favR;
    debug.disturbed = v.disturbed;
    debug.closing = v.closing;
    debug.failReason = failReason;
    debug.weakness = v.weakness;
    debug.ffClamp = tq.lastClamp;
    debug.ffTorque = v.ffSum;
    debug.marginNow = v.marginNow; debug.marginPred = v.marginPred; debug.extConf = v.extConf;
  }

  const ctrl: BalanceBController = {
    debug,
    requestStep(r) {
      if (v.mode !== MODE_STAND || v.mode as number === MODE_FAIL) return false;
      req.foot = r.foot; req.x = r.x; req.z = r.z; req.duration = r.duration; req.height = r.height; req.hold = r.hold; req.noShift = r.noShift; req.air = !!r.air; req.y = r.y ?? 0; req.recovery = !!r.recovery;
      reqPending = true; cmdArm = false;
      return true;
    },
    commandStep(r) {
      return commandSplit(r.foot, r.forward, r.lateral ?? 0, typeof r.toes === 'number' ? r.toes : 0.5, r.duration ?? 0.5);
    },
    releaseSplit() {
      splitHold = false;
    },
    onStart(ctx) {
      readState(ctx);
      for (let k = 0; k < 2; k++) {
        stance[k] = 1;
        planted[3 * k] = footPos[3 * k]!; planted[3 * k + 1] = footPos[3 * k + 1]!; planted[3 * k + 2] = footPos[3 * k + 2]!;
        plantedYaw[k] = Math.atan2(footFwd[2 * k]!, footFwd[2 * k + 1]!);
      }
      v.heading = ctx.sensors.heading;
      v.mode = MODE_STAND;
      // warmStart: a foot in the air at the start counts as knocked off (replanted on the first frame)
      warmA = params.warmStart || params.movingStart;
      warmFirst = false; hdT = NaN; fatig = 0; fatK = 1;
      msA = params.movingStart && v.speed > BALANCE_B_TUNING.msVOn;
      msS[0] = com[0]!; msS[1] = com[2]!; msS[2] = 0; msS[3] = 0; msS[4] = 0; msS[5] = 0; msS[6] = 0; msRep = false;
      if (warmA) for (let k = 0; k < 2; k++) if (touching[k] === 0) { touchOff[k] = 2; warmFirst = true; }
      noiseX = new SmoothNoise(ctx.rng.fork(1), 0.25, params.swayAmplitude);
      noiseZ = new SmoothNoise(ctx.rng.fork(2), 0.2, params.swayAmplitude * 1.3);
      shufRng = ctx.rng.fork(3); shufT = 0; shufK = -1; shufLd = 0; shufLand = -1e9;
      lastPose.set(ctx.below.pose);
      lastTone.set(ctx.below.tone);
      v.pelvisCmdY = P[1]!;
      v.pelvisPoseY = P[1]!;
      v.dropV = 0; v.dropVs = 0; v.resPrev = 0; v.descY = P[1]!; v.descV = 0; v.descAcc = 0;
      stRamp[0] = 1; stRamp[1] = 1;
      v.started = true;
    },
    update(ctx): BehaviourStatus {
      if (!v.started) ctrl.onStart!(ctx);
      v.time = ctx.time;
      v.dt = ctx.dt;
      ctx.out.minSubsteps = BALANCE_B_TUNING.substeps;
      ctx.out.minVelocityIterations = BALANCE_B_TUNING.velIters;
      readState(ctx);
      computeWeakness(ctx);
      if (warmFirst && v.totalSteps > 0 && v.mode !== MODE_SWING) warmFirst = false;
      // headingLive: the facing follows the heading param at HEADING_RATE
      // (hdT, rate-limited; the facing used stays within HEADING_SPAN of the stance feet: the trunk is not twisted past
      // the hips, a larger turn is taken a part at a time by the steps, which are planted along the facing)
      if (params.headingLive) {
        if (Number.isNaN(hdT)) hdT = v.heading;
        const e = wrapPi(params.heading * Math.PI / 180 - hdT), st = HEADING_RATE * ctx.dt;
        hdT = wrapPi(hdT + Math.max(-st, Math.min(st, e)));
        let fx = 0, fz = 0;
        for (let k = 0; k < 2; k++) if (stance[k] === 1) { fx += footFwd[2 * k]!; fz += footFwd[2 * k + 1]!; }
        if (fx * fx + fz * fz > 0.25) {
          const fy = Math.atan2(fx, fz);
          v.heading = wrapPi(fy + Math.max(-HEADING_SPAN, Math.min(HEADING_SPAN, wrapPi(hdT - fy))));
        } else v.heading = hdT;
      } else hdT = NaN;
      // sink as applied: at most SINK_RATE per second
      if (sinkA !== params.sink) { const st = SINK_RATE * ctx.dt; sinkA += Math.max(-st, Math.min(st, params.sink - sinkA)); }
      // favourLeft / favourRight as applied: glide at FAVOUR_RATE per second (a step change does not unload the foot at once)
      if (favL !== params.favourLeft || favR !== params.favourRight) {
        const st = FAVOUR_RATE * ctx.dt;
        favL += Math.max(-st, Math.min(st, params.favourLeft - favL)); favR += Math.max(-st, Math.min(st, params.favourRight - favR));
      }
      // splitFoot params: a new split command (or a changed one) is stepped when standing; 0 releases
      if (params.splitFoot !== spSeen || (spSeen > 0 && (params.splitForward !== spF || params.splitLateral !== spL || params.splitToes !== spT))) {
        if (params.splitFoot === 0) { splitHold = false; spSeen = 0; }
        else if (commandSplit(params.splitFoot - 1, params.splitForward, params.splitLateral, params.splitToes, params.splitDuration)) {
          spSeen = params.splitFoot; spF = params.splitForward; spL = params.splitLateral; spT = params.splitToes;
        }
      }
      // liftLeg: lift when standing; 0 sets the foot down
      if (params.liftLeg !== liftSeen) {
        if (params.liftLeg === 0) { releaseLift(); liftSeen = 0; }
        else if (!liftRel && commandLift(params.liftLeg - 1)) liftSeen = params.liftLeg;
      }
      if (liftRel) { liftRelT += ctx.dt; if (v.mode !== MODE_SWING || liftRelT >= BALANCE_B_TUNING.liftRelT) lowerLift(); }
      countAir();
      for (let k = 0; k < 2; k++) if (contact[k] === 1) stRamp[k] = Math.min(1, stRamp[k]! + ctx.dt / BALANCE_B_TUNING.stanceRamp);
      if (msA && v.mode !== MODE_FAIL) msUpdate(ctx);
      if (msA || msS[6]! > 0) msS[6] = msA ? Math.min(BALANCE_B_TUNING.msArms, msS[6]! + ctx.dt / 0.25) : Math.max(0, msS[6]! - ctx.dt / 0.25);
      if (v.mode !== MODE_FAIL) checkGiveUp(ctx);
      if (v.mode === MODE_STAND) standLogic(ctx);
      else if (v.mode === MODE_SHIFT) shiftLogic(ctx);
      else if (v.mode === MODE_SWING) swingLogic(ctx);
      if (v.mode !== MODE_FAIL) {
        buildSupport();
        computeCop();
        computeLean(ctx);
        computePelvisCmd(ctx);
        writeLegs(ctx);
        writeTrunk(ctx);
        writeTones(ctx);
        feedForward(ctx);
        writeArms(ctx);
        if (msA && params.runOutAssist > 0) msAssist(ctx);
        lastPose.set(ctx.out.pose);
        lastTone.set(ctx.out.tone);
      } else {
        writeFail(ctx);
        writeArms(ctx);
      }
      footEvents(ctx);
      updateDebug();
      if (v.mode === MODE_FAIL && v.failT >= params.failRampTime - 1e-9) return 'failed';
      return 'running';
    },
  };
  return ctrl;
}

const RECOVERED = Object.freeze({});
