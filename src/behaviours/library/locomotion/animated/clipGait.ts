/**
 * Clip-based pose source of the animated mode (GaitPoseSource, gaitSource.ts): baked animation clips (default: the
 * Quaternius UAL1 pack, clips/ual1.ts) instead of the procedural stand-in (animatedGait.ts). Same interface, so
 * `new AnimatedLocomotion(world, ch, { source: createClipGait(rig) })` takes it with no other change.
 *
 *  - Idle (speed 0): the idle clip's upper body (trunk, neck, head, arms) on a neutral stance (feet under the hips, flat;
 *    the idle clip's own stance is a turned contrapposto that does not fit feet planted wherever the walk stopped), pelvis
 *    pitch / roll from the clip, its yaw removed.
 *  - Locomotion: walk / jog / sprint loops on one CANONICAL phase (0 = left touchdown, 0.5 = right touchdown; each clip's
 *    own phase is warped so its touchdowns land there). Each clip's STRIDE is scaled about its mean foot position so
 *    that, played at the cycle frequency f(v), its stance feet move back at exactly the commanded speed
 *    (s_c = v / (L_c f), L_c = the clip's cycle length): feet stay planted under root motion v by construction.
 *  - Walk: cadence 0.7 x the clip's at v = 0 (stepping in place, for turning on the spot) rising to ~2.4 steps/s at
 *    2.1 m/s; bounce scaled with a shortened stride, the pelvis lowered for a long stride (1.4 cm at 1.6 m/s, 4.5 cm at 2 m/s) so the
 *    trailing leg is not at full stretch at toe-off.
 *  - Run (from walkRun[1], default 2.15 m/s; back to the walk below walkRun[0], 1.85; switched at a touchdown, blended
 *    over 0.3 s): the UAL1 jog is a 5.4 m/s leaping run (duty 0.16, 24 cm bounce, full arm pump). Below that speed it
 *    is reshaped toward human running by speed (RUN_KNOTS): human step frequency, a longer stance (each foot's stance
 *    re-timed to the duty, the body on a smooth warp), smaller vertical bounce, a lower heel kick and less forward
 *    reach of the swing foot, smaller arm / trunk excursions about their means, the trunk and shoulder means moved
 *    toward the walk's (less lean, arms nearer the body), flatter feet. Above the jog's speed it blends to the sprint.
 *  - Legs are re-solved by IK (ik/leg.ts) to the soles every sample (running: the swing foot drawn in where the leg
 *    would lock straight).
 *  - Start / stop as the procedural source: a blend g between idle and the cycle over 0.3 s; a start resets the phase
 *    to just before the right foot lifts (double support); a stop waits for double support at speed ~0.
 *  - Turning: the commanded yaw rate is root motion (yawRate) with a turn-acceleration limit; the animated mode's pose
 *    solver re-plants the feet (yaw lock while planted). There are no turn clips.
 *  - Crouch (optional, setCrouch(true)): blends to the crouch idle / crouch walk clips over 0.4 s.
 * Allocation-free per sample.
 */
import type { RigInfo } from '../../../../rig/types.js';
import { forwardKinematics } from '../../../kinematics.js';
import { createLegIk, type LegIk } from '../../../ik/leg.js';
import { clampPoseToLimits } from '../../../pose.js';
import { mulInto, normalizeAt, rotateInto } from '../../../quat.js';
import { rotate64, shapeAbout32, shapeAbout64, slerp32, slerp64 } from './qtyped.js';
import type { GaitPoseSource, GaitSample } from '../gaitSource.js';
import { ClipSampler, clipDuration, createClipFrame, decodeClipPack, type ClipData, type ClipFrame, type ClipPackData } from './clip.js';
import { UAL1 } from './clips/ual1.js';

export interface ClipGaitSource extends GaitPoseSource {
  setCommand(speed: number, turnRate: number): void;
  reset(phase: number, speed: number): void;
  /** Crouch on / off (needs crouch clips; ignored without them). */
  setCrouch(on: boolean): void;
  /** Debug view of the last sample: [0] speed (ramped), [1] turn rate, [2] gait blend g, [3] commanded speed, [4] jog/walk
   *  blend weight (0 walk .. 1 jog .. 2 sprint), [5] walk stride scale, [6] cycle frequency (Hz), [7] crouch blend. */
  readonly info: Float64Array;
  /** Natural speeds (m/s) of the walk, jog and sprint clips on this rig. */
  readonly naturalSpeeds: Float64Array;
  /** Debug: joint-limit clamping of the last sample (rad): hip, knee, ankle left; hip, knee, ankle right (leg IK), and the
   *  largest correction of any other joint (clampPoseToLimits); [7], [8]: leg IK reach shortfall left, right (m). */
  readonly clamp: Float64Array;
}

export interface ClipGaitNames {
  readonly idle: string; readonly walk: string; readonly jog: string; readonly sprint: string;
  readonly crouchIdle?: string; readonly crouchWalk?: string;
}

export interface ClipGaitOptions {
  /** Clips: a pack (default UAL1) or decoded clips by name. */
  readonly clips?: ClipPackData | ReadonlyMap<string, ClipData>;
  readonly names?: ClipGaitNames;
  /** Speed ramp (m/s²) up and down. Defaults 2 and 3. */
  readonly accel?: number;
  readonly decel?: number;
  /** Turn-rate change limit (rad/s²). Default 6. */
  readonly turnAccel?: number;
  /** Run -> walk and walk -> run switch speeds (m/s; hysteresis, the switch is made at a touchdown). Default
   *  [1.85, 2.15] (human walk-run transition ~2.0-2.1 m/s). */
  readonly walkRun?: readonly [number, number];
}

export const UAL1_NAMES: ClipGaitNames = {
  idle: 'Idle_Loop', walk: 'Walk_Loop', jog: 'Jog_Fwd_Loop', sprint: 'Sprint_Loop', crouchIdle: 'Crouch_Idle_Loop', crouchWalk: 'Crouch_Fwd_Loop',
};

/** Standing pelvis height below the straight-legged rest height (m). */
const IDLE_DROP = 0.012;
const GAIT_IN = 0.3, GAIT_OUT = 0.3, CROUCH_T = 0.4;
/** Cadence at standstill (fraction of the walk's natural frequency) and the longest stride scale used. */
const CADENCE_MIN = 0.7, STRIDE_MAX = 1.6;
/** Walk cadence at its natural speed, at 1.6 m/s and at 2.2 m/s (knots; the walk ends at walkRun[1]), as multiples of its natural frequency
 *  (the UAL1 walk steps slowly and long for ragdom's legs: 1.5 steps/s at 1 m/s). */
const WALK_CADENCE = 1.12, WALK_CADENCE_FAST = 1.5, WALK_CADENCE_MAX = 1.72;
/** Walk <-> run switch: blend time (s) once the switch is made at a touchdown. */
const RUN_SWITCH_T = 0.3;
/**
 * Running from the jog / sprint clips, by speed (m/s; piecewise linear, clamped at the ends). Human references (treadmill
 * and overground running studies, rounded): step frequency ~2.5 steps/s at 2 m/s, ~2.65 at 3, ~2.8 at 4, ~2.9 at 5.4;
 * duty factor (stance / cycle) ~0.4 at 2.5 m/s falling to ~0.3 at 5 m/s; vertical pelvis excursion 6-10 cm; easy jogging
 * has less arm swing, less knee lift and less forward lean than the UAL1 jog (a 5.4 m/s leaping run, duty 0.16, 24 cm
 * bounce). The last knot's cadence is replaced by the sprint clip's own.
 */
const RUN_KNOTS = {
  v: [2.0, 3.0, 4.0, 5.42, 8.35],
  stepHz: [2.5, 2.66, 2.78, 2.9, 3.0],
  duty: [0.42, 0.37, 0.33, 0.29, 0.24],
  /** Excursion of every non-leg joint about its cycle mean (1 = the clip's). */
  amp: [0.5, 0.62, 0.78, 1, 1],
  /** Trunk / pelvis mean rotation: 0 = the walk clip's mean posture, 1 = the run clip's (forward lean). */
  trunk: [0.25, 0.4, 0.65, 1, 1],
  /** Shoulder mean rotation: 0 = the walk clip's (upper arms hanging), 1 = the run clip's (held out and back). */
  shoulder: [0.4, 0.5, 0.7, 1, 1],
  /** Swing foot height (1 = the clip's: heel kicked high behind at full speed). */
  swingH: [0.55, 0.65, 0.8, 1, 1],
  /** How far (m) the swing foot may reach ahead of its touchdown point before landing (soft limit; the clips throw the
   *  foot far forward and pull it back, which a slower, shorter-flight run has no time for). */
  overreach: [0.06, 0.06, 0.1, 0.3, 0.3],
  /** Vertical pelvis excursion (m, peak to peak). */
  bounce: [0.06, 0.075, 0.085, 0.1, 0.14],
  /** Mean pelvis height: 0 = the walk clip's, 1 = the run clip's. */
  height: [0, 0, 0.4, 1, 1],
};
/** Largest stance sweep of a re-timed run as a multiple of the clip's own (longer stance at a low speed). */
const RUN_SWEEP_MAX = 1.15;
/** Running swing-leg reach: hip-ankle distances past [0] x the leg length are eased into [1] x it (see softReach). */
const RUN_REACH = [0.975, 0.998] as const;
/** Part of the cycle over which the swing-foot reach limit is eased in after lift-off. */
const SWING_EASE = 0.1;
/** Walk stride scale above which the pelvis is lowered (m per unit stride scale, at most _MAX) and the feet flattened
 *  (pitch scaled by 1 - WALK_LONG_FLAT per unit stride scale, at least _MIN). */
/** Walk cadence rise per rad/s of turn rate (at 2 m/s and up, none at 1.2 m/s and below). */
const WALK_TURN_CADENCE = 0.15;
const WALK_LONG_S = 1.1, WALK_LONG_DROP = 0.12, WALK_LONG_DROP_MAX = 0.05, WALK_LONG_FLAT = 0, WALK_LONG_FLAT_MIN = 0.35;

/** Height of the lowest sole corner below the sole centre for foot rotation q[o..o+3] (corners at ±hx, ±hz). */
function lowCorner(q: Float64Array, o: number, hx: number, hz: number): number {
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  return -Math.abs(2 * (x * y + w * z)) * hx - Math.abs(2 * (y * z - w * x)) * hz;
}

/** Piecewise-linear lookup, clamped at the ends. */
function knot(xs: Float64Array, ys: Float64Array, x: number): number {
  const n = xs.length;
  if (x <= xs[0]!) return ys[0]!;
  for (let i = 1; i < n; i++) if (x <= xs[i]!) { const u = (x - xs[i - 1]!) / (xs[i]! - xs[i - 1]!); return ys[i - 1]! + u * (ys[i]! - ys[i - 1]!); }
  return ys[n - 1]!;
}

const ID4 = Float64Array.of(0, 0, 0, 1);

/** Pose + pelvis + feet of one candidate (heading frame). */
class Layer {
  readonly pose: Float32Array;
  readonly pel = new Float64Array(3);
  readonly pelQ = Float64Array.of(0, 0, 0, 1);
  readonly sole = new Float64Array(6);
  readonly footQ = Float64Array.of(0, 0, 0, 1, 0, 0, 0, 1);
  /** Canonical duty (stance fraction) left, right. */
  readonly duty = new Float64Array(2);
  constructor(J: number) { this.pose = new Float32Array(4 * J); for (let j = 0; j < J; j++) this.pose[4 * j + 3] = 1; }
}

function blendLayers(a: Layer, b: Layer, w: number, out: Layer): void {
  const P = out.pose;
  for (let o = 0; o < P.length; o += 4) slerp32(P, o, a.pose, o, b.pose, o, w);
  for (let c = 0; c < 3; c++) out.pel[c] = a.pel[c]! + w * (b.pel[c]! - a.pel[c]!);
  slerp64(out.pelQ, 0, a.pelQ, 0, b.pelQ, 0, w);
  for (let c = 0; c < 6; c++) out.sole[c] = a.sole[c]! + w * (b.sole[c]! - a.sole[c]!);
  slerp64(out.footQ, 0, a.footQ, 0, b.footQ, 0, w);
  slerp64(out.footQ, 4, a.footQ, 4, b.footQ, 4, w);
  out.duty[0] = a.duty[0]! + w * (b.duty[0]! - a.duty[0]!);
  out.duty[1] = a.duty[1]! + w * (b.duty[1]! - a.duty[1]!);
}

/** A loop gait clip with its per-frame feet (heading frame, by FK at load). */
class LocoClip {
  readonly smp: ClipSampler;
  readonly F: number;
  readonly sole: Float64Array;
  readonly footQ: Float64Array;
  /** Mean sole z (stride centre), mean pelvis height, cycle length (m), natural frequency (Hz), natural speed. */
  readonly zc: number;
  readonly yc: number;
  readonly L: number;
  readonly f0: number;
  readonly v0: number;
  readonly rOn: number;
  /** Canonical duty of each foot. */
  readonly dutyL: number;
  readonly dutyR: number;
  /** Cycle mean of every joint delta (rig pose layout) and of the pelvis rotation; pelvis height range (m). */
  readonly mean: Float32Array;
  readonly pelMean = new Float64Array(4);
  readonly yRange: number;
  /** Pose offsets of the joints reshaped about their means (all but the legs), and which of them are trunk joints. */
  private readonly upper: Int32Array;
  private readonly trunk: Uint8Array;
  private readonly pA = new Float64Array(2);
  private readonly pT = new Float64Array(2);
  private readonly pS = new Float64Array(2);
  /** Per foot (left, right): clip phase of lift-off and touchdown, and the sole (y, z) there: [off, on, yOff, zOff, yOn,
   *  zOn] (the swing's chord, about which a run's swing path is scaled). NaN off: no swing data (no events). */
  readonly swing = new Float64Array(12);
  /** Foot box half extents across / along (m). */
  private readonly hx: number;
  private readonly hz: number;
  constructor(rig: RigInfo, clip: ClipData, fr: ClipFrame) {
    if (!clip.loop) throw new Error(`clip gait: ${clip.name} must be a loop`);
    this.smp = new ClipSampler(rig, clip);
    const F = clip.frames;
    this.F = F;
    this.sole = new Float64Array(6 * F);
    this.footQ = new Float64Array(8 * F);
    const st = new Float64Array(7 * rig.partCount), t3 = new Float64Array(3), q = new Float64Array(4);
    const fshape = rig.def.parts[rig.footL]!.shape;
    const hy = fshape.kind === 'box' ? fshape.halfExtents[1] : 0;
    this.hx = fshape.kind === 'box' ? fshape.halfExtents[0] : 0;
    this.hz = fshape.kind === 'box' ? fshape.halfExtents[2] : 0;
    const down = Float64Array.of(0, -hy, 0);
    let zs = 0, ys = 0;
    for (let i = 0; i < F; i++) {
      this.smp.samplePhase(i / F, fr);
      forwardKinematics(rig, fr.pose, fr.pelvisPos, fr.pelvisRot, st, 7);
      ys += fr.pelvisPos[1]!;
      for (let k = 0; k < 2; k++) {
        const fi = k === 0 ? rig.footL : rig.footR;
        for (let c = 0; c < 4; c++) q[c] = st[7 * fi + 3 + c]!;
        rotateInto(t3, 0, q, 0, down, 0);
        for (let c = 0; c < 3; c++) this.sole[6 * i + 3 * k + c] = st[7 * fi + c]! + t3[c]!;
        for (let c = 0; c < 4; c++) this.footQ[8 * i + 4 * k + c] = q[c]!;
        zs += this.sole[6 * i + 3 * k + 2]!;
      }
    }
    this.zc = zs / (2 * F);
    this.yc = ys / F;
    // cycle means (sign-aligned quaternion average) of every joint and of the pelvis rotation; pelvis height range
    const J = rig.jointCount;
    this.mean = new Float32Array(4 * J);
    const acc = new Float64Array(4 * J), first = new Float64Array(4 * J), pacc = new Float64Array(4), pfirst = new Float64Array(4);
    let yMin = Infinity, yMax = -Infinity;
    for (let i = 0; i < F; i++) {
      this.smp.samplePhase(i / F, fr);
      for (let o = 0; o < 4 * J; o += 4) {
        if (i === 0) for (let c = 0; c < 4; c++) first[o + c] = fr.pose[o + c]!;
        const sg = first[o]! * fr.pose[o]! + first[o + 1]! * fr.pose[o + 1]! + first[o + 2]! * fr.pose[o + 2]! + first[o + 3]! * fr.pose[o + 3]! < 0 ? -1 : 1;
        for (let c = 0; c < 4; c++) acc[o + c] = acc[o + c]! + sg * fr.pose[o + c]!;
      }
      if (i === 0) for (let c = 0; c < 4; c++) pfirst[c] = fr.pelvisRot[c]!;
      const sg = pfirst[0]! * fr.pelvisRot[0]! + pfirst[1]! * fr.pelvisRot[1]! + pfirst[2]! * fr.pelvisRot[2]! + pfirst[3]! * fr.pelvisRot[3]! < 0 ? -1 : 1;
      for (let c = 0; c < 4; c++) pacc[c] = pacc[c]! + sg * fr.pelvisRot[c]!;
      yMin = Math.min(yMin, fr.pelvisPos[1]!); yMax = Math.max(yMax, fr.pelvisPos[1]!);
    }
    for (let o = 0; o < 4 * J; o += 4) {
      const l = Math.hypot(acc[o]!, acc[o + 1]!, acc[o + 2]!, acc[o + 3]!) || 1;
      for (let c = 0; c < 4; c++) this.mean[o + c] = acc[o + c]! / l;
    }
    const pl = Math.hypot(pacc[0]!, pacc[1]!, pacc[2]!, pacc[3]!) || 1;
    for (let c = 0; c < 4; c++) this.pelMean[c] = pacc[c]! / pl;
    this.yRange = yMax - yMin;
    // joints reshaped about their means: everything but the legs (re-solved by IK); trunk joints also move their mean
    const up: number[] = [], tr: number[] = [];
    for (let j = 0; j < J; j++) {
      const r = rig.jointRegion[j]!;
      if (r === 'leg_l' || r === 'leg_r') continue;
      up.push(4 * j); tr.push(r === 'spine' || r === 'neck' || r === 'head' ? 1 : rig.jointNames[j]!.startsWith('shoulder_') ? 2 : 0);
    }
    this.upper = Int32Array.from(up); this.trunk = Uint8Array.from(tr);
    const T = clipDuration(clip);
    this.f0 = 1 / T;
    this.v0 = clip.speed;
    this.L = clip.speed * T;
    const ev = clip.events ?? { lOff: 0.6, rOn: 0.5, rOff: 0.1 };
    this.rOn = ev.rOn > 0.05 && ev.rOn < 0.95 ? ev.rOn : 0.5;
    {
      const at = (ph: number, c: number): number => { const f = (ph - Math.floor(ph)) * F; const i0 = Math.floor(f) % F, i1 = (i0 + 1) % F, u = f - Math.floor(f); return this.sole[6 * i0 + c]! + u * (this.sole[6 * i1 + c]! - this.sole[6 * i0 + c]!); };
      const ok = !!clip.events;
      const offs = [ev.lOff, ev.rOff], ons = [0, ev.rOn];
      for (let k = 0; k < 2; k++) {
        const o = 6 * k;
        this.swing[o] = ok ? offs[k]! : Number.NaN; this.swing[o + 1] = ons[k]!;
        this.swing[o + 2] = at(offs[k]!, 3 * k + 1); this.swing[o + 3] = at(offs[k]!, 3 * k + 2);
        this.swing[o + 4] = at(ons[k]!, 3 * k + 1); this.swing[o + 5] = at(ons[k]!, 3 * k + 2);
      }
    }
    this.dutyL = this.canon(ev.lOff);
    this.dutyR = (this.canon(ev.rOff) - 0.5 + 1) % 1;
  }
  /** Clip phase -> canonical phase (touchdowns at 0 and 0.5). */
  canon(p: number): number {
    const r = this.rOn;
    return p < r ? (0.5 * p) / r : 0.5 + (0.5 * (p - r)) / (1 - r);
  }
  /** Canonical phase -> clip phase. */
  clipPhase(phi: number): number {
    const r = this.rOn;
    return phi < 0.5 ? 2 * phi * r : r + (phi - 0.5) * 2 * (1 - r);
  }
  /** Flatter foot k (pitch / roll scaled by a toward level): the sole centre moves so the lowest corner keeps its height. */
  flatten(out: Layer, k: number, a: number): void {
    const lo0 = lowCorner(out.footQ, 4 * k, this.hx, this.hz);
    slerp64(out.footQ, 4 * k, ID4, 0, out.footQ, 4 * k, a);
    out.sole[3 * k + 1] = out.sole[3 * k + 1]! + lo0 - lowCorner(out.footQ, 4 * k, this.hx, this.hz);
  }
  /** Mean canonical duty of the two feet. */
  get duty(): number { return 0.5 * (this.dutyL + this.dutyR); }
  /**
   * Sample at canonical phase phi with stride scale s (and bounce scale b) into a layer. With a run shape `sh` (createClipGait
   * runOne: [0] excursion scale, [1] trunk mean weight, [2] stance duty, [3] swing path scale, [4] pelvis mean height,
   * [5] foot pitch scale, [6] shoulder mean weight, [7] swing overreach (m)):
   *  - each foot's own cycle is re-timed so its stance lasts sh[2] of the cycle (stance and swing each at a uniform rate);
   *    the body (pose, pelvis) follows a smooth (C1, monotone) half-cycle warp that puts the clip's mid-stance at the
   *    new mid-stance;
   *  - every joint but the legs is scaled about its cycle mean by sh[0]; the trunk's mean (spine, neck, head) and the
   *    shoulders' mean move toward `ref`'s (the walk) by 1 - sh[1] and 1 - sh[6]; the pelvis rotation scaled about its
   *    mean;
   *  - the swing path is the chord from lift-off to touchdown plus sh[3] x the clip's departure from it (lower heel kick,
   *    shorter back swing and reach);
   *  - feet flattened toward level by sh[5] (lowest corner height kept); pelvis mean height sh[4], bounce scaled by b.
   */
  sample(phi: number, s: number, b: number, fr: ClipFrame, out: Layer, sh: Float64Array | null = null, ref: LocoClip | null = null): void {
    let ph = phi;
    const dN = sh ? sh[2]! : 0;
    if (dN > 0) {
      // body: per half cycle u in [0, 1), monotone cubic Hermite through (0, 0), (e, ec), (1, 1), equal slopes m at the
      // knots (periodic, C1; m = harmonic mean of the two secants keeps it monotone)
      const h = ph < 0.5 ? 0 : 0.5, u = 2 * (ph - h), e = 2 * dN, ec = 2 * this.duty;
      const s1 = ec / e, s2 = (1 - ec) / (1 - e), m = (2 * s1 * s2) / (s1 + s2);
      let y: number;
      if (u < e) { const t = u / e, t2 = t * t, t3 = t2 * t; y = (t3 - 2 * t2 + t) * e * m + (-2 * t3 + 3 * t2) * ec + (t3 - t2) * e * m; }
      else { const w = 1 - e, t = (u - e) / w, t2 = t * t, t3 = t2 * t; y = (2 * t3 - 3 * t2 + 1) * ec + (t3 - 2 * t2 + t) * w * m + (-2 * t3 + 3 * t2) + (t3 - t2) * w * m; }
      ph = h + 0.5 * y;
    }
    let p = this.clipPhase(ph);
    p -= Math.floor(p);
    this.smp.samplePhase(p, fr);
    out.pose.set(fr.pose);
    const ym = sh && sh[4] === sh[4] ? sh[4]! : this.yc;
    out.pel[0] = fr.pelvisPos[0]!; out.pel[1] = ym + b * (fr.pelvisPos[1]! - this.yc); out.pel[2] = fr.pelvisPos[2]!;
    for (let c = 0; c < 4; c++) out.pelQ[c] = fr.pelvisRot[c]!;
    if (sh) {
      const rm = ref ? ref.mean : this.mean, pA = this.pA, pT = this.pT, pS = this.pS;
      pA[0] = sh[0]!; pA[1] = 1; pT[0] = sh[0]!; pT[1] = ref ? sh[1]! : 1; pS[0] = sh[0]!; pS[1] = ref ? sh[6]! : 1;
      const up = this.upper, tr = this.trunk;
      for (let k = 0; k < up.length; k++) { const t = tr[k]!; shapeAbout32(out.pose, up[k]!, this.mean, rm, t === 1 ? pT : t === 2 ? pS : pA); }
      shapeAbout64(out.pelQ, 0, this.pelMean, this.pelMean, pA);
    }
    const F = this.F, c = sh ? sh[3]! : 1, zc = this.zc, sw = this.swing;
    for (let k = 0; k < 2; k++) {
      // this foot's clip phase: its own stance [0, dN] -> [0, dk], swing [dN, 1] -> [dk, 1] (canonical, from its touchdown)
      let pk = p;
      if (dN > 0) {
        const dk = k === 0 ? this.dutyL : this.dutyR;
        let psi = phi - 0.5 * k;
        psi -= Math.floor(psi);
        let q = (psi < dN ? (psi * dk) / dN : dk + ((psi - dN) * (1 - dk)) / (1 - dN)) + 0.5 * k;
        q -= Math.floor(q);
        pk = this.clipPhase(q);
        pk -= Math.floor(pk);
      }
      const f = pk * F;
      let i0 = Math.floor(f);
      if (i0 >= F) i0 = F - 1;
      const u = f - i0, i1 = (i0 + 1) % F;
      for (let a = 0; a < 3; a++) out.sole[3 * k + a] = this.sole[6 * i0 + 3 * k + a]! + u * (this.sole[6 * i1 + 3 * k + a]! - this.sole[6 * i0 + 3 * k + a]!);
      slerp64(out.footQ, 4 * k, this.footQ, 8 * i0 + 4 * k, this.footQ, 8 * i1 + 4 * k, u);
      const o = 6 * k, off = sw[o]!;
      let x = -1, len = 1;
      if (sh && off === off) { len = sw[o + 1]! - off; len -= Math.floor(len); if (len <= 0) len = 1; x = pk - off; x -= Math.floor(x); }
      if (x >= 0 && x < len) {
        // swing: chord from lift-off to touchdown (both stance-scaled) plus c x the clip's departure from that chord
        const w = x / len, yL = sw[o + 2]! + w * (sw[o + 4]! - sw[o + 2]!), zL = sw[o + 3]! + w * (sw[o + 5]! - sw[o + 3]!);
        out.sole[3 * k + 1] = yL + c * (out.sole[3 * k + 1]! - yL);
        let z = zc + s * (zL - zc) + c * (s < 1 ? s : 1) * (out.sole[3 * k + 2]! - zL);
        // the reach past the touchdown point (the clip's leg thrown forward, then pulled back to land) eased to sh[7]
        const zT = zc + s * (sw[o + 5]! - zc), m = sh ? sh[7]! : 1;
        if (z > zT) z = zT + m * Math.tanh((z - zT) / m);
        out.sole[3 * k + 2] = z;
      } else out.sole[3 * k + 2] = zc + s * (out.sole[3 * k + 2]! - zc);
      if (sh && sh[5]! < 1) this.flatten(out, k, sh[5]!);
    }
    if (dN > 0) { out.duty[0] = dN; out.duty[1] = dN; } else { out.duty[0] = this.dutyL; out.duty[1] = this.dutyR; }
  }
}

/** Idle-type clip: upper body from the clip, pelvis yaw removed, feet either neutral (stand) or the clip's own. */
class StandClip {
  readonly smp: ClipSampler;
  private readonly yMean: number;
  private readonly xMean: number;
  private readonly zMean: number;
  private readonly own: LocoLike | null;
  private readonly yStand: number;
  constructor(rig: RigInfo, clip: ClipData, fr: ClipFrame, private readonly standSole: Float64Array, ownFeet: boolean) {
    this.yStand = rig.partRestPosition[3 * rig.pelvis + 1]! - IDLE_DROP;
    this.smp = new ClipSampler(rig, clip);
    let x = 0, y = 0, z = 0;
    for (let i = 0; i < clip.frames; i++) { x += clip.pelvisPos[3 * i]!; y += clip.pelvisPos[3 * i + 1]!; z += clip.pelvisPos[3 * i + 2]!; }
    this.xMean = x / clip.frames; this.yMean = y / clip.frames; this.zMean = z / clip.frames;
    this.own = ownFeet ? new LocoLike(rig, clip, fr) : null;
  }
  sample(time: number, fr: ClipFrame, out: Layer): void {
    this.smp.sample(time, fr);
    out.pose.set(fr.pose);
    out.pel[0] = fr.pelvisPos[0]! - this.xMean; out.pel[2] = fr.pelvisPos[2]! - this.zMean;
    // standing: the clip's breathing about a pelvis height IDLE_DROP below the rig's straight-legged rest height (the
    // retargeted UAL1 idle stands ~4 cm lower, knees visibly bent); the crouch idle keeps its own height
    out.pel[1] = this.own ? fr.pelvisPos[1]! : fr.pelvisPos[1]! - this.yMean + this.yStand;
    // pelvis rotation without its yaw (swing about the vertical removed: q = yaw · tilt -> tilt)
    const q = fr.pelvisRot, x = q[0]!, y = q[1]!, z = q[2]!, w = q[3]!;
    const fx = 2 * (x * z + w * y), fz = 1 - 2 * (x * x + y * y);
    const yaw = Math.atan2(fx, fz), c = Math.cos(0.5 * yaw), s = Math.sin(0.5 * yaw);
    // inv(yaw) · q
    out.pelQ[0] = c * x - s * z; out.pelQ[1] = c * y - s * w; out.pelQ[2] = c * z + s * x; out.pelQ[3] = c * w + s * y;
    normalizeAt(out.pelQ, 0);
    // the trunk keeps its world yaw relative to the de-yawed pelvis: fold the removed yaw into the lumbar joint is not
    // needed — the joint deltas are relative, so removing the pelvis yaw turns the whole upper body to face forward
    if (this.own) {
      this.own.feetAt(time, out, -this.xMean, -this.zMean, yaw);
    } else {
      out.sole.set(this.standSole);
      out.footQ[0] = 0; out.footQ[1] = 0; out.footQ[2] = 0; out.footQ[3] = 1;
      out.footQ[4] = 0; out.footQ[5] = 0; out.footQ[6] = 0; out.footQ[7] = 1;
    }
    out.duty[0] = 1; out.duty[1] = 1;
  }
}

/** The clip's own feet by FK (for crouch idle), turned by −yaw about the pelvis like the pelvis. */
class LocoLike {
  private readonly st: Float64Array;
  private readonly t3 = new Float64Array(3);
  private readonly q = new Float64Array(4);
  private readonly qy = new Float64Array(4);
  private readonly down: Float64Array;
  constructor(private readonly rig: RigInfo, private readonly clip: ClipData, private readonly fr: ClipFrame) {
    this.st = new Float64Array(7 * rig.partCount);
    const fshape = rig.def.parts[rig.footL]!.shape;
    this.down = Float64Array.of(0, -(fshape.kind === 'box' ? fshape.halfExtents[1] : 0), 0);
    void this.clip;
  }
  feetAt(_time: number, out: Layer, dx: number, dz: number, yaw: number): void {
    const rig = this.rig, fr = this.fr, st = this.st;
    // fr already holds the sample of this time (StandClip.sample)
    forwardKinematics(rig, fr.pose, fr.pelvisPos, fr.pelvisRot, st, 7);
    this.qy[0] = 0; this.qy[1] = -Math.sin(0.5 * yaw); this.qy[2] = 0; this.qy[3] = Math.cos(0.5 * yaw);
    for (let k = 0; k < 2; k++) {
      const fi = k === 0 ? rig.footL : rig.footR;
      for (let c = 0; c < 4; c++) this.q[c] = st[7 * fi + 3 + c]!;
      rotateInto(this.t3, 0, this.q, 0, this.down, 0);
      const x = st[7 * fi]! + this.t3[0]! - fr.pelvisPos[0]!, z = st[7 * fi + 2]! + this.t3[2]! - fr.pelvisPos[2]!;
      this.t3[0] = x; this.t3[1] = 0; this.t3[2] = z;
      rotateInto(this.t3, 0, this.qy, 0, this.t3, 0);
      out.sole[3 * k] = fr.pelvisPos[0]! + dx + this.t3[0]!;
      out.sole[3 * k + 1] = st[7 * fi + 1]! + (this.down[1]!);
      out.sole[3 * k + 2] = fr.pelvisPos[2]! + dz + this.t3[2]!;
      mulInto(out.footQ, 4 * k, this.qy, 0, this.q, 0);
    }
  }
}

/** Default natural cadence knots: (speed, frequency) built from the clips; piecewise linear in between. */
export function createClipGait(rig: RigInfo, options: ClipGaitOptions = {}): ClipGaitSource {
  const accel = options.accel ?? 2, decel = options.decel ?? 3, turnAccel = options.turnAccel ?? 6;
  const clips = options.clips instanceof Map ? options.clips : decodeClipPack((options.clips as ClipPackData | undefined) ?? UAL1);
  const names = options.names ?? UAL1_NAMES;
  const get = (n: string): ClipData => { const c = clips.get(n); if (!c) throw new Error(`clip gait: clip ${n} missing`); return c; };
  const J = rig.jointCount;
  const fr = createClipFrame(rig);
  // neutral stance soles (heading frame, pelvis at x = z = 0): under the hips, 2 cm ahead of the rest sole centre
  const rp = rig.partRestPosition;
  const standSole = new Float64Array(6);
  {
    const fs = rig.def.parts[rig.footL]!.shape;
    const hy = fs.kind === 'box' ? fs.halfExtents[1] : 0;
    for (let k = 0; k < 2; k++) {
      const fi = k === 0 ? rig.footL : rig.footR;
      standSole[3 * k] = rp[3 * fi]! - rp[3 * rig.pelvis]!;
      standSole[3 * k + 1] = rp[3 * fi + 1]! - hy;
      standSole[3 * k + 2] = rp[3 * fi + 2]! - rp[3 * rig.pelvis + 2]! + 0.02;
    }
  }
  const walk = new LocoClip(rig, get(names.walk), fr);
  const jog = new LocoClip(rig, get(names.jog), fr);
  const sprint = new LocoClip(rig, get(names.sprint), fr);
  const idle = new StandClip(rig, get(names.idle), fr, standSole, false);
  const cWalk = names.crouchWalk && clips.has(names.crouchWalk) ? new LocoClip(rig, get(names.crouchWalk), fr) : null;
  const cIdle = names.crouchIdle && clips.has(names.crouchIdle) ? new StandClip(rig, get(names.crouchIdle), fr, standSole, true) : null;
  const [vDn, vUp] = options.walkRun ?? [1.85, 2.15];
  const fw = walk.f0, vw = walk.v0, vj = jog.v0, vs = sprint.v0;
  // walking cadence (cycle Hz): the clip's at standstill .. its natural speed, then a fast-walk rise that levels off
  const wV = Float64Array.of(0, vw, 1.6, 2.2), wF = Float64Array.of(CADENCE_MIN * fw, WALK_CADENCE * fw, WALK_CADENCE_FAST * fw, WALK_CADENCE_MAX * fw);
  // running: cadence, stance duty, upper-body excursion scale, trunk-mean weight (1 = the jog clip's lean), swing foot
  // path scale, swing overreach, vertical pelvis excursion (m), pelvis mean height weight (0 = walk's, 1 = the clip's)
  const rV = Float64Array.of(...RUN_KNOTS.v);
  const rF = Float64Array.from(RUN_KNOTS.stepHz, (x) => x / 2);
  rF[rF.length - 1] = Math.max(rF[rF.length - 2]! * 1.01, sprint.f0);
  const rD = Float64Array.of(...RUN_KNOTS.duty), rA = Float64Array.of(...RUN_KNOTS.amp), rT = Float64Array.of(...RUN_KNOTS.trunk);
  const rS = Float64Array.of(...RUN_KNOTS.shoulder), rO = Float64Array.of(...RUN_KNOTS.overreach), rH = Float64Array.of(...RUN_KNOTS.swingH), rB = Float64Array.of(...RUN_KNOTS.bounce), rY = Float64Array.of(...RUN_KNOTS.height);
  const sh = new Float64Array(8);
  const legs: LegIk[] = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
  const la = new Layer(J), lb = new Layer(J), lw = new Layer(J), lr = new Layer(J), lup = new Layer(J), lcr = new Layer(J), lidle = new Layer(J), lgait = new Layer(J), lout = new Layer(J);
  const knee = new Float64Array(3), FWD = Float64Array.of(0, 0, 1), hipW = new Float64Array(3);
  /**
   * Running: a sole target the leg could only reach straight (the clip's forward swing reach with a higher pelvis) is drawn
   * in smoothly toward the hip, weight w: hip-ankle distances past RUN_REACH[0] x the leg length are compressed into
   * RUN_REACH[1] x it (tanh), so the knee eases out instead of locking straight and snapping bent at touchdown.
   */
  const softReach = (lay: Layer, k: number, w: number): void => {
    const lg = legs[k]!, R = lg.thighLength + lg.shinLength, d0 = RUN_REACH[0] * R, dm = RUN_REACH[1] * R;
    lg.hipWorld(lay.pel, 0, lay.pelQ, 0, hipW, 0);
    rotate64(knee, 0, lay.footQ, 4 * k, lg.soleOffset, 0);
    const o = 3 * k;
    const ax = lay.sole[o]! - knee[0]! - hipW[0]!, ay = lay.sole[o + 1]! - knee[1]! - hipW[1]!, az = lay.sole[o + 2]! - knee[2]! - hipW[2]!;
    const d = Math.hypot(ax, ay, az);
    if (!(d > d0)) return;
    const d1 = d0 + (dm - d0) * Math.tanh((d - d0) / (dm - d0)), m = (w * (d1 - d)) / d;
    lay.sole[o] = lay.sole[o]! + m * ax; lay.sole[o + 1] = lay.sole[o + 1]! + m * ay; lay.sole[o + 2] = lay.sole[o + 2]! + m * az;
  };
  // state: [0] speed, [1] turn, [2] g, [3] cmd speed, [4] cmd turn, [5] last time (NaN none), [6] canonical phase,
  //        [7] idle clock, [8] crouch blend, [9] crouch wanted, [10] running (0 / 1), [11] walk -> run blend
  const st = Float64Array.of(0, 0, 0, 0, 0, Number.NaN, 0, 0, 0, 0, 0, 0);
  const info = new Float64Array(8);
  const clamp = new Float64Array(9);
  const naturalSpeeds = Float64Array.of(vw, vj, vs);

  /** Walking layer at speed v, cycle frequency f. */
  const walkLayer = (v: number, f: number, phi: number, out: Layer): number => {
    const s = Math.min(STRIDE_MAX, v / (walk.L * f));
    walk.sample(phi, s, s < 1 ? s : 1, fr, out);
    // a long fast-walk stride: the pelvis lowered so that the trailing leg is not at full stretch at toe-off
    // and flatter feet (the clip's toe-off pitch on a long stride would need a leg longer than ragdom's)
    if (s > WALK_LONG_S) {
      const e = s - WALK_LONG_S;
      out.pel[1] = out.pel[1]! - Math.min(WALK_LONG_DROP_MAX, WALK_LONG_DROP * e);
      if (WALK_LONG_FLAT > 0) { const a = Math.max(WALK_LONG_FLAT_MIN, 1 - WALK_LONG_FLAT * e); walk.flatten(out, 0, a); walk.flatten(out, 1, a); }
    }
    return s;
  };
  /** Running layer: the jog (and above its natural speed the sprint) reshaped to a run of speed v at frequency f. */
  const runOne = (c: LocoClip, v: number, f: number, phi: number, out: Layer): number => {
    // stance duty: the target, but at least the clip's and with the stance sweep at most RUN_SWEEP_MAX x the clip's
    const s0 = v / (c.L * f), dc = c.duty;
    let d = knot(rV, rD, v);
    d = Math.max(dc, Math.min(d, (dc * RUN_SWEEP_MAX) / Math.max(1e-6, s0), 0.48));
    const s = Math.min(STRIDE_MAX, (s0 * d) / dc);
    const a = knot(rV, rA, v);
    sh[0] = a; sh[1] = knot(rV, rT, v); sh[2] = d; sh[3] = knot(rV, rH, v);
    const wy = knot(rV, rY, v);
    sh[4] = (1 - wy) * walk.yc + wy * c.yc;
    sh[5] = a; sh[6] = knot(rV, rS, v); sh[7] = knot(rV, rO, v);
    const b = Math.min(1, knot(rV, rB, v) / Math.max(1e-6, c.yRange));
    c.sample(phi, s, b, fr, out, sh, walk);
    return s;
  };
  const runLayer = (v: number, f: number, phi: number, out: Layer): number => {
    if (v <= vj) return runOne(jog, v, f, phi, out);
    if (v >= vs) return runOne(sprint, v, f, phi, out);
    const s = runOne(jog, v, f, phi, la);
    runOne(sprint, v, f, phi, lb);
    blendLayers(la, lb, (v - vj) / (vs - vj), out);
    return s;
  };
  /** Upright locomotion layer at speed v, frequency f, canonical phase phi, walk -> run weight r (0..1, smoothed). */
  const upright = (v: number, f: number, phi: number, r: number, out: Layer): void => {
    let s: number;
    if (r <= 0) s = walkLayer(v, f, phi, out);
    else if (r >= 1) s = runLayer(v, f, phi, out);
    else {
      // the walk half of a walk -> run blend made while still accelerating: its stride kept to that of the switch speed
      s = walkLayer(Math.min(v, vUp), f, phi, lw); runLayer(v, f, phi, lr); blendLayers(lw, lr, r, out);
    }
    info[4] = r + (r > 0 && v > vj ? Math.min(1, (v - vj) / (vs - vj)) : 0);
    info[5] = s;
  };

  const src: ClipGaitSource = {
    info, naturalSpeeds, clamp,
    setCommand(speed, turnRate) { st[3] = speed > 0 ? speed : 0; st[4] = turnRate; },
    setCrouch(on) { st[9] = on && cWalk && cIdle ? 1 : 0; },
    reset(phase, speed) {
      st[0] = speed > 0 ? speed : 0; st[1] = 0; st[2] = speed > 0.05 ? 1 : 0; st[5] = Number.NaN;
      st[6] = phase - Math.floor(phase);
      st[10] = st[0]! >= vUp ? 1 : 0; st[11] = st[10]!;
    },
    sample(time, out: GaitSample) {
      const last = st[5]!;
      let dt = last === last ? time - last : 0;
      if (!(dt > 0)) dt = 0; else if (dt > 0.1) dt = 0.1;
      st[5] = time;
      const vT = st[3]!, wT = st[4]!;
      const want = vT > 0.05 || Math.abs(wT) > 0.15;
      let v = st[0]!, w = st[1]!, g = st[2]!, phi = st[6]!;
      const rOffCanon = (0.5 + walk.dutyR) % 1;
      if (want && g === 0) phi = Math.max(0, rOffCanon - 0.02); // start: double support, right foot about to lift
      // stop: in double support of the canonical cycle (both feet inside their stance windows)
      const inL = phi < lgait.duty[0]!, inR = ((phi - 0.5 + 1) % 1) < lgait.duty[1]!;
      if (want) g = Math.min(1, g + dt / GAIT_IN);
      else if (g > 0 && v < 0.05 && (g < 1 || (inL && inR))) g = Math.max(0, g - dt / GAIT_OUT);
      const vt = want ? vT : 0;
      v += Math.max(-decel * dt, Math.min(accel * dt, vt - v));
      if (v < 0) v = 0;
      const wt = want ? wT * g : 0;
      w += Math.max(-turnAccel * dt, Math.min(turnAccel * dt, wt - w));
      // crouch blend
      let c = st[8]!;
      c += Math.max(-dt / CROUCH_T, Math.min(dt / CROUCH_T, st[9]! - c));
      st[8] = c;
      const cu = c * c * (3 - 2 * c);
      // cycle frequency: upright cadence, crouch walk cadence (its own natural frequency scaled like the walk's)
      // walk / run: switched with hysteresis at a touchdown (phase 0 or 0.5), then blended over RUN_SWITCH_T in phase
      let run = st[10]!, rb = st[11]!;
      if (g === 0) { run = v >= vUp ? 1 : 0; rb = run; }
      rb += Math.max(-dt / RUN_SWITCH_T, Math.min(dt / RUN_SWITCH_T, run - rb));
      const ru = rb * rb * (3 - 2 * rb);
      // walking while turning: quicker, shorter steps (the outer leg covers more ground; a long stride would over-extend it)
      const fW = knot(wV, wF, v) * (1 + WALK_TURN_CADENCE * Math.min(1, Math.abs(w)) * Math.max(0, Math.min(1, (v - 1.2) / 0.8)));
      const fUp = fW + ru * (knot(rV, rF, v) - fW);
      const fCr = cWalk ? cWalk.f0 * (v < cWalk.v0 ? CADENCE_MIN + (1 - CADENCE_MIN) * (v / cWalk.v0) : Math.min(1.3, v / cWalk.v0)) : fUp;
      const f = fUp + cu * (fCr - fUp);
      if (g > 0) {
        const p0 = phi;
        phi += dt * f; phi -= Math.floor(phi);
        if (phi < p0 || (p0 < 0.5 && phi >= 0.5)) {
          if (run === 0 && v >= vUp) run = 1; else if (run === 1 && v <= vDn) run = 0;
        }
      }
      st[0] = v; st[1] = w; st[2] = g; st[6] = phi; st[10] = run; st[11] = rb;
      st[7] = st[7]! + dt;
      info[0] = v; info[1] = w; info[2] = g; info[3] = vT; info[6] = f; info[7] = c;
      // ---- layers ----
      if (cu < 1) {
        if (g < 1) idle.sample(st[7]!, fr, lidle);
        if (g > 0) upright(v, f, phi, ru, lgait);
      }
      let res: Layer;
      const gu = g * g * (3 - 2 * g);
      if (cu < 1) {
        if (g <= 0) res = lidle; else if (g >= 1) res = lgait; else { blendLayers(lidle, lgait, gu, lup); res = lup; }
        if (res !== lup && cu > 0) { copyLayer(res, lup); res = lup; }
      } else res = lup;
      if (cu > 0 && cWalk && cIdle) {
        // crouch layers into lcr (idle -> lidle scratch, gait -> la/lb scratch)
        if (g < 1) cIdle.sample(st[7]!, fr, la);
        if (g > 0) { const s = Math.min(STRIDE_MAX, v / (cWalk.L * f)); cWalk.sample(phi, s, s < 1 ? s : 1, fr, lb); }
        if (g <= 0) copyLayer(la, lcr); else if (g >= 1) copyLayer(lb, lcr); else blendLayers(la, lb, gu, lcr);
        if (cu >= 1) res = lcr; else { blendLayers(lup, lcr, cu, lout); res = lout; }
      }
      // ---- legs by IK to the soles ----
      const pose = out.pose;
      pose.set(res.pose);
      for (let k = 0; k < 2; k++) {
        if (g > 0 && ru > 0 && res !== lidle) {
          // swing feet only (a stance foot moved would slip), eased in over the first SWING_EASE of the swing
          let psi = phi - 0.5 * k; psi -= Math.floor(psi);
          const ds = res.duty[k]!, ws = psi < ds ? 0 : Math.min(1, (psi - ds) / SWING_EASE);
          if (ws > 0) softReach(res, k, ws * ru * gu * (1 - cu));
        }
        rotate64(knee, 0, res.footQ, 4 * k, FWD, 0);
        const r = legs[k]!.solve(res.pel, 0, res.pelQ, 0, res.sole, 3 * k, res.footQ, 4 * k, knee, 0, pose, true, 0.999);
        clamp[3 * k] = r.hipCorrection; clamp[3 * k + 1] = r.kneeCorrection; clamp[3 * k + 2] = r.ankleCorrection; clamp[7 + k] = r.shortfall;
      }
      clamp[6] = clampPoseToLimits(rig, pose);
      out.weight.fill(1);
      const pp = out.pelvisPosition;
      if (pp) { pp[0] = res.pel[0]!; pp[1] = res.pel[1]!; pp[2] = res.pel[2]!; }
      for (let q = 0; q < 4; q++) out.pelvisRotation[q] = res.pelQ[q]!;
      // contacts: the canonical stance windows of the blend (both down while the gait is mostly idle)
      const dl = res.duty[0]!, dr = res.duty[1]!;
      const cl = g < 0.25 || phi < dl, cr = g < 0.25 || ((phi - 0.5 + 1) % 1) < dr;
      out.contact[0] = cl ? 1 : 0; out.contact[1] = cr ? 1 : 0;
      out.rootVelocity[0] = 0; out.rootVelocity[1] = 0; out.rootVelocity[2] = v;
      out.yawRate = w;
      out.phase = phi;
    },
  };
  return src;
}

function copyLayer(a: Layer, out: Layer): void {
  out.pose.set(a.pose); out.pel.set(a.pel); out.pelQ.set(a.pelQ); out.sole.set(a.sole); out.footQ.set(a.footQ); out.duty.set(a.duty);
}
