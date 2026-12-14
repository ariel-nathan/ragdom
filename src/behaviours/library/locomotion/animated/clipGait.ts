/**
 * Clip-based pose source of the animated mode (GaitPoseSource, gaitSource.ts): baked animation clips (default: the
 * Quaternius UAL1 pack, clips/ual1.ts) instead of the procedural stand-in (animatedGait.ts). Same interface, so
 * `new AnimatedLocomotion(world, ch, { source: createClipGait(rig) })` takes it with no other change.
 *
 *  - Idle (speed 0): the idle clip's upper body (trunk, neck, head, arms) on a neutral stance (feet under the hips, flat;
 *    the idle clip's own stance is a turned contrapposto that does not fit feet planted wherever the walk stopped), pelvis
 *    pitch / roll from the clip, its yaw removed.
 *  - Locomotion: walk / jog / sprint loops on one CANONICAL phase (0 = left touchdown, 0.5 = right touchdown; each clip's
 *    own phase is warped so its touchdowns land there), blended by commanded speed. The cycle frequency f(v) follows a
 *    cadence curve through the clips' natural frequencies; each clip's STRIDE is scaled about its mean foot position so
 *    that, played at f(v), its stance feet move back at exactly the commanded speed (s_c = v / (L_c f), L_c = the clip's
 *    cycle length): blended feet then stay planted under root motion v by construction. Below the walk's natural speed
 *    the cadence drops to 0.55 x at v = 0 and the stride to 0 (stepping in place, used for turning on the spot). The
 *    pelvis bounce is scaled with the stride when the stride is shortened. Legs are re-solved by IK (ik/leg.ts) to the
 *    scaled soles every sample.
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
import { rotate64, slerp32, slerp64 } from './qtyped.js';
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
  /** Walk -> jog blend speed range (m/s). Default [1.8, 2.6]. */
  readonly walkJog?: readonly [number, number];
}

export const UAL1_NAMES: ClipGaitNames = {
  idle: 'Idle_Loop', walk: 'Walk_Loop', jog: 'Jog_Fwd_Loop', sprint: 'Sprint_Loop', crouchIdle: 'Crouch_Idle_Loop', crouchWalk: 'Crouch_Fwd_Loop',
};

/** Standing pelvis height below the straight-legged rest height (m). */
const IDLE_DROP = 0.012;
const GAIT_IN = 0.3, GAIT_OUT = 0.3, CROUCH_T = 0.4;
/** Cadence at standstill (fraction of the walk's natural frequency) and the longest stride scale used. */
const CADENCE_MIN = 0.7, STRIDE_MAX = 1.6;
/** Walk cadence at its natural speed and at the start of the walk -> jog blend, as multiples of its natural frequency
 *  (the UAL1 walk steps slowly and long for sinew's legs: 1.5 steps/s at 1 m/s). */
const WALK_CADENCE = 1.12, WALK_CADENCE_FAST = 1.45;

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
    const T = clipDuration(clip);
    this.f0 = 1 / T;
    this.v0 = clip.speed;
    this.L = clip.speed * T;
    const ev = clip.events ?? { lOff: 0.6, rOn: 0.5, rOff: 0.1 };
    this.rOn = ev.rOn > 0.05 && ev.rOn < 0.95 ? ev.rOn : 0.5;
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
  /** Sample at canonical phase phi with stride scale s (and bounce scale b) into a layer. */
  sample(phi: number, s: number, b: number, fr: ClipFrame, out: Layer): void {
    let p = this.clipPhase(phi);
    p -= Math.floor(p);
    this.smp.samplePhase(p, fr);
    out.pose.set(fr.pose);
    out.pel[0] = fr.pelvisPos[0]!; out.pel[1] = this.yc + b * (fr.pelvisPos[1]! - this.yc); out.pel[2] = fr.pelvisPos[2]!;
    for (let c = 0; c < 4; c++) out.pelQ[c] = fr.pelvisRot[c]!;
    const F = this.F, f = p * F;
    let i0 = Math.floor(f);
    if (i0 >= F) i0 = F - 1;
    const u = f - i0, i1 = (i0 + 1) % F;
    for (let c = 0; c < 6; c++) out.sole[c] = this.sole[6 * i0 + c]! + u * (this.sole[6 * i1 + c]! - this.sole[6 * i0 + c]!);
    out.sole[2] = this.zc + s * (out.sole[2]! - this.zc);
    out.sole[5] = this.zc + s * (out.sole[5]! - this.zc);
    slerp64(out.footQ, 0, this.footQ, 8 * i0, this.footQ, 8 * i1, u);
    slerp64(out.footQ, 4, this.footQ, 8 * i0 + 4, this.footQ, 8 * i1 + 4, u);
    out.duty[0] = this.dutyL; out.duty[1] = this.dutyR;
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
  const [vA, vB] = options.walkJog ?? [1.6, 2.2];
  // cadence knots (speed m/s, cycle frequency Hz)
  const fw = walk.f0, fj = jog.f0, fs = sprint.f0, vw = walk.v0, vj = jog.v0, vs = sprint.v0;
  const fA = fw * WALK_CADENCE_FAST, fB = Math.max(fA * 1.01, fj * 1.03);
  const knotV = Float64Array.of(0, vw, vA, vB, Math.max(vB + 0.1, vj), Math.max(vB + 0.2, vs));
  const knotF = Float64Array.of(CADENCE_MIN * fw, WALK_CADENCE * fw, fA, fB, fj, fs);
  const cadence = (v: number): number => {
    if (v <= 0) return knotF[0]!;
    for (let i = 1; i < knotV.length; i++) if (v <= knotV[i]!) { const u = (v - knotV[i - 1]!) / (knotV[i]! - knotV[i - 1]!); return knotF[i - 1]! + u * (knotF[i]! - knotF[i - 1]!); }
    return knotF[knotF.length - 1]! * Math.min(1.2, v / knotV[knotV.length - 1]!);
  };
  const legs: LegIk[] = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
  const la = new Layer(J), lb = new Layer(J), lup = new Layer(J), lcr = new Layer(J), lidle = new Layer(J), lgait = new Layer(J), lout = new Layer(J);
  const knee = new Float64Array(3), FWD = Float64Array.of(0, 0, 1);
  // state: [0] speed, [1] turn, [2] g, [3] cmd speed, [4] cmd turn, [5] last time (NaN none), [6] canonical phase,
  //        [7] idle clock, [8] crouch blend, [9] crouch wanted
  const st = Float64Array.of(0, 0, 0, 0, 0, Number.NaN, 0, 0, 0, 0);
  const info = new Float64Array(8);
  const naturalSpeeds = Float64Array.of(vw, vj, vs);

  /** Upright locomotion layer at speed v, frequency f, canonical phase phi. */
  const upright = (v: number, f: number, phi: number, out: Layer): void => {
    const sOf = (c: LocoClip): number => Math.min(STRIDE_MAX, v / (c.L * f));
    const bOf = (s: number): number => (s < 1 ? s : 1);
    let w: number;
    if (v <= vA) { const s = sOf(walk); walk.sample(phi, s, bOf(s), fr, out); w = 0; info[5] = s; }
    else if (v < vB) {
      const u = (v - vA) / (vB - vA); w = u * u * (3 - 2 * u);
      const s1 = sOf(walk), s2 = sOf(jog);
      walk.sample(phi, s1, bOf(s1), fr, la); jog.sample(phi, s2, bOf(s2), fr, lb);
      blendLayers(la, lb, w, out); info[5] = s1;
    } else if (v <= vj) { const s = sOf(jog); jog.sample(phi, s, bOf(s), fr, out); w = 1; info[5] = s; }
    else if (v < vs) {
      w = (v - vj) / (vs - vj);
      const s1 = sOf(jog), s2 = sOf(sprint);
      jog.sample(phi, s1, bOf(s1), fr, la); sprint.sample(phi, s2, bOf(s2), fr, lb);
      blendLayers(la, lb, w, out); w += 1; info[5] = s1;
    } else { const s = sOf(sprint); sprint.sample(phi, s, bOf(s), fr, out); w = 2; info[5] = s; }
    info[4] = w;
  };

  const src: ClipGaitSource = {
    info, naturalSpeeds,
    setCommand(speed, turnRate) { st[3] = speed > 0 ? speed : 0; st[4] = turnRate; },
    setCrouch(on) { st[9] = on && cWalk && cIdle ? 1 : 0; },
    reset(phase, speed) {
      st[0] = speed > 0 ? speed : 0; st[1] = 0; st[2] = speed > 0.05 ? 1 : 0; st[5] = Number.NaN;
      st[6] = phase - Math.floor(phase);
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
      const fUp = cadence(v);
      const fCr = cWalk ? cWalk.f0 * (v < cWalk.v0 ? CADENCE_MIN + (1 - CADENCE_MIN) * (v / cWalk.v0) : Math.min(1.3, v / cWalk.v0)) : fUp;
      const f = fUp + cu * (fCr - fUp);
      if (g > 0) { phi += dt * f; phi -= Math.floor(phi); }
      st[0] = v; st[1] = w; st[2] = g; st[6] = phi;
      st[7] = st[7]! + dt;
      info[0] = v; info[1] = w; info[2] = g; info[3] = vT; info[6] = f; info[7] = c;
      // ---- layers ----
      if (cu < 1) {
        if (g < 1) idle.sample(st[7]!, fr, lidle);
        if (g > 0) upright(v, f, phi, lgait);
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
        rotate64(knee, 0, res.footQ, 4 * k, FWD, 0);
        legs[k]!.solve(res.pel, 0, res.pelQ, 0, res.sole, 3 * k, res.footQ, 4 * k, knee, 0, pose, true, 0.999);
      }
      clampPoseToLimits(rig, pose);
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
