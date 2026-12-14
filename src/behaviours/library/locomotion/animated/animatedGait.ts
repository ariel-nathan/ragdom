/**
 * Built-in pose source of the animated mode: idle / start / walk / jog / run / turn / stop, through the GaitPoseSource
 * interface (gaitSource.ts), with no animation files. A host replaces it with its own clips by passing any other
 * GaitPoseSource to AnimatedLocomotion.
 *
 * It wraps the procedural walk / jog cycle (proceduralGait.ts) in a small locomotion state machine:
 *  - g ∈ [0, 1] blends a standing pose (g = 0: both feet down, a slow breathing bob) with the gait cycle (g = 1). g rises
 *    over GAIT_IN when a speed above 0.05 m/s or a turn rate above 0.15 rad/s is commanded (start; the gait is reset to
 *    double support just before the right foot lifts, so the first step comes at once) and falls over GAIT_OUT once the
 *    command is gone, the speed has ramped below 0.05 m/s and the clip is in double support (stop).
 *  - The speed follows the command with accel / decel limits (root motion = that speed along the heading), the turn
 *    rate follows it with a turn acceleration limit. At speed ~0 with a turn rate the gait steps in place (turning).
 *  - While g < 0.25 both clip feet report contact (the stance is held; the animated mode keeps planted feet planted).
 *  - pelvisPosition is filled (the procedural gait's pelvis bob and sway; the stand pose's height).
 * Allocation-free per sample.
 */
import type { RigInfo } from '../../../../rig/types.js';
import { createLegIk, footRotation } from '../../../ik/leg.js';
import { slerpInto } from '../../../quat.js';
import { createGaitParams, gaitAt, GAIT_WALK } from '../gait.js';
import { createGaitSample, type GaitPoseSource, type GaitSample } from '../gaitSource.js';
import { createProceduralGait } from '../proceduralGait.js';

export interface AnimatedGaitSource extends GaitPoseSource {
  setCommand(speed: number, turnRate: number): void;
  reset(phase: number, speed: number): void;
  /** Debug view of the last sample: [0] speed (m/s, ramped), [1] turn rate (rad/s), [2] gait blend g, [3] commanded speed. */
  readonly info: Float64Array;
}

export interface AnimatedGaitOptions {
  /** Speed ramp (m/s²) up and down. Defaults 2 and 3. */
  readonly accel?: number;
  readonly decel?: number;
  /** Turn-rate change limit (rad/s²). Default 6. */
  readonly turnAccel?: number;
  /** Arm swing scale of the procedural gait. Default 1. */
  readonly armSwing?: number;
}

/** Blend in / out of the gait (s). */
const GAIT_IN = 0.3, GAIT_OUT = 0.3;
/** Pelvis lowering of the stand pose below the rest pelvis height (m): soft knees. */
const STAND_DROP = 0.012;

export function createAnimatedGait(rig: RigInfo, options: AnimatedGaitOptions = {}): AnimatedGaitSource {
  const accel = options.accel ?? 2, decel = options.decel ?? 3, turnAccel = options.turnAccel ?? 6;
  const gait = createProceduralGait(rig, { armSwing: options.armSwing ?? 1 });
  const gs = createGaitSample(rig);
  const J = rig.jointCount;
  // ---- stand pose (heading frame): the gait's upper body at rest speed, legs by IK to flat feet at the rest stance ----
  const stand = createGaitSample(rig);
  {
    const tmp = createProceduralGait(rig, { armSwing: options.armSwing ?? 1 });
    tmp.setCommand(0, 0);
    tmp.reset(0.02, 0);
    tmp.sample(0, stand);
    const fshape = rig.def.parts[rig.footL]!.shape;
    const hy = fshape.kind === 'box' ? fshape.halfExtents[1] : 0;
    const rp = rig.partRestPosition;
    const soleY = rp[3 * rig.footL + 1]! - hy;
    const px = rp[3 * rig.pelvis]!, pz = rp[3 * rig.pelvis + 2]!;
    const h = rp[3 * rig.pelvis + 1]! - soleY - STAND_DROP;
    const P = Float64Array.of(0, h, 0), Q = Float64Array.of(0, 0, 0, 1);
    const sole = new Float64Array(3), fq = new Float64Array(4), mat = new Float64Array(9);
    const up = Float64Array.of(0, 1, 0), fwd = Float64Array.of(0, 0, 1);
    footRotation(up, 0, fwd, 0, mat, fq, 0);
    for (const [side, fi] of [['l', rig.footL], ['r', rig.footR]] as const) {
      const ik = createLegIk(rig, side);
      sole[0] = rp[3 * fi]! - px; sole[1] = 0; sole[2] = rp[3 * fi + 2]! - pz + 0.02;
      ik.solve(P, 0, Q, 0, sole, 0, fq, 0, fwd, 0, stand.pose);
      stand.weight[ik.hipJoint] = 1; stand.weight[ik.kneeJoint] = 1; stand.weight[ik.ankleJoint] = 1;
    }
    stand.pelvisPosition![0] = 0; stand.pelvisPosition![1] = h; stand.pelvisPosition![2] = 0;
    stand.pelvisRotation[0] = 0; stand.pelvisRotation[1] = 0; stand.pelvisRotation[2] = 0; stand.pelvisRotation[3] = 1;
    stand.contact[0] = 1; stand.contact[1] = 1;
  }
  const gp = createGaitParams();
  // state: [0] speed, [1] turn rate, [2] g, [3] cmd speed, [4] cmd turn, [5] last time (NaN none), [6] bob clock
  const st = Float64Array.of(0, 0, 0, 0, 0, Number.NaN, 0);
  const info = new Float64Array(4);

  const src: AnimatedGaitSource = {
    info,
    setCommand(speed, turnRate) { st[3] = speed > 0 ? speed : 0; st[4] = turnRate; },
    reset(_phase, speed) {
      // speed 0: standing (the animated mode calls reset(0, 0) whenever it (re)enters animation from a standing body)
      st[0] = speed > 0 ? speed : 0; st[1] = 0; st[2] = speed > 0.05 ? 1 : 0; st[5] = Number.NaN;
      if (speed > 0.05) gait.reset(_phase, speed);
    },
    sample(time, out: GaitSample) {
      const last = st[5]!;
      let dt = last === last ? time - last : 0;
      if (!(dt > 0)) dt = 0; else if (dt > 0.1) dt = 0.1;
      st[5] = time;
      const vT = st[3]!, wT = st[4]!;
      const want = vT > 0.05 || Math.abs(wT) > 0.15;
      let v = st[0]!, w = st[1]!, g = st[2]!;
      if (want && g === 0) {
        // start: double support just before the right foot lifts (its lift-off is at phase duty − 0.5)
        gaitAt(GAIT_WALK, v, gp);
        const duty = gp.contactTime / (2 * gp.stepTime);
        gait.reset(Math.max(0, duty - 0.5 - 0.02), v);
      }
      if (want) g = Math.min(1, g + dt / GAIT_IN);
      else if (g > 0 && v < 0.05 && (g < 1 || (gs.contact[0]! > 0.5 && gs.contact[1]! > 0.5))) g = Math.max(0, g - dt / GAIT_OUT);
      const vt = want ? vT : 0;
      v += Math.max(-decel * dt, Math.min(accel * dt, vt - v));
      if (v < 0) v = 0;
      const wt = want ? wT * g : 0;
      w += Math.max(-turnAccel * dt, Math.min(turnAccel * dt, wt - w));
      st[0] = v; st[1] = w; st[2] = g;
      info[0] = v; info[1] = w; info[2] = g; info[3] = vT;
      st[6] = st[6]! + dt;
      const bob = 0.003 * Math.sin(2 * Math.PI * 0.25 * st[6]!);
      const pp = out.pelvisPosition;
      if (g <= 0) {
        // idle: the stand pose
        out.pose.set(stand.pose);
        out.weight.set(stand.weight);
        if (pp) { pp[0] = 0; pp[1] = stand.pelvisPosition![1]! + bob; pp[2] = 0; }
        for (let k = 0; k < 4; k++) out.pelvisRotation[k] = stand.pelvisRotation[k]!;
        out.contact[0] = 1; out.contact[1] = 1;
        out.rootVelocity[0] = 0; out.rootVelocity[1] = 0; out.rootVelocity[2] = 0;
        out.yawRate = 0;
        out.phase = 0;
        return;
      }
      gait.setCommand(v, w);
      gait.sample(time, gs);
      const ft = gait.feet;
      if (g >= 1) {
        out.pose.set(gs.pose);
        out.weight.set(gs.weight);
        if (pp) { pp[0] = ft[6]!; pp[1] = ft[7]!; pp[2] = ft[8]!; }
        for (let k = 0; k < 4; k++) out.pelvisRotation[k] = gs.pelvisRotation[k]!;
        out.contact[0] = gs.contact[0]!; out.contact[1] = gs.contact[1]!;
      } else {
        const u = g * g * (3 - 2 * g);
        for (let j = 0; j < J; j++) {
          slerpInto(out.pose, 4 * j, stand.pose, 4 * j, gs.pose, 4 * j, u);
          out.weight[j] = Math.max(stand.weight[j]!, gs.weight[j]!);
        }
        if (pp) {
          pp[0] = u * ft[6]!; pp[1] = (1 - u) * (stand.pelvisPosition![1]! + bob) + u * ft[7]!; pp[2] = u * ft[8]!;
        }
        slerpInto(out.pelvisRotation, 0, stand.pelvisRotation, 0, gs.pelvisRotation, 0, u);
        out.contact[0] = g >= 0.25 ? gs.contact[0]! : 1;
        out.contact[1] = g >= 0.25 ? gs.contact[1]! : 1;
      }
      out.rootVelocity[0] = 0; out.rootVelocity[1] = 0; out.rootVelocity[2] = v;
      out.yawRate = w;
      out.phase = gs.phase;
    },
  };
  return src;
}
