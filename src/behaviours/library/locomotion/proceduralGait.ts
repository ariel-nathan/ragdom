/**
 * Procedural walk / jog cycle: the built-in GaitPoseSource (gaitSource.ts). No animation files: every pose is
 * generated from a handful of gait parameters that are continuous functions of the commanded speed (gait.ts, the same
 * model the physical walker uses, so the two agree at the hand-over speed).
 *
 * Construction (heading frame: x left, y up, z forward; ground at y = 0 under the root):
 *  - Phase φ ∈ [0, 1) over a stride, advancing at cadence / 2; left touchdown at φ = 0, right at 0.5. Each foot is
 *    down for the duty fraction d of the stride. Walk and run parameters are blended over 1.9–2.3 m/s
 *    (u = smoothstep), so double support shrinks to zero and a flight phase appears without a jump in any parameter.
 *  - Stance foot: planted (it moves back at −v in the heading frame), from FOOT_AHEAD·v·t_c ahead of the root at
 *    touchdown to (1 − FOOT_AHEAD)·v·t_c behind at lift-off; heel strike with the toe up (pivot on the heel), heel rise
 *    late in stance (pivot on the toe) up to the toe-off pitch.
 *  - Swing foot: minimum-jerk from lift-off to the next landing point, a clearance arc that peaks early, the foot
 *    pitch going from toe-off to heel-strike.
 *  - Pelvis: mean height = standing height − gait pelvis drop; vertical bob at twice the stride rate, highest at
 *    mid-stance walking (vaulting) and lowest at mid-stance running (bouncing); lateral sway toward the stance foot;
 *    pelvis yaw toward the forward leg; forward lean from the gait model; a bank into turns (atan(v·ω/g)).
 *  - Legs: analytic leg IK (ik/leg.ts) from the pelvis to the feet. Upper body: arms swing against the legs (the
 *    opposite arm forward), elbows bending more with speed, a little thoracic counter-rotation, the head kept level.
 * Allocation-free per sample.
 */
import type { RigInfo } from '../../../rig/types.js';
import { GRAVITY } from '../../../core/types.js';
import { createLegIk, footRotation, type LegIk } from '../../ik/leg.js';
import { writeJointDofs } from '../../anatomy.js';
import { createGaitParams, gaitAt, GAIT_RUN, GAIT_WALK } from './gait.js';
import type { GaitPoseSource, GaitSample } from './gaitSource.js';

/** Fraction of the stance travel that lies ahead of the root at touchdown. */
const FOOT_AHEAD = 0.45;
/** Walk → run parameter blend band (m/s). */
const BLEND_LO = 1.9, BLEND_HI = 2.3;

export interface ProceduralGait extends GaitPoseSource {
  setCommand(speed: number, turnRate: number): void;
  reset(phase: number, speed: number): void;
  /** Debug / test view of the last sample: stride period (s), duty, walk→run blend, mean pelvis height (m). */
  readonly info: Float64Array;
  /** Last sample's sole centres in the heading frame (left xyz, right xyz), pelvis position (xyz). */
  readonly feet: Float64Array;
}

export interface ProceduralGaitOptions {
  /** Arm swing scale (default 1). */
  readonly armSwing?: number;
}

function smooth01(x: number): number { const t = x < 0 ? 0 : x > 1 ? 1 : x; return t * t * (3 - 2 * t); }
function minJerk(x: number): number { const t = x < 0 ? 0 : x > 1 ? 1 : x; return t * t * t * (10 + t * (-15 + 6 * t)); }
function frac(x: number): number { return x - Math.floor(x); }

export function createProceduralGait(rig: RigInfo, options: ProceduralGaitOptions = {}): ProceduralGait {
  const ik: readonly LegIk[] = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
  const pelvis = rig.pelvis;
  const fshape = rig.def.parts[rig.footL]!.shape;
  const footHZ = fshape.kind === 'box' ? fshape.halfExtents[2] : 0.13;
  const restSoleY = rig.partRestPosition[3 * rig.footL + 1]! - (fshape.kind === 'box' ? fshape.halfExtents[1] : 0);
  const standPelvisH = rig.partRestPosition[3 * pelvis + 1]! - restSoleY;
  const shL = rig.jointIndex('shoulder_l'), shR = rig.jointIndex('shoulder_r');
  const elL = rig.jointIndex('elbow_l'), elR = rig.jointIndex('elbow_r');
  const clL = rig.jointIndex('clavicle_l'), clR = rig.jointIndex('clavicle_r');
  const wrL = rig.jointIndex('wrist_l'), wrR = rig.jointIndex('wrist_r');
  const lumbar = rig.jointIndex('lumbar'), thoracic = rig.jointIndex('thoracic');
  const neck = rig.jointIndex('neck'), head = rig.jointIndex('head');
  const armSwing = options.armSwing ?? 1;
  const gw = createGaitParams(), gr = createGaitParams();
  // state: [0] phase, [1] last time (NaN = none), [2] speed, [3] turn rate
  const st = Float64Array.of(0, Number.NaN, 0, 0);
  const info = new Float64Array(4);
  const feet = new Float64Array(9);
  const P = new Float64Array(3), Q = Float64Array.of(0, 0, 0, 1);
  const sole = new Float64Array(3), nrm = new Float64Array(3), fwd = new Float64Array(3), mat = new Float64Array(9), fq = new Float64Array(4);
  const knee = Float64Array.of(0, 0, 1);
  const d3 = new Float64Array(3), d1 = new Float64Array(1);

  /** Sole centre and pitch of foot k (0 left) at stride phase φ into sole / returns pitch (+ = heel up). */
  function foot(k: number, phi: number, v: number, T: number, d: number, W: number, swingH: number, toeOff: number, heelStrike: number): number {
    const psi = frac(phi - 0.5 * k);
    const tc = d * T;
    const zA = FOOT_AHEAD * v * tc, zB = -(1 - FOOT_AHEAD) * v * tc;
    let zc: number, yc: number, p: number;
    if (psi < d) {
      const u = psi / d;
      zc = zA + (zB - zA) * u; yc = 0;
      // heel strike (toe up) over the first 12 % of stance, heel rise over the last 40 %
      p = -heelStrike * (1 - smooth01(u / 0.12)) + toeOff * smooth01((u - 0.6) / 0.4);
    } else {
      const s = (psi - d) / (1 - d);
      zc = zB + (zA - zB) * minJerk((s - 0.05) / 0.85);
      yc = swingH * Math.sin(Math.PI * s) * (1 - 0.3 * s);
      p = toeOff + (-heelStrike - toeOff) * smooth01(s / 0.75);
    }
    // pitch about the toe (heel up) or the heel (toe up)
    const H = footHZ;
    if (p > 0) { zc += H * (1 - Math.cos(p)); yc += H * Math.sin(p); } else if (p < 0) { zc -= H * (1 - Math.cos(p)); yc += H * Math.sin(-p); }
    sole[0] = (k === 0 ? 0.5 : -0.5) * W; sole[1] = yc; sole[2] = zc;
    return p;
  }

  /** q = yaw(a)·pitch(b)·roll(c) (about +Y, +X, +Z) into Q. */
  function pelvisRot(a: number, b: number, c: number): void {
    const sa = Math.sin(0.5 * a), ca = Math.cos(0.5 * a), sb = Math.sin(0.5 * b), cb = Math.cos(0.5 * b), sc = Math.sin(0.5 * c), cc = Math.cos(0.5 * c);
    // yaw·pitch
    const x1 = ca * sb, y1 = sa * cb, z1 = -sa * sb, w1 = ca * cb;
    // ·roll (about z)
    Q[0] = x1 * cc + y1 * sc; Q[1] = y1 * cc - x1 * sc; Q[2] = z1 * cc + w1 * sc; Q[3] = w1 * cc - z1 * sc;
  }

  const src: ProceduralGait = {
    info, feet,
    setCommand(speed, turnRate) { st[2] = speed > 0 ? speed : 0; st[3] = turnRate; },
    reset(phase, speed) { st[0] = frac(phase); st[1] = Number.NaN; st[2] = speed > 0 ? speed : 0; },
    sample(time, out: GaitSample) {
      const last = st[1]!;
      let dt = last === last ? time - last : 0;
      if (!(dt > 0)) dt = 0; else if (dt > 0.1) dt = 0.1;
      st[1] = time;
      const v = st[2]!, w = st[3]!;
      gaitAt(GAIT_WALK, v, gw);
      gaitAt(GAIT_RUN, v, gr);
      const u = smooth01((v - BLEND_LO) / (BLEND_HI - BLEND_LO));
      const cad = gw.cadence + (gr.cadence - gw.cadence) * u;
      const dW = gw.contactTime / (2 * gw.stepTime), dR = gr.contactTime / (2 * gr.stepTime);
      const d = dW + (dR - dW) * u;
      const T = 2 / cad;
      const W = gw.stepWidth + (gr.stepWidth - gw.stepWidth) * u;
      const swingH = gw.swingHeight + (gr.swingHeight - gw.swingHeight) * u;
      const drop = gw.pelvisDrop + (gr.pelvisDrop - gw.pelvisDrop) * u;
      const lean = gw.lean + (gr.lean - gw.lean) * u;
      const toeOff = 0.35 * smooth01((v - 0.6) / 1.2) + 0.15 * u;
      const heelStrike = 0.15 * smooth01((v - 0.5) / 1.0) * (1 - 0.7 * u);
      st[0] = frac(st[0]! + dt / T);
      const phi = st[0]!;
      const h0 = standPelvisH - drop;
      info[0] = T; info[1] = d; info[2] = u; info[3] = h0;
      // pelvis
      const sv = Math.min(1, v / 1.4);
      const A = (1 - u) * 0.025 * (0.6 + 0.4 * sv) + u * 0.012;
      const B = (1 - u) * 0.018 * sv - u * 0.03;
      const c4 = Math.cos(4 * Math.PI * (phi - 0.5 * d));
      P[0] = A * Math.cos(2 * Math.PI * (phi - 0.5 * d)); P[1] = h0 + B * c4; P[2] = 0;
      const yaw = -(0.06 + 0.04 * u) * sv * Math.cos(2 * Math.PI * phi);
      const bank = -Math.atan(v * w / GRAVITY);
      pelvisRot(yaw, lean, bank);
      feet[6] = P[0]!; feet[7] = P[1]!; feet[8] = P[2]!;
      // legs
      const pose = out.pose;
      for (let k = 0; k < 2; k++) {
        const p = foot(k, phi, v, T, d, W, swingH, toeOff, heelStrike);
        const sp = Math.sin(p), cp = Math.cos(p);
        nrm[0] = 0; nrm[1] = cp; nrm[2] = sp;
        fwd[0] = 0; fwd[1] = -sp; fwd[2] = cp;
        footRotation(nrm, 0, fwd, 0, mat, fq, 0);
        feet[3 * k] = sole[0]!; feet[3 * k + 1] = sole[1]!; feet[3 * k + 2] = sole[2]!;
        ik[k]!.solve(P, 0, Q, 0, sole, 0, fq, 0, knee, 0, pose);
        out.weight[ik[k]!.hipJoint] = 1; out.weight[ik[k]!.kneeJoint] = 1; out.weight[ik[k]!.ankleJoint] = 1;
        out.contact[k] = frac(phi - 0.5 * k) < d ? 1 : 0;
      }
      // upper body: the arm opposite the forward leg swings forward
      const split = feet[5]! - feet[2]!;
      const amp = armSwing * (0.75 + 0.15 * u);
      const a = Math.max(-0.6, Math.min(0.6, amp * split));
      const elbow = 0.3 + (1 - u) * 0.15 * Math.min(v, 2) + u * 1.1;
      d3[0] = 0.07 + a; d3[1] = 0.14; d3[2] = 0; writeJointDofs(rig, pose, shL, d3);
      d3[0] = 0.07 - a; writeJointDofs(rig, pose, shR, d3);
      d1[0] = elbow + Math.max(0, a) * 0.5; writeJointDofs(rig, pose, elL, d1);
      d1[0] = elbow + Math.max(0, -a) * 0.5; writeJointDofs(rig, pose, elR, d1);
      d3[0] = -0.03; d3[1] = 0; d3[2] = 0; writeJointDofs(rig, pose, clL, d3); writeJointDofs(rig, pose, clR, d3);
      d3[0] = 0.09; writeJointDofs(rig, pose, wrL, d3); writeJointDofs(rig, pose, wrR, d3);
      const tw = Math.max(-0.12, Math.min(0.12, -0.12 * split)) - 0.5 * yaw;
      d3[0] = 0.25 * lean; d3[1] = 0.25 * bank; d3[2] = 0.5 * tw; writeJointDofs(rig, pose, lumbar, d3);
      d3[0] = 0.15 * lean; d3[1] = 0.25 * bank; d3[2] = 0.5 * tw; writeJointDofs(rig, pose, thoracic, d3);
      d3[0] = -0.6 * lean; d3[1] = -0.5 * bank; d3[2] = -0.4 * tw; writeJointDofs(rig, pose, neck, d3);
      d3[0] = -0.4 * lean; d3[1] = -0.3 * bank; d3[2] = -0.3 * tw; writeJointDofs(rig, pose, head, d3);
      const wt = out.weight;
      wt[shL] = 1; wt[shR] = 1; wt[elL] = 1; wt[elR] = 1; wt[clL] = 1; wt[clR] = 1; wt[wrL] = 1; wt[wrR] = 1;
      wt[lumbar] = 1; wt[thoracic] = 1; wt[neck] = 1; wt[head] = 1;
      out.rootVelocity[0] = 0; out.rootVelocity[1] = 0; out.rootVelocity[2] = v;
      out.yawRate = w;
      out.pelvisRotation[0] = Q[0]!; out.pelvisRotation[1] = Q[1]!; out.pelvisRotation[2] = Q[2]!; out.pelvisRotation[3] = Q[3]!;
      out.phase = phi;
    },
  };
  return src;
}
