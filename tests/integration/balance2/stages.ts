/**
 * Stage runners for bodyBalanceB (bottom-up verification):
 *   S1 swing tracking with the pelvis pinned, S2 single-leg stance (lift a foot and hold),
 *   S3 voluntary steps. One world per call; metrics only (no judge).
 */
import { FIXED_DT, STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import type { BehaviourDef } from '../../../src/behaviours/types.js';
import { createLegIk } from '../../../src/behaviours/ik/leg.js';
import { bodyBalanceB, MODE_STAND, MODE_SWING, type BalanceBController } from '../../../src/behaviours/library/balance2/index.js';

export interface Setup { world: World; ch: Character; ctrl: BalanceBController }

export async function setupStanding(seed = 1, params: Record<string, number | boolean> = {}): Promise<Setup> {
  const world = await createWorld({ seed });
  world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [30, 0.5, 30] }, position: [0, -0.5, 0], friction: 0.9 });
  const ch = world.spawnCharacter({ position: [0, 0, 0] });
  let ctrl: BalanceBController | null = null;
  const def = { ...bodyBalanceB, create(p: never, rig: never) { ctrl = bodyBalanceB.create(p, rig) as BalanceBController; return ctrl; } } as unknown as BehaviourDef<object>;
  ch.behaviours.start(def, params);
  world.step();
  return { world, ch, ctrl: ctrl! };
}

export interface SwingResult {
  rmsError: number;
  maxError: number;
  /** Landing position error (m) and landing time relative to the plan (s, + = late). */
  landError: number;
  timeError: number;
  peakClearance: number;
  airTime: number;
  landed: boolean;
  supportSlide: number;
  pelvisDrop: number;
  stanceTiltMax: number;
  endBalanced: boolean;
  stanceWidth: number;
  stanceFore: number;
  steps: number;
}

/**
 * One requested step: foot k to (x, z) with duration T and height H. Pinned: pelvis held kinematically.
 * Measures the sole tracking error against the controller's (un-led) swing reference.
 */
export async function runStep(o: { foot: number; dx: number; dz: number; T: number; H: number; pinned?: boolean; hold?: number; seed?: number; settle?: number; trace?: boolean; air?: boolean }): Promise<SwingResult> {
  const { world, ch, ctrl } = await setupStanding(o.seed ?? 1, process.env.B2PARAMS ? JSON.parse(process.env.B2PARAMS) : {});
  try {
    const steps = (t: number): void => { for (let i = 0; i < Math.round(t / FIXED_DT); i++) world.step(); };
    if (o.trace && process.env.B2SETTLE) {
      for (let i = 0; i < 60; i++) { world.step(); if (i % 6 === 0) { const sn = ch.sensors; const stt = new Float32Array(ch.rig.partCount * STATE_STRIDE); world.backend.readStates(ch.bodies, stt); console.log(`settle ${i} pelvisY ${stt[ch.rig.pelvis * STATE_STRIDE + 1]!.toFixed(3)} cmd ${ctrl.debug.pelvisCmd[1]!.toFixed(3)} comY ${sn.com[1]!.toFixed(3)} tilt ${(sn.tilt * 57.3).toFixed(1)} upr ${sn.uprightness.toFixed(3)} loadL ${sn.footL.load.toFixed(2)} ff ${ctrl.debug.ffTorque.toFixed(0)}`); } }
    }
    steps(o.settle ?? 1.0);
    if (o.pinned) ch.setPinned('pelvis', true);
    steps(0.1);
    const s = ch.sensors;
    const f = o.foot === 0 ? s.footL : s.footR;
    const g = o.foot === 0 ? s.footR : s.footL;
    const x = f.position[0]! + o.dx, z = f.position[2]! + o.dz;
    const sup0 = [g.position[0]!, g.position[2]!];
    const st = new Float32Array(ch.rig.partCount * STATE_STRIDE);
    world.backend.readStates(ch.bodies, st);
    const pelvisY0 = st[ch.rig.pelvis * STATE_STRIDE + 1]!;
    // air target (pinned pelvis): the highest of the start height and the height the leg reaches with 5 % to spare
    let y = f.position[1]!;
    if (o.air) {
      const ik = createLegIk(ch.rig, o.foot === 0 ? 'l' : 'r');
      const rig = ch.rig;
      const hipY = pelvisY0 - (rig.partRestPosition[3 * rig.pelvis + 1]! - rig.partRestPosition[3 * rig.partIndex(o.foot === 0 ? 'thigh_l' : 'thigh_r') + 1]! - ik.thighLength / 2);
      const hipX = st[ch.rig.pelvis * STATE_STRIDE]! + ik.hipOffset[0]!, hipZ = st[ch.rig.pelvis * STATE_STRIDE + 2]!;
      const ax = x, az = z - ik.soleOffset[2]!;
      const dh = Math.hypot(ax - hipX, az - hipZ);
      const reach = 0.95 * (ik.thighLength + ik.shinLength);
      y = Math.max(y, hipY - Math.sqrt(Math.max(0, reach * reach - dh * dh)) + ik.soleOffset[1]!);
    }
    const okReq = ctrl.requestStep({ foot: o.foot, x, z, duration: o.T, height: o.H, hold: o.hold ?? 0, noShift: !!o.pinned, air: !!o.air, y });
    if (!okReq) throw new Error('step request refused');
    let sum2 = 0, n = 0, maxE = 0, peak = 0, air = 0, slide = 0, drop = 0, tiltMax = 0;
    let liftT = -1, landT = -1, landPos = [NaN, NaN], arriveT = -1;
    let t = 0;
    let swungAt = -1, supLifted = false;
    const total = o.T + (o.hold ?? 0);
    for (let i = 0; i < Math.round((total + (o.air ? 2.0 : 3.5)) / FIXED_DT); i++) {
      world.step();
      t += FIXED_DT;
      const d = ctrl.debug;
      const fs = o.foot === 0 ? s.footL : s.footR;
      const gs = o.foot === 0 ? s.footR : s.footL;
      if (o.trace && process.env.B2JT && i % 3 === 0 && ch.readJointTorques) {
        const jt = new Float32Array(ch.rig.jointCount * 4); ch.readJointTorques(jt);
        const q = (v: number): string => v.toFixed(0).padStart(4);
        let line = `${t.toFixed(3)} m${d.mode}`;
        for (const nm of ['hip_l', 'knee_l', 'ankle_l', 'hip_r', 'knee_r', 'ankle_r', 'lumbar']) {
          const j = ch.rig.jointIndex(nm);
          // drive torque (total) minus nothing; FF torque on the child
          line += ` ${nm} D ${q(jt[4 * j]!)},${q(jt[4 * j + 2]!)}${jt[4 * j + 3]! > 0.5 ? '*' : ' '} F ${q(d.ffJoint[3 * j]!)},${q(d.ffJoint[3 * j + 2]!)}`;
        }
        console.log(line);
      }
      if (o.trace && process.env.B2STATE && i % Number(process.env.B2EVERY ?? 3) === 0) {
        const q = (v: number): string => v.toFixed(3);
        console.log(`${q(t)} m${d.mode} ph${q(d.swingPhase)} vL ${q(Math.hypot(s.footL.velocity[0]!, s.footL.velocity[2]!))} vR ${q(Math.hypot(s.footR.velocity[0]!, s.footR.velocity[2]!))} tL${s.footL.touching ? 1 : 0}${s.footL.contactCount} tR${s.footR.touching ? 1 : 0}${s.footR.contactCount} com ${q(s.com[0]!)},${q(s.com[1]!)},${q(s.com[2]!)} xi ${q(d.xi[0]!)},${q(d.xi[1]!)} cop ${q(d.copDes[0]!)},${q(d.copDes[1]!)} L ${q(s.footL.position[0]!)},${q(s.footL.position[1]!)},${q(s.footL.position[2]!)} ${s.footL.contact ? 'C' : '-'}${q(s.footL.load)} t${q(s.footL.tilt)} R ${q(s.footR.position[0]!)},${q(s.footR.position[1]!)},${q(s.footR.position[2]!)} ${s.footR.contact ? 'C' : '-'}${q(s.footR.load)} t${q(s.footR.tilt)} est ${q(d.copEst[0]!)},${q(d.copEst[1]!)} I ${q(d.copI[0]!)},${q(d.copI[1]!)} pc ${q(d.pelvisCmd[1]!)} tilt ${(s.tilt * 57.3).toFixed(1)} ff ${d.ffTorque.toFixed(0)} cl ${d.ffClamp.toFixed(2)}`);
      }
      if (d.mode === MODE_SWING && d.swingSide === o.foot) {
        if (swungAt < 0) swungAt = t;
        const ex = fs.position[0]! - d.swingRef[0]!, ey = fs.position[1]! - d.swingRef[1]!, ez = fs.position[2]! - d.swingRef[2]!;
        const e = Math.hypot(ex, ey, ez);
        if (d.swingPhase <= 1) { sum2 += e * e; n++; maxE = Math.max(maxE, e); }
        if (o.air && arriveT < 0 && Math.hypot(fs.position[0]! - x, fs.position[1]! - y, fs.position[2]! - z) < 0.02) { arriveT = t; landPos = [fs.position[0]!, fs.position[2]!]; }
        if (o.trace && i % 2 === 0) console.log(`${t.toFixed(3)} ph ${d.swingPhase.toFixed(2)} sole ${fs.position[0]!.toFixed(3)},${fs.position[1]!.toFixed(3)},${fs.position[2]!.toFixed(3)} ref ${d.swingRef[0]!.toFixed(3)},${d.swingRef[1]!.toFixed(3)},${d.swingRef[2]!.toFixed(3)} c${fs.contact ? 1 : 0}${fs.touching ? 1 : 0} e ${(e * 100).toFixed(1)}cm tilt ${fs.tilt.toFixed(2)} cl ${fs.clearance.toFixed(3)} corners(TL,TR,HR,HL) ${Array.from(fs.cornerClearance ?? []).map((c) => c.toFixed(3)).join(',')}`);
      }
      peak = Math.max(peak, swungAt >= 0 && landT < 0 ? fs.clearance : 0);
      // air time of the commanded step only (from its swing start to its landing), not of later closing steps
      if (!fs.contact && swungAt >= 0 && (o.air ? arriveT < 0 : landT < 0)) { air += FIXED_DT; if (liftT < 0) liftT = t; }
      if (!o.air && swungAt >= 0 && landT < 0 && d.mode === MODE_STAND) { landT = t; landPos = [fs.position[0]!, fs.position[2]!]; }
      if (!gs.contact) supLifted = true;
      if (!supLifted) slide = Math.max(slide, Math.hypot(gs.position[0]! - sup0[0]!, gs.position[2]! - sup0[1]!));
      world.backend.readStates(ch.bodies, st);
      drop = Math.max(drop, pelvisY0 - st[ch.rig.pelvis * STATE_STRIDE + 1]!);
      tiltMax = Math.max(tiltMax, gs.tilt);
    }
    if (o.air) landT = arriveT;
    const landError = Number.isFinite(landPos[0]!) ? Math.hypot(landPos[0]! - x, landPos[1]! - z) : NaN;
    return {
      rmsError: n ? Math.sqrt(sum2 / n) : NaN, maxError: maxE,
      landError, timeError: landT >= 0 && swungAt >= 0 ? (landT - swungAt) - total : NaN,
      peakClearance: peak, airTime: air, landed: landT >= 0, supportSlide: slide, pelvisDrop: drop, stanceTiltMax: tiltMax,
      endBalanced: ctrl.debug.mode === MODE_STAND && s.uprightness > 0.95 && Math.hypot(s.comVel[0]!, s.comVel[2]!) < 0.1,
      stanceWidth: Math.abs(s.footL.position[0]! - s.footR.position[0]!), stanceFore: Math.abs(s.footL.position[2]! - s.footR.position[2]!),
      steps: ctrl.debug.totalSteps,
    };
  } finally {
    world.dispose();
  }
}

/** 8 directions (deg, character frame: 0 forward, 90 left) for a given foot: the step offset in world (heading 0). */
export function stepOffset(deg: number, len: number): [number, number] {
  const a = (deg * Math.PI) / 180;
  return [Math.sin(a) * len, Math.cos(a) * len];
}
