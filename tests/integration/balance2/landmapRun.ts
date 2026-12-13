/**
 * One landing-map run (see landmap.ts): a single commanded step of the LEFT foot, from standing (calm
 * voluntary step: weight shift, then swing) or right after a push in the step direction (recovery-style
 * step: no shift, recovery centre of pressure, fixed target). Unpinned, real balance. Measures where and
 * when the foot lands against the plan and what limited it.
 */
import { FIXED_DT, STATE_STRIDE } from '../../../src/core/types.js';
import { createLegIk } from '../../../src/behaviours/ik/leg.js';
import { MODE_SWING, BALANCE_B_TUNING } from '../../../src/behaviours/library/balance2/index.js';
import { setupStanding, stepOffset } from './stages.js';

export interface LandTask {
  readonly id: number;
  /** 'stand' (calm voluntary step) or a push impulse in N·s ('push45', 'push60'): recovery-style step. */
  readonly state: string;
  readonly dir: number;
  readonly dist: number;
  readonly T: number;
  readonly seed: number;
  /** BALANCE_B_TUNING overrides (experiments). */
  readonly tune?: Readonly<Record<string, number>>;
}

export interface LandResult {
  readonly id: number;
  readonly state: string;
  readonly dir: number;
  readonly dist: number;
  readonly T: number;
  /** Geometric reachability: leg reach with the pelvis allowed 0.15 m lower, no crossing of the stance foot, hip extension. */
  readonly reachable: boolean;
  readonly why: string;
  readonly lifted: boolean;
  /** Landing (where the foot came to rest after its first contact) minus target: along / across the step direction (m). */
  readonly errLon: number;
  readonly errLat: number;
  readonly err: number;
  /** First ground contact after lift-off: time minus plan (s, + late), phase (contact time / T). */
  readonly timeErr: number;
  readonly contactPhase: number;
  /** Which part of the sole struck first: toe / heel / flat, and the toe-heel height difference at that moment (m, + toe lower). */
  readonly strike: string;
  readonly strikePitch: number;
  /** Horizontal foot speed: peak during the swing, and at first contact (m/s). */
  readonly peakSpeed: number;
  readonly landSpeed: number;
  /** Fraction of swing frames with the swing hip / knee / ankle drive saturated; stance hip / knee / ankle. */
  readonly satSwing: readonly number[];
  readonly satStance: readonly number[];
  /** Smallest margin to the joint limit over the swing (deg): hip extension, hip flexion, knee flexion, ankle plantarflexion, ankle dorsiflexion. */
  readonly limMargin: readonly number[];
  /** Swing IK: largest reach shortfall (m) and limit corrections hip / knee / ankle (rad), over the swing. */
  readonly ikShort: number;
  readonly ikCorr: readonly number[];
  /** Peak sole clearance (m), pelvis drop (m), largest trunk tilt (rad) over the swing. */
  readonly peakClear: number;
  readonly pelvisDrop: number;
  readonly tiltMax: number;
  /** Controller touchdown minus plan (s). */
  readonly ctrlTimeErr: number;
  readonly fell: boolean;
}

const D2R = Math.PI / 180, R2D = 180 / Math.PI;
const trace = !!process.env.LMTRACE;

export async function runLanding(t: LandTask): Promise<LandResult> {
  const saved: Record<string, number> = {};
  if (t.tune) for (const [k, val] of Object.entries(t.tune)) { saved[k] = (BALANCE_B_TUNING as Record<string, number>)[k]!; (BALANCE_B_TUNING as Record<string, number>)[k] = val; }
  const { world, ch, ctrl } = await setupStanding(t.seed);
  try {
    const rig = ch.rig, s = ch.sensors;
    for (let i = 0; i < Math.round(1.1 / FIXED_DT); i++) world.step();
    const st = new Float32Array(rig.partCount * STATE_STRIDE);
    world.backend.readStates(ch.bodies, st);
    const pv = rig.pelvis;
    const pelvisY0 = st[pv * STATE_STRIDE + 1]!;
    const foot = 0;
    const f = s.footL, g = s.footR;
    const [ox, oz] = stepOffset(t.dir, t.dist);
    const tx = f.position[0]! + ox, tz = f.position[2]! + oz;
    const ux = ox / t.dist, uz = oz / t.dist; // step direction
    const ux0 = 0, uz0 = 1; // heading (spawned facing +z)
    // ---- reachability (geometric) ----
    const ik = createLegIk(rig, 'l');
    const L = ik.thighLength + ik.shinLength;
    // Reachability is judged from where the hip actually was at the planned landing time (liftT + T, below):
    // the leg (96 % of its length) must reach the target ankle point with the pelvis at most 0.15 m below
    // standing, the backward leg angle must stay within the hip extension limit (25 deg + 10 deg of pelvis
    // pitch), and the foot must not cross the stance foot (sole centres >= 0.14 m apart laterally).
    const thighY0 = rig.partRestPosition[3 * rig.partIndex('thigh_l') + 1]!;
    const hipDown = rig.partRestPosition[3 * pv + 1]! - thighY0 - ik.thighLength / 2; // pelvis origin above the hip joint
    const hipY0 = pelvisY0 - hipDown;
    const ankleUp = -ik.soleOffset[1]!, ankleBack = ik.soleOffset[2]!;
    const ax = tx, az = tz - ankleBack, ay = f.position[1]! + ankleUp;
    const crossOk = tx - g.position[0]! >= 0.14;
    let hipX = NaN, hipZ = NaN;
    // ---- the step ----
    const push = t.state.startsWith('push') ? Number(t.state.slice(4)) : 0;
    if (push > 0) ch.applyImpulse('spine_upper', [ux * push, 0, uz * push]);
    const ok = ctrl.requestStep({ foot, x: tx, z: tz, duration: t.T, height: 0.08, hold: 0, noShift: false, recovery: push > 0 });
    if (!ok) throw new Error('step request refused');
    const jt = new Float32Array(rig.jointCount * 4);
    const jIdx = ['hip_l', 'knee_l', 'ankle_l', 'hip_r', 'knee_r', 'ankle_r'].map((n) => rig.jointIndex(n));
    const sat = [0, 0, 0, 0, 0, 0];
    let satN = 0;
    const lim = [Infinity, Infinity, Infinity, Infinity, Infinity];
    let ikShort = 0;
    const ikCorr = [0, 0, 0];
    let liftT = -1, liftSeen = false, contactT = -1, strike = 'none', strikePitch = NaN, landSpeed = NaN, peakSpeed = 0;
    let landX = NaN, landZ = NaN, ctrlDownT = -1, peakClear = 0, drop = 0, tiltMax = 0;
    const parts = ['pelvis', 'thigh_l', 'shin_l', 'foot_l'].map((n) => rig.partIndex(n));
    const M = new Float64Array(16);
    const rr = rig.partRestRotation;
    let tm = 0;
    const tEnd = 1.1 + t.T + 1.5;
    while (tm < tEnd) {
      world.step();
      tm += FIXED_DT;
      const d = ctrl.debug;
      const swinging = d.mode === MODE_SWING && d.swingSide === foot;
      if (swinging && liftT < 0) liftT = tm - FIXED_DT; // lift-off happened in the update of this step
      if (liftT >= 0 && !swinging && ctrlDownT < 0) ctrlDownT = tm;
      if (liftT < 0) continue;
      if (!Number.isFinite(hipX) && tm - liftT >= t.T - 1e-9) {
        world.backend.readStates(ch.bodies, st);
        hipX = st[pv * STATE_STRIDE]! + ik.hipOffset[0]!; hipZ = st[pv * STATE_STRIDE + 2]! + ik.hipOffset[2]!;
      }
      const touching = f.touching ?? f.contact;
      const hv = Math.hypot(f.velocity[0]!, f.velocity[2]!);
      if (contactT < 0) {
        peakSpeed = Math.max(peakSpeed, hv);
        peakClear = Math.max(peakClear, f.clearance);
        if (!touching) liftSeen = true;
        else if (liftSeen) {
          contactT = tm;
          landSpeed = hv;
          const cc = f.cornerClearance!;
          const toe = Math.min(cc[0]!, cc[1]!), heel = Math.min(cc[2]!, cc[3]!);
          strikePitch = heel - toe;
          strike = Math.abs(strikePitch) < 0.01 ? 'flat' : strikePitch > 0 ? 'toe' : 'heel';
        }
        if (swinging) {
          if (ch.readJointTorques && ch.readJointTorques(jt)) {
            for (let i = 0; i < 6; i++) if (jt[4 * jIdx[i]! + 3]! > 0.5) sat[i]!++;
            satN++;
          }
          ikShort = Math.max(ikShort, d.swingIk[0]!);
          for (let i = 0; i < 3; i++) ikCorr[i] = Math.max(ikCorr[i]!, Math.abs(d.swingIk[1 + i]!));
          // joint angles about the sagittal (+X) axis from D = conj(Mparent) * Mchild, M = qWorld * conj(qRest)
          world.backend.readStates(ch.bodies, st);
          for (let p = 0; p < 4; p++) {
            const o = parts[p]! * STATE_STRIDE + 3, r = 4 * parts[p]!;
            const qx = st[o]!, qy = st[o + 1]!, qz = st[o + 2]!, qw = st[o + 3]!;
            const rx = -rr[r]!, ry = -rr[r + 1]!, rz = -rr[r + 2]!, rw = rr[r + 3]!;
            M[4 * p] = qw * rx + qx * rw + qy * rz - qz * ry;
            M[4 * p + 1] = qw * ry - qx * rz + qy * rw + qz * rx;
            M[4 * p + 2] = qw * rz + qx * ry - qy * rx + qz * rw;
            M[4 * p + 3] = qw * rw - qx * rx - qy * ry - qz * rz;
          }
          const angX = (a: number, b: number): number => {
            const x = -M[4 * a]!, y = -M[4 * a + 1]!, z = -M[4 * a + 2]!, w = M[4 * a + 3]!;
            const bx = M[4 * b]!, by = M[4 * b + 1]!, bz = M[4 * b + 2]!, bw = M[4 * b + 3]!;
            const dx = w * bx + x * bw + y * bz - z * by;
            const dw = w * bw - x * bx - y * by - z * bz;
            return 2 * Math.atan2(dx, dw) * R2D;
          };
          const hip = angX(0, 1), knee = angX(1, 2), ankle = angX(2, 3);
          // hip swing1 [-122 flexion, +25 extension]; knee [0, 140] (flexion as the shin rotates back); ankle swing1 [-25 dorsi, +50 plantar]
          lim[0] = Math.min(lim[0]!, 25 - hip); lim[1] = Math.min(lim[1]!, hip + 122);
          lim[2] = Math.min(lim[2]!, 140 - knee);
          lim[3] = Math.min(lim[3]!, 50 - ankle); lim[4] = Math.min(lim[4]!, ankle + 25);
          if (trace) {
            const cc = f.cornerClearance!;
            console.log(`${(tm - liftT).toFixed(3)} ph ${d.swingPhase.toFixed(2)} sole ${f.position[0]!.toFixed(3)},${f.position[1]!.toFixed(3)},${f.position[2]!.toFixed(3)} ref ${d.swingRef[0]!.toFixed(3)},${d.swingRef[1]!.toFixed(3)},${d.swingRef[2]!.toFixed(3)} v ${hv.toFixed(2)} T${touching ? 1 : 0} toe ${Math.min(cc[0]!, cc[1]!).toFixed(3)} heel ${Math.min(cc[2]!, cc[3]!).toFixed(3)} hip ${hip.toFixed(0)} knee ${knee.toFixed(0)} ank ${ankle.toFixed(0)} sat ${sat.map((x) => x).join(',')} ik ${Array.from(d.swingIk).map((x) => x.toFixed(2)).join(',')} pelY ${st[pv * STATE_STRIDE + 1]!.toFixed(3)}`);
          }
          drop = Math.max(drop, pelvisY0 - st[pv * STATE_STRIDE + 1]!);
          tiltMax = Math.max(tiltMax, s.tilt);
        }
      } else if (!Number.isFinite(landX)) {
        // where the foot comes to rest after its first contact (within 0.1 s: later motion is the next step or a slide)
        if (hv < 0.15 || tm > contactT + 0.1 - 1e-9) { landX = f.position[0]!; landZ = f.position[2]!; }
      }
      if (Number.isFinite(landX) && Number.isFinite(hipX) && ctrlDownT >= 0 && tm > ctrlDownT + 0.3) break;
    }
    if (!Number.isFinite(hipX)) { world.backend.readStates(ch.bodies, st); hipX = st[pv * STATE_STRIDE]! + ik.hipOffset[0]!; hipZ = st[pv * STATE_STRIDE + 2]! + ik.hipOffset[2]!; }
    const dh = Math.hypot(ax - hipX, az - hipZ);
    const reachOk = Math.hypot(dh, hipY0 - 0.15 - ay) <= BALANCE_B_TUNING.swingReach * L;
    const back = -((ax - hipX) * ux0 + (az - hipZ) * uz0); // ankle behind the hip (heading frame)
    const hipExtOk = Math.atan2(back, hipY0 - ay) <= (25 + 10) * D2R;
    const reachable = reachOk && crossOk && hipExtOk;
    const why = reachable ? '' : [!reachOk ? 'reach' : '', !crossOk ? 'cross' : '', !hipExtOk ? 'hipExt' : ''].filter(Boolean).join('+');
    world.backend.readStates(ch.bodies, st);
    const fell = st[pv * STATE_STRIDE + 1]! < 0.6 * pelvisY0;
    const ex = landX - tx, ez = landZ - tz;
    const r3 = (x: number): number => Math.round(x * 1000) / 1000;
    return {
      id: t.id, state: t.state, dir: t.dir, dist: t.dist, T: t.T, reachable, why, lifted: liftSeen,
      errLon: r3(ex * ux + ez * uz), errLat: r3(ex * uz - ez * ux), err: r3(Math.hypot(ex, ez)),
      timeErr: contactT >= 0 ? r3(contactT - liftT - t.T) : NaN, contactPhase: contactT >= 0 ? r3((contactT - liftT) / t.T) : NaN,
      strike, strikePitch: r3(strikePitch), peakSpeed: r3(peakSpeed), landSpeed: r3(landSpeed),
      satSwing: sat.slice(0, 3).map((x) => r3(x / Math.max(1, satN))), satStance: sat.slice(3).map((x) => r3(x / Math.max(1, satN))),
      limMargin: lim.map((x) => Math.round(x)), ikShort: r3(ikShort), ikCorr: ikCorr.map(r3),
      peakClear: r3(peakClear), pelvisDrop: r3(drop), tiltMax: r3(tiltMax),
      ctrlTimeErr: ctrlDownT >= 0 ? r3(ctrlDownT - liftT - t.T) : NaN, fell,
    };
  } finally {
    world.dispose();
    for (const [k, val] of Object.entries(saved)) (BALANCE_B_TUNING as Record<string, number>)[k] = val;
  }
}
