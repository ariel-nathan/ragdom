/**
 * Locomotion acceptance scenarios: a command schedule (desired world velocity and gait over time), optional pushes,
 * a stage number (1 straight walk + start/stop, 2 turning, 3 jog/run and transitions, 4 slopes, 5 steps/stairs,
 * 6 disturbances). Run by runLocomotion(), judged by judge.ts. Flat ground only so far: slope and stair scenarios
 * are listed in PLANNED, not built.
 */
import { createWorld } from '../../../world/index.js';
import { STATE_STRIDE } from '../../../core/types.js';
import { applyTrunkImpulse } from '../../../rig/variants.js';
import type { Vec3 } from '../../../core/types.js';
import { flatTerrain } from '../terrain.js';
import { spawnOnTerrain } from '../terrainSpawn.js';
import { CharacterController, GAIT_AUTO, type LocomotionParams } from '../../../behaviours/library/locomotion/index.js';
import { armsCounterbalance } from '../../../behaviours/library/armsCounterbalance.js';
import { PRIORITY } from '../../../behaviours/types.js';
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';

export interface LocoCommand { vx: number; vz: number; gait: number }
export interface LocoPush { readonly time: number; readonly part: string; readonly impulse: Vec3 }

export interface LocoSpec {
  readonly name: string;
  readonly stage: number;
  readonly duration: number;
  /** Desired world velocity at time t (writes into out). */
  readonly command: (t: number, out: LocoCommand) => void;
  readonly pushes?: readonly LocoPush[];
  /** Windows [t0, t1) in which the command is steady and tracking is judged. */
  readonly steady: readonly (readonly [number, number])[];
  /** Expected nominal speed in the steady windows (for cadence / step-length ranges). */
  readonly speed: number;
  /** The character should be standing still at the end. */
  readonly endStill?: boolean;
  /** Path-following scenarios: the reference path position at time t (world x, z), else undefined. */
  readonly path?: (t: number, out: Float64Array) => void;
  /** Locomotion params of this scenario (merged under the report's --params). */
  readonly params?: Partial<LocomotionParams>;
  /** Run armsCounterbalance (this style) at PRIORITY.upperBody above the locomotion layer, as the viewer does. */
  readonly arms?: 'natural' | 'classic';
}

const T0 = 1; // command starts after 1 s standing

function straight(name: string, v: number, dur: number, stage: number): LocoSpec {
  return {
    name, stage, duration: T0 + dur + 3, speed: v, endStill: true,
    command: (t, o) => { const on = t >= T0 && t < T0 + dur; o.vx = 0; o.vz = on ? v : 0; o.gait = GAIT_AUTO; },
    steady: [[T0 + 3, T0 + dur]],
  };
}

function circle(name: string, v: number, r: number, dur: number): LocoSpec {
  const w = v / r;
  return {
    name, stage: 2, duration: T0 + dur + 3, speed: v, endStill: true,
    command: (t, o) => { const on = t >= T0 && t < T0 + dur; const a = w * Math.max(0, t - T0); o.vx = on ? v * Math.sin(a) : 0; o.vz = on ? v * Math.cos(a) : 0; o.gait = GAIT_AUTO; },
    steady: [[T0 + 3, T0 + dur]],
  };
}

function turnBy(name: string, v: number, deg: number): LocoSpec {
  const a = (deg * Math.PI) / 180;
  return {
    name, stage: 2, duration: T0 + 8 + 3, speed: v, endStill: true,
    command: (t, o) => { const on = t >= T0 && t < T0 + 8; const h = t >= T0 + 4 ? a : 0; o.vx = on ? v * Math.sin(h) : 0; o.vz = on ? v * Math.cos(h) : 0; o.gait = GAIT_AUTO; },
    steady: [[T0 + 2.5, T0 + 4], [T0 + 6.5, T0 + 8]],
  };
}

export const LOCO_SCENARIOS: readonly LocoSpec[] = [
  // stage 1: straight walking on flat with start / stop
  straight('loco-walk-1.4', 1.4, 10, 1),
  straight('loco-walk-0.8', 0.8, 10, 1),
  // stage 1 rungs from zero: stepping in place (either foot first), then 0.2 … m/s, 30 s each
  { name: 'loco-inplace-L', stage: 1, duration: 31, speed: 0, params: { stepInPlace: 1, firstFoot: 0 }, command: (_t, o) => { o.vx = 0; o.vz = 0; o.gait = GAIT_AUTO; }, steady: [] },
  { name: 'loco-inplace-R', stage: 1, duration: 31, speed: 0, params: { stepInPlace: 1, firstFoot: 1 }, command: (_t, o) => { o.vx = 0; o.vz = 0; o.gait = GAIT_AUTO; }, steady: [] },
  straight('loco-rung-0.2', 0.2, 30, 1),
  straight('loco-rung-0.4', 0.4, 30, 1),
  straight('loco-rung-0.6', 0.6, 30, 1),
  // the same rungs with the natural arms layer above (the viewer's default)
  { ...straight('loco-arms-0.4', 0.4, 30, 1), arms: 'natural' },
  { ...straight('loco-arms-0.6', 0.6, 30, 1), arms: 'natural' },
  // stage 1 staircase: 30 s at each speed
  straight('loco-stair-0.8', 0.8, 30, 1),
  straight('loco-stair-1.0', 1.0, 30, 1),
  straight('loco-stair-1.2', 1.2, 30, 1),
  straight('loco-stair-1.4', 1.4, 30, 1),
  {
    name: 'loco-start-stop', stage: 1, duration: T0 + 12, speed: 1.4, endStill: true,
    command: (t, o) => { const on = (t >= T0 && t < T0 + 4) || (t >= T0 + 7 && t < T0 + 10); o.vx = 0; o.vz = on ? 1.4 : 0; o.gait = GAIT_AUTO; },
    steady: [[T0 + 2.5, T0 + 4]],
  },
  // stage 2: turning
  turnBy('loco-turn-90', 1.4, 90),
  turnBy('loco-turn-180', 1.4, 180),
  circle('loco-circle-r2', 1.0, 2, 12),
  circle('loco-circle-r4', 1.4, 4, 12),
  // stage 3: jog / run and transitions
  straight('loco-jog-3.0', 3.0, 10, 3),
  straight('loco-run-5.5', 5.5, 10, 3),
  {
    name: 'loco-ramp-0-5.5', stage: 3, duration: T0 + 14, speed: 5.5,
    command: (t, o) => { const u = Math.min(Math.max((t - T0) / 10, 0), 1); o.vx = 0; o.vz = t >= T0 && t < T0 + 11 ? 5.5 * u : 0; o.gait = GAIT_AUTO; },
    steady: [],
  },
  // stage 6: disturbances mid-stride
  { ...straight('loco-walk-push-side', 1.4, 8, 6), name: 'loco-walk-push-side', pushes: [{ time: T0 + 4, part: 'pelvis', impulse: [40, 0, 0] }], steady: [[T0 + 6.5, T0 + 8]] },
  { ...straight('loco-walk-push-back', 1.4, 8, 6), name: 'loco-walk-push-back', pushes: [{ time: T0 + 4, part: 'spine_upper', impulse: [0, 0, 40] }], steady: [[T0 + 6.5, T0 + 8]] },
];

/** Scenarios of the brief not yet built (need terrain: slopes, stairs, single steps, rough ground; thigh hits; favour). */
export const PLANNED = [
  'loco-slope-10/20-up/down/across', 'loco-stairs-up/down', 'loco-step-up/down', 'loco-rough',
  'loco-figure-eight', 'loco-turn-in-place', 'loco-circle-r1', 'loco-thigh-hit-walk/jog/run', 'loco-favour-left',
] as const;

/** Per-step samples of a run (what the judge needs). */
export interface LocoRun {
  readonly scenario: string;
  readonly seed: number;
  readonly dt: number;
  readonly n: number;
  /** Per step: t, cmdVx, cmdVz, comX, comZ, vx, vz, pelvisY, pitch, roll, contactL, contactR, footLx, footLz, footRx, footRz, loco active (1/0), fallen (1/0), loco phase (-1 none), ankleSatL, ankleSatR, hipSatL, hipSatR, tilt toward heading (+ forward, rad, signed) */
  readonly data: Float64Array;
  /** predErr: |actual − predicted (at lift-off)| capture point at this touchdown (m). */
  /** tdVh / tdVy: horizontal and downward speed of the landing foot at touchdown (m/s; previous step's velocity). */
  /** sw80/90/100 p|v: swing foot position / velocity error against its reference at 80 %, 90 % of the swing and at
   *  touchdown (m, m/s); swHipSat: fraction of the swing with the swing hip drive saturated; latMargin: capture point
   *  inward of the stance foot centre at the lift-off that started this swing (m, + toward the swing side); reach:
   *  maxStepLength minus the planned step's fore-aft length at that lift-off (m). */
  /** Peak torque (N·m, from 3 s until 0.5 s before a fall or the end) per joint kind (hip / knee / ankle, either side):
   *  ffReq = the locomotion feed-forward as requested before its clamp; applied = the PD drive torque read back. */
  readonly peakTorque: { ffReq: { hip: number; knee: number; ankle: number }; applied: { hip: number; knee: number; ankle: number } };
  /** Torque limits used (N·m) per joint kind (the rig's unless overridden for a measurement). */
  readonly torqueLimits: { hip: number; knee: number; ankle: number };
  readonly footsteps: { t: number; foot: 'l' | 'r'; x: number; z: number; predErr: number; tdVh: number; tdVy: number;
    sw80p: number; sw80v: number; sw90p: number; sw90v: number; sw100p: number; sw100v: number; swHipSat: number; latMargin: number; reach: number }[];
  readonly modes: { t: number; mode: string }[];
  readonly gaits: { t: number; gait: string }[];
  readonly hash: string;
  readonly msPerStep: number;
}
export const COLS = 32;

/** Small seed-dependent push at t = 0.5 s so seeds differ (the simulation itself is deterministic). */
function seedPush(seed: number): Vec3 {
  let s = (seed * 2654435761) >>> 0;
  const r = (): number => { s = (Math.imul(s, 1664525) + 1013904223) >>> 0; return s / 4294967296 - 0.5; };
  return [r() * 6, 0, r() * 6];
}

/** MEASUREMENT ONLY (never a tuning): per-run override of the rig's torque limits by joint kind (N·m), applied to
 *  both legs after spawn (the PD drives and the locomotion feed-forward read rig.jointMaxTorque each step; the passive
 *  friction and end-range stops keep the stock values). Also from env LOCO_TORQUE='{"ankle":150}'. */
export interface TorqueOverride { readonly hip?: number; readonly knee?: number; readonly ankle?: number }

export async function runLocomotion(spec: LocoSpec, seed: number, params?: Partial<LocomotionParams>, torque?: TorqueOverride): Promise<LocoRun> {
  const world = await createWorld({ seed });
  const terrain = flatTerrain(world);
  const c = spawnOnTerrain(world, terrain, { heading: 0 });
  const envT = (globalThis as { process?: { env: Record<string, string | undefined> } }).process?.env.LOCO_TORQUE;
  const tov: TorqueOverride = torque ?? (envT ? JSON.parse(envT) as TorqueOverride : {});
  const kinds = ['hip', 'knee', 'ankle'] as const;
  const kindJ = kinds.map((k) => [c.rig.jointIndex(`${k}_l`), c.rig.jointIndex(`${k}_r`)] as const);
  for (let q = 0; q < 3; q++) { const v = tov[kinds[q]!]; if (v !== undefined) for (const j of kindJ[q]!) (c.rig.jointMaxTorque as Float32Array)[j] = v; }
  const torqueLimits = { hip: c.rig.jointMaxTorque[kindJ[0]![0]]!, knee: c.rig.jointMaxTorque[kindJ[1]![0]]!, ankle: c.rig.jointMaxTorque[kindJ[2]![0]]! };
  const peakFF = [0, 0, 0], peakAp = [0, 0, 0];
  const peakBuf = new Float64Array(Math.round(spec.duration * 60 + 2) * 7); let pb = 0; // per step: t, (ff, applied)×3 (to cut the last 0.5 s before a fall)
  const merged = { ...(spec.params ?? {}), ...(params ?? {}) };
  // with an arms layer: the viewer's order (the host starts bodyBalanceB and the arms, then the controller adopts the
  // running balance layer); without: the controller starts bodyBalanceB itself
  const arms = (globalThis as { process?: { env: Record<string, string | undefined> } }).process?.env.LOCO_ARMS as LocoSpec['arms'] | undefined ?? spec.arms;
  if (arms) {
    c.behaviours.start(bodyBalanceB, {}, { priority: PRIORITY.balance, fadeIn: 0 });
    c.behaviours.start(armsCounterbalance as never, { style: arms } as never, { priority: PRIORITY.upperBody, fadeIn: 0 });
  }
  const cc = new CharacterController(c, { params: merged });
  const dt = 1 / 60;
  const n = Math.round(spec.duration / dt);
  const data = new Float64Array(n * COLS);
  const footsteps: LocoRun['footsteps'] = [], modes: LocoRun['modes'] = [], gaits: LocoRun['gaits'] = [];
  const cmd: LocoCommand = { vx: 0, vz: 0, gait: GAIT_AUTO };
  const sp = seedPush(seed);
  let h = 2166136261 >>> 0;
  const mix = (x: number): void => { const q = Math.round(x * 1e5) | 0; h = Math.imul(h ^ (q & 0xffff), 16777619) >>> 0; h = Math.imul(h ^ (q >>> 16), 16777619) >>> 0; };
  const jt = new Float32Array(c.rig.jointCount * 4);
  const prevFv = new Float64Array(6);
  const sw = { p80: NaN, v80: NaN, p90: NaN, v90: NaN, p100: NaN, v100: NaN, sat: 0, n: 0, lat: NaN, reach: NaN, lastS: 0, lastPh: -1 };
  const maxStep = merged.maxStepLength ?? 0.95;
  const aL = c.rig.jointIndex('ankle_l'), aR = c.rig.jointIndex('ankle_r'), hL = c.rig.jointIndex('hip_l'), hR = c.rig.jointIndex('hip_r');
  const w0 = performance.now();
  for (let i = 0; i < n; i++) {
    const t = i * dt;
    spec.command(t, cmd);
    cc.setVelocity(cmd.vx, cmd.vz);
    cc.setGait(cmd.gait);
    if (i === 30) c.applyImpulse('pelvis', sp);
    for (const p of spec.pushes ?? []) if (i === Math.round(p.time / dt)) applyTrunkImpulse(c, p.part, p.impulse);
    world.step();
    cc.update();
    { // swing tracking and lift-off capture-point margin
      const d = cc.loco?.debug;
      if (d && d.phase === 1 && d.swingSide >= 0) {
        const k = d.swingSide, f = k === 0 ? c.sensors.footL : c.sensors.footR;
        if (sw.lastPh !== 1) {
          sw.p80 = sw.v80 = sw.p90 = sw.v90 = NaN; sw.sat = 0; sw.n = 0;
          const st = 1 - k, sf = st === 0 ? c.sensors.footL : c.sensors.footR, side = k === 0 ? 1 : -1;
          const hh = cc.state.heading, lx = Math.cos(hh), lz = -Math.sin(hh), fx = Math.sin(hh), fz = Math.cos(hh);
          sw.lat = ((d.xi[0]! - sf.position[0]!) * lx + (d.xi[1]! - sf.position[2]!) * lz) * side;
          sw.reach = maxStep - ((d.target[0]! - sf.position[0]!) * fx + (d.target[2]! - sf.position[2]!) * fz);
        }
        const pe = Math.hypot(f.position[0]! - d.swingRef[0]!, f.position[1]! - d.swingRef[1]!, f.position[2]! - d.swingRef[2]!);
        const ve = Math.hypot(f.velocity[0]! - d.swingRefVel[0]!, f.velocity[1]! - d.swingRefVel[1]!, f.velocity[2]! - d.swingRefVel[2]!);
        if (sw.lastS < 0.8 && d.swingS >= 0.8) { sw.p80 = pe; sw.v80 = ve; }
        if (sw.lastS < 0.9 && d.swingS >= 0.9) { sw.p90 = pe; sw.v90 = ve; }
        sw.p100 = pe; sw.v100 = ve; sw.lastS = d.swingS;
        if (c.readJointTorques && c.readJointTorques(jt)) { sw.sat += jt[4 * (k === 0 ? hL : hR) + 3]! > 0 ? 1 : 0; sw.n++; }
      } else sw.lastS = 0;
      sw.lastPh = d ? d.phase : -1;
    }
    for (const e of cc.events) {
      if (e.type === 'footstep') { const d = cc.loco?.debug; const kk = e.foot === 'l' ? 0 : 1; footsteps.push({ sw80p: sw.p80, sw80v: sw.v80, sw90p: sw.p90, sw90v: sw.v90, sw100p: sw.p100, sw100v: sw.v100, swHipSat: sw.n ? sw.sat / sw.n : NaN, latMargin: sw.lat, reach: sw.reach, t, foot: e.foot, x: e.x, z: e.z, predErr: d ? Math.hypot(d.xi[0]! - d.predXi[0]!, d.xi[1]! - d.predXi[1]!) : Number.NaN, tdVh: Math.hypot(prevFv[3 * kk]!, prevFv[3 * kk + 2]!), tdVy: -prevFv[3 * kk + 1]! }); }
      else if (e.type === 'modeChanged') modes.push({ t, mode: e.mode });
      else if (e.type === 'gaitChanged') gaits.push({ t, gait: e.gait });
    }
    const s = c.sensors, st = s.states, p = c.rig.pelvis * STATE_STRIDE, o = i * COLS;
    data[o] = t; data[o + 1] = cmd.vx; data[o + 2] = cmd.vz;
    data[o + 3] = s.com[0]!; data[o + 4] = s.com[2]!; data[o + 5] = s.comVel[0]!; data[o + 6] = s.comVel[2]!;
    data[o + 7] = st[p + 1]!;
    data[o + 8] = Math.asin(Math.max(-1, Math.min(1, -s.chestForward[1]!)));
    data[o + 9] = Math.asin(Math.max(-1, Math.min(1, s.pelvisLeft[1]!)));
    data[o + 10] = s.footL.contact ? 1 : 0; data[o + 11] = s.footR.contact ? 1 : 0;
    data[o + 12] = s.footL.position[0]!; data[o + 13] = s.footL.position[2]!;
    data[o + 14] = s.footR.position[0]!; data[o + 15] = s.footR.position[2]!;
    data[o + 16] = cc.loco ? 1 : 0; data[o + 17] = cc.state.mode === 'fallen' ? 1 : 0;
    data[o + 18] = cc.loco ? cc.loco.debug.phase : -1;
    data[o + 31] = cc.state.assist;
    if (t >= 3) {
      const d = cc.loco?.debug, have = c.readJointTorques ? c.readJointTorques(jt) : false;
      peakBuf[pb++] = t;
      for (let q = 0; q < 3; q++) {
        let f = 0, a = 0;
        for (const j of kindJ[q]!) {
          if (d) f = Math.max(f, d.ffRatio[j]! * c.rig.jointMaxTorque[j]! * 0.85);
          if (have) a = Math.max(a, Math.hypot(jt[4 * j]!, jt[4 * j + 1]!, jt[4 * j + 2]!));
        }
        peakBuf[pb++] = f; peakBuf[pb++] = a;
      }
    }
    if (c.readJointTorques && c.readJointTorques(jt)) { data[o + 19] = jt[4 * aL + 3]!; data[o + 20] = jt[4 * aR + 3]!; data[o + 21] = jt[4 * hL + 3]!; data[o + 22] = jt[4 * hR + 3]!; }
    data[o + 23] = s.tilt * (s.tiltDirection[0]! * Math.sin(cc.state.heading) + s.tiltDirection[2]! * Math.cos(cc.state.heading));
    // contact-point slip of each foot: velocity of its lowest sole corner (v + ω × r), horizontal, while supporting
    for (let k = 0; k < 2; k++) {
      const f = k === 0 ? s.footL : s.footR, b = (k === 0 ? c.rig.footL : c.rig.footR) * STATE_STRIDE, cr = f.corners;
      let sx = 0, sz = 0;
      if (f.contact && cr) {
        let lo = 0;
        for (let q = 1; q < 4; q++) if (cr[3 * q + 1]! < cr[3 * lo + 1]!) lo = q;
        const rx = cr[3 * lo]! - st[b]!, ry = cr[3 * lo + 1]! - st[b + 1]!, rz = cr[3 * lo + 2]! - st[b + 2]!;
        const wx = st[b + 10]!, wy = st[b + 11]!, wz = st[b + 12]!;
        const vx = st[b + 7]! + wy * rz - wz * ry, vz = st[b + 9]! + wx * ry - wy * rx;
        const gv = f.groundVelocity;
        sx = vx - (gv ? gv[0]! : 0); sz = vz - (gv ? gv[2]! : 0);
      }
      data[o + 25 + 2 * k] = sx; data[o + 26 + 2 * k] = sz; data[o + 29 + k] = f.load;
    }
    prevFv.set(s.footL.velocity, 0); prevFv.set(s.footR.velocity, 3);
    { const d = cc.loco?.debug; data[o + 24] = d && d.phase === 1 ? Math.hypot(d.xi[0]! - d.xiRef[0]!, d.xi[1]! - d.xiRef[1]!) : Number.NaN; }
    mix(st[p]!); mix(st[p + 1]!); mix(st[p + 2]!);
  }
  const msPerStep = (performance.now() - w0) / n;
  world.dispose();
  let fellT = Infinity;
  for (let i = 0; i < n; i++) if (data[i * COLS + 17]! > 0 || data[i * COLS + 7]! < 0.6) { fellT = data[i * COLS]!; break; }
  for (let i = 0; i < pb; i += 7) {
    if (peakBuf[i]! > fellT - 0.5) break;
    for (let q = 0; q < 3; q++) { peakFF[q] = Math.max(peakFF[q]!, peakBuf[i + 1 + 2 * q]!); peakAp[q] = Math.max(peakAp[q]!, peakBuf[i + 2 + 2 * q]!); }
  }
  const peakTorque = { ffReq: { hip: peakFF[0]!, knee: peakFF[1]!, ankle: peakFF[2]! }, applied: { hip: peakAp[0]!, knee: peakAp[1]!, ankle: peakAp[2]! } };
  return { peakTorque, torqueLimits, scenario: spec.name, seed, dt, n, data, footsteps, modes, gaits, hash: h.toString(16).padStart(8, '0'), msPerStep };
}
