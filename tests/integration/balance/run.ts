/**
 * Scenario runner for bodyBalance on the real world (Jolt), shared by the
 * integration tests and scripts/balance-report.ts. One call = one character,
 * one scripted disturbance, full metrics.
 */
import { STATE_STRIDE, FIXED_DT, type Vec3 } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { bodyBalance } from '../../../src/behaviours/library/balance/index.js';
import type { BalanceController, BalanceParams } from '../../../src/behaviours/library/balance/controller.js';
import type { BehaviourDef } from '../../../src/behaviours/types.js';
import { CONTACT_STRIDE } from '../../../src/backend/types.js';

export const BODY_WEIGHT = 75 * 9.81;

export interface PushSpec {
  readonly time: number;
  readonly part: string;
  /** Impulse (N·s), world. */
  readonly impulse: Vec3;
}

export interface ShoveSpec {
  readonly t0: number;
  readonly t1: number;
  readonly part: string;
  /** Force (N), world; applied as force·dt impulses each step. */
  readonly force: Vec3;
}

export type Terrain =
  | { kind: 'flat' }
  /** Plane tilted by `angle` (deg) rising toward the horizontal direction `dir` (rad, heading sense: 0 = +Z). */
  | { kind: 'slope'; angle: number; dir: number }
  /** A box of height `height` under the left foot (character spawned with its left foot on it). */
  | { kind: 'kerb'; height: number }
  /** Ground drops by `depth` at distance `distance` in front (heading 0 → +Z) / direction `dir`. */
  | { kind: 'drop'; depth: number; distance: number; dir: number };

export interface CaseSpec {
  readonly seed?: number;
  readonly duration?: number;
  readonly pushes?: readonly PushSpec[];
  readonly shoves?: readonly ShoveSpec[];
  readonly terrain?: Terrain;
  readonly params?: Partial<BalanceParams>;
  readonly heading?: number;
  /** Record per-step time series (for debugging). */
  readonly trace?: boolean;
}

export interface StepRecord {
  foot: 'l' | 'r';
  liftTime: number;
  landTime: number;
  /** Horizontal distance from lift-off to landing position (m). */
  length: number;
  duration: number;
  /** Horizontal slide of the supporting foot during the swing (m). */
  supportSlide: number;
  adjust: boolean;
}

export interface CaseResult {
  outcome: 'noStep' | 'recovered' | 'fell' | 'unsettled';
  steps: StepRecord[];
  stepCount: number;
  lostTime: number;
  lostReason: string;
  /** Pelvis height (fraction of standing) when balanceLost was emitted. */
  lostPelvisFrac: number;
  recoveredEvents: number;
  /** Time after the first disturbance until upright and still for good (s); NaN if never. */
  timeToStill: number;
  /** Final stance: lateral width and front/back offset between the soles (m, heading frame). */
  finalWidth: number;
  finalOffset: number;
  maxPelvisAccY: number;
  maxTrunkTiltDeg: number;
  legSelfContact: number;
  maxPartSpeedAfter1s: number;
  maxPartSpeed: number;
  maxJointSeparation: number;
  maxLimitViolationDeg: number;
  hasNaN: boolean;
  assistPeakForceFrac: number;
  assistMeanForceFrac: number;
  assistPeakTorque: number;
  assistMeanTorque: number;
  /** Quiet-standing metrics (from t = 1 s to the end, or until the first push). */
  footSlide: number;
  comDrift: number;
  pelvisHeightStd: number;
  minPelvisFrac: number;
  behaviourMsMean: number;
  behaviourMsMax: number;
  finalUpright: boolean;
  trace?: Record<string, number[]>;
}

/** Wraps bodyBalance so the test can read the controller's debug state. */
export function capturingBalance(): { def: BehaviourDef<BalanceParams>; get: () => BalanceController | null } {
  let inst: BalanceController | null = null;
  const def = {
    ...bodyBalance,
    create(p: BalanceParams, rig: Parameters<typeof bodyBalance.create>[1]) {
      inst = bodyBalance.create(p, rig) as BalanceController;
      return inst;
    },
  } as BehaviourDef<BalanceParams>;
  return { def, get: () => inst };
}

function quatYaw(h: number): [number, number, number, number] {
  return [0, Math.sin(h / 2), 0, Math.cos(h / 2)];
}

function quatAxisAngle(ax: number, ay: number, az: number, a: number): [number, number, number, number] {
  const l = Math.hypot(ax, ay, az);
  const s = Math.sin(a / 2) / l;
  return [ax * s, ay * s, az * s, Math.cos(a / 2)];
}

/** Build terrain; returns the spawn position. */
function buildTerrain(world: World, t: Terrain): Vec3 {
  const ground = (top: number, x = 0, z = 0, half = 30): void => {
    world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [half, 0.5, half] }, position: [x, top - 0.5, z], friction: 0.9 });
  };
  switch (t.kind) {
    case 'flat':
      ground(0);
      return [0, 0, 0];
    case 'slope': {
      // plane through the origin rising toward dir: rotate about the horizontal axis perpendicular to dir
      const a = (t.angle * Math.PI) / 180;
      const dx = Math.sin(t.dir), dz = Math.cos(t.dir);
      // axis = dir × up  → rotating +a about (dz, 0, −dx)·(−1) tilts +dir upward
      const q = quatAxisAngle(-dz, 0, dx, a);
      // box top face passes through the origin: centre = −0.5·normal
      const nx = 2 * (q[0] * q[1] - q[3] * q[2]) * 0 + (2 * (q[0] * q[1] - q[3] * q[2]));
      void nx;
      // normal = R·(0,1,0)
      const x = q[0], y = q[1], z = q[2], w = q[3];
      const n: [number, number, number] = [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
      world.addStatic({ name: 'slope', shape: { kind: 'box', halfExtents: [20, 0.5, 20] }, position: [-0.5 * n[0], -0.5 * n[1], -0.5 * n[2]], rotation: q, friction: 0.9 });
      // spawn on the slope: feet at the surface height below the origin (0) → raise to the higher foot
      return [0, 0.11 * Math.tan(a) + 0.01, 0];
    }
    case 'kerb': {
      ground(0);
      // box under the left foot (x > 0), top at `height`
      world.addStatic({ name: 'kerb', shape: { kind: 'box', halfExtents: [0.4, t.height / 2, 0.6] }, position: [0.088 + 0.4 - 0.08, t.height / 2, 0.07], friction: 0.9 });
      return [0, 0, 0];
    }
    case 'drop': {
      const dx = Math.sin(t.dir), dz = Math.cos(t.dir);
      // upper level: a box ending at `distance` along dir; lower level everywhere at −depth
      ground(-t.depth);
      const half = 5;
      world.addStatic({
        name: 'upper', shape: { kind: 'box', halfExtents: [half, t.depth / 2, half] },
        position: [dx * (t.distance - half), -t.depth / 2, dz * (t.distance - half)], rotation: quatYaw(t.dir), friction: 0.9,
      });
      return [0, 0, 0];
    }
  }
}

export async function runCase(spec: CaseSpec): Promise<CaseResult> {
  const world = await createWorld({ seed: spec.seed ?? 1 });
  try {
    return runInWorld(world, spec);
  } finally {
    world.dispose();
  }
}

function runInWorld(world: World, spec: CaseSpec): CaseResult {
  const terrain = spec.terrain ?? { kind: 'flat' };
  const pos = buildTerrain(world, terrain);
  let spawn: Vec3 = pos;
  if (terrain.kind === 'kerb') {
    // spawn standing on the floor; the left foot is lifted onto the kerb by placing the character higher? No:
    // spawn with the left sole on the kerb by spawning at kerb height and letting the right leg reach down.
    spawn = [0, terrain.height, 0];
  }
  const ch = world.spawnCharacter({ position: spawn, heading: spec.heading ?? 0 });
  const cap = capturingBalance();
  ch.behaviours.start(cap.def, spec.params ?? {});
  const duration = spec.duration ?? 5;
  const steps = Math.round(duration / FIXED_DT);
  const rig = ch.rig;
  const states = new Float32Array(rig.partCount * STATE_STRIDE);
  const legPart = new Int8Array(rig.partCount).fill(-1);
  for (let p = 0; p < rig.partCount; p++) {
    const r = rig.partRegion[p];
    if (r === 'leg_l') legPart[p] = 0;
    if (r === 'leg_r') legPart[p] = 1;
  }

  const res: CaseResult = {
    outcome: 'noStep', steps: [], stepCount: 0, lostTime: NaN, lostReason: '', lostPelvisFrac: NaN, recoveredEvents: 0,
    timeToStill: NaN, finalWidth: NaN, finalOffset: NaN, maxPelvisAccY: 0, maxTrunkTiltDeg: 0, legSelfContact: 0,
    maxPartSpeedAfter1s: 0, maxPartSpeed: 0, maxJointSeparation: 0, maxLimitViolationDeg: 0, hasNaN: false,
    assistPeakForceFrac: 0, assistMeanForceFrac: 0, assistPeakTorque: 0, assistMeanTorque: 0,
    footSlide: 0, comDrift: 0, pelvisHeightStd: 0, minPelvisFrac: Infinity, behaviourMsMean: 0, behaviourMsMax: 0, finalUpright: false,
  };
  const trace: Record<string, number[]> | undefined = spec.trace ? {} : undefined;
  const tr = (k: string, v: number): void => {
    if (!trace) return;
    (trace[k] ??= []).push(v);
  };

  const pushes = spec.pushes ?? [];
  const shoves = spec.shoves ?? [];
  const firstDisturb = Math.min(...pushes.map((p) => p.time), ...shoves.map((s) => s.t0), Infinity);
  let quietEnd = Math.min(firstDisturb, duration);
  const footRef = new Float64Array(6);
  let comRef: number[] | null = null;
  let pelSum = 0, pelSum2 = 0, pelN = 0;
  let prevPelVy = NaN;
  let accBuf = [0, 0, 0];
  let assistF = 0, assistT = 0, assistN = 0;
  let behSum = 0, behN = 0;
  let stillSince = NaN;
  const openSteps: { foot: 'l' | 'r'; liftTime: number; startX: number; startZ: number; supX: number; supZ: number; adjust: boolean }[] = [];
  let pelvisStand = NaN;
  let lost = false;
  const PS = rig.pelvis * STATE_STRIDE;

  for (let k = 0; k < steps; k++) {
    const t = k * FIXED_DT; // time at the start of this step
    for (const p of pushes) if (Math.round(p.time / FIXED_DT) === k) ch.applyImpulse(p.part, p.impulse);
    for (const s of shoves) {
      if (k >= Math.round(s.t0 / FIXED_DT) && k < Math.round(s.t1 / FIXED_DT)) {
        ch.applyImpulse(s.part, [s.force[0] * FIXED_DT, s.force[1] * FIXED_DT, s.force[2] * FIXED_DT]);
      }
    }
    world.step();
    const sim = world.time;
    const sens = ch.sensors;
    world.backend.readStates(ch.bodies, states);
    const d = ch.diagnostics();
    if (d.hasNaN) res.hasNaN = true;
    res.maxJointSeparation = Math.max(res.maxJointSeparation, d.maxJointSeparation);
    res.maxLimitViolationDeg = Math.max(res.maxLimitViolationDeg, d.maxLimitViolationDeg);
    res.assistPeakForceFrac = Math.max(res.assistPeakForceFrac, d.assistForce / BODY_WEIGHT);
    res.assistPeakTorque = Math.max(res.assistPeakTorque, d.assistTorque);
    assistF += d.assistForce; assistT += d.assistTorque; assistN++;
    behSum += world.timings.behaviours; behN++;
    res.behaviourMsMax = Math.max(res.behaviourMsMax, k > 30 ? world.timings.behaviours : 0);
    let vmax = 0;
    for (let p = 0; p < rig.partCount; p++) {
      const o = p * STATE_STRIDE;
      vmax = Math.max(vmax, Math.hypot(states[o + 7]!, states[o + 8]!, states[o + 9]!));
    }
    res.maxPartSpeed = Math.max(res.maxPartSpeed, vmax);
    if (sim > 1) res.maxPartSpeedAfter1s = Math.max(res.maxPartSpeedAfter1s, vmax);
    const groundY = Math.min(sens.footL.position[1]!, sens.footR.position[1]!);
    const pelY = states[PS + 1]!;
    if (k === 30) pelvisStand = pelY - groundY;
    if (!lost && Number.isFinite(pelvisStand)) res.minPelvisFrac = Math.min(res.minPelvisFrac, (pelY - groundY) / 0.985);
    res.maxTrunkTiltDeg = Math.max(res.maxTrunkTiltDeg, (sens.tilt * 180) / Math.PI);
    // pelvis vertical acceleration (3-sample mean)
    const vy = states[PS + 8]!;
    if (Number.isFinite(prevPelVy) && !lost) {
      accBuf = [accBuf[1]!, accBuf[2]!, (vy - prevPelVy) / FIXED_DT];
      const a = Math.abs((accBuf[0]! + accBuf[1]! + accBuf[2]!) / 3);
      if (sim > 0.5) res.maxPelvisAccY = Math.max(res.maxPelvisAccY, a);
    }
    prevPelVy = vy;
    // self contact between the two legs
    const c = world.backend.contacts;
    for (let i = 0; i < c.count; i++) {
      const a = world.partOf(c.bodyA[i]!), b = world.partOf(c.bodyB[i]!);
      if (!a || !b || a.character !== ch || b.character !== ch) continue;
      const la = legPart[a.part]!, lb = legPart[b.part]!;
      if (la >= 0 && lb >= 0 && la !== lb && c.data[i * CONTACT_STRIDE + 6]! > -1) res.legSelfContact++;
    }
    // events
    for (const e of ch.behaviours.events) {
      if (e.behaviour !== 'bodyBalance') continue;
      if (e.type === 'step') {
        const foot = e.data!.foot as 'l' | 'r';
        const fs = foot === 'l' ? sens.footL : sens.footR;
        const ss = foot === 'l' ? sens.footR : sens.footL;
        const dbg = cap.get();
        openSteps.push({ foot, liftTime: sim, startX: fs.position[0]!, startZ: fs.position[2]!, supX: ss.position[0]!, supZ: ss.position[2]!, adjust: !!dbg && dbg.debug.stepCount === res.steps.filter((s) => !s.adjust).length && false });
      } else if (e.type === 'footDown') {
        const foot = e.data!.foot as 'l' | 'r';
        const i = openSteps.findIndex((s) => s.foot === foot);
        if (i >= 0) {
          const s = openSteps.splice(i, 1)[0]!;
          const ss = foot === 'l' ? sens.footR : sens.footL;
          res.steps.push({
            foot, liftTime: s.liftTime, landTime: sim, duration: sim - s.liftTime,
            length: Math.hypot((e.data!.x as number) - s.startX, (e.data!.z as number) - s.startZ),
            supportSlide: Math.hypot(ss.position[0]! - s.supX, ss.position[2]! - s.supZ),
            adjust: false,
          });
        }
      } else if (e.type === 'balanceLost') {
        lost = true;
        res.lostTime = sim;
        res.lostReason = String(e.data!.reason);
        res.lostPelvisFrac = (pelY - groundY) / 0.985;
      } else if (e.type === 'balanceRecovered') {
        res.recoveredEvents++;
      }
    }
    // quiet-standing metrics
    if (sim >= 1 && sim <= quietEnd) {
      if (!comRef) {
        comRef = [sens.com[0]!, sens.com[2]!];
        footRef.set([sens.footL.position[0]!, sens.footL.position[1]!, sens.footL.position[2]!, sens.footR.position[0]!, sens.footR.position[1]!, sens.footR.position[2]!]);
      }
      res.comDrift = Math.max(res.comDrift, Math.hypot(sens.com[0]! - comRef[0]!, sens.com[2]! - comRef[1]!));
      res.footSlide = Math.max(res.footSlide,
        Math.hypot(sens.footL.position[0]! - footRef[0]!, sens.footL.position[2]! - footRef[2]!),
        Math.hypot(sens.footR.position[0]! - footRef[3]!, sens.footR.position[2]! - footRef[5]!));
      pelSum += pelY; pelSum2 += pelY * pelY; pelN++;
    }
    // still?
    const speed = Math.hypot(sens.comVel[0]!, sens.comVel[2]!);
    const still = !lost && speed < 0.05 && sens.uprightness > 0.9 && sens.footL.contact && sens.footR.contact;
    if (still) { if (Number.isNaN(stillSince)) stillSince = sim; } else stillSince = NaN;
    const dbg = cap.get();
    if (trace && dbg) {
      tr('t', sim);
      tr('comX', sens.com[0]!); tr('comZ', sens.com[2]!); tr('comY', sens.com[1]!);
      tr('vX', sens.comVel[0]!); tr('vZ', sens.comVel[2]!);
      tr('xiX', sens.com[0]! + sens.comVel[0]! / sens.omega0); tr('xiZ', sens.com[2]! + sens.comVel[2]! / sens.omega0);
      tr('lX', sens.footL.position[0]!); tr('lY', sens.footL.position[1]!); tr('lZ', sens.footL.position[2]!);
      tr('rX', sens.footR.position[0]!); tr('rY', sens.footR.position[1]!); tr('rZ', sens.footR.position[2]!);
      tr('lC', sens.footL.contact ? 1 : 0); tr('rC', sens.footR.contact ? 1 : 0);
      tr('pelY', pelY); { const x = states[PS + 3]!, y = states[PS + 4]!, z = states[PS + 5]!, w = states[PS + 6]!; tr('pelRoll', Math.asin(Math.max(-1, Math.min(1, 2 * (x * y + w * z)))) * 57.3); tr('pelPitch', Math.asin(Math.max(-1, Math.min(1, 2 * (y * z - w * x)))) * -57.3); } tr('pelX', states[PS]!); tr('pelZ', states[PS + 2]!);
      tr('tilt', (sens.tilt * 180) / Math.PI);
      tr('mode', dbg.debug.mode); tr('swing', dbg.debug.swingSide); tr('phase', dbg.debug.swingPhase);
      tr('margin', dbg.debug.predictedMargin); tr('desp', dbg.debug.desperation);
      tr('cmdX', dbg.debug.comCommand[0]!); tr('cmdZ', dbg.debug.comCommand[1]!);
      tr('PcY', dbg.debug.pelvisCommand[1]!);
      tr('refX', dbg.debug.swingRef[0]!); tr('refY', dbg.debug.swingRef[1]!); tr('refZ', dbg.debug.swingRef[2]!);
      tr('tgtX', dbg.debug.swingTarget[0]!); tr('tgtZ', dbg.debug.swingTarget[2]!);
      tr('leanX', dbg.debug.lean[0]!); tr('leanZ', dbg.debug.lean[1]!);
      tr('ltilt', (sens.footL.tilt * 180) / Math.PI); tr('rtilt', (sens.footR.tilt * 180) / Math.PI);
      tr('maxErr', d.maxPoseErrorDeg);
      tr('ikS', dbg.debug.swingIk[0]!); tr('ikH', dbg.debug.swingIk[1]! * 57.3); tr('ikK', dbg.debug.swingIk[2]! * 57.3); tr('ikA', dbg.debug.swingIk[3]! * 57.3);
    }
    if (lost && !ch.behaviours.isRunning('bodyBalance') && sim - res.lostTime > 1.0) break;
  }
  if (!Number.isFinite(firstDisturb)) quietEnd = duration;
  const mean = pelN ? pelSum / pelN : 0;
  res.pelvisHeightStd = pelN ? Math.sqrt(Math.max(0, pelSum2 / pelN - mean * mean)) : 0;
  res.assistMeanForceFrac = assistN ? assistF / assistN / BODY_WEIGHT : 0;
  res.assistMeanTorque = assistN ? assistT / assistN : 0;
  res.behaviourMsMean = behN ? behSum / behN : 0;
  res.stepCount = res.steps.length + openSteps.length;
  const sens = ch.sensors;
  res.finalUpright = !lost && sens.uprightness > 0.9;
  const h = sens.heading;
  const fx = Math.sin(h), fz = Math.cos(h);
  const dx = sens.footL.position[0]! - sens.footR.position[0]!, dz = sens.footL.position[2]! - sens.footR.position[2]!;
  res.finalWidth = dx * fz - dz * fx;
  res.finalOffset = dx * fx + dz * fz;
  if (lost) res.outcome = 'fell';
  else if (!Number.isNaN(stillSince)) {
    res.outcome = res.stepCount > 0 ? 'recovered' : 'noStep';
    res.timeToStill = Number.isFinite(firstDisturb) ? Math.max(0, stillSince - firstDisturb) : 0;
  } else res.outcome = 'unsettled';
  if (trace) res.trace = trace;
  return res;
}

/** Unit vector in the horizontal plane at angle a (rad) from +Z toward +X. */
export function dirVec(a: number, mag: number): Vec3 {
  return [Math.sin(a) * mag, 0, Math.cos(a) * mag];
}

export type { Character };
