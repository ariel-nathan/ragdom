/**
 * Upper-body behaviours report (real physics).
 *   npx tsx scripts/upperbody-report.ts [--only reach,push,momentum,record] [--seeds 1,2,3,4,5]
 *
 * Writes reports/upperbody/:
 *   reach.json      armReach to named body sites: site × hand × posture → distance, contact, time, events
 *   push.json       bodyBalance with / without armsCounterbalance: 8 directions × {20..60} N·s × seeds,
 *                   per run and paired (same push, same seed) differences, plus arm motion metrics
 *   momentum.json   arms' angular momentum about the fall axis vs the rest of the body (pinned pelvis)
 *   traces/*.json   pose traces at 10 Hz (key joint angles, hand and head positions)
 *   rec/*.rec       recordings (harness Recorder / encodeRecording; open in the viewer)
 *
 * Nothing here is tuned against the balancer: bodyBalance runs with its defaults.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { createWorld } from '../src/world/index.js';
import type { Character, World } from '../src/world/types.js';
import { armReach, armsCounterbalance, flinch, getJointAngles, headLook, PRIORITY } from '../src/behaviours/index.js';
import { bodyBalance } from '../src/behaviours/library/index.js';
import { partRestRotationDelta } from '../src/behaviours/bodyFrame.js';
import { Recorder } from '../src/harness/recorder.js';
import { encodeRecording } from '../src/harness/serialize.js';
import { POSTURES, runReachTable, TABLE_SITES, type ReachRow } from '../tests/integration/behaviours/reachTable.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const OUT = join(root, 'reports', 'upperbody');
const STEP = 1 / 60;
const DEG = Math.PI / 180;
type V3 = [number, number, number];

const { values } = parseArgs({ options: { only: { type: 'string' }, seeds: { type: 'string' } } });
const only = new Set((values.only ?? 'reach,push,momentum,record').split(','));
const SEEDS = (values.seeds ?? '1,2,3,4,5').split(',').map(Number);
mkdirSync(join(OUT, 'traces'), { recursive: true });
mkdirSync(join(OUT, 'rec'), { recursive: true });
const write = (name: string, data: unknown): void => writeFileSync(join(OUT, name), JSON.stringify(data, null, 1));
const f1 = (v: number): string => (Number.isFinite(v) ? v.toFixed(1) : '  -');

function ground(world: World): void {
  world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [120, 0.5, 120] }, position: [0, -0.5, 0], friction: 0.9 });
}

/** Relative angular speed (deg/s) of joint j: |ω_child − ω_parent|. */
function jointSpeed(ch: Character, j: number): number {
  const st = ch.sensors.states, c = ch.rig.jointChild[j]!, p = ch.rig.partParent[c]!;
  return Math.hypot(st[13 * c + 10]! - st[13 * p + 10]!, st[13 * c + 11]! - st[13 * p + 11]!, st[13 * c + 12]! - st[13 * p + 12]!) / DEG;
}

/** Hand velocity relative to the chest (rigid-body frame of the chest), m/s, into out. */
function handRelVel(ch: Character, hand: number, chest: number, out: Float64Array): void {
  const st = ch.sensors.states, h = 13 * hand, c = 13 * chest;
  const rx = st[h]! - st[c]!, ry = st[h + 1]! - st[c + 1]!, rz = st[h + 2]! - st[c + 2]!;
  const wx = st[c + 10]!, wy = st[c + 11]!, wz = st[c + 12]!;
  out[0] = st[h + 7]! - (st[c + 7]! + wy * rz - wz * ry);
  out[1] = st[h + 8]! - (st[c + 8]! + wz * rx - wx * rz);
  out[2] = st[h + 9]! - (st[c + 9]! + wx * ry - wy * rx);
}

// ---------------------------------------------------------------- pose traces
const MEAS = new Float32Array(4 * 64);
const QA = new Float64Array(12);
/** Measured joint rotations D_j = A_parent⁻¹ · A_child into a pose array. */
function measuredPose(ch: Character): Float32Array {
  const rig = ch.rig, st = ch.sensors.states;
  for (let j = 0; j < rig.jointCount; j++) {
    const c = rig.jointChild[j]!, p = rig.partParent[c]!;
    partRestRotationDelta(rig, st, p, QA, 0);
    partRestRotationDelta(rig, st, c, QA, 4);
    const [ax, ay, az, aw] = [-QA[0]!, -QA[1]!, -QA[2]!, QA[3]!], [bx, by, bz, bw] = [QA[4]!, QA[5]!, QA[6]!, QA[7]!];
    MEAS[4 * j] = aw * bx + ax * bw + ay * bz - az * by;
    MEAS[4 * j + 1] = aw * by - ax * bz + ay * bw + az * bx;
    MEAS[4 * j + 2] = aw * bz + ax * by - ay * bx + az * bw;
    MEAS[4 * j + 3] = aw * bw - ax * bx - ay * by - az * bz;
  }
  return MEAS;
}
const TRACE_JOINTS = ['lumbar', 'thoracic', 'neck', 'head', 'clavicle_l', 'clavicle_r', 'shoulder_l', 'shoulder_r', 'elbow_l', 'elbow_r', 'wrist_l', 'wrist_r'];
interface Trace { name: string; hz: number; joints: Record<string, string[]>; samples: { t: number; deg: Record<string, number[]>; handL: number[]; handR: number[]; head: number[] }[] }
function newTrace(ch: Character, name: string): Trace {
  const joints: Record<string, string[]> = {};
  for (const n of TRACE_JOINTS) {
    const j = ch.rig.jointIndex(n);
    if (j >= 0) joints[n] = Object.keys(getJointAngles(ch.rig, measuredPose(ch), j));
  }
  return { name, hz: 10, joints, samples: [] };
}
function sampleTrace(tr: Trace, ch: Character, t: number): void {
  const rig = ch.rig, st = ch.sensors.states, pose = measuredPose(ch);
  const deg: Record<string, number[]> = {};
  for (const n of Object.keys(tr.joints)) {
    const a = getJointAngles(rig, pose, rig.jointIndex(n)) as Record<string, number>;
    deg[n] = tr.joints[n]!.map((k) => +(a[k]! / DEG).toFixed(1));
  }
  const pos = (p: number): number[] => [0, 1, 2].map((k) => +st[13 * p + k]!.toFixed(3));
  tr.samples.push({ t: +t.toFixed(2), deg, handL: pos(rig.handL), handR: pos(rig.handR), head: pos(rig.partIndex('head')) });
}

/** One recorded scenario: a world with one character, Recorder each step, trace at 10 Hz. */
async function record(name: string, seconds: number, setup: (world: World) => Character, onStep?: (k: number, ch: Character, world: World) => void): Promise<void> {
  const world = await createWorld({ seed: 7 });
  ground(world);
  const ch = setup(world);
  const steps = Math.round(seconds / STEP);
  const rec = new Recorder(world, { scenario: `upperbody/${name}`, seed: 7, expectedSteps: steps + 1 });
  rec.setMeta({ source: 'scripts/upperbody-report.ts', name });
  const tr = newTrace(ch, name);
  for (let k = 0; k < steps; k++) {
    onStep?.(k, ch, world);
    world.step();
    rec.capture();
    if (k % 6 === 5) sampleTrace(tr, ch, (k + 1) * STEP);
  }
  writeFileSync(join(OUT, 'rec', `${name}.rec`), encodeRecording(rec.finish()));
  write(`traces/${name}.json`, tr);
  world.dispose();
}
function standPinned(world: World): Character {
  const ch = world.spawnCharacter({ position: [0, 0, 0] });
  ch.setPinned('pelvis', true);
  return ch;
}

// ---------------------------------------------------------------- 1. reach table
if (only.has('reach')) {
  const t0 = Date.now();
  const rows: ReachRow[] = await runReachTable({ postures: POSTURES, sites: TABLE_SITES, seconds: 4 });
  write('reach.json', { note: 'dist: hand centre to the contact centre (surface point + hand radius); palm: palm point to the surface point; contact: hand sphere within 1 cm of the target part; time: first time within 2 cm for 0.1 s (s); default params (cooperate: true: an unloaded leg is drawn toward the hand for knee / shin / foot / inner-thigh sites; the standing posture pins the pelvis at 1.3 m, so its feet hang and its legs are unloaded; these worlds have no floor, so the ground posture is a relaxed body in free fall, not lying on a floor; the standing-on-a-floor case with bodyBalanceB underneath is the standing-balanced test in tests/integration/behaviours/reachTable.real.test.ts, with steps, balanceLost, min stability margin, capture-point excursion and trunk lean per row); peakShoulder / peakElbow: peak relative joint speed (deg/s) of either arm; best hand per site x posture is the row within 2 cm and in contact with the smallest distance', rows });
  console.log(`\nreach table (${rows.length} cases, ${((Date.now() - t0) / 1000).toFixed(0)} s): site × hand × posture → dist (cm) / contact / time (s)`);
  const byPosture = new Map<string, ReachRow[]>();
  for (const r of rows) byPosture.set(r.posture, [...(byPosture.get(r.posture) ?? []), r]);
  for (const [p, rs] of byPosture) {
    const ok = rs.filter((r) => r.dist <= 0.02 && r.contact).length;
    console.log(`  ${p.padEnd(8)} ${ok}/${rs.length} within 2 cm with contact; median dist ${f1(100 * median(rs.map((r) => r.dist)))} cm`);
  }
  console.log('  site            hand  | ' + POSTURES.map((p) => p.padEnd(16)).join(' | '));
  const keys = [...new Set(rows.map((r) => `${r.site}|${r.hand}`))];
  for (const key of keys) {
    const [site, hand] = key.split('|');
    const cells = POSTURES.map((p) => {
      const r = rows.find((x) => x.site === site && x.hand === hand && x.posture === p);
      return r ? `${f1(100 * r.dist).padStart(5)} ${r.contact ? 'C' : '-'} ${Number.isNaN(r.time) ? '  -  ' : r.time.toFixed(2)}${r.assist ? ' A' : '  '}` : '';
    });
    console.log(`  ${site!.padEnd(15)} ${hand!.padEnd(5)} | ${cells.map((c) => c.padEnd(16)).join(' | ')}`);
  }
}

// ---------------------------------------------------------------- 2. push matrix
interface PushRun {
  dir: string; mag: number; seed: number; arms: boolean;
  fell: boolean; steps: number; peakTiltDeg: number; timeToStill: number; engaged: boolean;
  peakShoulder: number; peakElbow: number; peakHandSpeed: number; peakHandAcc: number;
}
const DIRS: [string, number, number][] = [['fwd', 0, 1], ['fwd-left', 1, 1], ['left', 1, 0], ['back-left', 1, -1], ['back', 0, -1], ['back-right', -1, -1], ['right', -1, 0], ['fwd-right', -1, 1]];
const MAGS = [20, 30, 40, 50, 60];
if (only.has('push')) {
  const t0 = Date.now();
  const runs: PushRun[] = [];
  for (const seed of SEEDS) {
    for (const arms of [false, true]) {
      const world = await createWorld({ seed });
      ground(world);
      const cases = DIRS.flatMap(([dir, dx, dz]) => MAGS.map((mag) => ({ dir, dx, dz, mag })));
      const chars = cases.map((c, i) => {
        const ch = world.spawnCharacter({ position: [(i % 8) * 5 - 17.5, 0, Math.floor(i / 8) * 5 - 10] });
        ch.behaviours.start(bodyBalance, {}, { priority: PRIORITY.balance });
        if (arms) ch.behaviours.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody });
        const l = Math.hypot(c.dx, c.dz);
        return {
          ch, c, imp: [(c.mag * c.dx) / l, 0, (c.mag * c.dz) / l] as V3,
          r: { dir: c.dir, mag: c.mag, seed, arms, fell: false, steps: 0, peakTiltDeg: 0, timeToStill: NaN, engaged: false, peakShoulder: 0, peakElbow: 0, peakHandSpeed: 0, peakHandAcc: 0 } as PushRun,
          still: 0, prevV: [new Float64Array(3), new Float64Array(3)], accF: [0, 0],
        };
      });
      const rig = chars[0]!.ch.rig;
      const J = ['shoulder_l', 'shoulder_r', 'elbow_l', 'elbow_r'].map((n) => rig.jointIndex(n));
      const chest = rig.partIndex('spine_upper');
      const hv = new Float64Array(3);
      for (let k = 0; k < 360; k++) {
        if (k === 60) for (const x of chars) x.ch.applyImpulse('spine_upper', x.imp);
        world.step();
        for (const x of chars) {
          const s = x.ch.sensors, r = x.r;
          for (const e of x.ch.behaviours.events) {
            if (e.type === 'step') r.steps++;
            if (e.type === 'engaged') r.engaged = true;
          }
          if (k <= 60) continue;
          if (s.states[1]! < 0.6) r.fell = true;
          if (r.fell) continue;
          r.peakTiltDeg = Math.max(r.peakTiltDeg, s.tilt / DEG);
          const v = Math.hypot(s.comVel[0]!, s.comVel[2]!);
          x.still = v < 0.05 ? x.still + STEP : 0;
          if (Number.isNaN(r.timeToStill) && x.still >= 0.5) r.timeToStill = (k - 60) * STEP - 0.5;
          if (k < 60 + 90) {
            r.peakShoulder = Math.max(r.peakShoulder, jointSpeed(x.ch, J[0]!), jointSpeed(x.ch, J[1]!));
            r.peakElbow = Math.max(r.peakElbow, jointSpeed(x.ch, J[2]!), jointSpeed(x.ch, J[3]!));
            for (let h = 0; h < 2; h++) {
              handRelVel(x.ch, h === 0 ? rig.handL : rig.handR, chest, hv);
              r.peakHandSpeed = Math.max(r.peakHandSpeed, Math.hypot(hv[0]!, hv[1]!, hv[2]!));
              const pv = x.prevV[h]!;
              if (k > 61) {
                const a = Math.hypot(hv[0]! - pv[0]!, hv[1]! - pv[1]!, hv[2]! - pv[2]!) / STEP;
                x.accF[h] = x.accF[h]! + (a - x.accF[h]!) * 0.5; // light low-pass (finite differences are noisy)
                r.peakHandAcc = Math.max(r.peakHandAcc, x.accF[h]!);
              }
              pv.set(hv);
            }
          }
        }
      }
      for (const x of chars) runs.push(x.r);
      world.dispose();
    }
  }
  // paired comparison
  const pairs = runs.filter((r) => !r.arms).map((a) => ({ a, b: runs.find((r) => r.arms && r.dir === a.dir && r.mag === a.mag && r.seed === a.seed)! }));
  const saved = pairs.filter((p) => p.a.fell && !p.b.fell).length, lost = pairs.filter((p) => !p.a.fell && p.b.fell).length;
  const both = pairs.filter((p) => !p.a.fell && !p.b.fell);
  const dTilt = both.map((p) => p.b.peakTiltDeg - p.a.peakTiltDeg);
  const dSteps = both.map((p) => p.b.steps - p.a.steps);
  const stillPairs = both.filter((p) => Number.isFinite(p.a.timeToStill) && Number.isFinite(p.b.timeToStill));
  const dStill = stillPairs.map((p) => p.b.timeToStill - p.a.timeToStill);
  // two-sided sign test (normal approximation) on the outcome flips
  const n = saved + lost, z = n > 0 ? (Math.abs(saved - lost) - 1) / Math.sqrt(n) : 0;
  const summary = {
    runs: runs.length, pairs: pairs.length, seeds: SEEDS,
    recoveryRate: { without: rate(runs.filter((r) => !r.arms)), with: rate(runs.filter((r) => r.arms)) },
    outcomeFlips: { savedByArms: saved, lostWithArms: lost, signTestZ: +z.toFixed(2) },
    whenBothRecover: {
      n: both.length,
      peakTiltDeltaDeg: stats(dTilt), stepsDelta: stats(dSteps), timeToStillDeltaS: { ...stats(dStill), n: dStill.length },
    },
    byMagnitude: MAGS.map((m) => ({ mag: m, without: rate(runs.filter((r) => !r.arms && r.mag === m)), with: rate(runs.filter((r) => r.arms && r.mag === m)) })),
    byDirection: DIRS.map(([d]) => ({ dir: d, without: rate(runs.filter((r) => !r.arms && r.dir === d)), with: rate(runs.filter((r) => r.arms && r.dir === d)) })),
    armMotion: (() => {
      const w = runs.filter((r) => r.arms && r.engaged);
      return {
        n: w.length,
        peakShoulderDegS: stats(w.map((r) => r.peakShoulder)), peakElbowDegS: stats(w.map((r) => r.peakElbow)),
        peakHandSpeedMS: stats(w.map((r) => r.peakHandSpeed)), peakHandAccMS2: stats(w.map((r) => r.peakHandAcc)),
        reference: 'protective arm raise: shoulder up to ~500 deg/s, elbow ~400-700 deg/s; reaching hand speed ~1-2 m/s (Flash & Hogan 1985 minimum-jerk profiles; McIlroy & Maki 1995)',
      };
    })(),
  };
  write('push.json', { summary, runs });
  console.log(`\npush matrix (${runs.length} runs, ${((Date.now() - t0) / 1000).toFixed(0)} s): bodyBalance defaults, impulse on the chest at t = 1 s, 5 s after`);
  console.log(`  recovery rate: without arms ${pct(summary.recoveryRate.without)}, with armsCounterbalance ${pct(summary.recoveryRate.with)}`);
  console.log(`  outcome flips (paired): saved by arms ${saved}, lost with arms ${lost} (sign test z = ${z.toFixed(2)})`);
  console.log(`  both recovered (n = ${both.length}): Δpeak tilt ${fmtS(summary.whenBothRecover.peakTiltDeltaDeg, '°')}, Δsteps ${fmtS(summary.whenBothRecover.stepsDelta, '')}, Δtime-to-still ${fmtS(summary.whenBothRecover.timeToStillDeltaS, ' s')} (n = ${dStill.length})`);
  console.log('  by magnitude (N·s): ' + summary.byMagnitude.map((m) => `${m.mag}: ${pct(m.without)} → ${pct(m.with)}`).join(', '));
  console.log('  by direction:       ' + summary.byDirection.map((m) => `${m.dir}: ${pct(m.without)} → ${pct(m.with)}`).join(', '));
  const am = summary.armMotion;
  console.log(`  arm motion (engaged runs, first 1.5 s while up, n = ${am.n}): peak shoulder ${fmtS(am.peakShoulderDegS, ' deg/s')}, elbow ${fmtS(am.peakElbowDegS, ' deg/s')}, hand speed rel. chest ${fmtS(am.peakHandSpeedMS, ' m/s')}, hand acc ${fmtS(am.peakHandAccMS2, ' m/s²')}`);
}

// ---------------------------------------------------------------- 3. angular momentum (pinned pelvis)
if (only.has('momentum')) {
  const out: Record<string, unknown>[] = [];
  // pinned in the air: no support → danger 1 and fallDirection stays at its default (the
  // character's forward), so this is the sagittal windmill only (a lateral fall direction cannot be
  // produced on a pinned, unsupported character without faking sensors)
  for (const [label, yaw] of [['sagittal (fall forward)', 0]] as const) {
    const world = await createWorld({ seed: 3 });
    const ch = world.spawnCharacter({ position: [0, 1, 0], heading: yaw } as never);
    ch.setPinned('pelvis', true);
    ch.behaviours.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody });
    const rig = ch.rig;
    const arm = new Set<number>();
    for (let p = 0; p < rig.partCount; p++) if (rig.partRegion[p] === 'arm_l' || rig.partRegion[p] === 'arm_r') arm.add(p);
    const fd = ch.sensors.fallDirection;
    const La: number[] = [], Lb: number[] = [];
    for (let k = 0; k < 180; k++) {
      world.step();
      const st = ch.sensors.states;
      // fall axis: horizontal, perpendicular to the fall direction (up × fall)
      const ax = fd[2]!, az = -fd[0]!, al = Math.hypot(ax, az) || 1;
      const axis = [ax / al, 0, az / al];
      // whole-body COM
      let M = 0, cx = 0, cy = 0, cz = 0;
      for (let p = 0; p < rig.partCount; p++) { const m = rig.partMass[p]!; M += m; cx += m * st[13 * p]!; cy += m * st[13 * p + 1]!; cz += m * st[13 * p + 2]!; }
      const c = [cx / M, cy / M, cz / M];
      let la = 0, lb = 0;
      for (let p = 0; p < rig.partCount; p++) {
        const s = 13 * p, m = rig.partMass[p]!;
        const r = [st[s]! - c[0]!, st[s + 1]! - c[1]!, st[s + 2]! - c[2]!], v = [st[s + 7]!, st[s + 8]!, st[s + 9]!];
        const L = [m * (r[1]! * v[2]! - r[2]! * v[1]!), m * (r[2]! * v[0]! - r[0]! * v[2]!), m * (r[0]! * v[1]! - r[1]! * v[0]!)];
        // spin: R·diag(I)·Rᵀ·ω
        const I = rig.partInertiaDiag;
        if (I) {
          const qx = st[s + 3]!, qy = st[s + 4]!, qz = st[s + 5]!, qw = st[s + 6]!;
          const w = [st[s + 10]!, st[s + 11]!, st[s + 12]!];
          const wl = rotate([-qx, -qy, -qz, qw], w);
          const sl = [I[3 * p]! * wl[0]!, I[3 * p + 1]! * wl[1]!, I[3 * p + 2]! * wl[2]!];
          const sw = rotate([qx, qy, qz, qw], sl);
          for (let q = 0; q < 3; q++) L[q] = L[q]! + sw[q]!;
        }
        const along = L[0]! * axis[0]! + L[1]! * axis[1]! + L[2]! * axis[2]!;
        if (arm.has(p)) la += along; else lb += along;
      }
      La.push(la); Lb.push(lb);
    }
    world.dispose();
    const win = La.slice(12);
    const res = {
      direction: label,
      armsPeakAbs: +Math.max(...win.map(Math.abs)).toFixed(3), armsRms: +rms(win).toFixed(3),
      restPeakAbs: +Math.max(...Lb.slice(12).map(Math.abs)).toFixed(3), restRms: +rms(Lb.slice(12)).toFixed(3),
      unit: 'kg·m²/s about the whole-body COM, along up × fallDirection',
      reference: 'a 40 N·s chest push ~0.45 m above the COM gives the body ~18 kg·m²/s about the COM',
    };
    out.push(res);
    console.log(`\narms' angular momentum (pinned pelvis, ${label}): arms peak ${res.armsPeakAbs} / rms ${res.armsRms} kg·m²/s; rest of the body peak ${res.restPeakAbs} / rms ${res.restRms} (pelvis pinned). Reference: a 40 N·s push at the chest ≈ 18 kg·m²/s.`);
  }
  write('momentum.json', out);
}

// ---------------------------------------------------------------- 4. recordings + pose traces
if (only.has('record')) {
  const FL: [string, V3][] = [['left', [1, 0.2, 0.3]], ['right', [-1, 0.2, 0.3]], ['front-high', [0, 0.5, 1]], ['front-low', [0, -0.6, 1]]];
  for (const [n, d] of FL) {
    await record(`flinch-${n}`, 2.5, (w) => standPinned(w), (k, ch) => {
      if (k === 30) ch.behaviours.start(flinch, { x: d[0], y: d[1], z: d[2], intensity: 1 }, { fadeIn: 0, priority: PRIORITY.reaction });
    });
  }
  for (const site of ['face', 'head_top', 'chest_l', 'abdomen', 'lower_back', 'forearm_l', 'thigh_front_r', 'knee_l']) {
    await record(`reach-${site}`, 4, (w) => standPinned(w), (k, ch) => {
      if (k === 0) ch.behaviours.start(armReach, { target: 'part', site, hand: 'auto' }, { fadeIn: 0.1, priority: PRIORITY.upperBodyHigh });
    });
  }
  let hl: { setParams?(p: Record<string, unknown>): void } | null = null;
  await record('headlook-sweep', 8, (w) => standPinned(w), (k, ch) => {
    const yaw = 110 * Math.sin((2 * Math.PI * k * STEP) / 8) * DEG, pitch = 30 * Math.sin((2 * Math.PI * k * STEP) / 4) * DEG;
    const p = { mode: 'direction' as const, x: Math.sin(yaw) * Math.cos(pitch), y: Math.sin(pitch), z: Math.cos(yaw) * Math.cos(pitch), drift: 0 };
    if (k === 0) hl = ch.behaviours.start(headLook, p, { fadeIn: 0, priority: PRIORITY.upperBody }) as never;
    else if (k % 6 === 0) hl?.setParams?.(p);
  });
  await record('counterbalance-push', 5, (w) => {
    const ch = w.spawnCharacter({ position: [0, 0, 0] });
    ch.behaviours.start(bodyBalance, {}, { priority: PRIORITY.balance });
    ch.behaviours.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody });
    return ch;
  }, (k, ch) => { if (k === 60) ch.applyImpulse('spine_upper', [0, 0, 40]); });
  console.log(`\nrecordings and traces written to ${join(OUT, 'rec')} and ${join(OUT, 'traces')}`);
}

// ---------------------------------------------------------------- helpers
function median(a: number[]): number { const s = [...a].sort((x, y) => x - y); return s.length ? s[Math.floor(s.length / 2)]! : NaN; }
function rms(a: number[]): number { return Math.sqrt(a.reduce((s, v) => s + v * v, 0) / Math.max(1, a.length)); }
function stats(a: number[]): { mean: number; sd: number; min: number; max: number } {
  if (a.length === 0) return { mean: NaN, sd: NaN, min: NaN, max: NaN };
  const m = a.reduce((s, v) => s + v, 0) / a.length;
  const sd = Math.sqrt(a.reduce((s, v) => s + (v - m) ** 2, 0) / Math.max(1, a.length - 1));
  return { mean: +m.toFixed(3), sd: +sd.toFixed(3), min: +Math.min(...a).toFixed(3), max: +Math.max(...a).toFixed(3) };
}
function rate(rs: PushRun[]): number { return rs.length ? rs.filter((r) => !r.fell).length / rs.length : NaN; }
function pct(v: number): string { return `${(100 * v).toFixed(0)}%`; }
function fmtS(s: { mean: number; sd: number }, u: string): string { return `${s.mean.toFixed(2)} ± ${s.sd.toFixed(2)}${u}`; }
function rotate(q: number[], v: number[]): number[] {
  const [x, y, z, w] = q as [number, number, number, number];
  const tx = 2 * (y * v[2]! - z * v[1]!), ty = 2 * (z * v[0]! - x * v[2]!), tz = 2 * (x * v[1]! - y * v[0]!);
  return [v[0]! + w * tx + y * tz - z * ty, v[1]! + w * ty + z * tx - x * tz, v[2]! + w * tz + x * ty - y * tx];
}
