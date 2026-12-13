/**
 * Core physics report: the spike's scenarios (A, B, D, E, F, H) re-run through the real
 * World / Character / muscle / Jolt-backend stack (stub sensors + stub behaviour stack),
 * plus the impact quality-policy comparison. Writes reports/core-report.json.
 *   Run: npm run core:report        Subset: CORE_ONLY=A,B,Q,N npm run core:report
 *
 * "muscle m" (spike wording) = ControlFrame tone m and torqueScale m on every joint
 * (spike: stiffness ∝ m, damping ∝ sqrt(m), max torque ∝ m; m = 0 → motors off + friction).
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { performance } from 'node:perf_hooks';
import { STATE_STRIDE, type Vec3 } from '../src/core/types.js';
import { DEG, qAxisAngle, qConj, qMul, qRotate, vCross, vLen, vNorm, vScale, type Q4 } from '../src/core/math.js';
import { createWorldWith, type QualityPolicyOptions } from '../src/world/createWorld.js';
import { createStubBehaviourStack, createStubRng, createStubSensorSystem, type StubBehaviourStack } from '../src/world/stubs.js';
import { createLimitFrames } from '../src/rig/limits.js';
import type { Character, World } from '../src/world/types.js';
import { runStress } from '../tests/core/stressCases.js';

const DT = 1 / 60;
const ONLY = (process.env.CORE_ONLY ?? '').split(',').filter(Boolean);
const runs = (s: string): boolean => ONLY.length === 0 || ONLY.includes(s);
const SPIKE = { A_err: 1.11, B_sep_mm: 9.59, D_rest: 2.4, F_sep_mm: 13.0, H_ms: 0.187, limit: 12.14 };

// ---------------------------------------------------------------------------------------------
const f = (x: number | undefined, d = 2): string => (x === undefined || Number.isNaN(x) ? 'n/a' : !Number.isFinite(x) ? String(x) : x.toFixed(d));
const pad = (s: string, n: number): string => (s.length >= n ? s : s + ' '.repeat(n - s.length));
function table(headers: string[], rows: (string | number)[][]): void {
  const cells = rows.map((r) => r.map((c) => String(c)));
  const w = headers.map((h, i) => Math.max(h.length, ...cells.map((r) => (r[i] ?? '').length)));
  console.log('  ' + headers.map((h, i) => pad(h, w[i]!)).join('  '));
  console.log('  ' + w.map((x) => '-'.repeat(x)).join('  '));
  for (const r of cells) console.log('  ' + r.map((c, i) => pad(c, w[i]!)).join('  '));
}
const rms = (xs: number[]): number => (xs.length ? Math.sqrt(xs.reduce((s, x) => s + x * x, 0) / xs.length) : 0);
const mean = (xs: number[]): number => (xs.length ? xs.reduce((s, x) => s + x, 0) / xs.length : 0);
const pct = (xs: number[], p: number): number => {
  const s = [...xs].sort((a, b) => a - b);
  return s[Math.min(s.length - 1, Math.floor(p * s.length))] ?? 0;
};

interface WorldCfg {
  allowSleep?: boolean;
  quality?: QualityPolicyOptions;
}
async function makeWorld(cfg: WorldCfg = {}): Promise<World> {
  const createWorld = createWorldWith({
    createSensorSystem: createStubSensorSystem,
    createBehaviourStack: createStubBehaviourStack,
    createRng: createStubRng,
    allowSleep: cfg.allowSleep ?? false, // measurement default: sleeping off (as the spike)
    quality: cfg.quality,
  });
  const w = await createWorld();
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [100, 1, 100] }, position: [0, -1, 0], friction: 1 });
  return w;
}
const stackOf = (c: Character): StubBehaviourStack => c.behaviours as StubBehaviourStack;
function setMuscle(c: Character, m: number): void {
  const s = stackOf(c);
  s.frame.tone.fill(m);
  s.frame.torqueScale.fill(m);
}

// per-step metrics -----------------------------------------------------------------------------
interface Tracker {
  nan: boolean;
  peakLin: number;
  peakAng: number;
  peakSep: number;
  peakPen: number;
  peakLimit: number;
  restTime: number;
}
const newTracker = (): Tracker => ({ nan: false, peakLin: 0, peakAng: 0, peakSep: 0, peakPen: 0, peakLimit: 0, restTime: 0 });
const states = new Float32Array(64 * STATE_STRIDE);
function speeds(w: World, c: Character): { lin: number; ang: number; com: number } {
  w.backend.readStates(c.bodies, states);
  let lin = 0, ang = 0, cy = 0;
  for (let i = 0; i < c.rig.partCount; i++) {
    const o = i * STATE_STRIDE;
    lin = Math.max(lin, Math.hypot(states[o + 7]!, states[o + 8]!, states[o + 9]!));
    ang = Math.max(ang, Math.hypot(states[o + 10]!, states[o + 11]!, states[o + 12]!));
    cy += c.rig.partMass[i]! * states[o + 1]!;
  }
  return { lin, ang, com: cy / c.rig.totalMass };
}
function track(w: World, c: Character, t: Tracker, time: number): ReturnType<Character['diagnostics']> & { com: number } {
  const d = c.diagnostics();
  const s = speeds(w, c);
  if (d.hasNaN || !Number.isFinite(s.lin)) t.nan = true;
  t.peakLin = Math.max(t.peakLin, s.lin);
  t.peakAng = Math.max(t.peakAng, s.ang);
  t.peakSep = Math.max(t.peakSep, d.maxJointSeparation);
  t.peakPen = Math.max(t.peakPen, d.maxPenetration);
  t.peakLimit = Math.max(t.peakLimit, d.maxLimitViolationDeg);
  if (s.lin >= 0.05) t.restTime = time;
  return { ...d, com: s.com };
}
const exploded = (t: Tracker): boolean => t.nan || t.peakLin > 50 || t.peakSep > 0.15;

const report: Record<string, unknown> = { generated: new Date().toISOString(), node: process.version };
const verdict: { criterion: string; pass: boolean; value: string }[] = [];

// ---------------------------------------------------------------------------------------------
// A. pinned pose hold
// ---------------------------------------------------------------------------------------------
async function pinnedCharacter(muscle: number): Promise<{ w: World; c: Character }> {
  const w = await makeWorld();
  const tmp = w.spawnCharacter({ position: [0, 0, 0] });
  const lift = 1.3 - tmp.rig.partRestPosition[tmp.rig.pelvis * 3 + 1]!;
  w.removeCharacter(tmp);
  const c = w.spawnCharacter({ position: [0, lift, 0] });
  c.setPinned(c.rig.pelvis, true);
  setMuscle(c, muscle);
  return { w, c };
}
interface HoldResult { steadyMaxErr: number; steadyRmsErr: number; peakSep: number; jitter: number; nan: boolean }
async function poseHold(seconds = 5): Promise<HoldResult> {
  const { w, c } = await pinnedCharacter(1);
  const ends = ['hand_l', 'hand_r', 'foot_l', 'foot_r'].map((n) => c.rig.partIndex(n));
  const steps = Math.round(seconds / DT);
  const t = newTracker();
  const jit: number[] = [];
  const maxE: number[] = [];
  const rmsE: number[] = [];
  for (let i = 0; i < steps; i++) {
    w.step();
    const d = track(w, c, t, (i + 1) * DT);
    if (i >= steps - Math.round(2 / DT)) for (const b of ends) jit.push(Math.hypot(states[b * STATE_STRIDE + 10]!, states[b * STATE_STRIDE + 11]!, states[b * STATE_STRIDE + 12]!));
    if (i >= steps - Math.round(1 / DT)) {
      maxE.push(d.maxPoseErrorDeg);
      rmsE.push(d.rmsPoseErrorDeg);
    }
  }
  w.dispose();
  return { steadyMaxErr: mean(maxE), steadyRmsErr: mean(rmsE), peakSep: t.peakSep, jitter: rms(jit), nan: t.nan };
}

// ---------------------------------------------------------------------------------------------
// B. pose tracking
// ---------------------------------------------------------------------------------------------
type Target = Q4 | number | { dir: Vec3 };
type PoseSpec = { name: string; joints: [string, Target][] };
const X: Vec3 = [1, 0, 0];
const POSES: PoseSpec[] = [
  { name: 'arms overhead', joints: [['shoulder_l', { dir: [0, 1, 0] }], ['shoulder_r', { dir: [0, 1, 0] }]] },
  { name: 'arms fwd 90, elbows 90', joints: [['shoulder_l', qAxisAngle(X, -90 * DEG)], ['shoulder_r', qAxisAngle(X, -90 * DEG)], ['elbow_l', 90], ['elbow_r', 90]] },
  { name: 'hip_l 90 + knee_l 90', joints: [['hip_l', qAxisAngle(X, -90 * DEG)], ['knee_l', 90]] },
  { name: 'spine fwd 30', joints: [['lumbar', qAxisAngle(X, 15 * DEG)], ['thoracic', qAxisAngle(X, 15 * DEG)]] },
];
/** Joint delta D (anatomical) for a pose entry. */
function deltaFor(c: Character, joint: number, v: Target): Q4 {
  const def = c.rig.def.parts[c.rig.jointChild[joint]!]!.joint!;
  if (typeof v === 'number') {
    if (def.type !== 'hinge') throw new Error('number target on a ball joint');
    return qAxisAngle(vNorm(def.axis), v * DEG);
  }
  if ('dir' in v) {
    // minimum-twist swing taking the twist axis (CS X) onto `dir` (as the spike's setJointTargetDirection)
    const fr = createLimitFrames(c.rig)[joint]!;
    const dcs = qRotate(qConj(fr.cs1), vNorm(v.dir));
    const axis = vCross([1, 0, 0], dcs);
    const al = vLen(axis);
    const cosA = Math.max(-1, Math.min(1, dcs[0]));
    const swing: Q4 = al < 1e-9 ? (cosA > 0 ? [0, 0, 0, 1] : [0, 0, 1, 0]) : qAxisAngle(vScale(axis, 1 / al), Math.acos(cosA));
    return qMul(qMul(fr.cs1, swing), qConj(fr.cs2));
  }
  return v;
}
function applyPose(c: Character, pose: PoseSpec | null): void {
  const fr = stackOf(c).frame;
  for (let j = 0; j < c.rig.jointCount; j++) fr.pose.set([0, 0, 0, 1], j * 4);
  if (!pose) return;
  for (const [name, v] of pose.joints) {
    const j = c.rig.jointIndex(name);
    fr.pose.set(deltaFor(c, j, v), j * 4);
  }
}
interface TrackResult { pose: string; settle: number; steadyErr: number; peakSep: number }
async function poseTracking(muscle: number): Promise<TrackResult[]> {
  const { w, c } = await pinnedCharacter(muscle);
  for (let i = 0; i < 60; i++) w.step();
  const out: TrackResult[] = [];
  const W = Math.round(1.5 / DT);
  for (const pose of POSES) {
    applyPose(c, pose);
    const errs: number[] = [];
    let peakSep = 0;
    for (let i = 0; i < W; i++) {
      w.step();
      const d = c.diagnostics();
      errs.push(d.maxPoseErrorDeg);
      peakSep = Math.max(peakSep, d.maxJointSeparation);
    }
    let last = -1;
    errs.forEach((e, i) => {
      if (e > 5) last = i;
    });
    out.push({ pose: pose.name, settle: last === errs.length - 1 ? Infinity : (last + 1) * DT, steadyErr: mean(errs.slice(-15)), peakSep });
  }
  w.dispose();
  return out;
}

// ---------------------------------------------------------------------------------------------
// D, E, F: free runs
// ---------------------------------------------------------------------------------------------
interface FreeResult extends Tracker { toppleTime: number; footSlide1s: number; footTilt1s: number; endSep: number; minCom: number; avgMsPerStep: number; avgSubsteps: number }
async function freeRun(muscle: number, seconds: number, impulse?: { body: string; j: Vec3; at: number }, cfg: WorldCfg = {}): Promise<FreeResult> {
  const w = await makeWorld(cfg);
  const c = w.spawnCharacter();
  setMuscle(c, muscle);
  const feet = [c.rig.footL, c.rig.footR];
  w.backend.readStates(c.bodies, states);
  const foot0 = feet.map((b) => [states[b * STATE_STRIDE]!, states[b * STATE_STRIDE + 2]!] as const);
  const t = newTracker();
  let topple = Infinity, slide = 0, tilt = 0, minCom = Infinity, endSep = 0, ms = 0, subs = 0;
  const steps = Math.round(seconds / DT);
  for (let i = 0; i < steps; i++) {
    if (impulse && i === Math.round(impulse.at / DT)) c.applyImpulse(impulse.body, impulse.j);
    w.step();
    ms += w.timings.total;
    subs += w.backend.lastSubsteps;
    const time = (i + 1) * DT;
    const d = track(w, c, t, time);
    minCom = Math.min(minCom, d.com);
    if (d.com < 0.8 && topple === Infinity) topple = time;
    if (time <= 1 + 1e-9) {
      feet.forEach((b, k) => {
        const o = b * STATE_STRIDE;
        slide = Math.max(slide, Math.hypot(states[o]! - foot0[k]![0], states[o + 2]! - foot0[k]![1]));
        const qx = states[o + 3]!, qz = states[o + 5]!;
        tilt = Math.max(tilt, Math.acos(Math.min(1, 1 - 2 * (qx * qx + qz * qz))) / DEG);
      });
    }
    endSep = d.maxJointSeparation;
  }
  w.dispose();
  return { ...t, toppleTime: topple, footSlide1s: slide, footTilt1s: tilt, endSep, minCom, avgMsPerStep: ms / steps, avgSubsteps: subs / steps };
}

// ---------------------------------------------------------------------------------------------
async function main(): Promise<void> {
  const t0 = performance.now();
  console.log('Core physics report (World + muscles + Jolt backend, stub sensors/behaviours; Node ' + process.version + ', 60 Hz)');
  // JIT warm-up so the first timed scenario is not penalised
  await freeRun(0.3, 1, { body: 'head', j: [0, 0, 60], at: 0.2 });

  let holdA: HoldResult | undefined;
  const sepAB: number[] = [];
  if (runs('A')) {
    console.log('\nA. Pinned pose hold (muscle 1.0, 5 s)');
    holdA = await poseHold();
    table(['steady maxErr deg', 'steady rmsErr deg', 'peak sep mm', 'jitter rad/s (hands/feet, last 2 s)', 'NaN'],
      [[f(holdA.steadyMaxErr), f(holdA.steadyRmsErr), f(holdA.peakSep * 1000, 3), f(holdA.jitter, 4), String(holdA.nan)]]);
    report.A = holdA;
    sepAB.push(holdA.peakSep);
    verdict.push({ criterion: 'A steady pose error <= 3 deg (muscle 1)', pass: holdA.steadyMaxErr <= 3, value: `${f(holdA.steadyMaxErr)} deg (spike ${SPIKE.A_err})` });
  }

  if (runs('B')) {
    console.log('\nB. Pinned pose tracking (1.5 s per pose; settle = last time max joint error > 5 deg)');
    const rows: (string | number)[][] = [];
    const res: Record<string, TrackResult[]> = {};
    for (const m of [1, 0.5]) {
      const r = await poseTracking(m);
      res[`muscle_${m}`] = r;
      for (const x of r) {
        rows.push([m, x.pose, Number.isFinite(x.settle) ? f(x.settle) : 'never', f(x.steadyErr), f(x.peakSep * 1000, 2)]);
        sepAB.push(x.peakSep);
      }
    }
    table(['muscle', 'pose', 'settle s', 'steady maxErr deg', 'peak sep mm'], rows);
    report.B = res;
  }
  if (sepAB.length) {
    const worst = Math.max(...sepAB);
    verdict.push({ criterion: 'maxJointSeparation <= 1 cm in A-B', pass: worst <= 0.01, value: `${f(worst * 1000, 2)} mm (spike A-C ${SPIKE.B_sep_mm} mm)` });
  }

  const sepDEF: number[] = [];
  const limitDEF: number[] = [];
  const nanDEF: boolean[] = [];
  if (runs('D')) {
    console.log('\nD. Limp collapse (muscle 0, 6 s); 2 N*s forward nudge at the chest at t=0 breaks the symmetry');
    const rows: (string | number)[][] = [];
    const res: Record<string, FreeResult> = {};
    for (const [label, imp] of [['no nudge', undefined], ['2 N*s nudge', { body: 'spine_upper', j: [0, 0, 2] as Vec3, at: 0 }]] as const) {
      const r = await freeRun(0, 6, imp);
      res[label] = r;
      rows.push([label, String(r.nan), f(r.peakLin), f(r.peakSep * 1000, 2), f(r.peakPen * 1000, 1), f(r.minCom), r.restTime >= 6 - 1e-9 ? '>6' : f(r.restTime), f(r.peakLimit, 2)]);
    }
    table(['run', 'NaN', 'peak lin m/s', 'peak sep mm', 'max contact depth mm', 'min COM m', 'at rest after s', 'worst limit viol deg'], rows);
    report.D = res;
    const r = res['2 N*s nudge']!;
    sepDEF.push(r.peakSep);
    limitDEF.push(r.peakLimit);
    nanDEF.push(exploded(r));
    verdict.push({ criterion: 'limp ragdoll at rest <= 4 s (D, nudged)', pass: r.restTime <= 4, value: `${f(r.restTime)} s (spike ${SPIKE.D_rest} s)` });
  }

  if (runs('E')) {
    console.log('\nE. Stiff stand without balance controller (muscle 1, 6 s)');
    const rows: (string | number)[][] = [];
    const res: Record<string, FreeResult> = {};
    for (const [label, imp] of [['no push', undefined], ['30 N*s chest push (+Z)', { body: 'spine_upper', j: [0, 0, 30] as Vec3, at: 0 }]] as const) {
      const r = await freeRun(1, 6, imp);
      res[label] = r;
      rows.push([label, Number.isFinite(r.toppleTime) ? f(r.toppleTime) : '>6', f(r.footSlide1s * 1000, 1), f(r.footTilt1s, 2), String(r.nan), f(r.peakLin), f(r.peakSep * 1000, 2), f(r.peakPen * 1000, 1), f(r.peakLimit, 2)]);
      sepDEF.push(r.peakSep);
      limitDEF.push(r.peakLimit);
      nanDEF.push(exploded(r));
    }
    table(['run', 'COM>0.8m for s', 'foot slide 1st s mm', 'foot tilt 1st s deg', 'NaN', 'peak lin m/s', 'peak sep mm', 'max depth mm', 'worst limit viol deg'], rows);
    report.E = res;
  }

  if (runs('F')) {
    console.log('\nF. Impact robustness (impulse +Z at body COM at t=0.2 s, 2.5 s; explosion = NaN, >50 m/s or sep >15 cm). Quality policy ON.');
    const rows: (string | number)[][] = [];
    const res: unknown[] = [];
    const sep150: number[] = [];
    for (const muscle of [1, 0.3]) {
      for (const body of ['spine_upper', 'head', 'hand_l', 'foot_l']) {
        for (const J of [5, 20, 60, 150]) {
          const r = await freeRun(muscle, 2.5, { body, j: [0, 0, J], at: 0.2 });
          const ex = exploded(r);
          rows.push([muscle, body, J, String(r.nan), f(r.peakLin, 1), f(r.peakAng, 1), f(r.peakSep * 1000, 1), f(r.endSep * 1000, 2), f(r.peakPen * 1000, 1), f(r.peakLimit, 1), f(r.avgSubsteps, 2), ex ? 'EXPLODED' : 'ok']);
          res.push({ muscle, body, impulse: J, ...r, exploded: ex });
          if (J === 150) sep150.push(r.peakSep);
          else {
            sepDEF.push(r.peakSep);
            limitDEF.push(r.peakLimit);
            nanDEF.push(ex);
          }
        }
      }
    }
    table(['muscle', 'body', 'J N*s', 'NaN', 'peak lin m/s', 'peak ang rad/s', 'peak sep mm', 'end sep mm', 'max depth mm', 'limit viol deg', 'avg substeps', 'status'], rows);
    report.F = res;
    report.F150 = { worstSep: Math.max(...sep150) };
    console.log(`  150 N*s cases (excluded from verdict): worst peak separation ${f(Math.max(...sep150) * 1000, 1)} mm`);

    console.log('\nF-raw. Same violent impacts with the quality policy OFF (plain 2 substeps), informational');
    const rowsR: (string | number)[][] = [];
    const resR: unknown[] = [];
    for (const muscle of [1, 0.3]) {
      for (const body of ['head', 'hand_l', 'foot_l']) {
        for (const J of [20, 60]) {
          const r = await freeRun(muscle, 2.5, { body, j: [0, 0, J], at: 0.2 }, { quality: { enabled: false } });
          const ex = exploded(r);
          rowsR.push([muscle, body, J, f(r.peakLin, 1), f(r.peakSep * 1000, 1), f(r.endSep * 1000, 2), f(r.peakLimit, 1), ex ? 'EXPLODED' : 'ok']);
          resR.push({ muscle, body, impulse: J, ...r, exploded: ex });
        }
      }
    }
    table(['muscle', 'body', 'J N*s', 'peak lin m/s', 'peak sep mm', 'end sep mm', 'limit viol deg', 'status'], rowsR);
    report.Fraw = resR;
  }
  if (sepDEF.length) {
    const worst = Math.max(...sepDEF);
    verdict.push({ criterion: 'peak maxJointSeparation <= 3 cm in D-F (excl. 150 N*s)', pass: worst <= 0.03, value: `${f(worst * 1000, 1)} mm (spike ${SPIKE.F_sep_mm} mm)` });
  }
  if (nanDEF.length) {
    const n = nanDEF.filter(Boolean).length;
    verdict.push({ criterion: 'no NaN / explosion in D-F (excl. 150 N*s)', pass: n === 0, value: `${n} of ${nanDEF.length} runs` });
  }
  if (limitDEF.length) {
    const wv = Math.max(...limitDEF);
    verdict.push({ criterion: 'joint limit violations <= 5 deg (D-F, excl. 150 N*s)', pass: wv <= 5, value: `${f(wv, 2)} deg (spike ${SPIKE.limit} deg)` });
  }

  if (runs('H')) {
    console.log('\nH. Performance: World.step() wall time at 2 substeps, muscle 1, standing, sleeping allowed (world default);');
    console.log('   120 warm-up + 600 timed steps, every character reset every 150 steps. Per-character split of World.timings.');
    const rows: (string | number)[][] = [];
    const res: unknown[] = [];
    let worst = 0;
    for (const n of [1, 2, 4, 8]) {
      const w = await makeWorld({ allowSleep: true });
      const cs: Character[] = [];
      for (let i = 0; i < n; i++) cs.push(w.spawnCharacter({ position: [i * 1.5, 0, 0] }));
      const totals: number[] = [];
      const acc = { sensors: 0, behaviours: 0, muscles: 0, physics: 0 };
      for (let i = 0; i < 720; i++) {
        if (i % 150 === 0) for (const c of cs) c.reset();
        w.step();
        if (i >= 120) {
          totals.push(w.timings.total);
          acc.sensors += w.timings.sensors;
          acc.behaviours += w.timings.behaviours;
          acc.muscles += w.timings.muscles;
          acc.physics += w.timings.physics;
        }
      }
      const out = new Float32Array(w.bodyViews.length * 7);
      const tr: number[] = [];
      for (let i = 0; i < 300; i++) {
        const a = performance.now();
        w.readPoses(out);
        tr.push(performance.now() - a);
      }
      w.dispose();
      const m = mean(totals);
      worst = Math.max(worst, m / n);
      const per = (x: number): number => x / 600 / n;
      rows.push([n, f(m, 3), f(pct(totals, 0.95), 3), f(m / n, 3), f(per(acc.physics), 3), f(per(acc.sensors), 4), f(per(acc.behaviours), 4), f(per(acc.muscles), 4), f(mean(tr), 4)]);
      res.push({ characters: n, meanMs: m, p95Ms: pct(totals, 0.95), perCharMs: m / n, physicsPerChar: per(acc.physics), sensorsPerChar: per(acc.sensors), behavioursPerChar: per(acc.behaviours), musclesPerChar: per(acc.muscles), readPosesMs: mean(tr) });
    }
    table(['chars', 'mean ms', 'p95 ms', 'mean/char ms', 'physics/char', 'sensors(stub)/char', 'behaviours(stub)/char', 'muscles/char', 'readPoses ms'], rows);
    report.H = res;
    verdict.push({ criterion: 'step cost <= 0.35 ms per character @2 substeps (worst of 1,2,4,8 chars)', pass: worst <= 0.35, value: `${f(worst, 3)} ms (spike ${SPIKE.H_ms} ms)` });
  }

  if (runs('Q')) {
    console.log('\nQ. Quality policy: 60 N*s +Z impulse at t=0.2 s, 6 s run (stand -> fall -> ground). Cost = mean World.step() ms over the');
    console.log('   6 s (best of 3 identical runs, to suppress timer noise). Target: worst limit violation <= 5 deg AND cost <= 0.30 ms/char.');
    const cases: [string, number][] = [['head', 0.3], ['hand_l', 0.3], ['head', 1], ['hand_l', 1]];
    const rows: (string | number)[][] = [];
    const res: unknown[] = [];
    let worstOn = 0, worstCostOnSleep = 0, worstCostOnNoSleep = 0;
    for (const sleep of [true, false]) {
      for (const on of [true, false]) {
        for (const [body, m] of cases) {
          const rr: FreeResult[] = [];
          for (let k = 0; k < 3; k++) rr.push(await freeRun(m, 6, { body, j: [0, 0, 60], at: 0.2 }, { allowSleep: sleep, quality: { enabled: on } }));
          const r = rr[0]!;
          const ms = Math.min(...rr.map((x) => x.avgMsPerStep));
          rows.push([sleep ? 'on' : 'off', on ? 'ON' : 'off', body, m, f(r.peakLimit, 2), f(r.peakSep * 1000, 1), f(ms, 3), f(r.avgSubsteps, 2), r.peakLimit <= 5 && ms <= 0.3 ? 'PASS' : 'FAIL']);
          res.push({ sleep, policy: on, body, muscle: m, limitDeg: r.peakLimit, peakSepMm: r.peakSep * 1000, msPerStep: ms, avgSubsteps: r.avgSubsteps });
          if (on) {
            worstOn = Math.max(worstOn, r.peakLimit);
            if (sleep) worstCostOnSleep = Math.max(worstCostOnSleep, ms);
            else worstCostOnNoSleep = Math.max(worstCostOnNoSleep, ms);
          }
        }
      }
    }
    table(['sleep', 'policy', 'body', 'muscle', 'worst limit deg', 'peak sep mm', 'ms/step (1 char)', 'avg substeps', 'target'], rows);

    // robustness: 16 variants (2 bodies x 2 muscles x 2 times x 2 directions), sleep on
    console.log('\nQ-robust. 16 variants (head/hand_l x muscle 0.3/1 x t=0.2/0.25 s x dir +Z / (0.6,0,0.8)), 60 N*s, 6 s, sleep on');
    const rowsR: (string | number)[][] = [];
    const resR: unknown[] = [];
    for (const on of [true, false]) {
      const lims: number[] = [];
      const costs: number[] = [];
      for (const body of ['head', 'hand_l']) for (const m of [0.3, 1]) for (const at of [0.2, 0.25]) for (const dir of [[0, 0, 1], [0.6, 0, 0.8]] as Vec3[]) {
        const r = await freeRun(m, 6, { body, j: vScale(dir, 60) as Vec3, at }, { allowSleep: true, quality: { enabled: on } });
        lims.push(r.peakLimit);
        costs.push(r.avgMsPerStep);
      }
      rowsR.push([on ? 'ON' : 'off', f(Math.max(...lims), 2), f(mean(lims), 2), `${lims.filter((x) => x > 5).length}/16`, f(mean(costs), 3), f(Math.max(...costs), 3)]);
      resR.push({ policy: on, maxLimitDeg: Math.max(...lims), meanLimitDeg: mean(lims), over5: lims.filter((x) => x > 5).length, meanMs: mean(costs), maxMs: Math.max(...costs) });
    }
    table(['policy', 'max limit deg', 'mean limit deg', 'runs > 5 deg', 'mean ms/step', 'max ms/step'], rowsR);
    report.Q = { cases: res, robust: resR };
    verdict.push({ criterion: 'Q: spike worst cases (60 N*s head/hand) limit violation <= 5 deg with policy', pass: worstOn <= 5, value: `${f(worstOn, 2)} deg` });
    verdict.push({ criterion: 'Q: avg step cost over the 6 s fall <= 0.30 ms/char (sleep on, worst case)', pass: worstCostOnSleep <= 0.3, value: `${f(worstCostOnSleep, 3)} ms` });
    verdict.push({ criterion: 'Q: avg step cost over the 6 s fall <= 0.30 ms/char (sleep off, worst case)', pass: worstCostOnNoSleep <= 0.3, value: `${f(worstCostOnNoSleep, 3)} ms` });
  }

  if (runs('N')) {
    console.log('\nN. Joint-limit stress set (tests/core/stressCases.ts): Q-robust impulses (16), limp / tone-0.3 drops from 0.5-1.5 m');
    console.log('   head-first (straight, 30 deg, twisted), shoulder-first, back-first, face-first (36), 75 kg box on head / upper back of a prone,');
    console.log('   supine or side-lying body (12). Peak limit violation per run, cervical = max(neck, head). Sleep on, policy on.');
    const res = await runStress();
    const rows: (string | number)[][] = [];
    for (const g of ['Q', 'drop', '75 kg']) {
      const x = res.filter((r) => r.name.startsWith(g));
      const worst = x.reduce((a, r) => (r.worst > a.worst ? r : a), x[0]!);
      rows.push([g === '75 kg' ? 'box' : g, x.length, f(Math.max(...x.map((r) => Math.max(r.neck, r.head))), 2), f(worst.worst, 2), worst.worstJoint, worst.name,
        `${x.filter((r) => r.worst > 3).length}/${x.length}`, `${x.filter((r) => r.worst > 5).length}/${x.length}`, f(Math.max(...x.map((r) => r.peakSepMm)), 1), x.filter((r) => r.exploded).length]);
    }
    table(['group', 'runs', 'cervical max deg', 'worst deg', 'joint', 'worst run', '> 3 deg', '> 5 deg', 'peak sep mm', 'exploded'], rows);
    report.N = res;
    const cerv = Math.max(...res.map((r) => Math.max(r.neck, r.head)));
    const any = Math.max(...res.map((r) => r.worst));
    verdict.push({ criterion: 'N: stress set worst joint limit violation <= 5 deg (all joints, all runs)', pass: any <= 5, value: `${f(any, 2)} deg` });
    verdict.push({ criterion: 'N: stress set cervical (neck/head) violation <= 3 deg (target)', pass: cerv <= 3, value: `${f(cerv, 2)} deg` });
  }

  console.log('\nVERDICT');
  table(['criterion', 'result', 'value'], verdict.map((v) => [v.criterion, v.pass ? 'PASS' : 'FAIL', v.value]));
  report.verdict = verdict;
  console.log(`\nTotal report time ${f((performance.now() - t0) / 1000, 1)} s`);
  const here = dirname(fileURLToPath(import.meta.url));
  const outPath = resolve(here, '..', 'reports', 'core-report.json');
  mkdirSync(dirname(outPath), { recursive: true });
  writeFileSync(outPath, JSON.stringify(report, (_k, v) => (typeof v === 'number' && !Number.isFinite(v) ? String(v) : v), 2));
  console.log(`Wrote ${outPath}`);
}

await main();
