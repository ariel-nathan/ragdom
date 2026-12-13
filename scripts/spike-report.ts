/**
 * Phase 0 spike report: runs scenarios A-H headless against the Jolt humanoid and prints a
 * table + verdict. Writes reports/spike-report.json.  Run: npm run spike:report
 *
 * Optional: SPIKE_ONLY=A,B,...   to run a subset (verdict only covers what ran).
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { performance } from 'node:perf_hooks';
import {
  createSpikeSimInternal,
  spikeMath,
  type SpikeInternalOptions,
  type SpikeSimInternal,
} from '../src/spike/index.js';
import { probeRagdollApi } from '../src/spike/ragdollProbe.js';

const DT = 1 / 60;
const { qAxisAngleDeg, qIdentity, qConj, qMul } = spikeMath;
const ONLY = (process.env.SPIKE_ONLY ?? '').split(',').filter(Boolean);
const runs = (s: string): boolean => ONLY.length === 0 || ONLY.includes(s);

/**
 * Settings shared by all measurement scenarios (sleeping off so jitter is not hidden).
 * SPIKE_OPTS='{"substeps":4}' overrides spike options in every scenario (exploration only).
 */
const OVERRIDE: SpikeInternalOptions = JSON.parse(process.env.SPIKE_OPTS ?? '{}') as SpikeInternalOptions;
const MEASURE: SpikeInternalOptions = { allowSleeping: false, ...OVERRIDE };

// ---------------------------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------------------------
const f = (x: number | undefined, d = 2): string =>
  x === undefined || Number.isNaN(x) ? 'n/a' : !Number.isFinite(x) ? String(x) : x.toFixed(d);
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
const angSpeed = (sim: SpikeSimInternal, b: number): number => {
  const w = sim.bodyState().angVel;
  return Math.hypot(w[b * 3]!, w[b * 3 + 1]!, w[b * 3 + 2]!);
};

interface Tracker {
  nan: boolean;
  peakLin: number;
  peakAng: number;
  peakSep: number;
  peakPen: number;
  peakLimit: number;
  peakHingeHyper: number;
  peakHingeAxis: number;
  restTime: number; // last time any body moved faster than 0.05 m/s (+dt)
}
const newTracker = (): Tracker => ({
  nan: false, peakLin: 0, peakAng: 0, peakSep: 0, peakPen: 0, peakLimit: 0, peakHingeHyper: 0, peakHingeAxis: 0, restTime: 0,
});
/** Update stability metrics; returns diagnostics. */
function track(sim: SpikeSimInternal, t: Tracker, time: number): Record<string, number> {
  const d = sim.diagnostics();
  if (d.hasNaN) t.nan = true;
  t.peakLin = Math.max(t.peakLin, d.maxLinearSpeed!);
  t.peakAng = Math.max(t.peakAng, d.maxAngularSpeed!);
  t.peakSep = Math.max(t.peakSep, d.maxJointSeparation!);
  t.peakPen = Math.max(t.peakPen, d.groundPenetration!);
  t.peakLimit = Math.max(t.peakLimit, d.maxLimitViolationDeg!);
  t.peakHingeAxis = Math.max(t.peakHingeAxis, d.maxHingeAxisErrorDeg!);
  const m = sim.jointMetrics();
  for (const j of sim.joints) if (j.type === 'hinge') t.peakHingeHyper = Math.max(t.peakHingeHyper, hingeHyperext(sim, j.index, m));
  if (d.maxLinearSpeed! >= 0.05) t.restTime = time;
  return d;
}
/** Hyperextension = hinge angle below its 0 deg (straight) lower limit. */
function hingeHyperext(_sim: SpikeSimInternal, joint: number, m: { hingeAngleDeg: Float64Array }): number {
  return Math.max(0, -m.hingeAngleDeg[joint]!);
}
const exploded = (t: Tracker): boolean => t.nan || t.peakLin > 50 || t.peakSep > 0.15;

const report: Record<string, unknown> = { generated: new Date().toISOString(), node: process.version };
const verdict: { criterion: string; pass: boolean; value: string }[] = [];

// ---------------------------------------------------------------------------------------------
// A. pinned pose hold
// ---------------------------------------------------------------------------------------------
interface HoldResult {
  steadyMaxErr: number;
  steadyRmsErr: number;
  peakSep: number;
  jitter: number;
  nan: boolean;
  worstJoint: string;
}
async function poseHold(opts: SpikeInternalOptions, seconds = 5): Promise<HoldResult> {
  const sim = await createSpikeSimInternal({ ...MEASURE, pinPelvis: true, muscleScale: 1, ...opts });
  const ends = ['hand_l', 'hand_r', 'foot_l', 'foot_r'].map((n) => sim.bodyIndex(0, n));
  const steps = Math.round(seconds / DT);
  const t = newTracker();
  const jitterSamples: number[] = [];
  const maxErrs: number[] = [];
  const rmsErrs: number[] = [];
  let worst = '';
  for (let i = 0; i < steps; i++) {
    sim.step(DT);
    const d = track(sim, t, (i + 1) * DT);
    if (i >= steps - Math.round(2 / DT)) for (const b of ends) jitterSamples.push(angSpeed(sim, b));
    if (i >= steps - Math.round(1 / DT)) {
      maxErrs.push(d.maxPoseErrorDeg!);
      rmsErrs.push(d.rmsPoseErrorDeg!);
    }
  }
  const m = sim.jointMetrics();
  let we = -1;
  for (const j of sim.joints) if (m.poseErrorDeg[j.index]! > we) (we = m.poseErrorDeg[j.index]!), (worst = j.name);
  sim.dispose();
  return { steadyMaxErr: mean(maxErrs), steadyRmsErr: mean(rmsErrs), peakSep: t.peakSep, jitter: rms(jitterSamples), nan: t.nan, worstJoint: worst };
}

// ---------------------------------------------------------------------------------------------
// Poses for B (rotations D in anatomical axes, applied on top of the rest pose)
// ---------------------------------------------------------------------------------------------
type Target = ReturnType<typeof qIdentity> | number | { dir: [number, number, number] };
type PoseSpec = { name: string; joints: [string, Target][] };
const X: [number, number, number] = [1, 0, 0];
const POSES: PoseSpec[] = [
  // Overhead = upper arm pointing straight up, minimum twist (a plain 170 deg rotation about X
  // would carry ~36 deg of implicit humeral twist past the twist limit, see report notes).
  { name: 'arms overhead', joints: [['shoulder_l', { dir: [0, 1, 0] }], ['shoulder_r', { dir: [0, 1, 0] }]] },
  {
    name: 'arms fwd 90, elbows 90',
    joints: [['shoulder_l', qAxisAngleDeg(X, -90)], ['shoulder_r', qAxisAngleDeg(X, -90)], ['elbow_l', 90], ['elbow_r', 90]],
  },
  { name: 'hip_l 90 + knee_l 90', joints: [['hip_l', qAxisAngleDeg(X, -90)], ['knee_l', 90]] },
  { name: 'spine fwd 30', joints: [['lumbar', qAxisAngleDeg(X, 15)], ['thoracic', qAxisAngleDeg(X, 15)]] },
];
function applyPose(sim: SpikeSimInternal, pose: PoseSpec, character = 0): number {
  sim.resetTargets();
  let clamp = 0;
  for (const [name, v] of pose.joints) {
    const ji = sim.jointIndex(character, name);
    if (typeof v === 'number') sim.setHingeTarget(ji, (v * Math.PI) / 180);
    else if ('dir' in v) sim.setJointTargetDirection(ji, v.dir);
    else sim.setJointTarget(ji, v);
    clamp = Math.max(clamp, sim.targetClampDeg(ji));
  }
  return clamp;
}

interface TrackResult {
  pose: string;
  settle: number;
  steadyErr: number;
  worstJoint: string;
  clampDeg: number;
  peakSep: number;
}
async function poseTracking(muscle: number, opts: SpikeInternalOptions = {}): Promise<TrackResult[]> {
  const sim = await createSpikeSimInternal({ ...MEASURE, pinPelvis: true, muscleScale: muscle, ...opts });
  // settle in rest pose first
  for (let i = 0; i < 60; i++) sim.step(DT);
  const out: TrackResult[] = [];
  const W = Math.round(1.5 / DT);
  for (const pose of POSES) {
    const clamp = applyPose(sim, pose);
    const errs: number[] = [];
    let peakSep = 0;
    for (let i = 0; i < W; i++) {
      sim.step(DT);
      const d = sim.diagnostics();
      errs.push(d.maxPoseErrorDeg!);
      peakSep = Math.max(peakSep, d.maxJointSeparation!);
    }
    let lastAbove = -1;
    errs.forEach((e, i) => {
      if (e > 5) lastAbove = i;
    });
    const settle = lastAbove === errs.length - 1 ? Infinity : (lastAbove + 1) * DT;
    const m = sim.jointMetrics();
    let we = -1, worst = '';
    for (const j of sim.joints) if (m.poseErrorDeg[j.index]! > we) (we = m.poseErrorDeg[j.index]!), (worst = j.name);
    out.push({ pose: pose.name, settle, steadyErr: mean(errs.slice(-15)), worstJoint: `${worst} ${f(we, 1)}`, clampDeg: clamp, peakSep });
  }
  sim.dispose();
  return out;
}

// ---------------------------------------------------------------------------------------------
// Free-standing runs (D, E, F)
// ---------------------------------------------------------------------------------------------
interface FreeResult extends Tracker {
  toppleTime: number;
  footSlide1s: number;
  footTilt1s: number;
  endSep: number;
  minCom: number;
}
async function freeRun(
  opts: SpikeInternalOptions,
  seconds: number,
  impulse?: { body: string; j: [number, number, number]; at: number },
): Promise<FreeResult> {
  const sim = await createSpikeSimInternal({ ...MEASURE, ...opts });
  const feet = ['foot_l', 'foot_r'].map((n) => sim.bodyIndex(0, n));
  const s0 = sim.bodyState();
  const foot0 = feet.map((b) => [s0.pos[b * 3]!, s0.pos[b * 3 + 2]!] as const);
  const t = newTracker();
  let topple = Infinity, slide = 0, tilt = 0, minCom = Infinity, endSep = 0;
  const steps = Math.round(seconds / DT);
  for (let i = 0; i < steps; i++) {
    if (impulse && i === Math.round(impulse.at / DT)) sim.applyImpulse(sim.bodyIndex(0, impulse.body), impulse.j);
    sim.step(DT);
    const time = (i + 1) * DT;
    const d = track(sim, t, time);
    minCom = Math.min(minCom, d.comHeight!);
    if (d.comHeight! < 0.8 && topple === Infinity) topple = time;
    if (time <= 1 + 1e-9) {
      const s = sim.bodyState();
      feet.forEach((b, k) => {
        slide = Math.max(slide, Math.hypot(s.pos[b * 3]! - foot0[k]![0], s.pos[b * 3 + 2]! - foot0[k]![1]));
        // tilt = angle of the foot's local up axis from world up
        const qx = s.rot[b * 4]!, qz = s.rot[b * 4 + 2]!;
        tilt = Math.max(tilt, (Math.acos(Math.min(1, 1 - 2 * (qx * qx + qz * qz))) * 180) / Math.PI);
      });
    }
    endSep = d.maxJointSeparation!;
  }
  sim.dispose();
  return { ...t, toppleTime: topple, footSlide1s: slide, footTilt1s: tilt, endSep, minCom };
}

// ---------------------------------------------------------------------------------------------
async function main(): Promise<void> {
  const t0 = performance.now();
  console.log('Jolt humanoid spike report  (jolt-physics 1.1.2, Node ' + process.version + ', 60 Hz)');
  const base = await createSpikeSimInternal({ ...OVERRIDE });
  console.log('Default options: ' + JSON.stringify(base.options));
  console.log(`Bodies per character: ${base.bodiesPerCharacter}, joints per character: ${base.joints.length}`);
  report.options = base.options;
  base.dispose();

  // ---------------- A
  let holdA: HoldResult | undefined;
  if (runs('A')) {
    console.log('\nA. Pinned pose hold (muscle 1.0, 5 s)');
    holdA = await poseHold({});
    table(
      ['steady maxErr deg', 'steady rmsErr deg', 'worst joint', 'peak sep mm', 'jitter rad/s (hands/feet, last 2 s)', 'NaN'],
      [[f(holdA.steadyMaxErr), f(holdA.steadyRmsErr), holdA.worstJoint, f(holdA.peakSep * 1000, 3), f(holdA.jitter, 4), String(holdA.nan)]],
    );
    report.A = holdA;
    verdict.push({ criterion: 'A steady pose error <= 3 deg (muscle 1)', pass: holdA.steadyMaxErr <= 3, value: `${f(holdA.steadyMaxErr)} deg` });
  }

  // ---------------- B
  const sepABC: number[] = holdA ? [holdA.peakSep] : [];
  if (runs('B')) {
    console.log('\nB. Pinned pose tracking (1.5 s per pose; settle = last time max joint error > 5 deg)');
    const rowsB: (string | number)[][] = [];
    const resB: Record<string, TrackResult[]> = {};
    for (const m of [1, 0.5]) {
      const r = await poseTracking(m);
      resB[`muscle_${m}`] = r;
      for (const x of r) {
        rowsB.push([m, x.pose, Number.isFinite(x.settle) ? f(x.settle) : 'never', f(x.steadyErr), x.worstJoint, f(x.clampDeg, 1), f(x.peakSep * 1000, 2)]);
        sepABC.push(x.peakSep);
      }
    }
    table(['muscle', 'pose', 'settle s', 'steady maxErr deg', 'worst joint (deg)', 'target clamp deg', 'peak sep mm'], rowsB);
    report.B = resB;
  }

  // ---------------- C
  let stiffestStable = 1;
  const sepSweep: number[] = [];
  if (runs('C') || runs('G')) {
    console.log('\nC. Stiffness sweep, pinned hold 5 s.  quiet = no NaN, sep <= 1 cm, hand/foot jitter <= 0.05 rad/s');
    const rowsC: (string | number)[][] = [];
    const resC: unknown[] = [];
    const mults = [0.25, 1, 4, 16, 64, 256];
    const freqs = [2, 4, 8, 16, 32, 64];
    const stableRange: Record<string, string> = {};
    for (const sub of [1, 2, 4]) {
      const quietS: number[] = [];
      for (const k of mults) {
        const r = await poseHold({ substeps: sub, driveMode: 'stiffness', stiffnessMultiplier: k });
        const quiet = !r.nan && r.peakSep <= 0.01 && r.jitter <= 0.05;
        if (quiet) quietS.push(k);
        if (sub === 2 && quiet) stiffestStable = Math.max(stiffestStable, k);
        rowsC.push([sub, 'stiffness', `x${k}`, f(r.steadyMaxErr), f(r.peakSep * 1000, 3), f(r.jitter, 4), r.nan ? 'NaN' : quiet ? 'quiet' : 'JITTER/DRIFT']);
        resC.push({ substeps: sub, mode: 'stiffness', mult: k, ...r, quiet });
        // Only the shipped drive level (x1) counts for the A-C separation criterion; the other
        // levels are deliberately pushed past stability to find the edge.
        if (k === 1) sepABC.push(r.peakSep);
        else sepSweep.push(r.peakSep);
      }
      const quietF: number[] = [];
      for (const hz of freqs) {
        const r = await poseHold({ substeps: sub, driveMode: 'frequency', frequencyHz: hz });
        const quiet = !r.nan && r.peakSep <= 0.01 && r.jitter <= 0.05;
        if (quiet) quietF.push(hz);
        rowsC.push([sub, 'frequency', `${hz} Hz`, f(r.steadyMaxErr), f(r.peakSep * 1000, 3), f(r.jitter, 4), r.nan ? 'NaN' : quiet ? 'quiet' : 'JITTER/DRIFT']);
        resC.push({ substeps: sub, mode: 'frequency', hz, ...r, quiet });
        sepSweep.push(r.peakSep);
      }
      stableRange[`substeps_${sub}`] =
        `stiffness x${quietS.length ? Math.min(...quietS) : '-'}..x${quietS.length ? Math.max(...quietS) : '-'} quiet; ` +
        `frequency ${quietF.length ? Math.min(...quietF) : '-'}..${quietF.length ? Math.max(...quietF) : '-'} Hz quiet`;
    }
    table(['substeps', 'mode', 'level', 'steady maxErr deg', 'peak sep mm', 'jitter rad/s', 'status'], rowsC);
    console.log('  Quiet range (tested levels only): ' + JSON.stringify(stableRange, null, 1));
    report.C = { rows: resC, stableRange };
  }
  if (sepABC.length) {
    const worst = Math.max(...sepABC);
    verdict.push({
      criterion: 'maxJointSeparation <= 1 cm in A-C (C: default drive x1 at 1/2/4 substeps)',
      pass: worst <= 0.01,
      value: `${f(worst * 1000, 2)} mm` + (sepSweep.length ? ` (whole sweep incl. over-stiff/frequency levels: ${f(Math.max(...sepSweep) * 1000, 2)} mm)` : ''),
    });
  }

  // ---------------- D
  const sepDEF: number[] = [];
  const limitDEFG: number[] = [];
  const nanDEFG: boolean[] = [];
  if (runs('D')) {
    console.log('\nD. Limp collapse (muscle 0, 6 s). A 2 N*s forward nudge at the chest at t=0 breaks the perfect symmetry.');
    const rowsD: (string | number)[][] = [];
    const resD: Record<string, FreeResult> = {};
    for (const [label, imp] of [
      ['no nudge', undefined],
      ['2 N*s nudge', { body: 'spine_upper', j: [0, 0, 2] as [number, number, number], at: 0 }],
    ] as const) {
      const r = await freeRun({ muscleScale: 0 }, 6, imp);
      resD[label] = r;
      rowsD.push([label, String(r.nan), f(r.peakLin), f(r.peakSep * 1000, 2), f(r.peakPen * 1000, 1), f(r.minCom), r.restTime >= 6 - 1e-9 ? '>6' : f(r.restTime), f(r.peakLimit, 2), f(r.peakHingeHyper, 2), f(r.peakHingeAxis, 2)]);
    }
    table(['run', 'NaN', 'peak lin m/s', 'peak sep mm', 'max penetration mm', 'min COM m', 'at rest after s', 'worst limit viol deg', 'hinge limit viol deg', 'hinge axis drift deg'], rowsD);
    report.D = resD;
    const r = resD['2 N*s nudge']!;
    sepDEF.push(r.peakSep);
    limitDEFG.push(r.peakLimit);
    nanDEFG.push(exploded(r));
    verdict.push({ criterion: 'limp ragdoll at rest <= 4 s (D, nudged)', pass: r.restTime <= 4, value: `${f(r.restTime)} s` });
  }

  // ---------------- E
  if (runs('E')) {
    console.log('\nE. Stiff stand without balance controller (muscle 1, 6 s)');
    const rowsE: (string | number)[][] = [];
    const resE: Record<string, FreeResult> = {};
    for (const [label, imp] of [
      ['no push', undefined],
      ['30 N*s chest push (+Z)', { body: 'spine_upper', j: [0, 0, 30] as [number, number, number], at: 0 }],
    ] as const) {
      const r = await freeRun({ muscleScale: 1 }, 6, imp);
      resE[label] = r;
      rowsE.push([label, Number.isFinite(r.toppleTime) ? f(r.toppleTime) : '>6', f(r.footSlide1s * 1000, 1), f(r.footTilt1s, 2), String(r.nan), f(r.peakLin), f(r.peakSep * 1000, 2), f(r.peakPen * 1000, 1), f(r.peakLimit, 2)]);
      sepDEF.push(r.peakSep);
      limitDEFG.push(r.peakLimit);
      nanDEFG.push(exploded(r));
    }
    table(['run', 'COM>0.8m for s', 'foot slide 1st s mm', 'foot tilt 1st s deg', 'NaN', 'peak lin m/s', 'peak sep mm', 'max pen mm', 'worst limit viol deg'], rowsE);
    report.E = resE;
  }

  // ---------------- F
  if (runs('F')) {
    console.log('\nF. Impact robustness (impulse +Z at body COM at t=0.2 s, 2.5 s total; explosion = >50 m/s or sep >15 cm)');
    const rowsF: (string | number)[][] = [];
    const resF: unknown[] = [];
    const sep150: number[] = [];
    for (const muscle of [1, 0.3]) {
      for (const body of ['spine_upper', 'head', 'hand_l', 'foot_l']) {
        for (const J of [5, 20, 60, 150]) {
          const r = await freeRun({ muscleScale: muscle }, 2.5, { body, j: [0, 0, J], at: 0.2 });
          const ex = exploded(r);
          rowsF.push([muscle, body, J, String(r.nan), f(r.peakLin, 1), f(r.peakAng, 1), f(r.peakSep * 1000, 1), f(r.endSep * 1000, 2), f(r.peakPen * 1000, 1), f(r.peakLimit, 1), ex ? 'EXPLODED' : 'ok']);
          resF.push({ muscle, body, impulse: J, ...r, exploded: ex });
          if (J === 150) sep150.push(r.peakSep);
          else {
            sepDEF.push(r.peakSep);
            limitDEFG.push(r.peakLimit);
            nanDEFG.push(ex);
          }
        }
      }
    }
    table(['muscle', 'body', 'J N*s', 'NaN', 'peak lin m/s', 'peak ang rad/s', 'peak sep mm', 'end sep mm', 'max pen mm', 'limit viol deg', 'status'], rowsF);
    report.F = resF;
    report.F150 = { worstSep: Math.max(...sep150) };
    console.log(`  150 N*s cases (excluded from verdict): worst peak separation ${f(Math.max(...sep150) * 1000, 1)} mm`);

    // Raw backend behaviour: same violent cases with the adaptive impact substepping switched off.
    console.log('\nF-raw. Same impacts with impactBoost disabled (plain 2 substeps) - raw Jolt behaviour, informational');
    const rowsR: (string | number)[][] = [];
    const resR: unknown[] = [];
    for (const muscle of [1, 0.3]) {
      for (const body of ['head', 'hand_l', 'foot_l']) {
        for (const J of [20, 60]) {
          const r = await freeRun({ muscleScale: muscle, impactBoost: null }, 2.5, { body, j: [0, 0, J], at: 0.2 });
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
    verdict.push({ criterion: 'peak maxJointSeparation <= 3 cm in D-F (excl. 150 N*s)', pass: worst <= 0.03, value: `${f(worst * 1000, 1)} mm` });
  }

  // ---------------- G
  if (runs('G')) {
    console.log(`\nG. Mass-ratio stress: pinned, wrists+ankles at stiffness x${stiffestStable} (stiffest quiet level from C @2 substeps), left arm alternating targets at 2 Hz for 4 s`);
    const rowsG: (string | number)[][] = [];
    const resG: unknown[] = [];
    for (const mult of [1, stiffestStable]) {
      const sim = await createSpikeSimInternal({ ...MEASURE, pinPelvis: true, muscleScale: 1 });
      for (const n of ['wrist_l', 'wrist_r', 'ankle_l', 'ankle_r']) sim.setJointStiffnessMultiplier(sim.jointIndex(0, n), mult);
      const sh = sim.jointIndex(0, 'shoulder_l');
      const el = sim.jointIndex(0, 'elbow_l');
      const wr = sim.jointIndex(0, 'wrist_l');
      const hand = sim.bodyIndex(0, 'hand_l');
      const fore = sim.bodyIndex(0, 'forearm_l');
      const t = newTracker();
      const rel: number[] = [];
      const wErr: number[] = [];
      let wSep = 0;
      for (let i = 0; i < 240; i++) {
        if (i % 15 === 0) {
          const fwd = (i / 15) % 2 === 0;
          sim.setJointTarget(sh, qAxisAngleDeg(X, fwd ? -100 : 40));
          sim.setHingeTarget(el, fwd ? 0.2 : 1.4);
        }
        sim.step(DT);
        track(sim, t, (i + 1) * DT);
        const s = sim.bodyState();
        rel.push(Math.hypot(s.angVel[hand * 3]! - s.angVel[fore * 3]!, s.angVel[hand * 3 + 1]! - s.angVel[fore * 3 + 1]!, s.angVel[hand * 3 + 2]! - s.angVel[fore * 3 + 2]!));
        const m = sim.jointMetrics();
        wErr.push(m.poseErrorDeg[wr]!);
        wSep = Math.max(wSep, m.separation[wr]!);
      }
      sim.dispose();
      rowsG.push([`x${mult}`, String(t.nan), f(t.peakLin, 1), f(wSep * 1000, 2), f(t.peakSep * 1000, 2), f(rms(wErr), 2), f(Math.max(...wErr), 2), f(rms(rel), 3)]);
      resG.push({ mult, ...t, wristSep: wSep, wristErrRms: rms(wErr), wristErrMax: Math.max(...wErr), handRelAngRms: rms(rel) });
      nanDEFG.push(exploded(t));
      limitDEFG.push(t.peakLimit);
    }
    table(['wrist/ankle k', 'NaN', 'peak lin m/s', 'wrist sep max mm', 'any sep max mm', 'wrist err rms deg', 'wrist err max deg', 'hand-vs-forearm ang vel rms rad/s'], rowsG);
    report.G = resG;
  }
  if (nanDEFG.length) {
    const n = nanDEFG.filter(Boolean).length;
    verdict.push({ criterion: 'no NaN / explosion in D-G (excl. 150 N*s)', pass: n === 0, value: `${n} of ${nanDEFG.length} runs` });
  }
  if (limitDEFG.length) {
    const w = Math.max(...limitDEFG);
    verdict.push({ criterion: 'joint limit violations <= 5 deg (D-G, excl. 150 N*s)', pass: w <= 5, value: `${f(w, 2)} deg` });
  }

  // ---------------- H
  if (runs('H')) {
    console.log('\nH. Performance: step(1/60) wall time, 120 warm-up + 600 timed steps, reset() every 150 steps');
    const rowsH: (string | number)[][] = [];
    const resH: unknown[] = [];
    let worstPerChar2 = 0;
    for (const n of [1, 2, 4, 8]) {
      for (const sub of [1, 2, 4]) {
        const sim = await createSpikeSimInternal({ ...OVERRIDE, characters: n, substeps: sub, muscleScale: 1 });
        const times: number[] = [];
        for (let i = 0; i < 720; i++) {
          if (i % 150 === 0) sim.reset();
          const a = performance.now();
          sim.step(DT);
          const b = performance.now();
          if (i >= 120) times.push(b - a);
        }
        // JS-side overhead: update every motor target + read the frame.
        const frame = new Float32Array(sim.bodies.length * 7);
        const tTargets: number[] = [];
        const tRead: number[] = [];
        const qa = qAxisAngleDeg(X, -10);
        const qb = qAxisAngleDeg(X, -12);
        for (let i = 0; i < 300; i++) {
          const q = i % 2 ? qa : qb;
          const a = performance.now();
          for (const j of sim.joints) {
            if (j.type === 'hinge') sim.setHingeTarget(j.index, 0.1 + (i % 2) * 0.01);
            else sim.setJointTarget(j.index, q);
          }
          const b = performance.now();
          sim.readFrame(frame);
          const c = performance.now();
          tTargets.push(b - a);
          tRead.push(c - b);
        }
        const active = sim.diagnostics().numActiveBodies;
        sim.dispose();
        const m = mean(times);
        if (sub === 2) worstPerChar2 = Math.max(worstPerChar2, m / n);
        rowsH.push([n, sub, f(m, 3), f(pct(times, 0.95), 3), f(m / n, 3), f(mean(tTargets), 4), f(mean(tRead), 4), active ?? -1]);
        resH.push({ characters: n, substeps: sub, meanMs: m, p95Ms: pct(times, 0.95), perCharMs: m / n, targetsMs: mean(tTargets), readFrameMs: mean(tRead) });
      }
    }
    table(['chars', 'substeps', 'mean ms', 'p95 ms', 'mean/char ms', 'set all targets ms', 'readFrame ms', 'active bodies'], rowsH);
    console.log('  (Node WASM timings are a proxy for browser timings; the single-threaded wasm-compat build is used.)');
    report.H = resH;
    verdict.push({ criterion: 'step cost <= 0.35 ms per character @2 substeps (worst of 1,2,4,8 chars)', pass: worstPerChar2 <= 0.35, value: `${f(worstPerChar2, 3)} ms` });
  }

  // ---------------- Route 2 probe
  if (runs('R')) {
    console.log('\nR. Built-in Ragdoll route probe (3-part chain: kinematic root -> swing-twist -> hinge, target hinge 60 deg)');
    const viaPose = await probeRagdollApi('pose');
    const direct = await probeRagdollApi('direct');
    table(
      ['drive', 'hinge angle deg (target 60)', 'swing-twist err deg (target 0)', 'masses before', 'masses after Stabilize()'],
      [
        ['DriveToPoseUsingMotors', f(viaPose.hingeAngleAfterDriveDeg, 1), f(viaPose.swingTwistErrorAfterDriveDeg, 1), viaPose.massesBefore.map((m) => f(m)).join('/'), viaPose.massesAfterStabilize.map((m) => f(m)).join('/')],
        ['per-constraint motors', f(direct.hingeAngleAfterDriveDeg, 1), f(direct.swingTwistErrorAfterDriveDeg, 1), '', ''],
      ],
    );
    report.R = { viaPose, direct };
  }

  // ---------------- verdict
  console.log('\nVERDICT');
  table(['criterion', 'result', 'value'], verdict.map((v) => [v.criterion, v.pass ? 'PASS' : 'FAIL', v.value]));
  report.verdict = verdict;
  console.log(`\nTotal report time ${f((performance.now() - t0) / 1000, 1)} s`);

  const here = dirname(fileURLToPath(import.meta.url));
  const outPath = resolve(here, '..', 'reports', 'spike-report.json');
  mkdirSync(dirname(outPath), { recursive: true });
  writeFileSync(outPath, JSON.stringify(report, (_k, v) => (typeof v === 'number' && !Number.isFinite(v) ? String(v) : v), 2));
  console.log(`Wrote ${outPath}`);
}

void qConj;
void qMul;
await main();
