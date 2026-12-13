/**
 * bodyBalance report: runs the push-recovery battery on the real world (Jolt) and
 * prints an outcome matrix (direction × impulse, seeds 1–3), the other scenario
 * families (hit locations, shoves, double pushes, terrain, weakened character),
 * a ≥200-case random robustness sweep and motion-quality statistics. Writes
 * reports/balance-report.json.
 *
 *   npx tsx scripts/balance-report.ts [--jobs N] [--quick] [--stages-only]
 *
 * First the bottom-up stages (main thread, each its own world): S1 swing tracking with the
 * pelvis pinned, S2 single-leg stance, S3 voluntary steps (tests/integration/balance/stages.ts),
 * with the task's targets; then the push battery.
 *
 * Cases run on worker threads (each case has its own world and seed), results are
 * assembled in plan order, so the output does not depend on the job count.
 * Judging follows the acceptance targets of the task; nothing here is tuned to the
 * controller (thresholds are the task's numbers).
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { availableParallelism } from 'node:os';
import { isMainThread, parentPort, Worker } from 'node:worker_threads';
import { runCase, dirVec, type CaseResult, type CaseSpec } from '../tests/integration/balance/run.js';
import { runS1, runS2, runS3, S1_CASES, S3_CASES, type S1Result, type S2Result, type S3Result } from '../tests/integration/balance/stages.js';

const DIRS = [0, 45, 90, 135, 180, 225, 270, 315];
const DIR_NAME: Record<number, string> = { 0: 'F', 45: 'FL', 90: 'L', 135: 'BL', 180: 'B', 225: 'BR', 270: 'R', 315: 'FR' };
const MAGS = [15, 30, 45, 60, 75, 100, 150];
const SEEDS = [1, 2, 3];

interface Task {
  readonly family: string;
  readonly label: string;
  readonly spec: CaseSpec;
  readonly meta: Record<string, number | string>;
}

type Slim = Omit<CaseResult, 'trace'>;
interface Done { readonly task: Task; readonly r: Slim; readonly wallMs: number }

const rad = (d: number): number => (d * Math.PI) / 180;

function push(dirDeg: number, mag: number, part = 'spine_upper', time = 1): CaseSpec['pushes'] {
  return [{ time, part, impulse: dirVec(rad(dirDeg), mag) }];
}

/** Small deterministic PRNG for the random sweep (mulberry32). */
function prng(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function plan(quick: boolean): Task[] {
  const tasks: Task[] = [];
  const seeds = quick ? [1] : SEEDS;
  for (const seed of seeds) {
    tasks.push({ family: 'quiet', label: `quiet s${seed}`, spec: { seed, duration: 30 }, meta: { seed } });
  }
  for (const mag of MAGS) for (const dir of DIRS) for (const seed of seeds) {
    tasks.push({
      family: 'matrix', label: `${mag}Ns ${DIR_NAME[dir]} s${seed}`,
      spec: { seed, duration: mag >= 60 ? 6 : 5, pushes: push(dir, mag) }, meta: { mag, dir, seed },
    });
  }
  for (const part of ['head', 'pelvis', 'upperarm_l', 'thigh_l', 'shin_l']) for (const mag of [30, 60]) for (const dir of [0, 90, 180]) {
    tasks.push({ family: 'parts', label: `${part} ${mag}Ns ${DIR_NAME[dir]}`, spec: { seed: 1, duration: 5, pushes: push(dir, mag, part) }, meta: { part, mag, dir } });
  }
  for (const dir of [0, 90, 180, 270]) {
    tasks.push({
      family: 'shove', label: `shove 150N 0.6s ${DIR_NAME[dir]}`,
      spec: { seed: 1, duration: 5, shoves: [{ t0: 1, t1: 1.6, part: 'spine_upper', force: dirVec(rad(dir), 150) }] }, meta: { dir },
    });
  }
  for (const [d1, d2] of [[0, 0], [0, 180], [90, 90], [90, 270]] as const) {
    tasks.push({
      family: 'double', label: `40+40Ns ${DIR_NAME[d1]}+${DIR_NAME[d2]} (0.35 s)`,
      spec: { seed: 1, duration: 5, pushes: [{ time: 1, part: 'spine_upper', impulse: dirVec(rad(d1), 40) }, { time: 1.35, part: 'spine_upper', impulse: dirVec(rad(d2), 40) }] },
      meta: { d1, d2 },
    });
  }
  for (const [name, dir] of [['up', 0], ['down', Math.PI], ['across', Math.PI / 2]] as const) {
    tasks.push({ family: 'terrain', label: `slope 10° ${name}, quiet`, spec: { seed: 1, duration: 6, terrain: { kind: 'slope', angle: 10, dir } }, meta: { terrain: `slope-${name}` } });
    tasks.push({ family: 'terrain', label: `slope 10° ${name}, 30Ns F`, spec: { seed: 1, duration: 5, terrain: { kind: 'slope', angle: 10, dir }, pushes: push(0, 30) }, meta: { terrain: `slope-${name}` } });
  }
  tasks.push({ family: 'terrain', label: 'left foot on 10 cm box, quiet', spec: { seed: 1, duration: 6, terrain: { kind: 'kerb', height: 0.1 } }, meta: { terrain: 'kerb' } });
  tasks.push({ family: 'terrain', label: 'left foot on 10 cm box, 30Ns R', spec: { seed: 1, duration: 5, terrain: { kind: 'kerb', height: 0.1 }, pushes: push(270, 30) }, meta: { terrain: 'kerb' } });
  tasks.push({ family: 'terrain', label: '15 cm drop 0.4 m ahead, 45Ns F', spec: { seed: 1, duration: 5, terrain: { kind: 'drop', depth: 0.15, distance: 0.4, dir: 0 }, pushes: push(0, 45) }, meta: { terrain: 'drop' } });
  for (const strength of [0.5, 0.2]) {
    tasks.push({ family: 'weak', label: `strength ${strength}, quiet`, spec: { seed: 1, duration: 10, params: { strength } }, meta: { strength } });
    for (const dir of [0, 90, 180, 270]) {
      tasks.push({ family: 'weak', label: `strength ${strength}, 30Ns ${DIR_NAME[dir]}`, spec: { seed: 1, duration: 5, params: { strength }, pushes: push(dir, 30) }, meta: { strength, dir } });
    }
  }
  const rnd = prng(20261212);
  const parts = ['spine_upper', 'spine_upper', 'spine_lower', 'pelvis', 'head', 'upperarm_l', 'upperarm_r', 'thigh_l', 'thigh_r', 'shin_l'];
  const nRandom = quick ? 40 : 210;
  for (let i = 0; i < nRandom; i++) {
    const dir = rnd() * 360, mag = 5 + rnd() * 145, part = parts[Math.floor(rnd() * parts.length)]!;
    const time = 1 + rnd() * 0.5, seed = 1 + Math.floor(rnd() * 3), heading = (rnd() - 0.5) * Math.PI;
    tasks.push({
      family: 'random', label: `rand${i}`,
      spec: { seed, duration: 6, heading, pushes: [{ time, part, impulse: [Math.sin(rad(dir)) * mag, (rnd() - 0.5) * 0.2 * mag, Math.cos(rad(dir)) * mag] }] },
      meta: { dir, mag, part, seed },
    });
  }
  return tasks;
}

// ---------------------------------------------------------------- worker side
if (!isMainThread) {
  parentPort!.on('message', async (m: { id: number; task: Task }) => {
    const t0 = performance.now();
    const r = await runCase({ ...m.task.spec, trace: false });
    delete (r as CaseResult).trace;
    parentPort!.postMessage({ id: m.id, r, wallMs: performance.now() - t0 });
  });
  parentPort!.postMessage('ready');
}

// ------------------------------------------------------------------ main side
async function runAll(tasks: Task[], jobs: number): Promise<Done[]> {
  const out: (Done | undefined)[] = new Array(tasks.length);
  let next = 0, done = 0;
  const workers: Worker[] = [];
  await new Promise<void>((resolve, reject) => {
    const dispatch = (w: Worker): void => {
      if (next >= tasks.length) { if (done >= tasks.length) resolve(); return; }
      const id = next++;
      w.postMessage({ id, task: tasks[id] });
    };
    for (let i = 0; i < Math.min(jobs, tasks.length); i++) {
      const w = new Worker(new URL(import.meta.url));
      workers.push(w);
      w.on('message', (m: 'ready' | { id: number; r: Slim; wallMs: number }) => {
        if (m === 'ready') { dispatch(w); return; }
        out[m.id] = { task: tasks[m.id]!, r: m.r, wallMs: m.wallMs };
        done++;
        if (done % 25 === 0 || done === tasks.length) process.stderr.write(`  ${done}/${tasks.length}\n`);
        if (done >= tasks.length) resolve(); else dispatch(w);
      });
      w.on('error', reject);
    }
  });
  await Promise.all(workers.map((w) => w.terminate()));
  return out as Done[];
}

const f = (v: number, d = 2): string => (Number.isFinite(v) ? v.toFixed(d) : '-');
const code = (r: Slim): string => (r.outcome === 'noStep' ? 'n' : r.outcome === 'recovered' ? 'R' : r.outcome === 'fell' ? 'F' : 'U');
function stats(xs: number[]): { n: number; min: number; p10: number; median: number; p90: number; max: number; mean: number } {
  const s = xs.filter(Number.isFinite).sort((a, b) => a - b);
  const q = (p: number): number => (s.length ? s[Math.min(s.length - 1, Math.floor(p * (s.length - 1) + 0.5))]! : NaN);
  return { n: s.length, min: s[0] ?? NaN, p10: q(0.1), median: q(0.5), p90: q(0.9), max: s[s.length - 1] ?? NaN, mean: s.length ? s.reduce((a, b) => a + b, 0) / s.length : NaN };
}
const fmtStats = (s: ReturnType<typeof stats>, d = 2): string => `n=${s.n} min ${f(s.min, d)} p10 ${f(s.p10, d)} med ${f(s.median, d)} p90 ${f(s.p90, d)} max ${f(s.max, d)}`;

/** Normal stance at the end: feet side by side-ish, neither crossed nor split. */
function normalStance(r: Slim): boolean {
  return r.finalWidth > 0.1 && r.finalWidth < 0.4 && Math.abs(r.finalOffset) < 0.3;
}

/** Judge one case against the task's targets for its impulse band. Returns failure notes ('' = pass). */
function judge(task: Task, r: Slim): string[] {
  const notes: string[] = [];
  if (r.hasNaN) notes.push('NaN');
  const mag = Number(task.meta.mag ?? 0);
  if (task.family === 'quiet' || task.label.includes('quiet')) {
    if (r.stepCount > 0) notes.push(`steps ${r.stepCount}`);
    if (r.footSlide >= 0.01) notes.push(`slide ${f(r.footSlide * 100, 1)}cm`);
    if (r.comDrift >= 0.03) notes.push(`drift ${f(r.comDrift * 100, 1)}cm`);
    if (r.pelvisHeightStd >= 0.005) notes.push(`pelvisStd ${f(r.pelvisHeightStd * 1000, 1)}mm`);
    if (r.maxPartSpeedAfter1s >= 0.15) notes.push(`vmax ${f(r.maxPartSpeedAfter1s)}`);
    if (r.assistMeanForceFrac >= 0.01) notes.push(`assist ${f(r.assistMeanForceFrac * 100, 1)}%BW`);
    if (r.outcome === 'fell') notes.push('fell');
    return notes;
  }
  const fellSane = (): void => {
    if (r.outcome === 'fell') {
      if (!(r.lostPelvisFrac >= 0.6)) notes.push(`balanceLost late (pelvis ${f(r.lostPelvisFrac * 100, 0)}%)`);
    }
    if (r.maxJointSeparation >= 0.03) notes.push(`jointSep ${f(r.maxJointSeparation * 100, 1)}cm`);
    if (r.maxLimitViolationDeg >= 5) notes.push(`limit ${f(r.maxLimitViolationDeg, 1)}°`);
    if (r.maxPartSpeed >= 15) notes.push(`partSpeed ${f(r.maxPartSpeed, 1)}`);
  };
  if (task.family === 'matrix') {
    if (mag <= 15) {
      if (r.stepCount > 0) notes.push(`steps ${r.stepCount}`);
      if (!(r.timeToStill <= 2)) notes.push(`still ${f(r.timeToStill, 1)}s`);
    } else if (mag <= 45) {
      if (r.outcome !== 'recovered' && r.outcome !== 'noStep') notes.push(r.outcome === 'fell' ? `fell (${r.lostReason})` : r.outcome);
      else {
        if (r.stepCount > 3) notes.push(`steps ${r.stepCount}`);
        if (!(r.timeToStill <= 3)) notes.push(`still ${f(r.timeToStill, 1)}s`);
        if (!normalStance(r)) notes.push(`stance w${f(r.finalWidth)} o${f(r.finalOffset)}`);
      }
    } else if (mag <= 75) {
      if (r.outcome !== 'recovered' && r.outcome !== 'noStep') notes.push(r.outcome === 'fell' ? `fell (${r.lostReason})` : r.outcome);
      else {
        if (r.stepCount > 6) notes.push(`steps ${r.stepCount}`);
        if (!(r.timeToStill <= 4.5)) notes.push(`still ${f(r.timeToStill, 1)}s`);
      }
    } else {
      if (r.stepCount === 0 && r.outcome === 'fell') notes.push('no step attempted');
      fellSane();
    }
    if (mag <= 75) fellSane();
    return notes;
  }
  if (r.outcome === 'fell') notes.push(`fell (${r.lostReason})`);
  else if (r.outcome === 'unsettled') notes.push('unsettled');
  fellSane();
  return notes;
}

async function main(): Promise<void> {
  const argv = process.argv.slice(2);
  const quick = argv.includes('--quick');
  const ji = argv.indexOf('--jobs');
  const jobs = ji >= 0 ? Number(argv[ji + 1]) : Math.max(1, Math.min(10, availableParallelism() - 2));
  const lines0: string[] = [];
  const log0 = (x = ''): void => { lines0.push(x); console.log(x); };
  const stages = await runStages(log0);
  if (argv.includes('--stages-only')) {
    mkdirSync('reports', { recursive: true });
    writeFileSync('reports/balance-stages.json', JSON.stringify({ generated: new Date().toISOString(), stages, text: lines0 }, (_k, v) => (typeof v === 'number' && !Number.isFinite(v) ? null : v), 1));
    console.log('wrote reports/balance-stages.json');
    return;
  }
  const tasks = plan(quick);
  process.stderr.write(`bodyBalance report: ${tasks.length} cases on ${jobs} workers\n`);
  const t0 = performance.now();
  const res = await runAll(tasks, jobs);
  const wall = (performance.now() - t0) / 1000;
  const lines: string[] = [...lines0];
  const log = (s = ''): void => { lines.push(s); console.log(s); };

  // ---- outcome matrix
  log('== Outcome matrix (spine_upper push at t=1 s; per cell one letter per seed 1..3: n=no step, R=recovered, F=fell (balanceLost), U=unsettled; then steps per seed)');
  log('impulse  ' + DIRS.map((d) => DIR_NAME[d]!.padEnd(13)).join(''));
  const matrix: Record<string, Record<string, { outcome: string; steps: number; timeToStill: number; lostReason: string; lostPelvisFrac: number }[]>> = {};
  for (const mag of MAGS) {
    matrix[mag] = {};
    const cells: string[] = [];
    for (const dir of DIRS) {
      const rs = res.filter((d) => d.task.family === 'matrix' && d.task.meta.mag === mag && d.task.meta.dir === dir);
      matrix[mag]![DIR_NAME[dir]!] = rs.map((d) => ({ outcome: d.r.outcome, steps: d.r.stepCount, timeToStill: d.r.timeToStill, lostReason: d.r.lostReason, lostPelvisFrac: d.r.lostPelvisFrac }));
      cells.push((rs.map((d) => code(d.r)).join('') + '/' + rs.map((d) => d.r.stepCount).join(',')).padEnd(13));
    }
    log(`${String(mag).padStart(4)}Ns   ${cells.join('')}`);
  }
  log();
  log('Per impulse: success = target met for that band (see judge()):');
  const bandRows: Record<string, unknown>[] = [];
  for (const mag of MAGS) {
    const rs = res.filter((d) => d.task.family === 'matrix' && d.task.meta.mag === mag);
    const ok = rs.filter((d) => judge(d.task, d.r).length === 0).length;
    const fell = rs.filter((d) => d.r.outcome === 'fell').length;
    const rec = rs.filter((d) => d.r.outcome === 'recovered' || d.r.outcome === 'noStep').length;
    const tts = stats(rs.map((d) => d.r.timeToStill));
    const steps = stats(rs.filter((d) => d.r.outcome !== 'fell').map((d) => d.r.stepCount));
    bandRows.push({ mag, cases: rs.length, targetMet: ok, upright: rec, fell, medianTimeToStill: tts.median, medianSteps: steps.median });
    log(`  ${String(mag).padStart(3)} N·s: target met ${ok}/${rs.length}, ended upright+still ${rec}/${rs.length}, fell ${fell}, time-to-still med ${f(tts.median, 1)} s, steps (upright cases) med ${f(steps.median, 0)}`);
  }

  // ---- other families
  const familyTable = (fam: string, title: string): Record<string, unknown>[] => {
    log();
    log(`== ${title}`);
    const rows: Record<string, unknown>[] = [];
    for (const d of res.filter((x) => x.task.family === fam)) {
      const notes = judge(d.task, d.r);
      const row = {
        case: d.task.label, outcome: d.r.outcome, steps: d.r.stepCount, timeToStill: d.r.timeToStill, lostReason: d.r.lostReason,
        lostPelvisFrac: d.r.lostPelvisFrac, finalWidth: d.r.finalWidth, finalOffset: d.r.finalOffset, maxTrunkTiltDeg: d.r.maxTrunkTiltDeg,
        footSlide: d.r.footSlide, comDrift: d.r.comDrift, pelvisHeightStd: d.r.pelvisHeightStd, maxPartSpeedAfter1s: d.r.maxPartSpeedAfter1s,
        pass: notes.length === 0, notes,
      };
      rows.push(row);
      const extra = d.task.label.includes('quiet')
        ? `slide ${f(d.r.footSlide * 100, 1)}cm drift ${f(d.r.comDrift * 100, 1)}cm pStd ${f(d.r.pelvisHeightStd * 1000, 1)}mm vmax ${f(d.r.maxPartSpeedAfter1s)}`
        : `steps ${d.r.stepCount} still ${f(d.r.timeToStill, 1)}s tilt ${f(d.r.maxTrunkTiltDeg, 0)}°${d.r.outcome === 'fell' ? ` lost:${d.r.lostReason}@${f(d.r.lostPelvisFrac * 100, 0)}%` : ''}`;
      log(`  ${d.task.label.padEnd(36)} ${d.r.outcome.padEnd(9)} ${extra}${notes.length ? '   FAIL: ' + notes.join('; ') : '   ok'}`);
    }
    return rows;
  };
  const families = {
    quiet: familyTable('quiet', 'Quiet standing (30 s)'),
    parts: familyTable('parts', 'Other hit locations (seed 1)'),
    shove: familyTable('shove', 'Sustained shove 150 N for 0.6 s at spine_upper'),
    double: familyTable('double', 'Double push 40 + 40 N·s, 0.35 s apart'),
    terrain: familyTable('terrain', 'Terrain'),
    weak: familyTable('weak', 'Weakened character (strength param)'),
  };

  // ---- robustness sweep
  log();
  log('== Robustness sweep (random direction, 5–150 N·s, random part/heading/seed)');
  const rnd = res.filter((d) => d.task.family === 'random');
  const nan = rnd.filter((d) => d.r.hasNaN).length;
  const explode = rnd.filter((d) => d.r.maxPartSpeed >= 15 || d.r.maxJointSeparation >= 0.03).length;
  const endOk = rnd.filter((d) => d.r.outcome !== 'unsettled').length;
  log(`  cases ${rnd.length}: NaN ${nan}, explosion (part speed ≥15 m/s or joint sep ≥3 cm) ${explode}, ended recovered/still or balanceLost ${endOk}/${rnd.length} (unsettled ${rnd.length - endOk})`);
  const lateLost = rnd.filter((d) => d.r.outcome === 'fell' && !(d.r.lostPelvisFrac >= 0.6)).length;
  log(`  balanceLost emitted below 60 % pelvis height: ${lateLost}`);
  const bins = [[5, 20], [20, 35], [35, 50], [50, 65], [65, 80], [80, 100], [100, 125], [125, 150]];
  const recoveryTable: Record<string, unknown>[] = [];
  log('  impulse bin   cases  upright  fell  unsettled  recovery%');
  for (const [lo, hi] of bins) {
    const b = rnd.filter((d) => Number(d.task.meta.mag) >= lo! && Number(d.task.meta.mag) < hi!);
    const up = b.filter((d) => d.r.outcome === 'recovered' || d.r.outcome === 'noStep').length;
    const fl = b.filter((d) => d.r.outcome === 'fell').length;
    recoveryTable.push({ bin: `${lo}-${hi}`, cases: b.length, upright: up, fell: fl, unsettled: b.length - up - fl });
    log(`  ${`${lo}-${hi}`.padEnd(12)} ${String(b.length).padStart(5)}  ${String(up).padStart(7)}  ${String(fl).padStart(4)}  ${String(b.length - up - fl).padStart(9)}  ${f(b.length ? (100 * up) / b.length : NaN, 0).padStart(8)}`);
  }

  // ---- motion quality
  log();
  log('== Motion quality (all steps of non-random push cases ≤75 N·s, and all cases where noted)');
  const pushCases = res.filter((d) => d.task.family !== 'random' && d.task.family !== 'quiet');
  const steps = pushCases.filter((d) => d.task.family !== 'matrix' || Number(d.task.meta.mag) <= 75).flatMap((d) => d.r.steps);
  const len = stats(steps.map((s) => s.length));
  const dur = stats(steps.map((s) => s.duration));
  const slide = stats(steps.map((s) => s.supportSlide));
  log(`  step length (m):        ${fmtStats(len)}   (target 0.2–0.9; out of range ${steps.filter((s) => s.length < 0.2 || s.length > 0.9).length}/${steps.length})`);
  log(`  step duration (s):      ${fmtStats(dur)}   (target 0.25–0.6; out of range ${steps.filter((s) => s.duration < 0.25 || s.duration > 0.6).length}/${steps.length})`);
  log(`  support slide/step (m): ${fmtStats(slide, 3)}   (target <0.02; over ${steps.filter((s) => s.supportSlide >= 0.02).length}/${steps.length})`);
  const upright = pushCases.filter((d) => d.r.outcome !== 'fell');
  const acc = stats(upright.map((d) => d.r.maxPelvisAccY));
  const tilt = stats(upright.map((d) => d.r.maxTrunkTiltDeg));
  const tts = stats(upright.map((d) => d.r.timeToStill));
  const selfC = pushCases.filter((d) => d.r.legSelfContact > 0).length;
  log(`  max pelvis vertical accel, upright cases (m/s²): ${fmtStats(acc, 1)}`);
  log(`  peak trunk tilt, upright cases (deg):            ${fmtStats(tilt, 1)}`);
  log(`  time to still, upright cases (s):                ${fmtStats(tts, 2)}`);
  log(`  cases with leg-leg self contact: ${selfC}/${pushCases.length} (contact steps: total ${pushCases.reduce((a, d) => a + d.r.legSelfContact, 0)})`);
  const all = res;
  const assistPeak = Math.max(...all.map((d) => d.r.assistPeakForceFrac));
  const assistMean = all.reduce((a, d) => a + d.r.assistMeanForceFrac, 0) / all.length;
  log(`  assists: peak force ${f(assistPeak * 100, 2)} % BW, mean ${f(assistMean * 100, 3)} % BW; peak torque ${f(Math.max(...all.map((d) => d.r.assistPeakTorque)), 1)} N·m`);
  const fallers = res.filter((d) => d.r.outcome === 'fell');
  log(`  falls: ${fallers.length}; max joint separation ${f(Math.max(0, ...fallers.map((d) => d.r.maxJointSeparation)) * 100, 2)} cm, max limit violation ${f(Math.max(0, ...fallers.map((d) => d.r.maxLimitViolationDeg)), 2)}°, max part speed ${f(Math.max(0, ...fallers.map((d) => d.r.maxPartSpeed)), 2)} m/s, balanceLost pelvis height ${fmtStats(stats(fallers.map((d) => d.r.lostPelvisFrac * 100)), 0)} %`);
  const reasons: Record<string, number> = {};
  for (const d of fallers) reasons[d.r.lostReason] = (reasons[d.r.lostReason] ?? 0) + 1;
  log(`  balanceLost reasons: ${Object.entries(reasons).map(([k, v]) => `${k} ${v}`).join(', ')}`);
  const behMean = stats(all.map((d) => d.r.behaviourMsMean));
  const behMax = stats(all.map((d) => d.r.behaviourMsMax));
  log(`  world.timings.behaviours per step (ms, 1 character, worker threads in parallel): mean-of-case ${fmtStats(behMean, 3)}; max-of-case ${fmtStats(behMax, 3)}`);
  log();
  log(`${res.length} cases, ${f(wall, 1)} s wall on ${jobs} workers`);

  const report = {
    generated: new Date().toISOString(),
    cases: res.length,
    wallSeconds: wall,
    jobs,
    stages,
    matrix,
    bands: bandRows,
    families,
    robustness: { cases: rnd.length, nan, explosion: explode, endedRecoveredOrLost: endOk, lateBalanceLost: lateLost, recoveryTable },
    quality: {
      stepLength: len, stepDuration: dur, supportSlide: slide, maxPelvisAccY: acc, trunkTiltDeg: tilt, timeToStill: tts,
      legSelfContactCases: selfC, assistPeakForceFrac: assistPeak, assistMeanForceFrac: assistMean,
      behaviourMsMean: behMean, behaviourMsMax: behMax, balanceLostReasons: reasons,
    },
    text: lines,
    raw: res.map((d) => ({ family: d.task.family, label: d.task.label, meta: d.task.meta, result: d.r, notes: judge(d.task, d.r) })),
  };
  mkdirSync('reports', { recursive: true });
  writeFileSync('reports/balance-report.json', JSON.stringify(report, (_k, v) => (typeof v === 'number' && !Number.isFinite(v) ? null : v), 1));
  console.log('wrote reports/balance-report.json');
}

/** S1–S3 with the task's targets; prints a table per stage. */
async function runStages(log: (s?: string) => void): Promise<{ s1: (S1Result & { pass: boolean })[]; s2: (S2Result & { pass: boolean })[]; s3: (S3Result & { pass: boolean })[] }> {
  const cm = (x: number): string => (Number.isFinite(x) ? (x * 100).toFixed(1) : '-');
  log('== S1 swing tracking, pelvis pinned at standing height (targets: RMS <= 3 cm, arrival <= 2 cm and <= 30 ms late, no ground overshoot)');
  log('case                              RMS cm  arrive cm  late ms  clear cm  under cm  pass');
  const s1: (S1Result & { pass: boolean })[] = [];
  for (const c of S1_CASES) {
    const r = await runS1(c);
    const pass = r.rms <= 0.03 && r.arrival <= 0.02 && r.lateness <= 0.03 && r.groundOvershoot <= 0.005;
    s1.push({ ...r, pass });
    log(`${c.label.padEnd(34)}${cm(r.rms).padStart(6)}  ${cm(r.arrival).padStart(9)}  ${(r.lateness * 1000).toFixed(0).padStart(7)}  ${cm(r.peakClearance).padStart(8)}  ${cm(r.groundOvershoot).padStart(8)}  ${pass ? 'yes' : 'NO'}`);
  }
  log();
  log('== S2 single-leg stance: lift one foot ~8 cm and hold 1.5 s (targets: pelvis drop <= 2 cm, COM/CoP inside the stance sole, no fall)');
  log('foot  air s  hold clear cm  pelvis drop cm  COM in sole (min) cm  stance slide cm  lost         pass');
  const s2: (S2Result & { pass: boolean })[] = [];
  for (const side of [0, 1] as const) {
    const r = await runS2(side);
    const pass = !r.lost && r.airTime >= 1.5 && r.pelvisDrop <= 0.02 && r.comInSoleMin > 0;
    s2.push({ ...r, pass });
    log(`${r.side.padEnd(4)}  ${r.airTime.toFixed(2).padStart(5)}  ${cm(r.holdClearanceMin).padStart(13)}  ${cm(r.pelvisDrop).padStart(14)}  ${cm(r.comInSoleMin).padStart(20)}  ${cm(r.stanceSlide).padStart(15)}  ${(r.lost || '-').padEnd(11)}  ${pass ? 'yes' : 'NO'}`);
  }
  log();
  log('== S3 voluntary steps from quiet standing, foot stays (targets: lands <= 4 cm from the event target, air 0.3-0.45 s, support slide < 1 cm, one step, ends balanced)');
  log('case              raw-contact steps (foot:air s/length m)            land cm  clear cm  slide cm  events  unrep  end       pass');
  const s3: (S3Result & { pass: boolean })[] = [];
  for (const c of S3_CASES) {
    const r = await runS3(c);
    const first = r.steps[0];
    const pass = r.landingError <= 0.04 && !!first && first.air >= 0.3 && first.air <= 0.45 && r.supportSlide < 0.01 && r.steps.length === 1 && r.balanced;
    s3.push({ ...r, pass });
    const st = r.steps.map((x) => `${x.foot}:${x.air.toFixed(2)}/${x.length.toFixed(2)}`).join(' ');
    log(`${c.label.padEnd(18)}${st.padEnd(52)}${cm(r.landingError).padStart(7)}  ${cm(r.peakClearance).padStart(8)}  ${cm(r.supportSlide).padStart(8)}  ${(r.stepEvents + '/' + r.footDownEvents).padStart(6)}  ${String(r.unreported).padStart(5)}  ${(r.balanced ? 'balanced' : r.lost || 'moving').padEnd(9)} ${pass ? 'yes' : 'NO'}`);
  }
  log();
  return { s1, s2, s3 };
}

if (isMainThread) {
  main().catch((e: unknown) => {
    console.error(e);
    process.exit(1);
  });
}
