/**
 * Calibration of the moving-reaction grades (docs/MOVING-REACTIONS-NOTES.md): on the PHYSICAL body standing on
 * bodyBalanceB (default params), for every judge zone and hit direction, the smallest impulse that makes the balance take
 * a recovery step (step threshold) and the smallest that makes it fall (balanceLost; fall threshold). Bisection, seeds
 * 1..N (the seed changes the world's RNG and the standing settle).
 *   npx tsx scripts/movehit-calibrate.ts [--seeds 1,2,3] [--jobs 3] [--iters 7] [--out reports/movehit-cal]
 * A hit below the step threshold is absorbed by the body where it stands (ankle / hip strategy): a walker absorbs it in
 * its current stance, so the legs need not change (grade light). At or above it the body has to place a foot to catch
 * itself (grade medium: a stagger). Prints the table and writes <out>/calibration.json.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { isMainThread, parentPort, Worker } from 'node:worker_threads';
import type { Vec3 } from '../src/core/types.js';
import { STATE_STRIDE } from '../src/core/types.js';
import { createWorld } from '../src/world/index.js';
import { flatTerrain } from '../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../src/behaviours/library/balance2/index.js';
import { HIT_FROM, hitDirection, hitPoint, MOVE_HIT_ZONES } from '../src/harness/scenarios/moveHit/zones.js';

interface Task { id: number; zone: string; part: string; from: string; deg: number; seed: number; iters: number }
interface Res { id: number; zone: string; from: string; seed: number; step: number; step2: number; fall: number }

/** Parts not among the judge's zones (their grade thresholds come from here too). */
const EXTRA_PARTS = ['pelvis', 'neck', 'forearm_r', 'hand_r', 'foot_l'];
const SETTLE = 1.5, WATCH = 3.0, J_MAX_STEP = 60, J_MAX_FALL = 160;

/** One trial: did the standing body step / fall after an impulse J on `part` from `deg`? */
async function trial(part: string, deg: number, seed: number, J: number): Promise<{ step: boolean; step2: boolean; fall: boolean }> {
  const w = await createWorld({ seed });
  const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
  const bal = c.behaviours.start(bodyBalanceB);
  const st = new Float32Array(c.rig.partCount * STATE_STRIDE);
  const pi = c.rig.partIndex(part);
  let steps = 0, fall = false;
  const n = Math.round((SETTLE + WATCH) * 60), hitAt = Math.round(SETTLE * 60);
  for (let i = 0; i < n && !fall; i++) {
    if (i === hitAt && J > 0) {
      w.backend.readStates(c.bodies, st);
      const d: [number, number, number] = [0, 0, 0], p: [number, number, number] = [0, 0, 0];
      hitDirection(deg, 0, d);
      hitPoint(c, st, pi, d, p);
      c.applyImpulse(pi, [d[0] * J, d[1] * J, d[2] * J], p);
    }
    w.step();
    if (i < hitAt) continue;
    for (const e of c.behaviours.events) {
      if (e.layer !== bal.id) continue;
      if (e.type === 'step') steps++;
      if (e.type === 'balanceLost') fall = true;
    }
  }
  w.dispose();
  return { step: steps >= 1 || fall, step2: steps >= 2 || fall, fall };
}

async function bisect(part: string, deg: number, seed: number, iters: number, key: 'step' | 'step2' | 'fall', lo0: number, hi0: number): Promise<number> {
  let lo = lo0, hi = hi0;
  if (!(await trial(part, deg, seed, hi))[key]) return Infinity;
  for (let k = 0; k < iters; k++) {
    const mid = 0.5 * (lo + hi);
    if ((await trial(part, deg, seed, mid))[key]) hi = mid; else lo = mid;
  }
  return hi;
}

if (!isMainThread) {
  parentPort!.on('message', (t: Task) => {
    (async (): Promise<Res> => {
      const step = await bisect(t.part, t.deg, t.seed, t.iters, 'step', 0, J_MAX_STEP);
      const step2 = await bisect(t.part, t.deg, t.seed, t.iters, 'step2', Math.min(step, J_MAX_STEP), J_MAX_FALL);
      const fall = await bisect(t.part, t.deg, t.seed, t.iters, 'fall', Math.min(step2, J_MAX_FALL), J_MAX_FALL);
      return { id: t.id, zone: t.zone, from: t.from, seed: t.seed, step, step2, fall };
    })().then((r) => parentPort!.postMessage(r), (e: unknown) => parentPort!.postMessage({ id: t.id, error: String(e) }));
  });
  parentPort!.postMessage('ready');
} else {
  const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
  const { values } = parseArgs({ options: { seeds: { type: 'string' }, jobs: { type: 'string' }, iters: { type: 'string' }, out: { type: 'string', default: 'reports/movehit-cal' } }, strict: true });
  const seeds = values.seeds ? values.seeds.split(',').map(Number) : [1, 2, 3];
  const jobs = Math.max(1, Math.min(3, Number(values.jobs ?? 3)));
  const iters = Number(values.iters ?? 7);
  // the judge's zones and every other part (the grade thresholds are per part)
  const ZONES = [...MOVE_HIT_ZONES, ...EXTRA_PARTS.map((p) => ({ label: p, part: p }))];
  const tasks: Task[] = [];
  for (const z of ZONES) for (const [from, deg] of HIT_FROM) for (const seed of seeds) tasks.push({ id: tasks.length, zone: z.label, part: z.part, from, deg, seed, iters });
  const t0 = performance.now();
  const res: Res[] = new Array(tasks.length);
  let next = 0, done = 0;
  const workers: Worker[] = [];
  await new Promise<void>((ok, fail) => {
    const give = (w: Worker): void => { if (next < tasks.length) w.postMessage(tasks[next++]); };
    for (let i = 0; i < Math.min(jobs, tasks.length); i++) {
      const w = new Worker(new URL(import.meta.url));
      workers.push(w);
      w.on('message', (m: 'ready' | Res) => {
        if (m === 'ready') { give(w); return; }
        res[m.id] = m; done++;
        if (done % 12 === 0) console.log(`  ${done}/${tasks.length}`);
        if (done >= tasks.length) ok(); else give(w);
      });
      w.on('error', fail);
    }
  });
  await Promise.all(workers.map((w) => w.terminate()));
  const f = (x: number): string => (Number.isFinite(x) ? x.toFixed(1) : `>${J_MAX_FALL}`);
  const med = (a: number[]): number => { const s = [...a].sort((x, y) => x - y); return s[Math.floor((s.length - 1) / 2)]!; };
  const keys = ['step', 'step2', 'fall'] as const;
  const table: Record<string, Record<string, Record<string, number[]>> & { min: Record<string, number> }> = {};
  for (const key of keys) {
    console.log(`\n## Standing physical body (bodyBalanceB): impulse (N s) for ${key === 'step' ? 'a recovery step' : key === 'step2' ? 'two or more recovery steps' : 'a fall (balanceLost)'}; min over seeds [median]`);
    console.log(`| zone | ${HIT_FROM.map(([n]) => n).join(' | ')} | min (all directions, all seeds) |`);
    console.log(`|---|${HIT_FROM.map(() => '---|').join('')}---|`);
    for (const z of ZONES) {
      const rs = res.filter((r) => r.zone === z.label);
      const row = (table[z.label] ??= { min: {} } as never) as Record<string, Record<string, number[]>> & { min: Record<string, number> };
      row[key] = {};
      let mn = Infinity;
      for (const [n] of HIT_FROM) { row[key]![n] = rs.filter((r) => r.from === n).map((r) => r[key]); mn = Math.min(mn, ...row[key]![n]!); }
      row.min[key] = mn;
      console.log(`| ${z.label} | ${HIT_FROM.map(([n]) => `${f(Math.min(...row[key]![n]!))} [${f(med(row[key]![n]!))}]`).join(' | ')} | ${f(mn)} |`);
    }
  }
  const outDir = resolve(root, values.out!);
  mkdirSync(outDir, { recursive: true });
  writeFileSync(join(outDir, 'calibration.json'), JSON.stringify({ seeds, iters, table, runs: res }, null, 1) + '\n');
  console.log(`\n(${((performance.now() - t0) / 1000).toFixed(0)} s) ${join(outDir, 'calibration.json')}`);
  process.exit(0);
}
