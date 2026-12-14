/**
 * Phase 4 acceptance report (hit reactions, wounds, bleed-out).
 *   npm run phase4:report -- [--seeds 1,...,10] [--jobs N] [--filter substring] [--out reports/phase4] [--save-failed]
 * Runs every phase 4 scenario × seed on worker threads, re-runs seed 1 of every scenario for the determinism
 * check, prints the per-scenario table, the failing checks and the cross-run checks, and writes <out>/summary.json.
 */
import { availableParallelism } from 'node:os';
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { Worker } from 'node:worker_threads';
import { determinismCheck, formatSummary, PHASE4_SCENARIOS, SEEDS, summarise, type Phase4Run } from '../src/harness/scenarios/phase4/index.js';
import type { P4Task } from './phase4-worker.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({ options: { seeds: { type: 'string' }, jobs: { type: 'string' }, filter: { type: 'string', multiple: true }, out: { type: 'string', default: 'reports/phase4' }, 'save-failed': { type: 'boolean', default: false }, verbose: { type: 'boolean', default: false } }, strict: true });
const seeds = values.seeds ? values.seeds.split(',').map(Number) : [...SEEDS];
const jobs = values.jobs ? Number(values.jobs) : Math.max(1, Math.min(8, availableParallelism() - 1));
const outDir = resolve(root, values.out!);
const selected = PHASE4_SCENARIOS.filter((s) => !values.filter || values.filter.some((f) => s.name.includes(f)));

async function pool(tasks: Omit<P4Task, 'id'>[]): Promise<Phase4Run[]> {
  const res: Phase4Run[] = new Array(tasks.length);
  let next = 0, done = 0;
  const workers: Worker[] = [];
  await new Promise<void>((ok, fail) => {
    const give = (w: Worker): void => { if (next < tasks.length) { const id = next++; w.postMessage({ id, ...tasks[id]! } satisfies P4Task); } else if (done >= tasks.length) ok(); };
    for (let i = 0; i < Math.min(jobs, tasks.length); i++) {
      const w = new Worker(new URL('./phase4-worker.ts', import.meta.url));
      workers.push(w);
      w.on('message', (m: 'ready' | (Phase4Run & { id: number })) => {
        if (m === 'ready') { give(w); return; }
        res[m.id] = m; done++;
        if (done % 50 === 0) console.log(`  ${done}/${tasks.length}`);
        if (done >= tasks.length) ok(); else give(w);
      });
      w.on('error', fail);
    }
  });
  await Promise.all(workers.map((w) => w.terminate()));
  return res;
}

const t0 = performance.now();
const save = values['save-failed'] ? join(outDir, 'recordings') : undefined;
const plan = selected.flatMap((s) => seeds.map((seed) => ({ scenario: s.name, seed, ...(save ? { save } : {}) })));
console.log(`phase 4: ${selected.length} scenarios, ${plan.length} runs, ${jobs} job(s)...`);
const runs = await pool(plan);
const again = await pool(selected.map((s) => ({ scenario: s.name, seed: seeds[0]! })));
if (values.verbose) for (const r of runs) { console.log(`\n${r.scenario} seed ${r.seed}: ${r.pass ? 'PASS' : 'FAIL'}`); for (const c of r.checks) console.log(`  ${c.pass ? ' ' : 'X'} ${c.name}: ${typeof c.value === 'number' ? c.value.toFixed(3) : c.value} ${c.op} ${c.limit} ${c.unit}`); }
const summary = summarise(runs, [determinismCheck(runs, again)]);
mkdirSync(outDir, { recursive: true });
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ ...summary, seeds, wallSeconds: Math.round((performance.now() - t0) / 100) / 10 }, null, 2) + '\n');
console.log(`\n${formatSummary(summary)}\n(${((performance.now() - t0) / 1000).toFixed(0)} s) summary: ${join(outDir, 'summary.json')}`);
process.exit(0);
