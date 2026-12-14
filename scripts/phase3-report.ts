/**
 * Phase 3 (falls) report.
 *   npm run phase3:report -- [--modes protective,limp,rigid,today] [--family push150,trip] [--seeds 1,...,10] [--jobs N]
 *                            [--name x] [--worst 8] [--no-determinism] [--push-scale 1]
 *
 * Runs the phase 3 scenarios (one per mode) over the seeds in parallel, then re-runs seed 1 of every protective scenario and
 * compares the poses hash (determinism). Writes reports/phase3-<name>/summary.json and report.md (tables protective vs limp vs
 * rigid vs today, per family and per fall direction, plus the failed-check counts) and prints the tables. `--worst N` saves the
 * recordings of the N protective falls with the highest head impact speed (viewer: sandbox replay).
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { planRuns } from '../src/harness/runner.js';
import { directionKey, failureTable, familyKey, formatTable, parseName, PHASE3_SCENARIOS, SEEDS, type FallAnalysis, type Phase3Run } from '../src/harness/scenarios/phase3/index.js';
import { defaultJobs, runPool } from './scenario-pool.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({
  options: {
    modes: { type: 'string' }, family: { type: 'string' }, seeds: { type: 'string' }, jobs: { type: 'string' }, name: { type: 'string', default: 'current' },
    worst: { type: 'string', default: '0' }, 'push-scale': { type: 'string' }, 'no-determinism': { type: 'boolean', default: false }, help: { type: 'boolean', default: false },
  },
  strict: true,
});
if (values.help) {
  console.log('Usage: npm run phase3:report -- [--modes protective,limp,rigid,today] [--family push150,trip] [--seeds 1,2] [--jobs N] [--name x] [--worst N] [--no-determinism] [--push-scale s]');
  process.exit(0);
}
const modes = values.modes?.split(',');
const fams = values.family?.split(',');
const selected = PHASE3_SCENARIOS.filter((s) => {
  const p = parseName(s.name);
  return (!modes || modes.includes(p.mode)) && (!fams || fams.includes(p.family));
});
const seeds = values.seeds ? values.seeds.split(',').map(Number) : [...SEEDS];
const jobs = values.jobs ? Number(values.jobs) : defaultJobs();
const plan = planRuns(selected, seeds);
const outDir = resolve(root, `reports/phase3-${values.name}`);
mkdirSync(outDir, { recursive: true });
const workerFile = new URL('./phase3-worker.ts', import.meta.url);
// --push-scale s: every scripted push impulse x s (noise probe: phase 3 outcomes are sensitive to small changes; default 1 = off)
const pushScale = values['push-scale'] !== undefined ? Number(values['push-scale']) : undefined;
const workerData = pushScale !== undefined && pushScale !== 1 ? { pushScale } : undefined;
if (workerData) console.log(`push scale ${pushScale}`);
console.log(`phase 3: ${selected.length} scenarios, ${plan.length} runs, ${jobs} job(s)...`);
const t0 = performance.now();
const reports = await runPool(plan.map((p) => ({ scenario: p.scenario.name, seed: p.seed })), {
  jobs, save: 'none', outDir: join(outDir, 'recordings'), diagEvery: 1, workerFile, workerData, onResult: (_r, done, total) => done % 200 === 0 && console.log(`  ${done}/${total}`),
});
const runs: Phase3Run[] = reports.filter((r) => r.analysis).map((r) => ({ scenario: r.scenario, seed: r.seed, pass: r.pass, checks: r.checks, analysis: r.analysis as FallAnalysis }));
const errors = reports.filter((r) => !r.analysis);
for (const e of errors) console.log(`ERROR ${e.scenario}#${e.seed}: ${e.checks[0]?.name}`);

// determinism: seed 1 of every protective scenario again
let determinism = { checked: 0, mismatches: [] as string[] };
if (!values['no-determinism']) {
  const prot = runs.filter((r) => r.seed === seeds[0] && parseName(r.scenario).mode === 'protective');
  const again = await runPool(prot.map((r) => ({ scenario: r.scenario, seed: r.seed })), { jobs, save: 'none', outDir: join(outDir, 'recordings'), diagEvery: 1, workerFile, workerData });
  const h = new Map(prot.map((r) => [r.scenario, r.analysis.hash]));
  determinism = { checked: again.length, mismatches: again.filter((a) => (a.analysis as FallAnalysis | undefined)?.hash !== h.get(a.scenario)).map((a) => a.scenario) };
}
const worst = Number(values.worst);
if (worst > 0) {
  const prot = runs.filter((r) => parseName(r.scenario).mode === 'protective' && r.analysis.fell).sort((a, b) => b.analysis.headImpactSpeed - a.analysis.headImpactSpeed).slice(0, worst);
  await runPool(prot.map((r) => ({ scenario: r.scenario, seed: r.seed })), { jobs, save: 'all', outDir: join(outDir, 'recordings'), diagEvery: 1, workerFile, workerData });
}
const wall = (performance.now() - t0) / 1000;
const fam = formatTable(runs, familyKey, 'family');
const dir = formatTable(runs, directionKey, 'direction');
const fails = failureTable(runs);
const det = values['no-determinism'] ? 'determinism: not checked' : `determinism: ${determinism.checked} protective seed-${seeds[0]} reruns, ${determinism.mismatches.length} hash mismatches${determinism.mismatches.length ? ': ' + determinism.mismatches.join(', ') : ''}`;
const md = [`# Phase 3 falls report (${values.name})`, '', `${plan.length} runs, seeds ${seeds.join(',')}, ${wall.toFixed(0)} s wall, ${jobs} jobs. ${det}`, '', '## By family', '', fam, '', '## By fall direction (push families pooled)', '', dir, '', '## Failed checks (falls only)', '', fails, ''].join('\n');
writeFileSync(join(outDir, 'report.md'), md);
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ name: values.name, seeds, wall, determinism, runs: runs.map((r) => ({ scenario: r.scenario, seed: r.seed, pass: r.pass, analysis: r.analysis, failed: r.checks.filter((c) => !c.pass).map((c) => c.name) })) }, null, 1));
console.log(md);
console.log(`\nReport: ${join(outDir, 'report.md')}`);
process.exit(0);
