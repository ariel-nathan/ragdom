/**
 * Phase 5 (get-up) report.
 *   npm run phase5:report -- [--family push150,collapse,slope,knockout,injured,refuse,interrupt,blocked,anim,forced] [--seeds 1,...,10] [--jobs N]
 *                            [--name x] [--no-determinism]
 *
 * Runs the phase 5 scenarios (src/harness/scenarios/phase5) over the seeds in parallel, then re-runs the first seed of every
 * scenario and compares the final-state hash (determinism). Writes reports/phase5-<name>/summary.json and report.md.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { failureTable, PHASE5_SCENARIOS, PHASE5_SEEDS, scenarioTable, type Phase5Analysis, type Phase5Run } from '../src/harness/scenarios/phase5/index.js';
import { defaultJobs, runPool } from './scenario-pool.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({
  options: {
    family: { type: 'string' }, seeds: { type: 'string' }, jobs: { type: 'string' }, name: { type: 'string', default: 'current' },
    'no-determinism': { type: 'boolean', default: false }, help: { type: 'boolean', default: false },
  },
  strict: true,
});
if (values.help) {
  console.log('Usage: npm run phase5:report -- [--family push150,collapse,slope,knockout,injured,refuse,interrupt,blocked,anim,forced] [--seeds 1,2] [--jobs N] [--name x] [--no-determinism]');
  process.exit(0);
}
const fams = values.family?.split(',');
const selected = PHASE5_SCENARIOS.filter((s) => !fams || fams.includes(s.family));
const seeds = values.seeds ? values.seeds.split(',').map(Number) : [...PHASE5_SEEDS];
const jobs = Math.min(8, values.jobs ? Number(values.jobs) : defaultJobs());
const tasks = selected.flatMap((s) => seeds.map((seed) => ({ scenario: s.name, seed })));
const outDir = resolve(root, `reports/phase5-${values.name}`);
mkdirSync(outDir, { recursive: true });
const workerFile = new URL('./phase5-worker.ts', import.meta.url);
console.log(`phase 5: ${selected.length} scenarios, ${tasks.length} runs, ${jobs} job(s)...`);
const t0 = performance.now();
const reports = await runPool(tasks, { jobs, save: 'none', outDir, diagEvery: 1, workerFile, onResult: (_r, done, total) => done % 20 === 0 && console.log(`  ${done}/${total}`) });
const runs: Phase5Run[] = reports.filter((r) => r.analysis).map((r) => ({ scenario: r.scenario, seed: r.seed, pass: r.pass, checks: r.checks, analysis: r.analysis as Phase5Analysis }));
for (const e of reports.filter((r) => !r.analysis)) console.log(`ERROR ${e.scenario}#${e.seed}: ${e.checks[0]?.name}`);

let determinism = { checked: 0, mismatches: [] as string[] };
if (!values['no-determinism']) {
  const first = runs.filter((r) => r.seed === seeds[0]);
  const again = await runPool(first.map((r) => ({ scenario: r.scenario, seed: r.seed })), { jobs, save: 'none', outDir, diagEvery: 1, workerFile });
  const h = new Map(first.map((r) => [r.scenario, r.analysis.hash]));
  determinism = { checked: again.length, mismatches: again.filter((a) => (a.analysis as Phase5Analysis | undefined)?.hash !== h.get(a.scenario)).map((a) => a.scenario) };
}
const wall = (performance.now() - t0) / 1000;
const det = values['no-determinism'] ? 'determinism: not checked' : `determinism: ${determinism.checked} seed-${seeds[0]} reruns, ${determinism.mismatches.length} hash mismatches${determinism.mismatches.length ? ': ' + determinism.mismatches.join(', ') : ''}`;
const getUps = runs.filter((r) => PHASE5_SCENARIOS.find((s) => s.name === r.scenario)?.kind === 'getUp');
const md = [
  `# Phase 5 get-up report (${values.name})`, '',
  `${tasks.length} runs, seeds ${seeds.join(',')}, ${wall.toFixed(0)} s wall, ${jobs} jobs. ${det}`, '',
  `Get-up runs passed (stood and held): ${getUps.filter((r) => r.pass).length}/${getUps.length}. All runs passed: ${runs.filter((r) => r.pass).length}/${runs.length}.`, '',
  '## By scenario', '', scenarioTable(runs), '',
  '## Failed checks', '', failureTable(runs), '',
].join('\n');
writeFileSync(join(outDir, 'report.md'), md);
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ name: values.name, seeds, wall, determinism, runs: runs.map((r) => ({ scenario: r.scenario, seed: r.seed, pass: r.pass, analysis: r.analysis, failed: r.checks.filter((c) => !c.pass).map((c) => c.name) })) }, null, 1));
console.log(md);
console.log(`\nReport: ${join(outDir, 'report.md')}`);
process.exit(0);
