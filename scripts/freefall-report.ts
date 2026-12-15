/**
 * Free-fall (airborne) report.
 *   npm run freefall:report -- [--modes protective,limp,rigid,today] [--family drop,dropSlope,walkoff,spin] [--variant regex]
 *                              [--seeds 1,...,10] [--jobs N] [--name x] [--save failed|all] [--no-determinism]
 *
 * Runs the free-fall scenarios over the seeds in parallel, then re-runs seed 1 of every protective scenario and compares the
 * poses hash (determinism). Writes reports/freefall-<name>/summary.json and report.md (per family / variant by mode, the
 * failed-check counts) and prints them.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { planRuns } from '../src/harness/runner.js';
import { ffFailureTable, ffTable, FF_SEEDS, FREEFALL_SCENARIOS, parseFfName, type FfRun, type FreefallAnalysis } from '../src/harness/scenarios/freefall/index.js';
import { defaultJobs, runPool } from './scenario-pool.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({
  options: {
    modes: { type: 'string' }, family: { type: 'string' }, variant: { type: 'string' }, seeds: { type: 'string' }, jobs: { type: 'string' },
    name: { type: 'string', default: 'current' }, save: { type: 'string', default: 'none' }, 'no-determinism': { type: 'boolean', default: false }, help: { type: 'boolean', default: false },
  },
  strict: true,
});
if (values.help) {
  console.log('Usage: npm run freefall:report -- [--modes protective,limp] [--family drop,spin] [--variant re] [--seeds 1,2] [--jobs N] [--name x] [--save failed|all] [--no-determinism]');
  process.exit(0);
}
const modes = values.modes?.split(',');
const fams = values.family?.split(',');
const vre = values.variant ? new RegExp(values.variant) : undefined;
const selected = FREEFALL_SCENARIOS.filter((s) => {
  const p = parseFfName(s.name);
  return (!modes || modes.includes(p.mode)) && (!fams || fams.includes(p.family)) && (!vre || vre.test(p.variant));
});
const seeds = values.seeds ? values.seeds.split(',').map(Number) : [...FF_SEEDS];
const jobs = values.jobs ? Number(values.jobs) : defaultJobs();
const plan = planRuns(selected, seeds);
const outDir = resolve(root, `reports/freefall-${values.name}`);
mkdirSync(outDir, { recursive: true });
const workerFile = new URL('./freefall-worker.ts', import.meta.url);
const save = values.save === 'all' || values.save === 'failed' ? values.save : 'none';
console.log(`freefall: ${selected.length} scenarios, ${plan.length} runs, ${jobs} job(s), spine ${process.env.RAGDOM_SPINE ?? 2}...`);
const t0 = performance.now();
const reports = await runPool(plan.map((p) => ({ scenario: p.scenario.name, seed: p.seed })), {
  jobs, save, outDir: join(outDir, 'recordings'), diagEvery: 1, workerFile, onResult: (_r, done, total) => done % 200 === 0 && console.log(`  ${done}/${total}`),
});
const runs: FfRun[] = reports.filter((r) => r.analysis).map((r) => ({ scenario: r.scenario, seed: r.seed, pass: r.pass, checks: r.checks, analysis: r.analysis as FreefallAnalysis }));
for (const e of reports.filter((r) => !r.analysis)) console.log(`ERROR ${e.scenario}#${e.seed}: ${e.checks[0]?.name}`);

let determinism = { checked: 0, mismatches: [] as string[] };
if (!values['no-determinism']) {
  const prot = runs.filter((r) => r.seed === seeds[0] && parseFfName(r.scenario).mode === 'protective');
  const again = await runPool(prot.map((r) => ({ scenario: r.scenario, seed: r.seed })), { jobs, save: 'none', outDir: join(outDir, 'recordings'), diagEvery: 1, workerFile });
  const h = new Map(prot.map((r) => [r.scenario, r.analysis.hash]));
  determinism = { checked: again.length, mismatches: again.filter((a) => (a.analysis as FreefallAnalysis | undefined)?.hash !== h.get(a.scenario)).map((a) => a.scenario) };
}
const wall = (performance.now() - t0) / 1000;
const usedModes = [...new Set(runs.map((r) => parseFfName(r.scenario).mode))];
const order = ['protective', 'limp', 'rigid', 'today'].filter((m) => usedModes.includes(m));
const fam = ffTable(runs, (r) => parseFfName(r.scenario).family, 'family', order);
const vari = ffTable(runs, (r) => { const p = parseFfName(r.scenario); return `${p.family} ${p.variant}`; }, 'variant', order);
const fails = ffFailureTable(runs, order);
const det = values['no-determinism'] ? 'determinism: not checked' : `determinism: ${determinism.checked} protective seed-${seeds[0]} reruns, ${determinism.mismatches.length} hash mismatches${determinism.mismatches.length ? ': ' + determinism.mismatches.join(', ') : ''}`;
const passed = runs.filter((r) => r.pass).length;
const md = [`# Free-fall report (${values.name})`, '', `${plan.length} runs (${passed} pass), seeds ${seeds.join(',')}, spine ${process.env.RAGDOM_SPINE ?? 2}, ${wall.toFixed(0)} s wall, ${jobs} jobs. ${det}`, '', '## By family', '', fam, '', '## By variant', '', vari, '', '## Failed checks', '', fails, ''].join('\n');
writeFileSync(join(outDir, 'report.md'), md);
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ name: values.name, seeds, wall, determinism, runs: runs.map((r) => ({ scenario: r.scenario, seed: r.seed, pass: r.pass, analysis: r.analysis, failed: r.checks.filter((c) => !c.pass).map((c) => c.name) })) }, null, 1));
console.log(md);
console.log(`\nReport: ${join(outDir, 'report.md')}`);
process.exit(0);
