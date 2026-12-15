/**
 * Fit judge report: the reduced balance / get-up / walk / wound-reach set on the stock body and on fitted bodies
 * (src/harness/scenarios/fit, docs/RIG-FIT-NOTES.md).
 *   npm run -s fit:report -- [--name x] [--jobs N] [--builds stock,s0.85,...] [--tests stand,push/40/0,...] [--seeds 1,2,3,4,5]
 * Writes reports/fit-<name>/summary.json and report.md.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { FIT_BUILDS, FIT_SEEDS, FIT_TESTS, buildDefinition, type FitResult } from '../src/harness/scenarios/fit/index.js';
import { createRigInfo } from '../src/rig/rigInfo.js';
import { defaultJobs, runPool } from './scenario-pool.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({
  options: { name: { type: 'string', default: 'current' }, jobs: { type: 'string' }, builds: { type: 'string' }, tests: { type: 'string' }, seeds: { type: 'string' } },
  strict: true,
});
const builds = values.builds ? values.builds.split(',') : FIT_BUILDS.map((b) => b.name);
const tests = values.tests ? values.tests.split(',') : [...FIT_TESTS];
const seeds = values.seeds ? values.seeds.split(',').map(Number) : [...FIT_SEEDS];
const jobs = Math.min(8, values.jobs ? Number(values.jobs) : defaultJobs());
const tasks = builds.flatMap((b) => tests.flatMap((t) => seeds.map((seed) => ({ scenario: `${b}|${t}`, seed }))));
const outDir = resolve(root, `reports/fit-${values.name}`);
mkdirSync(outDir, { recursive: true });
console.log(`fit judge: ${builds.length} builds x ${tests.length} tests x ${seeds.length} seeds = ${tasks.length} runs, ${jobs} job(s)...`);
const t0 = performance.now();
const reports = await runPool(tasks, { jobs, save: 'none', outDir, diagEvery: 1, workerFile: new URL('./fit-worker.ts', import.meta.url), onResult: (_r, d, n) => d % 50 === 0 && console.log(`  ${d}/${n}`) });
const wall = (performance.now() - t0) / 1000;
const results: FitResult[] = reports.map((r) => (r.analysis as FitResult | undefined) ?? { build: r.scenario.split('|')[0]!, test: r.scenario.split('|')[1]!, seed: r.seed, pass: false, detail: r.checks[0]?.name ?? 'error', hash: '' });
const group = (t: string): string => (t.startsWith('push/') ? `push${t.split('/')[1]}` : t);
const groups = [...new Set(tests.map(group))];
const cell = (b: string, g: string): string => {
  const rs = results.filter((r) => r.build === b && group(r.test) === g);
  return rs.length ? `${rs.filter((r) => r.pass).length}/${rs.length}` : '';
};
const info = (b: string): string => {
  const r = createRigInfo(buildDefinition(b));
  return `${r.stature!.toFixed(3)} m, ${r.totalMass.toFixed(1)} kg, leg ${r.legLength!.toFixed(3)} m`;
};
const lines = [
  `# Fit judge (${values.name})`, '',
  `${tasks.length} runs, seeds ${seeds.join(',')}, ${wall.toFixed(0)} s wall, ${jobs} jobs.`, '',
  `| build | body | ${groups.join(' | ')} | all |`,
  `|---|---|${groups.map(() => '---').join('|')}|---|`,
  ...builds.map((b) => `| ${b} | ${info(b)} | ${groups.map((g) => cell(b, g)).join(' | ')} | ${results.filter((r) => r.build === b && r.pass).length}/${results.filter((r) => r.build === b).length} |`),
  '', '## Failed runs', '',
  '| build | test | seed | detail |', '|---|---|---|---|',
  ...results.filter((r) => !r.pass).map((r) => `| ${r.build} | ${r.test} | ${r.seed} | ${r.detail} |`),
  '',
];
writeFileSync(join(outDir, 'report.md'), lines.join('\n'));
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ name: values.name, seeds, wall, results }, null, 1));
console.log(lines.join('\n'));
console.log(`\nReport: ${join(outDir, 'report.md')}`);
process.exit(0);
