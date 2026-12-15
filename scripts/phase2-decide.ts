/**
 * Decision mode: the phase 2 suite over ten seeds, compared with a stored baseline.
 *   npm run phase2:decide -- --balance B [--name x] [--save-baseline] [--jobs N]
 *   npm run phase2:decide -- --compare <summary-a.json> <summary-b.json>
 * Body: --spine 4 runs the 21-part four-segment spine variant (src/rig/variants.ts; same as RAGDOM_SPINE=4 in the environment,
 * which every worker inherits). Default: today's 19-part humanoid.
 *
 * Runs `phase2:report` with seeds 1-10 into `reports/dec-<name>` (default name: the balance letter), then prints the comparison against
 * `reports/dec-baseline-<A|B>/summary.json` (per family pass / recovered with a two-proportion |z| >= 2 mark, totals, the families that got
 * significantly worse). `--save-baseline` stores this run's summary as the new baseline after printing the comparison with the old one.
 */
import { spawnSync } from 'node:child_process';
import { copyFileSync, existsSync, mkdirSync, readFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import type { SummaryJson } from '../src/harness/index.js';
import { compareSummaries, formatComparison } from '../src/harness/scenarios/phase2/decide.js';
import { parseBalanceImpl, parseTune, validateTune } from '../src/harness/scenarios/phase2/index.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values, positionals } = parseArgs({
  options: { balance: { type: 'string' }, name: { type: 'string' }, 'save-baseline': { type: 'boolean', default: false }, compare: { type: 'boolean', default: false }, jobs: { type: 'string' }, tune: { type: 'string' }, spine: { type: 'string' }, help: { type: 'boolean', default: false } },
  allowPositionals: true,
  strict: true,
});
const read = (p: string): SummaryJson => JSON.parse(readFileSync(resolve(root, p), 'utf8')) as SummaryJson;

if (values.help) {
  console.log('Usage: npm run phase2:decide -- --balance A|B [--name x] [--save-baseline] [--jobs N] [--tune json]\n       npm run phase2:decide -- --compare a/summary.json b/summary.json');
  process.exit(0);
}
if (values.compare) {
  const [a, b] = positionals;
  if (!a || !b) {
    console.error('--compare needs two summary.json paths');
    process.exit(2);
  }
  const [sa, sb] = [read(a), read(b)];
  for (const [n, sm] of [[a, sa], [b, sb]] as const) if (sm.tune && Object.keys(sm.tune).length) console.log(`${n}: tuning overrides ${JSON.stringify(sm.tune)}`);
  console.log(formatComparison(compareSummaries(sa, sb), { base: a, cur: b }));
  process.exit(0);
}

const impl = parseBalanceImpl(values.balance ?? 'A');
if (!impl) {
  console.error('--balance must be A or B');
  process.exit(2);
}
const tune = parseTune(values.tune ?? process.env.PHASE2_TUNE);
try {
  validateTune(tune, impl);
} catch (e) {
  console.error((e as Error).message);
  process.exit(2);
}
const tuneSlug = Object.entries(tune).map(([k, v]) => `${k}=${v}`).join('_').replace(/[^A-Za-z0-9=._-]/g, '');
// without --name the folder name carries the overrides, so two sweeps are distinguishable on disk (the summary stores them too)
const name = values.name ?? (tuneSlug ? `${impl}-tune-${tuneSlug}` : impl);
const outRel = `reports/dec-${name}`;
const args = ['tsx', 'scripts/phase2-report.ts', '--balance', impl, '--seeds', '1,2,3,4,5,6,7,8,9,10', '--out', outRel, '--worst', '0'];
if (values.jobs) args.push('--jobs', values.jobs);
const r = spawnSync('npx', args, { cwd: root, stdio: 'inherit', shell: true, env: { ...process.env, ...(values.tune !== undefined ? { PHASE2_TUNE: values.tune } : {}), ...(values.spine !== undefined ? { RAGDOM_SPINE: values.spine } : {}) } });
if (r.error) throw r.error;
const summaryPath = join(root, outRel, 'summary.json');
if (!existsSync(summaryPath)) {
  console.error(`The run produced no ${summaryPath}`);
  process.exit(1);
}
const baselineRel = `reports/dec-baseline-${impl}/summary.json`;
const current = read(join(outRel, 'summary.json'));
if (current.tune && Object.keys(current.tune).length) console.log(`tuning overrides of this run: ${JSON.stringify(current.tune)}`);
console.log('\n==== decision: comparison with the stored baseline ====');
if (existsSync(join(root, baselineRel))) console.log(formatComparison(compareSummaries(read(baselineRel), current), { base: `baseline ${impl}`, cur: `dec-${name}` }));
else console.log(`no baseline at ${baselineRel} yet (use --save-baseline)`);
if (values['save-baseline']) {
  mkdirSync(join(root, dirname(baselineRel)), { recursive: true });
  copyFileSync(summaryPath, join(root, baselineRel));
  console.log(`baseline saved: ${baselineRel}`);
}
process.exit(0);
