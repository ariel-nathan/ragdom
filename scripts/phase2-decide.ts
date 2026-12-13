/**
 * Decision mode: the phase 2 suite over ten seeds, compared with a stored baseline.
 *   npm run phase2:decide -- --balance B [--name x] [--save-baseline] [--jobs N]
 *   npm run phase2:decide -- --compare <summary-a.json> <summary-b.json>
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
import { parseBalanceImpl } from '../src/harness/scenarios/phase2/index.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values, positionals } = parseArgs({
  options: { balance: { type: 'string' }, name: { type: 'string' }, 'save-baseline': { type: 'boolean', default: false }, compare: { type: 'boolean', default: false }, jobs: { type: 'string' }, help: { type: 'boolean', default: false } },
  allowPositionals: true,
  strict: true,
});
const read = (p: string): SummaryJson => JSON.parse(readFileSync(resolve(root, p), 'utf8')) as SummaryJson;

if (values.help) {
  console.log('Usage: npm run phase2:decide -- --balance A|B [--name x] [--save-baseline] [--jobs N]\n       npm run phase2:decide -- --compare a/summary.json b/summary.json');
  process.exit(0);
}
if (values.compare) {
  const [a, b] = positionals;
  if (!a || !b) {
    console.error('--compare needs two summary.json paths');
    process.exit(2);
  }
  console.log(formatComparison(compareSummaries(read(a), read(b)), { base: a, cur: b }));
  process.exit(0);
}

const impl = parseBalanceImpl(values.balance ?? 'A');
if (!impl) {
  console.error('--balance must be A or B');
  process.exit(2);
}
const name = values.name ?? impl;
const outRel = `reports/dec-${name}`;
const args = ['tsx', 'scripts/phase2-report.ts', '--balance', impl, '--seeds', '1,2,3,4,5,6,7,8,9,10', '--out', outRel, '--worst', '0'];
if (values.jobs) args.push('--jobs', values.jobs);
const r = spawnSync('npx', args, { cwd: root, stdio: 'inherit', shell: true });
if (r.error) throw r.error;
const summaryPath = join(root, outRel, 'summary.json');
if (!existsSync(summaryPath)) {
  console.error(`The run produced no ${summaryPath}`);
  process.exit(1);
}
const baselineRel = `reports/dec-baseline-${impl}/summary.json`;
const current = read(join(outRel, 'summary.json'));
console.log('\n==== decision: comparison with the stored baseline ====');
if (existsSync(join(root, baselineRel))) console.log(formatComparison(compareSummaries(read(baselineRel), current), { base: `baseline ${impl}`, cur: `dec-${name}` }));
else console.log(`no baseline at ${baselineRel} yet (use --save-baseline)`);
if (values['save-baseline']) {
  mkdirSync(join(root, dirname(baselineRel)), { recursive: true });
  copyFileSync(summaryPath, join(root, baselineRel));
  console.log(`baseline saved: ${baselineRel}`);
}
process.exit(0);
