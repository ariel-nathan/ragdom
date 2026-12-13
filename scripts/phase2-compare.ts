/**
 * Compare the phase 2 results of the two balance implementations.
 *   npm run phase2:compare -- [--a reports/phase2-A] [--b reports/phase2-B] [--out reports/phase2-compare] [--run]
 * Reads <dir>/summary.json of both (run `npm run phase2:report -- --balance A|B` first, or pass --run to do both here)
 * and writes <out>/report.html (self-contained) and <out>/compare.json.
 */
import { spawnSync } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join, relative, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import type { SummaryJson } from '../src/harness/index.js';
import { aggregate } from '../src/harness/scenarios/phase2/report.js';
import { compareSummaries, renderCompareHtml } from '../src/harness/scenarios/phase2/compare.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({
  options: {
    a: { type: 'string', default: 'reports/phase2-A' },
    b: { type: 'string', default: 'reports/phase2-B' },
    out: { type: 'string', default: 'reports/phase2-compare' },
    run: { type: 'boolean', default: false },
    jobs: { type: 'string' },
    help: { type: 'boolean', default: false },
  },
  strict: true,
});
if (values.help) {
  console.log('Usage: npm run phase2:compare -- [--a dir] [--b dir] [--out dir] [--run] [--jobs N]');
  process.exit(0);
}

const dirA = resolve(root, values.a!);
const dirB = resolve(root, values.b!);
const outDir = resolve(root, values.out!);

if (values.run) {
  for (const impl of ['A', 'B']) {
    const args = ['tsx', 'scripts/phase2-report.ts', '--balance', impl, '--out', impl === 'A' ? values.a! : values.b!];
    if (values.jobs) args.push('--jobs', values.jobs);
    const r = spawnSync('npx', args, { cwd: root, stdio: 'inherit', shell: true });
    if (r.error) throw r.error; // a failing suite (exit 1) is the normal case while balancing is unfinished
  }
}

const load = (dir: string): SummaryJson => {
  const p = join(dir, 'summary.json');
  if (!existsSync(p)) {
    console.error(`Missing ${p}. Run: npm run phase2:report -- --balance A|B (or pass --run).`);
    process.exit(2);
  }
  return JSON.parse(readFileSync(p, 'utf8')) as SummaryJson;
};
const sa = load(dirA);
const sb = load(dirB);
const ra = aggregate(sa);
const rb = aggregate(sb);
mkdirSync(outDir, { recursive: true });
const link = (d: string): string => relative(outDir, join(d, 'report.html')).replace(/\\/g, '/');
writeFileSync(join(outDir, 'report.html'), renderCompareHtml(ra, rb, sa, sb, { linkA: link(dirA), linkB: link(dirB) }));
const cmp = compareSummaries(sa, sb);
writeFileSync(
  join(outDir, 'compare.json'),
  JSON.stringify({ a: { balance: sa.balance, passed: ra.totals.passed, runs: ra.totals.runs }, b: { balance: sb.balance, passed: rb.totals.passed, runs: rb.totals.runs }, winsA: cmp.winsA, winsB: cmp.winsB, ties: cmp.ties, differing: cmp.differing.map((r) => r.name) }, null, 2) + '\n',
);
console.log(`A ${ra.totals.passed}/${ra.totals.runs} passed, B ${rb.totals.passed}/${rb.totals.runs} passed; scenario winners: A ${cmp.winsA}, B ${cmp.winsB}, tie ${cmp.ties}; ${cmp.differing.length} scenario(s) differ.`);
console.log(`Report: ${join(outDir, 'report.html')}`);
