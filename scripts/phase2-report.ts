/**
 * Phase 2 acceptance report.
 *   npm run phase2:report -- [--balance A|B] [--jobs N] [--out reports/phase2-<A|B>] [--seeds 1,2,3] [--worst 12]
 *                            [--sandbox-url http://localhost:5173] [--from-summary]
 *
 * Runs the `phase2` scenarios in parallel (no recordings), picks the worst failing runs,
 * re-runs just those saving their `.rec` files, then writes `<out>/summary.json` and the
 * self-contained `<out>/report.html`. The previous summary (if any) is kept as
 * `<out>/summary.previous.json` and diffed against; regressions are highlighted.
 * The balance implementation is A (bodyBalance) by default or B (bodyBalanceB); `--balance` / env BALANCE_IMPL.
 * `--from-summary` re-renders the HTML from the existing summary.json without running anything.
 */
import { existsSync, mkdirSync, readFileSync, renameSync, rmSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { ALL_SCENARIOS, buildSummary, filterScenarios, planRuns, summaryToJson } from '../src/harness/index.js';
import type { SummaryJson } from '../src/harness/index.js';
import { aggregate, familyTable, formatFamilyTable, renderHtml, worstKeys } from '../src/harness/scenarios/phase2/report.js';
import { PERF_SUBSET, SEEDS } from '../src/harness/scenarios/phase2/targets.js';
import { envTune, validateTune, applicableScenarios, filterSubset, currentBalanceImpl, parseBalanceImpl } from '../src/harness/scenarios/phase2/index.js';
import { defaultJobs, runPool } from './scenario-pool.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({
  options: {
    jobs: { type: 'string' },
    out: { type: 'string' },
    balance: { type: 'string' },
    family: { type: 'string', multiple: true },
    perf: { type: 'boolean', default: false },
    tune: { type: 'string' },
    dirs: { type: 'string' },
    impulses: { type: 'string' },
    seeds: { type: 'string' },
    worst: { type: 'string', default: '12' },
    tag: { type: 'string', default: 'phase2' },
    'sandbox-url': { type: 'string', default: 'http://localhost:5173' },
    'from-summary': { type: 'boolean', default: false },
    help: { type: 'boolean', default: false },
  },
  strict: true,
});
if (values.help) {
  console.log('Usage: npm run phase2:report -- [--jobs N] [--out dir] [--seeds 1,2,3] [--worst N] [--tag phase2] [--sandbox-url url] [--from-summary]\n  Subsets for quick iteration (written to reports/phase2-<A|B>-subset unless --out is given):\n    --family push-30 --family hit-60 (repeatable; ids: stand-quiet, push-<J>, hit-<J>, shove, double-push, slope-quiet, slope-push, box-quiet, ledge, rough-quiet, rough-push, strength, random; push = all pushes; terrain = slope/box/rough/ledge)\n    --dirs 0,180  --impulses 30,45\n  --tune <json object> (or env PHASE2_TUNE): override entries of the active balance implementation tuning object in every worker (unknown keys are an error)\n  --perf: run the fixed PERF_SUBSET serially (1 worker, seed 1) with the timing budgets as real checks (quiet machine only; written to reports/phase2-<A|B>-perf).');
  process.exit(0);
}

if (values.balance !== undefined) {
  const impl = parseBalanceImpl(values.balance);
  if (!impl) {
    console.error('--balance must be A or B');
    process.exit(2);
  }
  process.env.BALANCE_IMPL = impl; // read by the scenarios; inherited by the worker threads
}
if (values.perf) process.env.PHASE2_PERF = '1'; // timing budgets become checks (scenarios.ts: perfMode)
const balance = currentBalanceImpl();
if (values.tune !== undefined) process.env.PHASE2_TUNE = values.tune; // read by every worker (tuning.ts)
let tune: Readonly<Record<string, number | boolean | string>> = {};
try {
  tune = envTune();
  validateTune(tune, balance); // unknown keys are an error
} catch (e) {
  console.error((e as Error).message);
  process.exit(2);
}
if (Object.keys(tune).length) console.log(`tuning overrides: ${JSON.stringify(tune)}`);
const numList = (v: string | undefined): number[] | undefined => (v ? v.split(',').map(Number) : undefined);
const subset = { families: values.family?.flatMap((f) => f.split(',')), dirs: numList(values.dirs), impulses: numList(values.impulses) };
const isSubset = !values.perf && !!(subset.families?.length || subset.dirs?.length || subset.impulses?.length);
const outRel = values.out ?? `reports/phase2-${balance}${values.perf ? '-perf' : isSubset ? '-subset' : ''}`;
const outDir = resolve(root, outRel);
const summaryPath = join(outDir, 'summary.json');
const previousPath = join(outDir, 'summary.previous.json');
const recDir = join(outDir, 'recordings');
const readSummary = (p: string): SummaryJson | undefined => {
  try {
    return existsSync(p) ? (JSON.parse(readFileSync(p, 'utf8')) as SummaryJson) : undefined;
  } catch {
    return undefined;
  }
};

mkdirSync(outDir, { recursive: true });
let summary: SummaryJson;
let previous: SummaryJson | undefined;

if (values['from-summary']) {
  const s = readSummary(summaryPath);
  if (!s) {
    console.error(`No ${summaryPath} to render from.`);
    process.exit(2);
  }
  summary = s;
  previous = readSummary(previousPath);
} else {
  previous = readSummary(summaryPath);
  const seeds = values.perf ? [1] : values.seeds ? values.seeds.split(',').map(Number) : [...SEEDS];
  const jobs = values.perf ? 1 : values.jobs ? Number(values.jobs) : defaultJobs();
  const tagged = applicableScenarios(filterScenarios(ALL_SCENARIOS, { tags: [values.tag!] }));
  const selected = values.perf ? tagged.filter((s) => (PERF_SUBSET as readonly string[]).includes(s.name)) : filterSubset(tagged, subset);
  const plan = planRuns(selected, seeds);
  if (plan.length === 0) {
    console.error(`No scenarios tagged ${values.tag}.`);
    process.exit(2);
  }
  console.log(`phase 2 (balance ${balance}): ${selected.length} scenarios, ${plan.length} runs, ${jobs} job(s)...`);
  const t0 = performance.now();
  const reports = await runPool(
    plan.map((p) => ({ scenario: p.scenario.name, seed: p.seed })),
    { jobs, save: 'none', outDir: recDir, diagEvery: 1, onResult: (_r, done, total) => done % 100 === 0 && console.log(`  ${done}/${total}`) },
  );
  const asResults = reports.map((r) => ({ scenario: r.scenario, seed: r.seed, pass: r.pass, checks: r.checks, wallMs: r.wallMs, recording: { steps: r.steps } as never }));
  const details = new Map(reports.map((r) => [`${r.scenario}#${r.seed}`, { meta: r.meta, analysis: r.analysis }]));
  const files = new Map<string, string>();

  // Second pass: save recordings of the worst cases only (a full set would be hundreds of MB).
  const first = aggregate(buildSummary(asResults, files, undefined, details));
  const worst = worstKeys(first).slice(0, Number(values.worst));
  if (worst.length > 0) {
    rmSync(recDir, { recursive: true, force: true });
    const saved = await runPool(worst, { jobs, save: 'all', outDir: recDir, diagEvery: 1 });
    for (const s of saved) if (s.recordingFile) files.set(`${s.scenario}#${s.seed}`, s.recordingFile);
  }
  const wall = (performance.now() - t0) / 1000;
  const built = buildSummary(asResults, files, undefined, details, { suiteWallSeconds: Math.round(wall * 10) / 10, jobs, balance });
  const ft = familyTable(built);
  summary = { ...built, ...(Object.keys(tune).length ? { tune } : {}), families: ft.rows, phase2Totals: { ...ft.totals, timing: ft.timing } };
  if (existsSync(summaryPath)) renameSync(summaryPath, previousPath);
  writeFileSync(summaryPath, summaryToJson(summary));
}

const report = aggregate(summary, previous);
const html = renderHtml(report, { sandboxUrl: values['sandbox-url'], recordingsUrlPath: `/${outRel.replace(/\\/g, '/').replace(/^\/+/, '')}/recordings` });
writeFileSync(join(outDir, 'report.html'), html);
// Machine-readable aggregate next to the raw summary.
writeFileSync(join(outDir, 'report.json'), JSON.stringify(report, null, 2) + '\n');

const failing = report.totals.runs - report.totals.passed;
const fam = familyTable(summary);
console.log(`\n${formatFamilyTable(fam, !!values.perf)}`);
console.log(`\n${report.totals.runs} runs: ${report.totals.passed} passed, ${failing} failed.`);
if (report.diff) console.log(`vs previous: ${report.diff.regressions.length} regression(s), ${report.diff.fixes.length} fixed.`);
console.log(`Summary: ${summaryPath}\nReport:  ${join(outDir, 'report.html')}`);
process.exit(failing > 0 ? 1 : 0);
