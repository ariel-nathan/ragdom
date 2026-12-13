/**
 * Scenario CLI.
 *   npm run scenarios -- [--tag balance] [--name pattern] [--seeds 1,2,3] [--out reports/scenarios]
 *                        [--save all|failed|none] [--bail] [--fake] [--diag-every N] [--list]
 *
 * Exit codes: 0 all passed, 1 at least one scenario failed, 2 usage/infrastructure error
 * (e.g. src/world/index.ts missing).
 */
import { existsSync, mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { parseArgs } from 'node:util';
import {
  ALL_SCENARIOS,
  planRuns,
  buildSummary,
  encodeRecording,
  filterScenarios,
  formatResultsTable,
  formatSummaryLine,
  runSuite,
  summaryToJson,
} from '../src/harness/index.js';
import type { ScenarioResult } from '../src/harness/index.js';
import { analyse, applicableScenarios, currentBalanceImpl, parseBalanceImpl } from '../src/harness/scenarios/phase2/index.js';
import type { CreateWorld, World } from '../src/world/types.js';
import { defaultJobs, runPool } from './scenario-pool.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');

function fail(message: string, code = 2): never {
  console.error(message);
  process.exit(code);
}

const { values } = parseArgs({
  options: {
    tag: { type: 'string', multiple: true },
    name: { type: 'string', multiple: true },
    seeds: { type: 'string' },
    out: { type: 'string', default: 'reports/scenarios' },
    save: { type: 'string', default: 'failed' },
    bail: { type: 'boolean', default: false },
    fake: { type: 'boolean', default: false },
    'diag-every': { type: 'string' },
    jobs: { type: 'string' },
    balance: { type: 'string' },
    list: { type: 'boolean', default: false },
    verbose: { type: 'boolean', default: false },
    help: { type: 'boolean', default: false },
  },
  strict: true,
});

if (values.help) {
  console.log(
    'Usage: npm run scenarios -- [--tag t] [--name pattern] [--seeds 1,2,3] [--out dir] [--save all|failed|none]\n' +
      '                            [--bail] [--fake] [--diag-every N] [--jobs N] [--balance A|B] [--list] [--verbose]\n' +
      '  --balance A|B: balance implementation for the phase2 suite (A = bodyBalance, B = bodyBalanceB; default A, or env BALANCE_IMPL).\n' +
      '  --jobs N: run on N worker threads (default: cores - 1, max 8; 1 = in this process). Results are identical for any N.\n' +
      '  --tag/--name may be repeated or comma separated; --name accepts substrings or /regex/.',
  );
  process.exit(0);
}

const split = (xs: string[] | undefined): string[] => (xs ?? []).flatMap((x) => x.split(',')).map((x) => x.trim()).filter(Boolean);
const tags = split(values.tag);
const names = values.name ?? []; // regexes may contain commas, so no splitting
const save = values.save;
if (save !== 'all' && save !== 'failed' && save !== 'none') fail(`--save must be all, failed or none (got "${save}")`);
let seeds: number[] = [1];
if (values.seeds) {
  seeds = values.seeds.split(',').map((s) => Number(s.trim()));
  if (seeds.length === 0 || seeds.some((s) => !Number.isInteger(s))) fail(`--seeds must be a comma-separated list of integers (got "${values.seeds}")`);
}
const diagEvery = values['diag-every'] ? Number(values['diag-every']) : 1;
if (!Number.isInteger(diagEvery) || diagEvery < 1) fail('--diag-every must be a positive integer');

if (values.balance !== undefined) {
  const impl = parseBalanceImpl(values.balance);
  if (!impl) fail('--balance must be A or B');
  process.env.BALANCE_IMPL = impl; // read by the scenarios and inherited by the worker threads
}
const balanceImpl = currentBalanceImpl();
const selected = applicableScenarios(filterScenarios(ALL_SCENARIOS, { tags, names }));
if (values.list) {
  for (const s of selected) console.log(`${s.name.padEnd(28)} ${String(s.duration).padStart(5)} s  [${s.tags.join(', ')}]  ${s.description}`);
  process.exit(0);
}
if (selected.length === 0) fail(`No scenarios match (tags: ${tags.join(',') || '-'}; names: ${names.join(',') || '-'}). ${ALL_SCENARIOS.length} scenarios registered.`);

async function loadCreateWorld(): Promise<(seed: number) => Promise<World>> {
  if (values.fake) {
    const mod = await import('../tests/harness/fakeWorld.js');
    return (seed) => mod.createFakeWorld({ seed });
  }
  const worldIndex = join(root, 'src', 'world', 'index.ts');
  if (!existsSync(worldIndex)) {
    fail(
      `src/world/index.ts does not exist yet, so there is no real world to run against.\n` +
        `Run with --fake to exercise the harness pipeline with the FakeWorld fixture.`,
    );
  }
  let mod: { createWorld?: CreateWorld };
  try {
    mod = (await import(pathToFileURL(worldIndex).href)) as { createWorld?: CreateWorld };
  } catch (err) {
    fail(`Failed to import src/world/index.ts: ${err instanceof Error ? (err.stack ?? err.message) : String(err)}`);
  }
  const createWorld = mod.createWorld;
  if (typeof createWorld !== 'function') fail('src/world/index.ts does not export a createWorld function.');
  return (seed) => createWorld({ seed });
}

const jobs = values.jobs ? Number(values.jobs) : values.fake ? 1 : defaultJobs();
if (!Number.isInteger(jobs) || jobs < 1) fail('--jobs must be a positive integer');
const useColor = Boolean(process.stdout.isTTY) && !process.env.NO_COLOR;
const outDir = resolve(root, values.out);
const files = new Map<string, string>();
const details = new Map<string, { meta?: Readonly<Record<string, number | string | boolean>>; analysis?: unknown }>();
const safe = (s: string): string => s.replace(/[^A-Za-z0-9._-]+/g, '_');
const plan = planRuns(selected, seeds);
const t0 = performance.now();

console.log(`Running ${selected.length} scenario(s), ${plan.length} run(s) against ${values.fake ? 'FakeWorld' : 'src/world'} on ${jobs} job(s)...`);

function maybeSave(r: ScenarioResult): void {
  if (save === 'none' || (save === 'failed' && r.pass)) return;
  if (r.recording.steps === 0) return;
  mkdirSync(outDir, { recursive: true });
  const file = `${safe(r.scenario)}__seed${r.seed}${r.pass ? '' : '__FAIL'}.rec`;
  writeFileSync(join(outDir, file), encodeRecording(r.recording));
  files.set(`${r.scenario}#${r.seed}`, file);
}

let results: ScenarioResult[];
const quiet = plan.length > 80 && !values.verbose;
if (jobs > 1 && !values.fake) {
  const reports = await runPool(
    plan.map((p) => ({ scenario: p.scenario.name, seed: p.seed })),
    {
      jobs,
      save: save as 'all' | 'failed' | 'none',
      outDir,
      diagEvery,
      bail: values.bail,
      onResult: (r, done, total) => {
        if (quiet ? done % 50 === 0 || !r.pass : true) console.log(`  [${done}/${total}] ${r.pass ? 'pass' : 'FAIL'}  ${r.scenario} seed ${r.seed}  (${r.wallMs.toFixed(0)} ms)`);
      },
    },
  );
  results = reports.map((r) => {
    const key = `${r.scenario}#${r.seed}`;
    if (r.recordingFile) files.set(key, r.recordingFile);
    details.set(key, { meta: r.meta, analysis: r.analysis });
    // Poses stay in the worker; the table and the summary only need the step count.
    return { scenario: r.scenario, seed: r.seed, pass: r.pass, checks: r.checks, wallMs: r.wallMs, recording: { steps: r.steps } as ScenarioResult['recording'] };
  });
} else {
  const createWorld = await loadCreateWorld();
  results = await runSuite(selected, createWorld, {
    seeds,
    keepPoses: true, // pose-based metrics (feet sliding, path length) need the poses even when not saving
    diagnosticsEvery: diagEvery,
    bail: values.bail,
    onResult: (r) => {
      maybeSave(r);
      let analysis: unknown;
      if (r.recording.meta?.p2kind !== undefined) {
        try {
          analysis = analyse(r.recording);
        } catch {
          analysis = undefined;
        }
      }
      details.set(`${r.scenario}#${r.seed}`, { meta: r.recording.meta, analysis });
      if (!quiet) console.log(`  ${r.pass ? 'pass' : 'FAIL'}  ${r.scenario} seed ${r.seed}  (${r.wallMs.toFixed(0)} ms)`);
    },
  });
}
const suiteSeconds = (performance.now() - t0) / 1000;

console.log('');
const shown = quiet ? results.filter((r) => !r.pass) : results;
if (quiet) console.log(`(${results.length - shown.length} passing run(s) hidden; --verbose lists everything)`);
console.log(formatResultsTable(shown, { color: useColor, verbose: values.verbose }));
console.log('');
console.log(formatSummaryLine(results, { color: useColor }) + `  (suite wall ${suiteSeconds.toFixed(1)} s on ${jobs} job(s))`);

mkdirSync(outDir, { recursive: true });
const summaryPath = join(outDir, 'summary.json');
writeFileSync(summaryPath, summaryToJson(buildSummary(results, files, undefined, details, { suiteWallSeconds: Math.round(suiteSeconds * 10) / 10, jobs, balance: balanceImpl })));
console.log(`Summary: ${summaryPath}`);
if (files.size > 0) console.log(`Recordings: ${files.size} file(s) in ${outDir}`);

process.exit(results.some((r) => !r.pass) ? 1 : 0);
