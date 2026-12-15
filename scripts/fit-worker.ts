/**
 * Worker thread of the fit judge (scenario-pool protocol): one (build/test, seed) run of src/harness/scenarios/fit.
 * The pool's scenario name is `${build}|${test}`.
 */
import { parentPort } from 'node:worker_threads';
import { runFit } from '../src/harness/scenarios/fit/index.js';
import type { RunReport, TaskMessage } from './scenario-worker.js';

async function run(t: TaskMessage): Promise<RunReport> {
  const [build, test] = t.scenario.split('|') as [string, string];
  const t0 = performance.now();
  const r = await runFit(build, test, t.seed);
  return { id: t.id, scenario: t.scenario, seed: t.seed, pass: r.pass, wallMs: performance.now() - t0, steps: 0, checks: [], analysis: r };
}

parentPort!.on('message', (t: TaskMessage | 'exit') => {
  if (t === 'exit') process.exit(0);
  run(t).then(
    (report) => parentPort!.postMessage(report),
    (err: unknown) => parentPort!.postMessage({
      id: t.id, scenario: t.scenario, seed: t.seed, pass: false, wallMs: 0, steps: 0,
      checks: [{ name: `worker error: ${err instanceof Error ? err.message : String(err)}`.slice(0, 300), pass: false, value: Number.NaN, limit: 0, unit: '', op: '==' }],
    } satisfies RunReport),
  );
});
parentPort!.postMessage('ready');
