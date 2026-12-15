/** Worker thread of the hands report (scenario-worker protocol): runs one (scenario, seed) of src/harness/scenarios/hands. */
import { parentPort } from 'node:worker_threads';
import { handsChecks, runHandsScenario } from '../src/harness/scenarios/hands/index.js';
import type { RunReport, TaskMessage } from './scenario-worker.js';

async function run(t: TaskMessage): Promise<RunReport> {
  const t0 = performance.now();
  const analysis = await runHandsScenario(t.scenario, t.seed);
  const checks = handsChecks(analysis);
  return { id: t.id, scenario: t.scenario, seed: t.seed, pass: checks.every((c) => c.pass), wallMs: performance.now() - t0, steps: 0, checks, analysis };
}

parentPort!.on('message', (t: TaskMessage | 'exit') => {
  if (t === 'exit') process.exit(0);
  run(t).then(
    (report) => parentPort!.postMessage(report),
    (err: unknown) => parentPort!.postMessage({
      id: t.id, scenario: t.scenario, seed: t.seed, pass: false, wallMs: 0, steps: 0,
      checks: [{ name: `worker error: ${err instanceof Error ? err.stack ?? err.message : String(err)}`.slice(0, 600), pass: false, value: Number.NaN, limit: 0, unit: '', op: '==' }],
    } satisfies RunReport),
  );
});
parentPort!.postMessage('ready');
