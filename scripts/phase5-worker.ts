/**
 * Worker thread of the phase 5 report (same protocol as scenario-worker.ts): runs one (scenario, seed) of the get-up suite
 * and returns its checks and analysis (incl. the final-state hash for the determinism check). Recordings are not saved.
 */
import { parentPort } from 'node:worker_threads';
import { phase5Checks, runPhase5, scenarioOf } from '../src/harness/scenarios/phase5/index.js';
import type { RunReport, TaskMessage } from './scenario-worker.js';

async function run(t: TaskMessage): Promise<RunReport> {
  const s = scenarioOf(t.scenario);
  if (!s) throw new Error(`unknown scenario ${t.scenario}`);
  const t0 = performance.now();
  const analysis = await runPhase5(s, t.seed);
  const checks = phase5Checks(s, analysis);
  return { id: t.id, scenario: t.scenario, seed: t.seed, pass: checks.every((c) => c.pass), wallMs: performance.now() - t0, steps: 0, checks, analysis };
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
