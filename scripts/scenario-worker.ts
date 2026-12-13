/**
 * Worker thread of the parallel scenario runner (see `scenario-pool.ts`). Each task is one
 * (scenario, seed) run in its own world; the worker judges it, saves the recording when asked
 * and returns a small JSON-safe report (no poses cross the thread boundary).
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { parentPort } from 'node:worker_threads';
import { ALL_SCENARIOS, encodeRecording, runScenario } from '../src/harness/index.js';
import { analyse } from '../src/harness/scenarios/phase2/index.js';
import type { Check } from '../src/harness/index.js';
import { createWorld } from '../src/world/index.js';

export interface TaskMessage {
  readonly id: number;
  readonly scenario: string;
  readonly seed: number;
  readonly save: 'all' | 'failed' | 'none';
  readonly outDir: string;
  readonly diagEvery: number;
}

export interface RunReport {
  readonly id: number;
  readonly scenario: string;
  readonly seed: number;
  readonly pass: boolean;
  readonly wallMs: number;
  readonly steps: number;
  readonly checks: readonly Check[];
  readonly recordingFile?: string;
  readonly meta?: Readonly<Record<string, number | string | boolean>>;
  readonly analysis?: unknown;
}

const byName = new Map(ALL_SCENARIOS.map((s) => [s.name, s]));
const safe = (s: string): string => s.replace(/[^A-Za-z0-9._-]+/g, '_');

async function run(t: TaskMessage): Promise<RunReport> {
  const scenario = byName.get(t.scenario);
  if (!scenario) throw new Error(`unknown scenario ${t.scenario}`);
  const [r] = await runScenario(scenario, (seed) => createWorld({ seed }), { seeds: [t.seed], keepPoses: true, diagnosticsEvery: t.diagEvery });
  if (!r) throw new Error('no result');
  let recordingFile: string | undefined;
  if (t.save !== 'none' && !(t.save === 'failed' && r.pass) && r.recording.steps > 0) {
    mkdirSync(t.outDir, { recursive: true });
    recordingFile = `${safe(r.scenario)}__seed${r.seed}${r.pass ? '' : '__FAIL'}.rec`;
    writeFileSync(join(t.outDir, recordingFile), encodeRecording(r.recording));
  }
  let analysis: unknown;
  if (r.recording.meta?.p2kind !== undefined) {
    try {
      analysis = analyse(r.recording);
    } catch {
      analysis = undefined;
    }
  }
  return {
    id: t.id,
    scenario: r.scenario,
    seed: r.seed,
    pass: r.pass,
    wallMs: r.wallMs,
    steps: r.recording.steps,
    checks: r.checks,
    ...(recordingFile ? { recordingFile } : {}),
    ...(r.recording.meta ? { meta: r.recording.meta } : {}),
    ...(analysis !== undefined ? { analysis } : {}),
  };
}

parentPort!.on('message', (t: TaskMessage | 'exit') => {
  if (t === 'exit') {
    process.exit(0);
  }
  run(t).then(
    (report) => parentPort!.postMessage(report),
    (err: unknown) =>
      parentPort!.postMessage({
        id: t.id,
        scenario: t.scenario,
        seed: t.seed,
        pass: false,
        wallMs: 0,
        steps: 0,
        checks: [{ name: `worker error: ${err instanceof Error ? err.message : String(err)}`.slice(0, 300), pass: false, value: Number.NaN, limit: 0, unit: '', op: '==' }],
      } satisfies RunReport),
  );
});
parentPort!.postMessage('ready');
