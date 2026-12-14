/**
 * Worker thread of the phase 3 report (same protocol as scenario-worker.ts): runs one (scenario, seed) of the falls suite,
 * returns its checks and the fall analysis (incl. the poses hash for the determinism check), saves the recording when asked.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { parentPort, workerData } from 'node:worker_threads';
import { encodeRecording, runScenario } from '../src/harness/index.js';
import { analyseFall, phase3HeightAt, PHASE3_SCENARIOS, setPhase3PushScale } from '../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../src/world/index.js';
import type { RunReport, TaskMessage } from './scenario-worker.js';

const ps = (workerData as { pushScale?: number } | undefined)?.pushScale;
if (ps !== undefined) setPhase3PushScale(ps);
const byName = new Map(PHASE3_SCENARIOS.map((s) => [s.name, s]));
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
  const analysis = r.recording.steps > 0 ? analyseFall(r.recording, phase3HeightAt(r.scenario)) : undefined;
  return {
    id: t.id, scenario: r.scenario, seed: r.seed, pass: r.pass, wallMs: r.wallMs, steps: r.recording.steps, checks: r.checks,
    ...(recordingFile ? { recordingFile } : {}),
    ...(r.recording.meta ? { meta: r.recording.meta } : {}),
    ...(analysis ? { analysis } : {}),
  };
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
