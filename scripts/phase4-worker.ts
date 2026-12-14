/** Worker thread of `phase4:report`: runs one (scenario, seed) of the phase 4 suite and returns its checks and a hash. */
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { parentPort } from 'node:worker_threads';
import { encodeRecording, runScenario, type Recording } from '../src/harness/index.js';
import { PHASE4_SCENARIOS, type Phase4Run } from '../src/harness/scenarios/phase4/index.js';
import { createWorld } from '../src/world/index.js';

export interface P4Task { readonly id: number; readonly scenario: string; readonly seed: number; readonly save?: string }

const byName = new Map(PHASE4_SCENARIOS.map((s) => [s.name, s]));

/** FNV-1a over the bytes of the poses and every extra track. */
export function hashRecording(rec: Recording): string {
  let h = 0x811c9dc5;
  const feed = (a: Float32Array): void => {
    const u = new Uint8Array(a.buffer, a.byteOffset, a.byteLength);
    for (let i = 0; i < u.length; i++) { h ^= u[i]!; h = Math.imul(h, 0x01000193) >>> 0; }
  };
  feed(rec.poses);
  for (const k of Object.keys(rec.tracks.extra).sort()) feed(rec.tracks.extra[k]!);
  return h.toString(16).padStart(8, '0');
}

parentPort!.on('message', (t: P4Task) => {
  const sc = byName.get(t.scenario);
  const run = async (): Promise<Phase4Run & { id: number }> => {
    if (!sc) throw new Error(`unknown scenario ${t.scenario}`);
    const [r] = await runScenario(sc, (seed) => createWorld({ seed }), { seeds: [t.seed], keepPoses: true });
    if (!r) throw new Error('no result');
    if (t.save) { mkdirSync(t.save, { recursive: true }); writeFileSync(join(t.save, `${r.scenario}__seed${r.seed}${r.pass ? '' : '__FAIL'}.rec`), encodeRecording(r.recording)); }
    return { id: t.id, scenario: r.scenario, seed: r.seed, pass: r.pass, checks: r.checks, hash: hashRecording(r.recording), wallMs: r.wallMs };
  };
  run().then((m) => parentPort!.postMessage(m), (e: unknown) => parentPort!.postMessage({
    id: t.id, scenario: t.scenario, seed: t.seed, pass: false, hash: '', wallMs: 0,
    checks: [{ name: `worker error: ${e instanceof Error ? e.message : String(e)}`.slice(0, 300), pass: false, value: Number.NaN, limit: 0, unit: '', op: '==' }],
  }));
});
parentPort!.postMessage('ready');
