/** Worker thread of `anim:report`: runs one (scenario, seed, spine) of the animated locomotion suite. */
import { parentPort } from 'node:worker_threads';
import { ANIM_SCENARIOS, runAnim } from '../src/harness/scenarios/animated/index.js';

export interface AnimTask { readonly id: number; readonly scenario: string; readonly seed: number; readonly spine: number; readonly source?: 'procedural' | 'clip' }

const byName = new Map(ANIM_SCENARIOS.map((s) => [s.name, s]));

parentPort!.on('message', (t: AnimTask) => {
  const sc = byName.get(t.scenario);
  const go = async (): Promise<unknown> => {
    if (!sc) throw new Error(`unknown scenario ${t.scenario}`);
    return { id: t.id, ...(await runAnim(sc, t.seed, t.spine, t.source ?? 'procedural')) };
  };
  go().then((m) => parentPort!.postMessage(m), (e: unknown) => parentPort!.postMessage({ id: t.id, scenario: t.scenario, seed: t.seed, spine: t.spine, error: e instanceof Error ? `${e.message}\n${e.stack}` : String(e) }));
});
parentPort!.postMessage('ready');
