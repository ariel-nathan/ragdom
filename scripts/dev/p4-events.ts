/** Dev: print the events (and every EVERY-th sample of the named tracks) of one phase 4 run.
 *  npx tsx scripts/dev/p4-events.ts <scenario> [seed] [track,track,...]   (EVERY=15 default) */
import { runScenario } from '../../src/harness/index.js';
import { PHASE4_SCENARIOS } from '../../src/harness/scenarios/phase4/index.js';
import { createWorld } from '../../src/world/index.js';
const [name, seedS] = process.argv.slice(2);
const sc = PHASE4_SCENARIOS.find((s) => s.name === name)!;
const [r] = await runScenario(sc, (seed) => createWorld({ seed }), { seeds: [Number(seedS ?? 1)] });
for (const e of r!.recording.events) if (e.type !== 'rig' && !e.type.startsWith('footDown') && e.type !== 'step') console.log((e.step / 60).toFixed(3), e.source, e.type, JSON.stringify(e.data ?? {}).slice(0, 200));
const tr = (process.argv[4] ?? 'handWound').split(',');
for (let i = 0; i < r!.recording.steps; i += Number(process.env.EVERY ?? 15)) console.log((i / 60).toFixed(2), tr.map((t) => `${t}=${r!.recording.tracks.extra[t]?.[i]?.toFixed(3)}`).join(' '));
