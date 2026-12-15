// @ts-nocheck
// Per seed of one phase 4 scenario: pass, failing checks (value), and the hand-to-wound distance every EVERY steps (cm).
// Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-p4.ts <scenario> [seeds 1,2,..] [track]
import { runScenario } from '../../src/harness/index.js';
import { PHASE4_SCENARIOS } from '../../src/harness/scenarios/phase4/index.js';
import { createWorld } from '../../src/world/index.js';
const name = process.argv[2], seeds = (process.argv[3] ?? '1,2,3,4,5,6,7,8,9,10').split(',').map(Number), track = process.argv[4] ?? 'handWound';
const sc = PHASE4_SCENARIOS.find((s) => s.name === name);
const every = Number(process.env.EVERY ?? 15);
for (const seed of seeds) {
  const [r] = await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
  const tr = r.recording.tracks.extra[track] ?? [];
  const row = []; for (let i = 0; i < r.recording.steps; i += every) row.push(tr[i] === undefined || Number.isNaN(tr[i]) ? '  .' : (100 * tr[i]).toFixed(0).padStart(3));
  console.log(String(seed).padStart(2), r.pass ? 'ok  ' : 'FAIL', r.checks.filter((c) => !c.pass).map((c) => `${c.name.slice(0, 50)}=${typeof c.value === 'number' ? c.value.toFixed(3) : c.value}`).join('; '));
  if (process.env.TRACK) console.log('   ', row.join(''));
}
process.exit(0);
